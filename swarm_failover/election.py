"""Leader election: a simple Bully algorithm with term numbers.

Pure state machine - no MAVSDK, no sockets, no wall clock. The caller passes
`now` into every method and supplies a `send(type, payload, term)` callback,
which makes this fully unit-testable with a fake clock and a fake network.

States
------
FOLLOWER  --leader lost / timeout-->           CANDIDATE (term += 1, send ELECTION)
CANDIDATE --no ELECTION_OK in election_timeout--> LEADER (send COORDINATOR)
CANDIDATE --ELECTION_OK, then no COORDINATOR--> CANDIDATE again (term += 1)
CANDIDATE/LEADER --higher term or higher-priority leader seen--> FOLLOWER
LEADER    --local health fails-->               FOLLOWER (steps down)

Rules
-----
* priority = (health_ok, battery bucket, -sys_id); bigger wins, so ties go to the lowest sys_id.
* Unhealthy nodes never start or win an election.
* Messages with a lower term are ignored (a current leader re-announces itself to stale electors).
* A healthy current leader is never pre-empted: if anyone calls an election (packet loss, a
  node coming back), it answers with ELECTION_OK + COORDINATOR in the new term and stays leader.
* Split brain (two leaders): higher term wins; same term -> higher priority wins.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import Enum
from typing import Any, Callable

from .messages import Message, MsgType, parse_priority

Priority = tuple[int, int, int]
SendFn = Callable[[MsgType, dict[str, Any], int], None]
LogFn = Callable[[str], None]
RoleChangeFn = Callable[["Role", "Role"], None]


class Role(str, Enum):
    FOLLOWER = "FOLLOWER"
    CANDIDATE = "CANDIDATE"
    LEADER = "LEADER"


@dataclass
class ElectionConfig:
    leader_timeout: float = 1.5       # no word from the leader this long -> leader failed
    election_timeout: float = 0.5     # candidate wins if nobody higher answers within this
    coordinator_timeout: float = 1.5  # after ELECTION_OK, wait this long for a COORDINATOR
    battery_bucket_pct: float = 25.0  # coarse buckets so tiny battery differences don't matter


def compute_priority(health_ok: bool, battery_pct: float, sys_id: int,
                     bucket_pct: float = 25.0) -> Priority:
    """Bigger tuple = better leader. Healthy first, then battery bucket, then lowest sys_id."""
    bucket = int(max(0.0, min(100.0, battery_pct)) // bucket_pct)
    return (1 if health_ok else 0, bucket, -sys_id)


class Election:
    """Bully-with-terms election state machine for one node."""

    def __init__(self, sys_id: int, send: SendFn, cfg: ElectionConfig | None = None,
                 now: float = 0.0, log: LogFn | None = None,
                 on_role_change: RoleChangeFn | None = None) -> None:
        self.sys_id = sys_id
        self.cfg = cfg or ElectionConfig()
        self._send = send
        self._log = log or (lambda _m: None)
        self._on_role_change = on_role_change

        self.role = Role.FOLLOWER
        self.term = 0
        self.leader_id: int | None = None
        self._leader_priority: Priority | None = None
        # Startup grace: wait one leader_timeout to hear an existing leader before electing.
        self._leader_last_seen = now

        self._health_ok = True
        self._battery_pct = 100.0

        self._candidate_since = 0.0
        self._got_ok = False
        self._ok_at = 0.0

    # ------------------------------------------------------------------ properties
    @property
    def priority(self) -> Priority:
        return compute_priority(self._health_ok, self._battery_pct, self.sys_id,
                                self.cfg.battery_bucket_pct)

    @property
    def is_leader(self) -> bool:
        return self.role is Role.LEADER

    @property
    def health_ok(self) -> bool:
        return self._health_ok

    # ------------------------------------------------------------------ inputs
    def update_self(self, health_ok: bool, battery_pct: float, now: float) -> None:
        """Feed local health. An unhealthy leader/candidate steps down immediately."""
        self._health_ok = health_ok
        self._battery_pct = battery_pct
        if not health_ok and self.role is not Role.FOLLOWER:
            self._log("local health failed -> stepping down")
            self._become_follower(None, None, now)

    def handle(self, msg: Message, now: float) -> None:
        """Process one swarm message."""
        if msg.sender_id == self.sys_id:
            return
        if msg.type is MsgType.ELECTION_OK and msg.term != self.term:
            return
        if msg.term < self.term:
            # Stale node trying to elect or claim leadership: remind it who's in charge.
            if self.role is Role.LEADER and msg.type in (MsgType.ELECTION, MsgType.COORDINATOR):
                self._announce()
            return

        sender_prio = parse_priority(msg.payload.get("priority")) or (0, 0, -msg.sender_id)

        if msg.type is MsgType.ELECTION:
            self._on_election(msg, sender_prio, now)
        elif msg.type is MsgType.ELECTION_OK:
            # OKs are broadcast: only one from a node that outranks me means "back off".
            if self.role is Role.CANDIDATE and sender_prio > self.priority:
                self._got_ok = True
                self._ok_at = now
        elif msg.type is MsgType.COORDINATOR:
            self._on_coordinator(msg, sender_prio, now)
        elif msg.type in (MsgType.HEARTBEAT, MsgType.LEADER_STATE):
            self._on_status(msg, sender_prio, now)

    def tick(self, now: float) -> None:
        """Advance timers. Call at ~10-20 Hz."""
        if self.role is Role.FOLLOWER:
            if not self._health_ok:
                return
            if now - self._leader_last_seen > self.cfg.leader_timeout:
                if self.leader_id is not None:
                    self._log(f"leader {self.leader_id} timed out")
                self.leader_id = None
                self._start_candidacy(self.term + 1, now)
        elif self.role is Role.CANDIDATE:
            if not self._health_ok:
                self._become_follower(None, None, now)
            elif not self._got_ok and now - self._candidate_since >= self.cfg.election_timeout:
                self._become_leader(now)
            elif self._got_ok and now - self._ok_at > self.cfg.coordinator_timeout:
                self._log("got ELECTION_OK but no COORDINATOR -> re-electing")
                self._start_candidacy(self.term + 1, now)

    # ------------------------------------------------------------------ handlers
    def _on_election(self, msg: Message, sender_prio: Priority, now: float) -> None:
        new_term = msg.term
        if self.role is Role.LEADER and self._health_ok:
            # Healthy leader: no pre-emption. Pull everyone into the new term under us.
            self.term = new_term
            self._send(MsgType.ELECTION_OK, {"priority": list(self.priority)}, self.term)
            self._announce()
            return
        if self._health_ok and self.priority > sender_prio:
            # Bully: I outrank the sender. Tell it to back off and run for this term myself.
            already_running = self.role is Role.CANDIDATE and self.term == new_term
            self.term = new_term
            self._send(MsgType.ELECTION_OK, {"priority": list(self.priority)}, self.term)
            if not already_running:
                self._start_candidacy(new_term, now)
        else:
            # Sender outranks me: defer and wait for its COORDINATOR (timeout = leader_timeout).
            if new_term > self.term or self.role is not Role.FOLLOWER:
                self.term = new_term
                self._become_follower(None, None, now)

    def _on_coordinator(self, msg: Message, sender_prio: Priority, now: float) -> None:
        if (self.role is Role.LEADER and msg.term == self.term
                and self._health_ok and self.priority > sender_prio):
            self._announce()  # same-term split brain and I win: re-assert
            return
        self.term = msg.term
        self._become_follower(msg.sender_id, sender_prio, now)

    def _on_status(self, msg: Message, sender_prio: Priority, now: float) -> None:
        claims_leader = (msg.type is MsgType.LEADER_STATE
                         or msg.payload.get("role") == Role.LEADER.value)
        sender_healthy = bool(msg.payload.get("health_ok", True))

        if msg.term > self.term:
            self.term = msg.term
            if self.role is not Role.FOLLOWER:
                self._log(f"saw higher term {msg.term} from {msg.sender_id} -> stepping down")
            self._become_follower(None, None, now, keep_timer=False)

        if claims_leader and sender_healthy:
            if self.role is Role.LEADER:
                if self._health_ok and self.priority > sender_prio:
                    return  # it will step down when it hears my heartbeat
                self._log(f"split brain: yielding to leader {msg.sender_id}")
                self._become_follower(msg.sender_id, sender_prio, now)
            elif self.role is Role.CANDIDATE:
                self._become_follower(msg.sender_id, sender_prio, now)
            else:
                stale = now - self._leader_last_seen > self.cfg.leader_timeout
                if (self.leader_id in (None, msg.sender_id) or stale
                        or self._leader_priority is None or sender_prio > self._leader_priority):
                    self._become_follower(msg.sender_id, sender_prio, now)
        elif msg.sender_id == self.leader_id and self.role is Role.FOLLOWER:
            # Our leader stepped down (role changed) or reports itself unhealthy: elect now.
            self._log(f"leader {msg.sender_id} stepped down / unhealthy")
            self.leader_id = None
            self._leader_priority = None
            self._leader_last_seen = -math.inf

    # ------------------------------------------------------------------ transitions
    def _start_candidacy(self, term: int, now: float) -> None:
        if not self._health_ok:
            return
        self.term = term
        self.leader_id = None
        self._candidate_since = now
        self._got_ok = False
        self._set_role(Role.CANDIDATE)
        self._send(MsgType.ELECTION, {"priority": list(self.priority)}, self.term)

    def _become_leader(self, now: float) -> None:
        self.leader_id = self.sys_id
        self._leader_priority = self.priority
        self._leader_last_seen = now
        self._set_role(Role.LEADER)
        self._announce()

    def _become_follower(self, leader_id: int | None, leader_prio: Priority | None,
                         now: float, keep_timer: bool = False) -> None:
        self.leader_id = leader_id
        self._leader_priority = leader_prio
        if not keep_timer:
            self._leader_last_seen = now
        self._set_role(Role.FOLLOWER)

    def _announce(self) -> None:
        self._send(MsgType.COORDINATOR, {"priority": list(self.priority)}, self.term)

    def _set_role(self, new: Role) -> None:
        old = self.role
        if old is new:
            return
        self.role = new
        self._log(f"role {old.value} -> {new.value} (term {self.term})")
        if self._on_role_change:
            self._on_role_change(old, new)
