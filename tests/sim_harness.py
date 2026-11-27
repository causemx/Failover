"""Discrete-time simulated network of Election nodes (fake clock, lossy links, partitions)."""

from __future__ import annotations

import random
from collections import defaultdict
from dataclasses import dataclass, field
from typing import Any

from swarm_failover.election import Election, ElectionConfig, Role
from swarm_failover.messages import Message, MsgType


@dataclass
class _InFlight:
    deliver_at: float
    dest: int
    msg: Message


@dataclass
class SimSwarm:
    n: int = 4
    drop: float = 0.0
    latency: float = 0.02
    hb_period: float = 0.2
    dt: float = 0.05
    seed: int = 1
    cfg: ElectionConfig = field(default_factory=ElectionConfig)

    def __post_init__(self) -> None:
        self.now = 0.0
        self.rng = random.Random(self.seed)
        self.alive: set[int] = set(range(1, self.n + 1))
        self.health: dict[int, bool] = {i: True for i in self.alive}
        self.battery: dict[int, float] = {i: 100.0 for i in self.alive}
        self.partition: dict[int, int] = {}  # sys_id -> group; empty = fully connected
        self.queue: list[_InFlight] = []
        self.leaders_per_term: dict[int, set[int]] = defaultdict(set)
        self.max_simultaneous_leaders = 0
        self.nodes: dict[int, Election] = {
            i: Election(i, self._sender(i), self.cfg, now=0.0) for i in self.alive
        }
        self._next_hb = 0.0

    # ---------------------------------------------------------------- network
    def _sender(self, src: int):
        def send(mtype: MsgType, payload: dict[str, Any], term: int) -> None:
            self._broadcast(src, Message(type=mtype, sender_id=src, term=term,
                                         payload=payload, timestamp=self.now))
        return send

    def _reachable(self, a: int, b: int) -> bool:
        if not self.partition:
            return True
        return self.partition.get(a, 0) == self.partition.get(b, 0)

    def _broadcast(self, src: int, msg: Message) -> None:
        if src not in self.alive:
            return
        for dest in self.nodes:
            if dest == src or not self._reachable(src, dest):
                continue
            if self.drop and self.rng.random() < self.drop:
                continue
            self.queue.append(_InFlight(self.now + self.latency, dest, msg))

    # ---------------------------------------------------------------- simulation
    def step(self) -> None:
        self.now += self.dt
        due = [m for m in self.queue if m.deliver_at <= self.now]
        self.queue = [m for m in self.queue if m.deliver_at > self.now]
        for m in due:
            if m.dest in self.alive:
                self.nodes[m.dest].handle(m.msg, self.now)
        for i in sorted(self.alive):
            self.nodes[i].update_self(self.health[i], self.battery[i], self.now)
            self.nodes[i].tick(self.now)
        if self.now >= self._next_hb:
            self._next_hb = self.now + self.hb_period
            for i in sorted(self.alive):
                e = self.nodes[i]
                self._broadcast(i, Message(type=MsgType.HEARTBEAT, sender_id=i, term=e.term, timestamp=self.now,
                                           payload={"role": e.role.value, "health_ok": self.health[i],
                                                    "priority": list(e.priority)}))
        leaders = self.leaders()
        self.max_simultaneous_leaders = max(self.max_simultaneous_leaders, len(leaders))
        for i in leaders:
            self.leaders_per_term[self.nodes[i].term].add(i)

    def run(self, seconds: float) -> None:
        end = self.now + seconds
        while self.now < end - 1e-9:
            self.step()

    def run_until(self, predicate, timeout: float) -> float:
        """Step until predicate() is true; return the elapsed sim time (raises on timeout)."""
        t0 = self.now
        while not predicate():
            if self.now - t0 > timeout:
                raise TimeoutError(f"condition not met within {timeout}s")
            self.step()
        return self.now - t0

    # ---------------------------------------------------------------- control & queries
    def kill(self, i: int) -> None:
        self.alive.discard(i)

    def revive(self, i: int, fresh_state: bool = False) -> None:
        if fresh_state:
            self.nodes[i] = Election(i, self._sender(i), self.cfg, now=self.now)
        self.alive.add(i)

    def leaders(self) -> list[int]:
        return [i for i in sorted(self.alive) if self.nodes[i].role is Role.LEADER]

    def sole_leader(self) -> int | None:
        ls = self.leaders()
        return ls[0] if len(ls) == 1 else None

    def agreed(self) -> bool:
        """Exactly one leader and every live node follows it in the same term."""
        ldr = self.sole_leader()
        if ldr is None:
            return False
        t = self.nodes[ldr].term
        return all(self.nodes[i].leader_id == ldr and self.nodes[i].term == t for i in self.alive)

    def assert_one_leader_per_term(self) -> None:
        bad = {t: ids for t, ids in self.leaders_per_term.items() if len(ids) > 1}
        assert not bad, f"multiple leaders in the same term: {bad}"
