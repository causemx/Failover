"""Election state-machine tests - no PX4, fake clock, simulated network."""

from __future__ import annotations

import pytest

from swarm_failover.election import Election, ElectionConfig, Role, compute_priority
from swarm_failover.messages import Message, MsgType

from .sim_harness import SimSwarm


def test_priority_ordering():
    assert compute_priority(True, 90, 1) > compute_priority(True, 90, 2)       # lower id wins ties
    assert compute_priority(True, 90, 4) > compute_priority(True, 30, 1)       # battery bucket beats id
    assert compute_priority(True, 10, 4) > compute_priority(False, 100, 1)     # health beats everything
    assert compute_priority(True, 76, 1) > compute_priority(True, 99, 2)       # same bucket -> id decides


def test_normal_startup_election():
    s = SimSwarm(n=4)
    s.run_until(s.agreed, timeout=5)
    assert s.sole_leader() == 1
    s.run(5)
    assert s.agreed() and s.sole_leader() == 1
    s.assert_one_leader_per_term()
    assert s.max_simultaneous_leaders == 1


def test_leader_failure_failover_under_3s():
    s = SimSwarm(n=4)
    s.run_until(s.agreed, timeout=5)
    s.run(2)
    old_term = s.nodes[1].term
    s.kill(1)
    t = s.run_until(lambda: s.agreed() and s.sole_leader() == 2, timeout=5)
    assert t < 3.0, f"failover took {t:.2f}s"
    assert s.nodes[2].term > old_term
    s.assert_one_leader_per_term()


def test_two_consecutive_failures():
    s = SimSwarm(n=4)
    s.run_until(s.agreed, timeout=5)
    s.kill(1)
    s.run_until(lambda: s.agreed() and s.sole_leader() == 2, timeout=5)
    s.run(2)
    s.kill(2)
    t = s.run_until(lambda: s.agreed() and s.sole_leader() == 3, timeout=5)
    assert t < 3.0
    s.run(3)
    assert s.agreed() and s.sole_leader() == 3
    s.assert_one_leader_per_term()


def test_simultaneous_candidates():
    """Every follower times out at the same instant -> still exactly one winner."""
    s = SimSwarm(n=6)
    s.run_until(s.agreed, timeout=5)
    s.kill(1)
    # align all timers so every survivor starts an election in the same tick
    for i in s.alive:
        s.nodes[i]._leader_last_seen = s.now
    s.run_until(lambda: s.agreed(), timeout=5)
    assert s.sole_leader() == 2
    s.assert_one_leader_per_term()
    assert s.max_simultaneous_leaders == 1


@pytest.mark.parametrize("seed", [1, 2, 3, 4, 5])
def test_packet_loss_converges(seed):
    s = SimSwarm(n=4, drop=0.2, seed=seed)
    s.run_until(s.agreed, timeout=10)
    s.kill(s.sole_leader())
    s.run_until(s.agreed, timeout=10)
    s.run(5)
    assert len(s.leaders()) == 1  # stable single leader after convergence


def test_old_leader_returns_with_stale_state_does_not_preempt():
    s = SimSwarm(n=4)
    s.run_until(s.agreed, timeout=5)
    s.kill(1)
    s.run_until(lambda: s.agreed() and s.sole_leader() == 2, timeout=5)
    s.run(1)
    # node 1 comes back still believing it is LEADER of an old term
    assert s.nodes[1].role is Role.LEADER
    s.revive(1)
    s.run(3)
    assert s.agreed() and s.sole_leader() == 2
    assert s.nodes[1].role is Role.FOLLOWER and s.nodes[1].leader_id == 2


def test_old_leader_returns_fresh_process_does_not_preempt():
    s = SimSwarm(n=4)
    s.run_until(s.agreed, timeout=5)
    s.kill(1)
    s.run_until(lambda: s.agreed() and s.sole_leader() == 2, timeout=5)
    s.revive(1, fresh_state=True)
    s.run(5)
    assert s.agreed() and s.sole_leader() == 2


def test_unhealthy_high_priority_node_never_leads():
    s = SimSwarm(n=4)
    s.health[1] = False
    s.run_until(lambda: s.sole_leader() is not None, timeout=5)
    s.run(5)
    assert s.sole_leader() == 2
    assert all(1 not in ids for ids in s.leaders_per_term.values())


def test_leader_becomes_unhealthy_steps_down():
    s = SimSwarm(n=4)
    s.run_until(s.agreed, timeout=5)
    s.health[1] = False   # e.g. low battery: node keeps talking but must hand over
    t = s.run_until(lambda: s.sole_leader() == 2, timeout=5)
    assert t < 3.0
    s.run(5)
    assert s.sole_leader() == 2 and s.nodes[1].role is Role.FOLLOWER


def test_split_brain_resolves_after_partition_heals():
    s = SimSwarm(n=4)
    s.run_until(s.agreed, timeout=5)
    s.partition = {1: 0, 2: 0, 3: 1, 4: 1}
    s.run(5)
    assert sorted(s.leaders()) == [1, 3]        # each side elected its own leader
    s.partition = {}
    s.run_until(s.agreed, timeout=5)
    s.run(3)
    assert len(s.leaders()) == 1 and s.agreed()


def test_same_term_split_brain_higher_priority_wins():
    sent: list[tuple[MsgType, int]] = []
    e = Election(3, lambda t, p, term: sent.append((t, term)), ElectionConfig(), now=0.0)
    e.tick(2.0)                       # no leader heard -> candidate in term 1
    e.tick(2.6)                       # no ELECTION_OK -> leader
    assert e.role is Role.LEADER and e.term == 1
    hb = Message(MsgType.HEARTBEAT, sender_id=2, term=1,
                 payload={"role": "LEADER", "health_ok": True, "priority": [1, 4, -2]})
    e.handle(hb, 2.7)
    assert e.role is Role.FOLLOWER and e.leader_id == 2


def test_lower_term_messages_ignored():
    e = Election(2, lambda *a: None, ElectionConfig(), now=0.0)
    e.handle(Message(MsgType.COORDINATOR, sender_id=1, term=5, payload={"priority": [1, 4, -1]}), 0.1)
    assert e.leader_id == 1 and e.term == 5
    e.handle(Message(MsgType.COORDINATOR, sender_id=3, term=4, payload={"priority": [1, 4, -3]}), 0.2)
    assert e.leader_id == 1 and e.term == 5
