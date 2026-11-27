import pytest

from swarm_failover.config import MissionConfig, Waypoint
from swarm_failover.follower import apply_separation, assign_slot, follower_setpoint
from swarm_failover.geo import bearing_deg, body_to_ne, distance_m, ne_offset, offset_latlon
from swarm_failover.leader import MissionRunner, Phase
from swarm_failover.models import PeerState, Setpoint, VehicleState

HOME = (47.397742, 8.545594)


def test_offset_roundtrip():
    lat, lon = offset_latlon(*HOME, 30.0, -40.0)
    dn, de = ne_offset(*HOME, lat, lon)
    assert dn == pytest.approx(30.0, abs=0.01) and de == pytest.approx(-40.0, abs=0.01)
    assert distance_m(*HOME, lat, lon) == pytest.approx(50.0, abs=0.02)


def test_bearing_and_rotation():
    lat, lon = offset_latlon(*HOME, 0.0, 10.0)
    assert bearing_deg(*HOME, lat, lon) == pytest.approx(90.0, abs=0.01)
    dn, de = body_to_ne(-5.0, 0.0, 90.0)   # 5 m behind an east-facing leader = 5 m west
    assert dn == pytest.approx(0.0, abs=1e-9) and de == pytest.approx(-5.0)


def test_slot_assignment_shifts_after_failover():
    assert assign_slot(3, [3, 4]) == 0     # drone 2 became leader: 3 moves up to slot 0
    assert assign_slot(4, [3, 4]) == 1
    assert assign_slot(4, [2, 3]) == 2


def test_follower_setpoint_offset():
    leader = PeerState(sys_id=1, lat=HOME[0], lon=HOME[1], alt_amsl=500.0, heading_deg=0.0)
    sp = follower_setpoint(leader, (-6.0, 6.0, 1.0))
    dn, de = ne_offset(*HOME, sp.lat, sp.lon)
    assert dn == pytest.approx(-6.0, abs=0.01) and de == pytest.approx(6.0, abs=0.01)
    assert sp.alt_amsl == 501.0


def test_separation_pushes_away():
    plat, plon = offset_latlon(*HOME, 0.0, 1.0)  # peer 1 m east of me
    peer = PeerState(sys_id=2, lat=plat, lon=plon, alt_amsl=500.0)
    tgt = Setpoint(plat, plon, 500.0, 0.0)
    sp, who = apply_separation(HOME[0], HOME[1], 500.0, tgt, [peer], 3.0, 3.0)
    assert who == 2
    dn, de = ne_offset(*HOME, sp.lat, sp.lon)
    assert de == pytest.approx(-3.0, abs=0.01)   # pushed west, away from the peer
    sp2, who2 = apply_separation(HOME[0], HOME[1], 520.0, tgt, [peer], 3.0, 3.0)
    assert who2 is None and sp2 == tgt


def test_mission_runner_advances_and_resumes():
    wps = [Waypoint(*offset_latlon(*HOME, 50, 0), 15), Waypoint(*offset_latlon(*HOME, 50, 50), 15)]
    m = MissionRunner(MissionConfig(waypoints=wps))
    st = VehicleState(lat=HOME[0], lon=HOME[1], alt_amsl=503.0, home_alt_amsl=488.0)
    assert m.setpoint(st) is None              # WAITING
    m.start()
    sp = m.setpoint(st)
    assert distance_m(st.lat, st.lon, sp.lat, sp.lon) == pytest.approx(6.0, abs=0.05)  # carrot
    st.lat, st.lon = wps[0].lat, wps[0].lon
    m.setpoint(st)
    assert m.index == 1
    m2 = MissionRunner(MissionConfig(waypoints=wps))
    m2.resume_from(1, "MISSION")
    assert m2.index == 1 and m2.phase is Phase.MISSION
    m2.resume_from(0, "WAITING")                # never goes backwards
    assert m2.index == 1
    m2.resume_from(2, "MISSION")
    assert m2.phase is Phase.DONE
