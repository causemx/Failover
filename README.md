# Swarm Failover - PX4 + MAVSDK-Python

A leader-follower drone swarm with automatic leader failover. One drone leads and flies the
mission. The other drones hold formation slots behind it. If the leader fails, the remaining
drones elect a new leader within about 2-2.5 s, and the new leader resumes the mission from the
last waypoint the old leader reported.

Each drone runs its own **agent process** (standing in for its companion computer). Each agent
has its own `mavsdk_server`. Drones talk to each other over a separate UDP swarm network, not
over MAVLink.

---

## 1. Design note

### State machine (per drone)

```
             leader heartbeat lost (1.5 s) / leader unhealthy / no leader at startup
   ┌──────────┐ ─────────────────────────────────────────────▶ ┌───────────┐
   │ FOLLOWER │                                                 │ CANDIDATE │  term += 1, send ELECTION
   └──────────┘ ◀──── ELECTION_OK from higher node, COORDINATOR, └───────────┘
        ▲             or a leader heartbeat in my term                │
        │                                                             │ no ELECTION_OK from a higher-
        │  higher term seen / higher-priority leader in same term     │ priority node within 0.5 s
        │  / my own health fails (step down -> RTL)                   ▼
        │                                                       ┌──────────┐
        └────────────────────────────────────────────────────── │  LEADER  │ COORDINATOR, LEADER_STATE 5 Hz
                                                                └──────────┘
```

**Election = Bully + term numbers.**
- Priority is `(health_ok, battery_bucket, -sys_id)`. Bigger wins, so a healthy drone with more
  battery wins, and a tie goes to the lowest sys_id.
- Unhealthy nodes never run for leader or win.
- Messages from a lower term are ignored.
- **No pre-emption.** If a healthy leader receives an ELECTION (for example from a node that came
  back, or one that lost a few packets), it pulls everyone into the new term with
  ELECTION_OK + COORDINATOR and stays leader.
- **Split brain.** A higher term wins. Within the same term, the higher priority wins and the
  other leader steps down as soon as it hears the winner's heartbeat.

### Failover message sequence (leader 1 dies, 4 drones)

```
t=0.0   drone 1 (leader) PX4 crashes
t≈1.0   drone 1 agent: no position update for 1.0 s  -> telemetry_stale
t≈1.5   + 0.5 s debounce -> UNHEALTHY -> steps down, heartbeat says role=FOLLOWER, health_ok=false
t≈1.7   drones 2,3,4 see "leader stepped down" -> CANDIDATE term 2, ELECTION broadcast
        drone 2 outranks 3 and 4 -> ELECTION_OK; 3 and 4 back off
t≈2.2   drone 2 got no OK from anyone higher -> LEADER, COORDINATOR(term 2)
        drone 2 resumes the mission at the cached mission_index; 3 and 4 shift to slots 0 and 1
```

If the agent process (companion computer) dies instead, the path is
`leader_timeout 1.5 s + election 0.5 s ≈ 2.0 s`.

### Timing budget

| Step | Time |
|---|---|
| Fault detection: heartbeat timeout, or telemetry stale + debounce | 1.5 s |
| Heartbeat period (worst-case extra delay) | 0.2 s |
| Election timeout | 0.5 s |
| **Total (target < 3 s)** | **≈ 2.0 - 2.5 s** |

Measured in mock runs: 2.12 s (agent killed), 2.27 s and 2.43 s (vehicle crash, twice in a row).

### Design decisions
- **Shared frame = GPS.** Every PX4 instance has its own NED origin, so all formation maths is
  done on lat/lon (`geo.py`). Setpoints are sent with `offboard.set_position_global(...)` using
  AMSL altitude. The leader also flies the mission with offboard setpoints rather than
  `goto_location`. Every role then uses the same 10 Hz setpoint stream, which keeps flowing
  through role changes, so PX4 never sees an offboard gap.
- **Followers shift slots.** After any leadership change, the healthy followers sort by sys_id
  and take slots 0, 1, 2… Each drone computes the same assignment locally from heartbeats, so no
  extra messages are needed and the formation has no hole where the new leader used to fly.
- **The leader flies a "carrot".** It chases a point 6 m ahead on the path instead of jumping to
  the waypoint, which limits its speed so the followers can keep up.
- **Health latches once airborne.** A drone that becomes unhealthy in flight hands over
  leadership, goes to RTL, and leaves the swarm for good. It keeps sending heartbeats marked
  unhealthy so the others still know where it is.
- **Collision avoidance (simple).** If any airborne peer is closer than 3 m, the setpoint is
  replaced with a point 3 m directly away from it.
- **Swarm link loss.** If a drone hears nothing from any peer for 5 s it hovers. After 15 s it
  goes to RTL. Note that the last surviving drone of a swarm will also RTL, because it cannot
  tell "everyone else died" apart from "my radio died".

---

## 2. Project layout

```
swarm_failover/
  config.py        dataclass config + CLI args (all timeouts, ports, offsets, mission)
  messages.py      JSON schema, encode/decode with validation (protocol version field)
  comms.py         async UDP transport (unicast for SITL, multicast for real hardware)
  vehicle.py       MAVSDK wrapper: connect, telemetry, arm/takeoff, offboard, land, RTL
  mock_vehicle.py  kinematic stand-in with the same interface (no PX4 needed)
  health.py        self-health monitor (link, stale telemetry, GPS, battery, failsafe mode)
  election.py      pure Bully+terms state machine (no I/O, unit-tested)
  leader.py        mission runner (carrot following, resume after failover)
  follower.py      slot assignment, formation setpoint, separation
  geo.py           lat/lon <-> metres helpers
  models.py        dataclasses: VehicleState, Setpoint, PeerState
  agent.py         main entry: one per drone
scripts/
  launch_sitl.sh   start N PX4 SITL instances (Gazebo x500)
  run_swarm.sh     start N agents (Ctrl+C = everyone lands)
  kill_leader.py   fault injection + failover-time measurement
  monitor.py       live status table + leader-change events
  stop_all.sh      kill everything
tests/             election, messages, geo/formation/mission tests (no PX4 required)
```

---

## 3. Running it

### Requirements
- Ubuntu 22.04, Python 3.10+
- `pip install -r requirements.txt` (installs `mavsdk`, which bundles `mavsdk_server`, and `pytest`)
- For SITL: PX4-Autopilot v1.14+ built with `make px4_sitl`, plus Gazebo (gz)

### A. Mock mode (no PX4, runs on any machine)
```bash
./scripts/run_swarm.sh 4 --mock          # terminal 1
python3 scripts/monitor.py               # terminal 2
python3 scripts/kill_leader.py --mode simfail --delay 15 --count 2 --interval 12   # terminal 3
```

### B. PX4 SITL
```bash
# terminal 1: PX4 + Gazebo (instance i -> sys_id i+1, MAVLink udp 14540+i)
PX4_DIR=~/PX4-Autopilot ./scripts/launch_sitl.sh 4
# terminal 2: agents
./scripts/run_swarm.sh 4
# terminal 3: watch
python3 scripts/monitor.py
# terminal 4: once the swarm is flying, kill the leader's PX4 (repeat to kill a second leader)
python3 scripts/kill_leader.py --mode px4
# acceptance test: two failovers 20 s apart
python3 scripts/kill_leader.py --mode px4 --count 2 --interval 20
# cleanup
./scripts/stop_all.sh
```
Logs are written to `/tmp/swarm_logs/`, for example:
`[t=  21.64][sys=2][role=LEADER][term=2] *** I AM THE LEADER ***`

### C. Unit tests
```bash
python3 -m pytest -q
```

### Compatibility notes
- **MAVSDK connection URL.** The default is `udpin://0.0.0.0:{port}` (MAVSDK ≥ 2). For older
  mavsdk, pass `--mavlink-url-template "udp://:{port}"`.
- **PX4 model variable.** `launch_sitl.sh` uses `PX4_SIM_MODEL=gz_x500`. Some PX4 versions use
  `PX4_GZ_MODEL=x500` instead, so adjust it if Gazebo doesn't spawn the vehicle.
- **SITL failsafe params.** On connect, the agent sets `COM_RCL_EXCEPT=4` and `NAV_DLL_ACT=0`
  so offboard works without an RC transmitter. Disable this with `--no-sitl-params`, and do not
  carry these values over to real hardware without reviewing them.
- **Battery reading.** MAVSDK < 2 reports battery as 0..1 and MAVSDK ≥ 2 as 0..100. The wrapper
  normalises both.

### Real hardware checklist
1. Run each agent on its drone's companion computer with
   `--comms-mode multicast --interface-ip <wifi ip>`, and point `--mavlink-url-template` at the
   FC link (for example `serial:///dev/ttyAMA0:921600`).
2. **Add message authentication.** Swarm packets are plain JSON. Add an HMAC field in
   `messages.py` (shared key) before flying outdoors.
3. Review the PX4 failsafes (`COM_OF_LOSS_T`, `COM_OBL_RC_ACT`, RC/datalink loss) for the case
   where an agent dies while PX4 is still flying.
4. Raise `--min-separation` and the formation slot spacing to suit your GPS accuracy (RTK is
   strongly recommended for close formations).

---

## 4. Tuning (CLI flags)
`--leader-timeout 1.5  --election-timeout 0.5  --coordinator-timeout 1.5  --min-battery 20
 --min-separation 3  --link-loss-hover 5  --link-loss-rtl 15  --takeoff-alt 10  --mission-file wp.json`

Mission file format: `[{"lat": 47.3982, "lon": 8.5456, "rel_alt": 15}, ...]`
