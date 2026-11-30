# Swarm Failover - PX4 + MAVSDK-Python

A leader-follower drone swarm with automatic leader failover. One drone leads and flies the
mission. The other drones hold formation slots behind it. If the leader fails, the remaining
drones elect a new leader within about 2-2.5 s, and the new leader resumes the mission from the
last waypoint the old leader reported.

Each drone runs its own **agent process** (standing in for its companion computer). Each agent
has its own `mavsdk_server`. Drones talk to each other over a separate UDP swarm network, not
over MAVLink.
