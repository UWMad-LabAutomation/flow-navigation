# Forward travel preference for FLOW MPPI

Jazzy’s `mppi::critics::ForwardTravelCritic` scores body-frame velocities outside
a 15° forward cone using `max(abs(vy) - tan(half_angle) * max(vx, 0), 0)`.
The weight drops from 60 to 2 when both conditions hold.

- Heading is within 0.5 rad of the local route.
- A known lethal costmap cell lies 0.36–1.90 m ahead and within ±0.48 m laterally.
  Unknown cells never trigger this reduction.

Omni retains lateral corrections and avoidance. Hybrid A* transit pairs this
critic with PathAngle and PreferForward. Reverse is limited to 0.10 m/s.
Footprint checks, speed limiting and collision monitoring remain active.
Unit tests cover cone boundaries, heading alignment, lethal obstacles and unknown cells.
The forward camera has side and rear blind spots. Hardware validation is pending.
