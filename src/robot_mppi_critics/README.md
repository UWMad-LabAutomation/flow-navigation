# FLOW motion scoring for Nav2 MPPI

## Lab corridor travel

The expanded height-aware lab loads [LateralVelocityCritic](src/lateral_velocity_critic.cpp).
[Lab configuration](../robot_navigation/robot_navigation/lab_heights.py)
passes it the [limiter's](../robot_navigation/robot_navigation/lateral_gate.py)
0.05 m/s lateral cap and the same rectangles for the mill and doorways.

Outside those rectangles, each proposed trajectory pays for sideways
distance above the cap. The score is `24 × dt × sum(max(0, |vy| − cap))`.
This encourages turning into a hallway before the downstream limiter has
to intervene. The preference switches off within 0.75 m of the goal for
final alignment. The limiter, height checks and collision monitor still
apply. The [Dock 4 run](../../Progress_Reports/lab_sim_to_real_2026-12-23/results.txt)
includes the command trace summary.

## Hybrid A* transit

[ForwardTravelCritic](src/forward_travel_critic.cpp) scores body-frame
velocity outside a 15° forward cone with
`max(abs(vy) − tan(half_angle) × max(vx, 0), 0)`. Its weight drops from
60 to 2 when both conditions hold.

- The heading is within 0.5 rad of the local route.
- A known lethal cell is 0.36–1.90 m ahead and within ±0.48 m laterally.
  Unknown cells never trigger the reduction.

Hybrid A* pairs this preference with PathAngle and PreferForward. Flat Omni
permits planned lateral approaches. The forward camera has side and rear
blind spots in every mode.
