# Autonomous Vehicle Simulation of Rajagiri Valley Campus

ECE Beta2 built a CARLA digital twin of the campus route. The vehicle drives from the main gate to the bus bay, stops, and returns via the Auditorium loop. The demo also includes a live campus map, a forward obstacle check and a pedestrian crossing scenario.

[Run the simulator](simulator/rajagiri/README.md) · [Screenshots and test results](simulator/rajagiri/evidence/README.md) · [ECE Beta2 project board](https://github.com/users/jefinjans/projects/1/views/1)

![CARLA vehicle at the Rajagiri campus entrance](simulator/rajagiri/evidence/02-mission-departure.png)

## Current demo

- CARLA 0.9.16, Python 3.12 x64, PowerShell on Windows, and OpenDRIVE maps.
- The recorded run completed the outbound and return legs. In separate controlled scenarios, the vehicle braked for a stopped car, yielded for a pedestrian and resumed after the crossing.
- OpenDRIVE validation covered 132 roads, 18 junctions, 97 movements and 9 directed loops. The CARLA map parser traversed all nine loops and matched 163 driving-lane successor sets.
- [Graphics refinement](https://github.com/gilbert7545/Autonomous-vehicle/issues/2) remains open. [PR #1](https://github.com/gilbert7545/Autonomous-vehicle/pull/1) tracks the simulator, evidence and documentation.

## Team modules

- [M1 — Digital Twin & Integration](M1_Digital_Twin_Integration/)
- [M2 — Perception](M2_Perception/)
- [M3 — Localisation & Mapping](M3_Localization_Mapping/)
- [M4 — Planning & Behaviour](M4_Planning_Behaviour/)
- [M5 — Control & Vehicle Model](M5_Control_Vehicle_Model/)
