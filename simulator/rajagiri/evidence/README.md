# Rajagiri CARLA simulation evidence

Captured in the Rajagiri visual revision using CARLA 0.9.16. The run reached the bus bay, stopped there and returned to the main gate via the Auditorium loop. Two separate controlled simulator scenarios exercised the forward obstacle check and pedestrian yielding.

[Simulator pull request #1](https://github.com/gilbert7545/Autonomous-vehicle/pull/1) · [ECE Beta2 project board](https://github.com/users/jefinjans/projects/1)

## Map and complete journey

[![OpenDRIVE mission map](15-opendrive-mission-map.png)](15-opendrive-mission-map.png)

The route diagram uses the same OpenDRIVE network and mission waypoints as the simulator. Blue is outbound and amber is the return leg.

| Evidence | Capture |
|---|---|
| Aerial campus view | [Rendered aerial overview](01-route-aerial.png) |
| Departure | [Main-gate departure](02-mission-departure.png) |
| Outbound journey | [Entry road](03-journey-entry-road.png), [campus segment](04-journey-campus.png), [bus bay approach](05-journey-bay-approach.png) |
| Bus bay stop | [Vehicle stopped at the bay](06-mission-bus-bay-stop.png) |
| Return journey | [Auditorium return loop](07-return-loop.png), [return through campus](08-return-campus.png), [vehicle back at the main gate](09-mission-returned-to-gate.png) |

## Obstacle detection and braking

The staged stationary vehicle triggered the mission's forward CARLA ray check. The mission reported `Obstacle detected` and applied full braking (`brake=1.00`).

[Obstacle ahead](10-obstacle-on-route.png) · [Vehicle braking after detection](11-obstacle-detected-braking.png)

## Pedestrian crossing

In the controlled crossing scenario on road 4, the mission reported `Waiting for crossing` and applied full braking (`brake=1.00`). It resumed after the pedestrian cleared its path.

[Vehicle yielding for pedestrian](12-yield-for-pedestrian.png) · [Crossing from above](13-crossing-overview.png) · [Drive resumes](14-resume-after-crossing.png)

## Existing campus visuals

[Entrance sequence and streetscape](../Rajagiri_Visual_Revision/Entrance_Preview/) · [Bus bay overview](../Rajagiri_Visual_Revision/rajagiri_finished_bus_bay.png) · [Campus overhead](../Rajagiri_Visual_Revision/rajagiri_updated_overhead.png)

Graphics refinement stays open. The current renders are evidence of the working simulator and the scenarios exercised.
