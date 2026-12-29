# M2 — Perception

## Team members

- Dhrishya Pradeep
- Kaashinath P Menon
- Malavika V

## Scope

Camera and LiDAR perception, road lanes, obstacles and pedestrians.

## Current demo

The scripted CARLA demo uses forward ray checks for obstacles and a staged crossing actor for pedestrian yielding. The captured obstacle and crossing runs each logged full braking. These runs verify simulated responses. The separate camera and LiDAR pipeline has no acceptance run recorded in this repository.

## Evidence

- [Obstacle detected and braking](../simulator/rajagiri/evidence/11-obstacle-detected-braking.png)
- [Full simulator gallery and recorded checks](../simulator/rajagiri/evidence/README.md)
- [Implementation and evidence in PR #1](https://github.com/gilbert7545/Autonomous-vehicle/pull/1)
