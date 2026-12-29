# Campus Navigation Architecture

The submitted simulator runs the Rajagiri OpenDRIVE campus in CARLA 0.9.16. The [setup guide](../simulator/rajagiri/README.md) describes the Windows launcher, dependencies and validation commands. Gazebo and ROS 2 were in the original architecture plan. The current CARLA package and recorded checks document the team demo.

| Module | Role in the current demo |
| --- | --- |
| [Digital Twin and Integration](../M1_Digital_Twin_Integration/) | The launcher creates the campus world, scenery, vehicle and live map viewer. |
| [Perception](../M2_Perception/) | A forward CARLA ray check detects obstructions on the scripted route. The staged crossing provides pedestrian yield scenarios. |
| [Localisation and Mapping](../M3_Localization_Mapping/) | OpenDRIVE provides the road network. The live viewer uses simulator vehicle positions. |
| [Planning and Behaviour](../M4_Planning_Behaviour/) | The lane graph and mission state machine guide the vehicle to the bus bay and back via the Auditorium loop. |
| [Control and Vehicle Model](../M5_Control_Vehicle_Model/) | The CARLA vehicle model responds to commanded steering, throttle and braking. |

## Verification

The [evidence gallery](../simulator/rajagiri/evidence/README.md) records the completed driving mission, the obstacle stop, the pedestrian crossing and the campus map. Standalone camera/LiDAR perception, GNSS/IMU fusion and ROS 2 integration are architecture scope. The repository's recorded acceptance checks cover the CARLA demo.

Track the work on the [ECE Beta2 board](https://github.com/users/jefinjans/projects/1/views/1). [Graphics refinement](https://github.com/gilbert7545/Autonomous-vehicle/issues/2) is the remaining visual follow-up.
