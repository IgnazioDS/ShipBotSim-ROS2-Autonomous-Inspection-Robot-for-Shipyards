# ShipBotSim — ROS 2 Inspection Robot for Shipyards

**Status: work in progress. This repository is a partial scaffold and cannot run a robot mission yet.**

The planned simulator targets autonomous inspections in shipyard engine rooms
using ROS 2 Jazzy, Gazebo Harmonic, Nav2, and OpenCV. The architecture describes
the intended system; it is not a record of completed functionality.

## Implemented

- Custom ROS messages: `InspectionFinding`, `MissionStatus`, and `GenerateReport`.
- Engine-room layout and ground-truth fault configuration.
- A standalone OpenCV HSV detector for green leak markers and orange hot zones
  (`ros2_ws/src/shipbot_perception/shipbot_perception/detection.py`).
- Initial navigation and reporting package metadata.
- [Architecture and planned interfaces](docs/ARCHITECTURE.md).

The detector uses color markers in synthetic scenes. It does not identify real
industrial leaks or temperature from ordinary camera images.

## Still required for a runnable demo

- Robot URDF, sensor configuration, and complete ROS package manifests.
- Gazebo world generation, maps, simulator launch, and ROS/Gazebo bridge.
- Nav2 localization, configuration, and navigation launch files.
- Perception ROS node wrapping the existing detector.
- Waypoint mission controller and navigation action client.
- Reporting node and Markdown/JSON report generation.
- Docker image, Compose services, build/run scripts, and automated tests.

The navigation and reporting package metadata currently refer to files that
have not been implemented. There are no supported installation or launch
commands yet.

## Intended demo

1. Start a simulated engine room and differential-drive inspection robot.
2. Localize the robot and navigate a sequence of machine inspection waypoints.
3. Detect synthetic fault markers and associate findings with machines.
4. Generate a maintenance report with findings and suggested follow-up actions.

Completion requires an end-to-end ROS/Gazebo run and tests for detection,
mission transitions, and reporting. No hardware validation has been performed.

## License

[MIT](LICENSE).
