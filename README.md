# SUAS Mission Workspace

ROS 1 and MAVROS workspace for sequencing UAV mission tasks and capturing geotagged survey imagery. The launch configuration connects a mission manager to distinct lap, survey, and payload-task nodes.

## Mission coordination

The manager publishes a task on `/task_command`, waits for a positive response on `/task_status`, and then advances to the next task. Task nodes use MAVROS for waypoint missions. The survey node computes a zigzag route and combines camera frames with GPS information to write geotagged images.

```mermaid
flowchart LR
  A["Mission manager"] -->|task command| B["Lap, survey, and payload task nodes"]
  B -->|task status| A
  B --> C["MAVROS flight interface"]
  D["Camera and GPS"] --> E["Survey node"]
  E --> F["Geotagged images"]
```

## Repository layout

```text
src/
  mission_management/   Task coordinator and ROS launch files
  simulation_lap/       Lap task node
  survey_system/        Survey waypoints and geotagged image capture
  airdrop_task/         Payload task node
  avoidance/           Catkin package scaffolding
```

Entry points include the [mission coordinator](src/mission_management/src/mission_control.py), [ROS launch file](src/mission_management/launch/node.launch), and [survey node](src/survey_system/src/survey_task.py).

## Environment and reproducibility

The code uses ROS 1, catkin, rospy, MAVROS, cv_bridge, OpenCV, Pillow, piexif, and geopy. The launch setup takes MAVROS connection and configuration arguments. The mission nodes reference waypoint and boundary input files via absolute paths from the original workspace. Those inputs must be supplied before a clean checkout can reproduce the mission. The tracked tree also includes catkin-generated artifacts. A clean build and end-to-end launch remain unverified.

## Evidence and ownership

The workspace documents implementation. Field deployment, mission completion rates, avoidance behavior, and survey coverage remain unverified. A simulated mission recording and one geotagged sample image would show the survey pipeline. GitHub history records workspace imports under the portfolio owner’s account, with individual team responsibilities still to confirm.
