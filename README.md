# Vision-Based Pick-and-Place Sorting with Franka Emika Panda

This project implements a robotic pick-and-place sorting system using a Franka Emika Panda manipulator, ROS Noetic, MoveIt, Intel RealSense camera, and computer vision. The system detects objects, estimates their positions, transforms object poses into the robot coordinate frame, and executes pick-and-place motions for object sorting.

## Project Overview

The goal of this project is to integrate visual perception and robotic manipulation into a complete ROS-based automation pipeline. A camera-based perception node detects objects and publishes their poses, while a MoveIt-based manipulation node plans and executes pick-and-place motions with the Franka Emika Panda robot.

The project demonstrates practical experience with robot motion planning, perception, coordinate transformations, gripper control, and ROS node integration.

## Key Features

- ROS Noetic-based robotic manipulation pipeline
- Franka Emika Panda robot motion planning using MoveIt
- Intel RealSense camera-based perception
- Object detection and pose publishing
- TF2-based coordinate transformation from camera frame to robot frame
- C++ node for robot motion planning and execution
- Python node for object detection and perception
- Franka gripper control for grasping and placing objects
- Pick-and-place sorting workflow for colored objects

## System Architecture

```text
Intel RealSense Camera
        ↓
Object Detection Node
        ↓
Object Pose Publishing
        ↓
TF2 Coordinate Transformation
        ↓
MoveIt Motion Planning
        ↓
Franka Emika Panda Robot
        ↓
Pick-and-Place Sorting
```

## Technologies Used

- ROS Noetic
- MoveIt
- Franka Emika Panda
- Franka ROS
- Intel RealSense
- OpenCV
- TF2
- C++
- Python
- RViz

## Repository Structure

```text
Franka_Emika_pick_place/
├── README.md
├── .gitignore
└── moveit_test/
    ├── CMakeLists.txt
    ├── package.xml
    ├── requirements.txt
    ├── launch/
    │   └── pick_place_demo.launch
    ├── scripts/
    │   ├── object_detection_node.py
    │   ├── weights/
    │   │   └── best.pt
    │   ├── weights_real/
    │   │   └── best.pt
    │   └── weights_segment/
    │       └── best.pt
    └── src/
        └── pick_place_controller.cpp
```

## Main Components

### Object Detection Node

The perception node processes camera data, detects objects, and publishes pose information for the manipulation pipeline.

Main file:

```text
moveit_test/scripts/object_detection_node.py
```

### Pick-and-Place Controller

The manipulation controller receives object pose information, transforms the pose into the robot frame, plans robot motion using MoveIt, and controls the Franka gripper.

Main file:

```text
moveit_test/src/pick_place_controller.cpp
```

## ROS Topics

| Topic | Description |
|---|---|
| `/object_poses` | Publishes detected object poses |
| `/objects_number` | Publishes the number of detected objects |
| `/tf` | Provides coordinate transformations |
| `/franka_gripper/grasp/goal` | Sends grasp commands to the Franka gripper |

## Installation

ROS Noetic with Ubuntu 20.04 is recommended.

```bash
cd ~/catkin_ws/src
git clone https://github.com/Osama461995/Franka_Emika_pick_place.git
cd ~/catkin_ws
catkin_make
source devel/setup.bash
```

Install Python dependencies:

```bash
cd ~/catkin_ws/src/Franka_Emika_pick_place/moveit_test
pip install -r requirements.txt
```

## Running the Project

After starting the Franka robot and MoveIt environment, run:

```bash
roslaunch moveit_test pick_place_demo.launch
```

The launch file starts:

- the static camera transform publisher
- the object detection node
- the pick-and-place controller

## Manual Execution

### Terminal 1: Start Franka MoveIt control

```bash
cd ~/catkin_ws
source devel/setup.bash
roslaunch panda_moveit_config franka_control.launch robot_ip:=172.16.0.2
```

### Terminal 2: Start object detection

```bash
cd ~/catkin_ws
source devel/setup.bash
rosrun moveit_test object_detection_node.py
```

### Terminal 3: Start pick-and-place controller

```bash
cd ~/catkin_ws
source devel/setup.bash
rosrun moveit_test pick_place_controller
```

## Results

The project demonstrates a complete robotic manipulation workflow including object detection, pose publishing, coordinate transformation, motion planning, gripper control, and pick-and-place sorting.
### Real Robot Demonstration

The following demo shows the Franka Emika Panda robot executing the pick-and-place sorting task on the real setup.

![Real Robot Demo](docs/real_robot_demo.gif)

### Simulation Result

The following image shows the simulated pick-and-place environment used for testing and visualization.

![Simulation Result](docs/simulation_result.png)
| Function | Status |
|---|---|
| Object detection | Implemented |
| Object pose publishing | Implemented |
| Camera-to-robot transformation | Implemented |
| MoveIt motion planning | Implemented |
| Franka gripper control | Implemented |
| Pick-and-place execution | Implemented |

## Safety Notes

- The robot workspace must be clear before execution.
- Object poses should be verified before running the robot.
- Gripper force and grasp dimensions should be adapted to the physical object.
- An emergency stop should always be available during real robot operation.
- The system is intended for controlled lab environments.

## Future Improvements

- Add a demo video or GIF
- Add a system architecture figure
- Add camera calibration documentation
- Improve object pose filtering
- Add collision objects to the MoveIt planning scene
- Add simulation instructions for Gazebo or RViz
- Extend object detection beyond simple color-based sorting
