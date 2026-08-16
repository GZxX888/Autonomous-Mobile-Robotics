# Autonomous Mobile Robotics — Mapping, Localization & Navigation

A ROS-based autonomous navigation system for a **Jackal UGV** in a Gazebo simulation environment, developed as part of the NUS ME5413 Autonomous Mobile Robotics course (AY25/26).

The robot autonomously maps an unknown environment, localises itself within it, and navigates through a multi-level world to reach a series of goals while avoiding dynamic obstacles.

> **Note:** The complete group project also includes a perception module (YOLOv5-based object detection and EasyOCR digit recognition) developed by teammates. This repository covers only the **mapping, localization, and navigation** components.

---

## System Overview

```
Mapping  ──►  slam_toolbox (online SLAM)  ──►  2D occupancy map
                      │
Localization  ──►  AMCL (particle filter)  ──►  robot pose estimate
                      │
Navigation  ──►  move_base  ──►  global + local path planning  ──►  cmd_vel
```

---

## Tech Stack

| Module | Technology |
|---|---|
| Middleware | ROS Noetic |
| Simulator | Gazebo |
| Robot | Jackal UGV |
| Mapping | slam_toolbox (Ceres-based online SLAM) |
| Localization | AMCL (Adaptive Monte Carlo Localization) |
| Navigation | move_base (DWA local planner) |
| Visualization | RViz with custom interactive panel |

---

## Repository Structure

```
src/
├── world/                  # Gazebo world, maps, launch files, goal publisher
│   ├── launch/
│   │   ├── world.launch              # Start Gazebo simulation
│   │   ├── slam_toolbox_mapping.launch  # SLAM mapping
│   │   ├── navigation.launch         # AMCL + move_base navigation
│   │   └── manual.launch             # Manual teleoperation
│   ├── maps/               # Pre-built map files
│   ├── config/             # Navigation and AMCL parameters
│   └── src/                # Goal publisher and pose initialiser (C++)
├── slam_toolbox/           # SLAM implementation
├── amcl/                   # Particle filter localization
├── jackal_description/     # Jackal URDF robot model
└── interactive_tools/      # Custom RViz interactive panel plugin
```

---

## Requirements

- Ubuntu 20.04
- ROS Noetic
- Gazebo
- Jackal simulation packages

```bash
sudo apt install ros-noetic-jackal-simulator ros-noetic-jackal-desktop
sudo apt install ros-noetic-move-base ros-noetic-dwa-local-planner
```

---

## How to Run

**1. Launch the simulation world:**
```bash
roslaunch world world.launch
```

**2. Mapping — build a map with SLAM:**
```bash
roslaunch world slam_toolbox_mapping.launch
```
Drive the robot manually to explore the environment, then save the map:
```bash
rosrun map_server map_saver -f ~/map
```

**3. Navigation — localise and navigate autonomously:**
```bash
roslaunch world navigation.launch
```
Set a goal in RViz using the **2D Nav Goal** tool or the custom interactive panel.

---

## Acknowledgements

Built upon the [ME5413 starter framework](https://github.com/BenedictChannn/ME5413_Final_Project-Team10) provided by the course. SLAM and navigation stacks are based on [slam_toolbox](https://github.com/SteveMacenski/slam_toolbox) and ROS Navigation Stack.
