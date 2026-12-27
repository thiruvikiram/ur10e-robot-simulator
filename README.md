# UR10e robot simulator

Browser simulation of a Universal Robots UR10e arm with a Robotiq 2F-85 gripper. The robot picks nine parts from a tray and drops them in a bin, with live physics and three live camera views.

**[Open the live demo](https://thiruvikiram.github.io/ur10e-robot-simulator/)**

![The robot cell with the control panel and three camera views](docs/preview.jpg)

## Features

- **Live physics:** MuJoCo runs in the browser and calculates gravity, contact and friction. Only friction holds a part in the gripper, so a part can slip or be missed.
- **Grasp checks:** the robot checks for missed parts, an uneven grip and slipping, and tries again once if needed.
- **Three camera views:** overview, bin and wrist camera, rendered live with the position and lens of the cameras in the Gazebo cell. Click a camera to make it bigger, the robot stays visible beside it.
- **Two ways to control it:** buttons, or typed commands.

## How to use it

Press a part button, or type a command:

```
pick red cube
pick green and purple cube
pick all except the cylinder
pause
reset
```

Drag to turn the view and scroll to zoom.

## Background

This page is the web version of a ROS 2 Jazzy project that runs in Gazebo Harmonic with MoveIt 2. The work cell, part positions, arm poses, speeds and pick and place steps are the same.

The physics engine is different: Gazebo uses DART and this page uses MuJoCo, so small details can behave differently. The website itself does not use ROS 2. The ROS 2 and Gazebo code is not part of this repository.

## Current status

In the Gazebo project, the robot is operated by text commands through ROS 2.

## Upcoming work

- **LLM-based voice control:** spoken natural language instructions, interpreted by a large language model and turned into robot actions.
- **Vision-based monitoring:** camera supervision of every pick, to detect missed or dropped parts.
- **Safety sensors:** integration of safety sensors for safer operation.

## Run it on your computer

```
git clone https://github.com/thiruvikiram/ur10e-robot-simulator
cd ur10e-robot-simulator
python3 -m http.server 8000
```

Then open http://localhost:8000 in the browser.

## Files

| File | What it does |
|---|---|
| `index.html` | Page, buttons and camera boxes |
| `app.js` | Robot skills, job list and typed commands |
| `robot.js` | Forward and inverse kinematics, timed moves |
| `physics.js` | MuJoCo model of the work cell |
| `cell.js` | 3D scene |
| `cameras.js` | Live camera views |
| `models.js` | 3D models of the robot and gripper |

## Third-party work

MuJoCo (Apache 2.0), three.js (MIT), UR10e model by Universal Robots (BSD-3-Clause), gripper model by PickNik Robotics (BSD-3-Clause) and Barlow fonts (OFL). The licence texts are in [LICENSES.txt](LICENSES.txt).
