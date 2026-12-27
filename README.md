<div align="center">

# UR10e Robot Simulator

**A UR10e robot arm that picks and places parts live in your browser, with real physics and three camera views.**

### [▶ Open the live demo](https://thiruvikiram.github.io/ur10e-robot-simulator/)

![Physics](https://img.shields.io/badge/physics-MuJoCo-23617f) ![3D](https://img.shields.io/badge/3D-three.js-23617f) ![Robot](https://img.shields.io/badge/robot-UR10e%20%2B%20Robotiq%202F--85-23617f) ![Background](https://img.shields.io/badge/based%20on-ROS%202%20%2B%20Gazebo-23617f)

![The robot picks the red cube from the tray and drops it in the bin](docs/demo.gif)

*Recording shown about 2.4 times faster than real time.*

</div>

## About the project

This is the web version of my robot project in ROS 2 Jazzy, Gazebo Harmonic and MoveIt 2. The robot picks nine parts from a tray and drops them in a bin. You can control it with buttons or typed commands. It needs no installation and no server.

The work cell, part positions, arm poses, speeds and pick and place steps are the same as in the Gazebo project.

## Features

| | |
|---|---|
| **Live physics** | Gravity, contact and friction are calculated while you watch. Only friction holds a part, so it can slip or be missed. |
| **Grasp checks** | The robot checks for missed parts, an uneven grip and slipping, and tries again once if needed. |
| **Three live cameras** | Overview, bin and wrist camera, with the position and lens of the cameras in the Gazebo cell. Click one to make it bigger. |
| **Text commands** | `pick red cube`, `pick all except the cylinder`, `pause`, `reset`. Small typing mistakes are fine. |

## How it works

```mermaid
flowchart LR
    A[Button or<br>text command] --> B[Robot skills<br>pick, place, checks]
    B --> C[Arm movement<br>inverse kinematics]
    C --> D[Physics<br>MuJoCo]
    D --> E[3D view and<br>three cameras]
    D -- finger position --> B
```

## Current status and next steps

- [x] Pick and place with text commands through ROS 2 in the Gazebo project
- [x] Web version with live physics and three cameras
- [ ] **LLM-based voice control:** spoken instructions, interpreted by a large language model and turned into robot actions
- [ ] **Vision-based monitoring:** camera supervision of every pick, to detect missed or dropped parts
- [ ] **Safety sensors** for safer operation

## Run it on your computer

```
git clone https://github.com/thiruvikiram/ur10e-robot-simulator
cd ur10e-robot-simulator
python3 -m http.server 8000
```

Then open http://localhost:8000 in the browser.

<details>
<summary><b>Files in this repository</b></summary>

| File | What it does |
|---|---|
| `index.html` | Page, buttons and camera boxes |
| `app.js` | Robot skills, job list and typed commands |
| `robot.js` | Forward and inverse kinematics, timed moves |
| `physics.js` | MuJoCo model of the work cell |
| `cell.js` | 3D scene |
| `cameras.js` | Live camera views |
| `models.js` | 3D models of the robot and gripper |

</details>

## Good to know

- It is a simulation, not a real robot.
- Gazebo uses the physics engine DART and this page uses MuJoCo, so small details can behave differently.
- The website does not use ROS 2, and the ROS 2 and Gazebo code is not part of this repository.
- The web version was built with the help of AI (Claude).

## Author

**Tirivikiraman** (Master Sensor Systems)
[LinkedIn](https://www.linkedin.com/in/tirivikiraman-bashyam-657a12200) · [GitHub](https://github.com/thiruvikiram)

## Third-party work

MuJoCo (Apache 2.0), three.js (MIT), UR10e model by Universal Robots (BSD-3-Clause), gripper model by PickNik Robotics (BSD-3-Clause) and Barlow fonts (OFL). The licence texts are in [LICENSES.txt](LICENSES.txt).
