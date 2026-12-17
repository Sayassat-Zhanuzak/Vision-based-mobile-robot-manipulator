# Vision-Based Mobile Robot Manipulator

<p align="center">
  <img src="robot.png" width="650" alt="Mobile Robotic Manipulator">
</p>

<p align="center">
  <a href="https://youtu.be/Lwo3m_VK7_s">
    <strong>▶ Watch Project Demonstration on YouTube</strong>
  </a>
</p>

An integrated mobile robotic system that combines computer vision, robotic manipulation, inverse kinematics, and autonomous navigation to detect, collect, transport, and place objects.

---

## Overview

This project focuses on the development of a mobile robotic manipulator capable of performing object collection and transportation tasks. The main idea was to combine a mobile robotic platform with a manipulator, allowing the robot not only to interact with objects within its workspace but also to navigate between different locations.

The developed system consists of a mobile rover equipped with a three-degree-of-freedom (3-DOF) robotic manipulator, a gripper, and an Intel RealSense RGB-D camera. The camera provides visual and depth information used for object detection and spatial estimation.

The Raspberry Pi 5 serves as the main computational platform, running ROS 2, computer vision algorithms, and high-level control applications. An ESP32 microcontroller handles low-level manipulator control and servo actuation. Communication between the Raspberry Pi and ESP32 is established through Bluetooth Classic.

The project combines several areas of robotics and engineering:

- Forward and inverse kinematics.
- Denavit–Hartenberg (DH) convention.
- Computer vision and RGB-D perception.
- Camera-to-robot coordinate transformations.
- Embedded systems and servo motor control.
- Mobile robot navigation.
- Autonomous object selection and visual docking.
- Software testing and verification.

The objective was not simply to assemble a robotic arm on a mobile platform, but to integrate the different subsystems into a single system where perception, decision-making, navigation, and manipulation work together.

## Robot Design

<p align="center">
  <img src="robot_front.png" width="600" alt="Front View of the Robot">
</p>

The robotic platform consists of a mobile rover and a lightweight 3-DOF manipulator mounted on its upper structure.

The manipulator uses three revolute joints to control the position of the end-effector, while an additional servo controls the gripper.

The mobile platform extends the operational workspace of the manipulator, allowing the robot to approach objects that would otherwise be outside the arm's reachable region.

## Hardware Components

| Component | Function |
|---|---|
| Raspberry Pi 5 | Main computational platform |
| ESP32-WROOM-32 | Embedded manipulator controller |
| Intel RealSense RGB-D Camera | Visual perception and depth estimation |
| UGV Rover PT Pi5 AI Kit | Mobile robotic platform |
| Servo Motors (DS3225, MG996R) | Manipulator joint actuation |
| Gripper Servo | Object grasping and release |
| ESP32 Expansion Board | Electrical connections and servo integration |
| DC-DC Power Converter | Voltage regulation for electronic components |

The manipulator uses four servo motors in total: three for the main joints and one for the gripper.

The servo motors are powered through a separate power distribution system rather than directly from the Raspberry Pi.

---

## System Architecture

The robot is divided into several interconnected subsystems.

### 1. Computational Platform – Raspberry Pi 5

The Raspberry Pi 5 acts as the main computational unit.

Its responsibilities include:

- Running ROS 2 applications.
- Processing RGB and depth images.
- Executing computer vision algorithms.
- Calculating inverse kinematics.
- Generating manipulator movement commands.
- Controlling the mobile rover.
- Communicating with the ESP32 through Bluetooth.

### 2. Embedded Control – ESP32

The ESP32 handles low-level control of the manipulator.

Its main responsibilities include:

- Receiving joint commands from the Raspberry Pi.
- Converting theoretical joint angles into calibrated servo positions.
- Controlling three manipulator joints.
- Controlling the gripper.
- Generating intermediate servo positions for smoother movement.
- Monitoring Bluetooth communication.
- Validating incoming commands.

Bluetooth Classic is used for communication, while USB serial communication is also supported for debugging and direct testing.

### 3. Computer Vision – Intel RealSense

The Intel RealSense RGB-D camera provides both RGB images and depth measurements.

It is used for:

- Detecting coloured objects.
- Estimating object positions.
- Obtaining spatial information from depth measurements.
- Detecting the ArUco marker attached to the collection basket.
- Estimating the relative position and orientation of the basket.

### 4. Mobile Platform

The mobile platform provides locomotion and allows the manipulator to operate beyond its fixed mechanical workspace.

The rover receives movement commands from the high-level control software and performs forward movement, turning, stopping, and controlled approach procedures.

---

## Mechanical Design and Kinematic Modeling

The manipulator consists of three revolute joints:

- Joint 1 controls rotation around the vertical axis.
- Joint 2 controls the shoulder angle.
- Joint 3 controls the elbow angle.

The manipulator is modelled as a two-link planar mechanism mounted on a rotating base.

### Geometric Parameters

| Parameter | Value | Description |
|---|---:|---|
| $a_2$ | 175 mm | First link length |
| $a_3$ | 190.80 mm | Second link length |
| $g$ | 85 mm | Vertical base offset |
| $\theta_1$ | Variable | Base joint angle |
| $\theta_2$ | Variable | Shoulder joint angle |
| $\theta_3$ | Variable | Elbow joint angle |

### Inverse Kinematics

Inverse kinematics is used to determine the required joint angles for a specified Cartesian position of the end-effector.

The calculation is performed geometrically.

First, the base rotation is calculated:

$$
\theta_1 = \operatorname{atan2}(p_y,p_x)
$$

The radial and vertical distances relative to the shoulder joint are:

$$
r = \sqrt{p_x^2+p_y^2}
$$

$$
z = p_z-g
$$

The distance between the shoulder joint and the target is:

$$
L = \sqrt{r^2+z^2}
$$

Using the cosine rule:

$$
D_2 = \frac{L^2+a_2^2-a_3^2}{2La_2}
$$

$$
D_3 = \frac{L^2-a_2^2-a_3^2}{2a_2a_3}
$$

The remaining joint angles are calculated as:

$$
\theta_2 =
\operatorname{atan2}(z,r)
+
\operatorname{atan2}
\left(\sqrt{1-D_2^2},D_2\right)
$$

$$
\theta_3 =
\operatorname{atan2}
\left(-\sqrt{1-D_3^2},-D_3\right)
$$

The implementation checks whether the calculated values are geometrically valid before returning a solution.

### Forward Kinematics

Forward kinematics determines the end-effector position using the current joint angles.

The Cartesian coordinates are:

$$
p_x =
a_2\cos\theta_2\cos\theta_1
+
a_3\cos(\theta_2+\theta_3)\cos\theta_1
$$

$$
p_y =
a_2\cos\theta_2\sin\theta_1
+
a_3\cos(\theta_2+\theta_3)\sin\theta_1
$$

$$
p_z =
g+a_2\sin\theta_2
+a_3\sin(\theta_2+\theta_3)
$$

### Denavit–Hartenberg Representation

The standard Denavit–Hartenberg convention is used to describe the relationship between consecutive coordinate frames.

| Joint | $\theta_i$ | $d_i$ | $a_i$ | $\alpha_i$ |
|---|---|---:|---:|---:|
| 1 | $\theta_1$ | $g$ | 0 | $\pi/2$ |
| 2 | $\theta_2$ | 0 | $a_2$ | 0 |
| 3 | $\theta_3$ | 0 | $a_3$ | 0 |

The complete homogeneous transformation is obtained through:

$$
{}^0T_E = {}^0T_1 \, {}^1T_2 \, {}^2T_E
$$

### Workspace and Reachability

The minimum and maximum theoretical distances reachable by the two-link mechanism are:

$$
L_{\min}=|a_3-a_2|
$$

$$
L_{\max}=a_2+a_3
$$

For our manipulator:

$$
L_{\min}=15.80\text{ mm}
$$

$$
L_{\max}=365.80\text{ mm}
$$

Therefore, the target must satisfy:

$$
15.80 \leq L \leq 365.80\text{ mm}
$$

This condition is used to reject geometrically unreachable target positions. The actual workspace is additionally restricted by servo angular limits and mechanical constraints.

### MATLAB Simulation

The kinematic model was also implemented in MATLAB to visualize manipulator movement.

<p align="center">
  <img src="kinematics.png" width="650" alt="Manipulator Kinematics and Simulation">
</p>

The simulation includes:

- Three-dimensional visualization of the manipulator.
- Definition of Cartesian target positions.
- Modelling of the collection basket.
- Inverse kinematics calculations.
- Forward kinematics verification.
- Joint-space trajectory interpolation.
- Sequential movement between objects and the basket.

Linear interpolation is used to generate intermediate joint configurations:

$$
q(k)=q_{\text{start}}+
\frac{k}{N}(q_{\text{end}}-q_{\text{start}})
$$

The simulation provides a way to verify the mathematical model before applying the calculated configurations to the physical manipulator.

---

## Computer Vision and Object Detection

The perception subsystem uses the Intel RealSense RGB-D camera to detect objects and estimate their positions.

### Object Detection

Colour-based image processing is used to identify objects in the environment.

The system processes RGB images and combines the detected object information with depth measurements.

The resulting object coordinates are initially expressed in the camera coordinate frame.

### Camera-to-Robot Coordinate Transformation

Since the camera and manipulator use different coordinate frames, the detected object coordinates must be transformed before applying inverse kinematics.

The implemented transformation is:

$$
x_R = 1000z_C+100+\Delta x
$$

$$
y_R = -1000x_C+40+\Delta y
$$

$$
z_R = -1000y_C+20+\Delta z
$$

where:

- $x_C,y_C,z_C$ are the camera-frame coordinates in metres.
- $x_R,y_R,z_R$ are the robot-frame coordinates in millimetres.
- $\Delta x,\Delta y,\Delta z$ are adjustable offsets.

The transformation accounts for the relative orientation and position of the camera with respect to the robot coordinate frame.

These offsets can be adjusted to compensate for differences in the physical camera mounting position and the manipulator reference frame.

### ArUco Marker Detection

An ArUco marker is attached to the collection basket.

The marker provides a visual reference that allows the robot to identify the basket and estimate its relative position and orientation.

The marker has a known physical width of 150 mm, excluding the surrounding white border.

The detected marker pose is used by the docking controller to determine whether the robot is correctly aligned with the basket.

---

## Autonomous Navigation and Decision-Making

The autonomous subsystem connects object detection, mobile navigation, manipulator reachability, and basket localization.

The robot uses visual information to decide whether it should move forward, turn, stop, or execute a manipulation sequence.

### Object Selection

The robot follows a predefined colour priority:

$$
\text{Red} \succ \text{Blue} \succ
\text{Green} \succ \text{Yellow}
$$

Among the available objects belonging to the highest-priority colour, the closest valid object is selected based on its depth coordinate.

Only objects with valid numerical coordinates are considered.

### Visual Approach

The navigation controller evaluates the relative position and depth of the selected object.

The implemented movement parameters include:

| Parameter | Value |
|---|---:|
| Normal forward speed | 0.12 m/s |
| Reduced forward speed | 0.05 m/s |
| Near-object threshold | 0.26 m |
| Minimum depth | 0.14 m |
| Stop depth | 0.16 m |
| Steering ratio | 0.35 |
| Edge ratio | 0.55 |

The robot reduces its forward speed when approaching nearby objects.

If the object is outside the manipulator's reachable workspace, the navigation controller generates movement commands to reposition the rover.

If the target is reachable, the rover stops and the manipulator executes the pick operation.

### Visual Docking

After collecting an object, the robot searches for the ArUco marker attached to the basket.

The docking controller uses the estimated marker position and orientation to determine the next movement.

Depending on the detected pose, the robot can:

- Approach the basket.
- Adjust its alignment.
- Retreat when it is too close.
- Wait if the marker is temporarily lost.
- Stop when the docking configuration is reached.

### Autonomous Operation Workflow

The general operating sequence is:

1. Initialize the system and select autonomous mode.
2. Detect available objects using the RGB-D camera.
3. Select an object according to the predefined colour priority.
4. Estimate its spatial coordinates.
5. Check whether the target is reachable by the manipulator.
6. Move the rover towards the object if necessary.
7. Stop the rover when the object enters the reachable workspace.
8. Calculate the required joint angles using inverse kinematics.
9. Execute the grasping sequence.
10. Search for the basket's ArUco marker.
11. Align the rover with the basket.
12. Release the object into the basket.
13. Repeat the process while objects remain available.

The autonomous controller also incorporates movement limits, object reacquisition timeouts, and restricted recovery procedures.

---

## ESP32 Programming and Manipulator Control

The ESP32 firmware is responsible for converting high-level movement commands into physical servo positions.

The firmware uses the following libraries:

- `ESP32Servo.h` – servo motor control.
- `BluetoothSerial.h` – Bluetooth Classic communication.
- `math.h` – mathematical operations and numerical validation.

### Servo Calibration

The theoretical joint angles are not directly equal to the physical servo positions.

Therefore, experimentally determined calibration relationships are applied:

$$
\theta_{1,\text{servo}}=\theta_1+90
$$

$$
\theta_{2,\text{servo}}=180-\theta_2
$$

$$
\theta_{3,\text{servo}}=180-|\theta_3|
$$

Before executing a movement, the firmware checks whether the resulting servo positions are within the permitted interval of 0–180 degrees.

### Smooth Joint Movement

Instead of immediately commanding the final servo positions, the ESP32 generates intermediate positions.

The maximum angular displacement determines the number of interpolation steps.

This allows the three main joints to move together while maintaining proportional angular changes.

The implemented parameters include:

| Parameter | Value |
|---|---:|
| Step size | 5° |
| Step delay | 10 ms |
| Settling delay | 300 ms |
| Gripper delay | 500 ms |

This is linear interpolation rather than acceleration-controlled trajectory generation.

### Bluetooth Communication Protocol

The Raspberry Pi communicates with the ESP32 using a simple text-based command protocol.

| Command | Description |
|---|---|
| `PING` | Checks communication |
| `STATUS` | Returns the last commanded servo positions |
| `M,θ1,θ2,θ3` | Commands the three manipulator joints |
| `G,θg` | Commands the gripper |

The ESP32 returns responses such as:

- `PONG`
- `OK MOVE`
- `OK GRIP`
- Error messages when a command is invalid or interrupted.

USB serial communication is also available for direct testing and debugging.

---

## Software Testing and Verification

Software testing was included to verify the main functions of the robotic system and reduce the possibility of introducing errors during further development.

The testing framework uses Python's built-in `unittest` library.

The main testing areas include:

| Subsystem | Testing Purpose |
|---|---|
| Computer Vision | Object and marker detection |
| Inverse Kinematics | Joint angle calculations |
| Coordinate Transformation | Camera-to-robot coordinate conversion |
| Manipulation Planning | Correct ordering of movement commands |
| Basket Docking | Alignment, retreat, and missing-marker conditions |
| Autonomous State Machine | Decision-making under different conditions |

Synthetic images are used to test ArUco detection without requiring a physical camera.

Mocked hardware interfaces allow selected autonomous behaviours to be evaluated without commanding the physical rover or manipulator.

Regression tests are also used to ensure that previously implemented coordinate transformations and manipulation sequences continue to behave as expected after software modifications.

It is important to distinguish software verification from physical validation. Passing software tests does not automatically guarantee correct motor behaviour, camera accuracy, mechanical reliability, or navigation performance in a real environment.

---

## Technologies Used

| Category | Technologies |
|---|---|
| Programming Languages | Python, C++ |
| Robotics Middleware | ROS 2 |
| Computer Vision | OpenCV |
| Numerical Computing | NumPy |
| Kinematics and Simulation | MATLAB |
| Embedded Systems | ESP32, Arduino IDE |
| Hardware Platform | Raspberry Pi 5 |
| Depth Sensing | Intel RealSense |
| Communication | Bluetooth Classic, Wi-Fi, USB Serial |
| Testing | Python unittest |
| Mechanical Design | Fusion 360, AutoCAD |

---

## Current Limitations

Although the project integrates several robotic subsystems, there are still areas that can be improved.

The main limitations identified during development are:

1. **Navigation without wheel odometry:** The current navigation approach relies primarily on visual observations and commanded movement durations rather than measured wheel displacement.

2. **Limited rear obstacle detection:** The rover does not use rear obstacle sensing, which restricts the reliability of autonomous recovery and reverse movements.

3. **Camera calibration:** More accurate camera calibration and extrinsic transformation estimation could improve object localization and manipulation accuracy.

4. **Servo limitations:** The physical servo angular ranges, mechanical constraints, and calibration relationships limit the configurations that can be executed reliably.

5. **Trajectory generation:** The current manipulator movement uses linear interpolation in joint space. More advanced trajectory generation could improve movement smoothness and dynamic behaviour.

6. **Physical validation:** Software testing verifies important algorithms and control routines, but additional systematic experiments are required to evaluate the accuracy and repeatability of the complete physical system.

## Future Improvements

Several improvements could make the system more reliable and extend its capabilities:

- Implement wheel odometry for more accurate mobile robot localization.
- Introduce more advanced obstacle avoidance.
- Improve camera-to-robot extrinsic calibration.
- Implement more advanced manipulator trajectory planning.
- Improve servo calibration and joint position control.
- Introduce additional feedback mechanisms for manipulation.
- Evaluate object localization and grasping accuracy through systematic experiments.
- Improve autonomous recovery procedures.

---

## Project Demonstration

<p align="center">
  <a href="https://youtu.be/Lwo3m_VK7_s">
    <img src="https://img.youtube.com/vi/Lwo3m_VK7_s/hqdefault.jpg" width="650" alt="Mobile Robot Manipulator Demonstration">
  </a>
</p>

<p align="center">
  <a href="https://youtu.be/Lwo3m_VK7_s">Watch the full demonstration on YouTube</a>
</p>

---

## Project Contributors

This project was developed as a team project at **Kazakh-British Technical University (KBTU)** in 2026.

| Contributor | Main Responsibilities |
|---|---|
| Zhanuzak Sayassat | Team leadership, manipulator kinematics, ROS 2 programming, MATLAB simulation, system integration, and technical documentation |
| Amina Tokhtamyssova | Mechanical design, CAD modelling, engineering drawings, and structural analysis |
| Yekaterina Romanova | Computer vision, object detection, and image processing |

The project involved collaboration across mechanical engineering, electronics, programming, and robotics.

## Acknowledgements and References

The project was developed as part of the following university courses:

- Introduction to Robotics and Mechatronics.
- Actuators, Sensors and Signals.

Some of the main technical references used during development:

1. Kevin M. Lynch and Frank C. Park, *Modern Robotics: Mechanics, Planning, and Control*, Cambridge University Press, 2017.
2. [ROS 2 Documentation](https://docs.ros.org/en/humble/)
3. [OpenCV Documentation](https://docs.opencv.org/)
4. [Intel RealSense SDK Documentation](https://dev.realsenseai.com/)
5. [Arduino-ESP32 Documentation](https://docs.espressif.com/projects/arduino-esp32/)
6. [NumPy Documentation](https://numpy.org/doc/)

---

## Final Remarks

This project was a practical opportunity to work with different areas of robotics and understand how they interact in a complete robotic system.

One of the main challenges was integrating the mathematical model of the manipulator with the physical hardware and computer vision system. Calculating joint angles theoretically was only one part of the problem. Coordinate transformations, servo calibration, communication, and the mechanical limitations of the actual robot also had to be considered.

Working on this project helped me develop a better understanding of robotic manipulation, mobile robotics, embedded systems, and system integration. It also showed me how much work is required to move from an individual algorithm or simulation to a functioning physical robotic platform.
