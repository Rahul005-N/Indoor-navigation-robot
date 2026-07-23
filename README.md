Indoor Navigation Robot

Overview
This project implements an autonomous indoor navigation robot using ROS 2, Raspberry Pi, and RPLiDAR. The robot performs real-time mapping, localization, and navigation while avoiding obstacles. Sensor data from the LiDAR, IMU, and wheel encoders are processed to estimate the robot's position and visualize its environment in RViz.

Features
- Real-time LiDAR-based mapping
- Wheel odometry
- IMU integration
- ROS 2 communication
- URDF robot model
- RViz visualization
- NodeMCU firmware for encoder data

Hardware
- Raspberry Pi
- RPLiDAR
- NodeMCU (ESP8266)
- L298N Motor Driver
- DC Motors with Encoders
- IMU Sensor

Software
- ROS 2
- Python
- RViz
- Ubuntu
- URDF

Project Structure

```
IndoorNavigationRobot/
├── src/
├── firmware/
├── urdf/
├── docs/
├── README.md
└── .gitignore
```

 Repository Contents
- `imu_uart_node.py` – IMU data publisher
- `odometry.py` – Wheel odometry calculations
- `node_mcu_encoder.ino` – NodeMCU firmware for encoder interface
- `robot.urdf` – Robot description model
- Project report and terminal logs in the `docs` folder

 Results
The robot successfully collected LiDAR data, estimated its position using odometry and IMU information, and visualized the robot model and sensor data in RViz.

 Future Work
- Autonomous path planning
- Navigation2 integration
- Camera-based object detection
- Remote monitoring dashboard

Author
Rahul Nampally