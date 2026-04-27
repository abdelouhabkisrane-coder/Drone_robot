# Drone ROS2 Simulation

Simulation du drone Iris avec ROS2 Jazzy, RViz2 et Gazebo Harmonic.

## Composants
- RViz2 visualisation
- IMU sensor
- Camera
- LiDAR
- PID controller
- Gazebo Harmonic simulation

## Lancer RViz2
```bash
source /opt/ros/jazzy/setup.bash
source ~/drone_ws/install/setup.bash
ros2 launch drone_description drone.launch.py
```

## Lancer le vol avec PID
```bash
python3 fly.py
```

## Lancer Gazebo
```bash
export LIBGL_ALWAYS_SOFTWARE=1
gz sim -v 4 urdf/drone_world.sdf
```
