# ROS2 Autonomous Mobile Robot Navigation

A simulated Mirte robot that drives through a cone track on its own, avoids obstacles and stops for pedestrians. ROS2 Humble, C++. Individual project, TU Delft.

<img src="images/cone_detection.png" alt="The robot and the cones it detects, shown as green boxes in RViz" width="650">

## How it works

1. **Obstacles:** removes the ground from the depth camera's point cloud and groups the rest into 3D boxes (PCL).
2. **People:** a camera detector from the course finds pedestrians (OpenCV).
3. **Driving:** steers away from the closest obstacle within 0.7 m and stops for good when a pedestrian is near.

## Run it

Put this repo in the `src` folder of a ROS2 workspace together with the course simulator, then:

```bash
colcon build --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
source install/local_setup.bash
ros2 launch control_barrel_world solution.launch.xml use_sim_time:=true
```

The simulator comes from the TU Delft course and isn't public.

## Full lab report

All the steps, the package structure and the checks are in [docs/REPORT.md](docs/REPORT.md).
