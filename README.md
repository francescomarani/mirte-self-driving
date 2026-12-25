# Mirte drives between barrels

I programmed a small robot to follow a road that is marked only by barrels. It sees them with a depth camera, steers away from the closest one and stops when a person walks onto the road. It runs on ROS 2, in C++, in a Gazebo simulation. In five test drives it stopped for the person every time and never touched a barrel.

<p align="center">
  <img src="media/barrel_track.gif" alt="The robot drives along a bend between two rows of orange barrels and stops in front of a person" width="800"><br>
  <em>One complete run, 3 times real speed. Bottom right: what the robot sees, with a box around the person.</em>
</p>

The robot is a [MIRTE Pioneer](https://mirte.org) with its camera 6 cm above the floor. It has no map and does not know where the road goes. It decides how to drive from the latest camera frame only.

## How it works

### Obstacle detection

The package `pcl_obstacle_detector` receives a cloud of 76,800 points from the depth camera and turns it into 3D boxes. First it cuts away everything more than 2 m ahead or too far to the side. Then it keeps one point per 5 mm cube, which makes the rest faster. After that it removes the floor, groups the points that are left and puts a box around each group. One cloud takes about 45 ms on a laptop.

Removing the floor was the hardest part. My first version searched for any plane in the cloud and sometimes missed the floor, and a strip of floor looks like an obstacle right in front of the robot. Now only planes that are almost horizontal count, and the search gets 200 attempts instead of 50. I tried both on clouds saved from the simulation: the first version left floor behind in 21 of 150 tries, the new one never, in a third of the time.

### Robot control

The package `barrel_controller` receives the boxes and decides the speed. First it moves them from the camera to the robot's own frame. Barrels behind the robot or more than 0.7 m away are ignored. If none is left the robot drives straight at 0.17 m/s. Otherwise it slows down to 60 % and turns away from the closest one.

People are found in the colour image with OpenCV's HOG detector. When the box around a person gets larger than 2500 pixels, which is about 2 m away, the robot stops and does not move again until the node is restarted.

The calculations are plain functions without ROS, in [`obstacle_extraction.cpp`](src/pcl_obstacle_detector/src/obstacle_extraction.cpp) and [`avoidance.cpp`](src/barrel_controller/src/avoidance.cpp), so the tests can check them without a robot.

## Results

I ran the track five times, three from the middle of the road and two starting 15 cm to one side. Every time the robot reached the person without touching a barrel and stopped 1.9 to 2.2 m in front of them. The closest it came to a barrel was 0.45 m, measured from the centre of the robot. A drive is about 6 m long and takes a little over 40 seconds.

## Repository structure

```text
src/
├── pcl_obstacle_detector/
│   ├── src/obstacle_extraction.cpp       # point cloud in, boxes out
│   ├── src/obstacle_detector_node.cpp    # connects it to the camera topic
│   └── test/
├── barrel_controller/
│   ├── src/avoidance.cpp                 # the steering rule
│   ├── src/barrel_controller_node.cpp    # receives boxes and people, sends the speed
│   └── test/
└── barrel_track_simulation/
    ├── worlds/barrel_track.world         # 24 barrels, a bend and a walking person
    ├── scripts/person_detector.py        # finds people in the colour image
    └── launch/barrel_track.launch.xml    # starts everything
dependencies.repos                        # the robot model, from the MIRTE project
```

## Setup and run

You need Ubuntu 22.04 with ROS 2 Humble, Gazebo Classic 11, `vcstool` and `rosdep`.

```bash
git clone https://github.com/francescomarani/mirte-self-driving.git
cd mirte-self-driving
vcs import src < dependencies.repos      # download the robot model
source /opt/ros/humble/setup.bash
rosdep install --ignore-src -y --from-paths src/pcl_obstacle_detector src/barrel_controller \
    src/barrel_track_simulation src/mirte-ros-packages/mirte_description
colcon build --packages-up-to barrel_track_simulation
source install/setup.bash

ros2 launch barrel_track_simulation barrel_track.launch.xml    # add gui:=false to hide Gazebo
```

The simulator waits for the cameras, so without a graphics card it runs slower than real time.

The tests:

```bash
colcon test --packages-select pcl_obstacle_detector barrel_controller
colcon test-result --verbose
```

Speeds, distances and thresholds are parameters of the two nodes. Their defaults are in [`avoidance.hpp`](src/barrel_controller/include/barrel_controller/avoidance.hpp) and [`obstacle_extraction.hpp`](src/pcl_obstacle_detector/include/pcl_obstacle_detector/obstacle_extraction.hpp).

## Credits

Francesco Marani, TU Delft, MSc Robotics, 2025/26. The robot model comes from [mirte-ros-packages](https://github.com/mirte-robot/mirte-ros-packages) (Apache 2.0). The point cloud steps use the [Point Cloud Library](https://pointclouds.org). This code is under [Apache 2.0](LICENSE).
