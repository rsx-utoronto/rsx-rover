# Robotics for Space Exploration (RSX)

## What is RSX?

Robotics for Space Exploration (RSX) is the University of Toronto Faculty of Applied Science and Engineering’s affiliated Mars Rover design team. 
RSX designs, builds, and competes with Mars Rovers in international competitions, such as the University Rover Challenge, European Rover Challenge, and Canadian International Rover Challenge. 
RSX was formed in 2013 by passionate roboticists, space enthusiasts, and undergraduate students. RSX challenges students to be innovative, striving to push boundaries in extraterrestrial exploration. We encourage students to learn about, experiment with, and develop proficiency in engineering technology, and promote growth through hands-on experience. 

For us, the sky is not the limit – it’s just in the way.

For more information, visit our [website](https://rsx.skule.ca/). 

## Repository Details 

We primarily develop is C++ and Python using ROS2 Humble.

## Getting Started 

Note: It is recommended to set up [ssh keys](https://docs.github.com/en/authentication/connecting-to-github-with-ssh/generating-a-new-ssh-key-and-adding-it-to-the-ssh-agent)

### Requirements

- Ubuntu 22.04
- ROS2 Humble

### On Ubuntu Jammy w/ ROS2 Huumble
```
cd ~
mkdir -p rover_ws/src 
git clone git@github.com:rsx-utoronto/rsx-rover.git
cd ..
colcon build
```

### Managing Repository Dependencies using vcs2l (Experimental, added by Jiaxu Zhao on Dec 31 2026)

The ROS vcs2l (previously vcstool) package allows users to manage and maintain consistent dependencies in workspaces that rely on multiple repositories/packages. 
([GitHub](https://github.com/ros-infrastructure/vcs2l), [ROS infrastructure docs](https://ros-infrastructure.github.io/vcs2l/index.html)) 

Our repository dependencies ([Robosense Lidar SDK](https://github.com/rsx-utoronto/rslidar_sdk), [FAST_LIO_ROS2](https://github.com/rsx-utoronto/FAST_LIO_ROS2.git), [calian-gnss-ros2-drivers](https://github.com/rsx-utoronto/calian-gnss-ros2-drivers), etc.) can be managed this way. 

