# EuRoC Replay ROS 2 Package

This package provides tools to replay EuRoC dataset sequences as ROS 2 IMU and odometry streams.

## Overview

The `euroc_replay` package implements a ROS 2 node that reads EuRoC dataset files and publishes them as ROS 2 messages for simulation and testing purposes.

## Usage

1. Build the package with ament:
   ```bash
   colcon build
   ```

2. Source the setup and run the node:
   ```bash
   source install/setup.bash
   euroc_replay
   ```

## TODO

- Implement CSV file parsing for EuRoC dataset
- Add configuration options for replay speed and synchronization
- Implement ROS 2 message publishing
- Add comprehensive documentation

See the repository for more detailed information and examples.
