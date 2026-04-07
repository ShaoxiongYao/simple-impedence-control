# simple-impedence-control

Minimal C++ example for Franka Cartesian impedance control with waypoint-file input.

## 1) Install libfranka (Ubuntu 22.04 / Jammy)

Run these commands first:

```bash
wget https://github.com/frankarobotics/libfranka/releases/download/0.19.0/libfranka_0.19.0_jammy_amd64.deb
wget https://github.com/frankarobotics/libfranka/releases/download/0.19.0/libfranka_0.19.0_jammy_amd64.deb.sha256
sha256sum -c libfranka_0.19.0_jammy_amd64.deb.sha256
sudo dpkg -i libfranka_0.19.0_jammy_amd64.deb
```

Also make sure CMake and Eigen3 are installed on your system.

## 2) Build this project

From this folder, create a `bin` folder and build with CMake + Make:

```bash
mkdir -p bin
cd bin
cmake ..
make
```

This builds the executable:

- `bin/cartesian_impedance_control`

## 3) Run

The executable expects two command-line arguments:

1. Robot hostname/IP
2. Waypoints file path

Example:

```bash
./cartesian_impedance_control <robot-hostname> ../waypoints.txt
```

## 4) Waypoints format

Waypoint file format (one waypoint per line):

```text
max_duration_seconds x y z
```

Example is provided in `waypoints.txt`.
