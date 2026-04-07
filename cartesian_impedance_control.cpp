// Copyright (c) 2023 Franka Robotics GmbH
// Use of this source code is governed by the Apache-2.0 license, see LICENSE
#include <array>
#include <cmath>
#include <functional>
#include <iostream>
#include <chrono>
#include <fstream>
#include <sstream>
#include <vector>

#include <Eigen/Dense>

#include <franka/duration.h>
#include <franka/exception.h>
#include <franka/model.h>
#include <franka/robot.h>

#include "examples_common.h"

/**
 * @struct Waypoint
 * Represents a waypoint with maximum duration and target position
 */
struct Waypoint {
  double max_duration;  // Maximum time to reach this waypoint (in seconds)
  Eigen::Vector3d position;  // Target x, y, z position
};

/**
 * @example cartesian_impedance_control.cpp
 * An example showing a simple cartesian impedance controller without inertia shaping
 * that renders a spring damper system where the equilibrium is the initial configuration.
 * After starting the controller try to push the robot around and try different stiffness levels.
 *
 * @warning collision thresholds are set to high values. Make sure you have the user stop at hand!
 */

/**
 * Parse waypoints from a file
 * File format (each line):
 * duration_in_seconds x y z
 */
std::vector<Waypoint> parseWaypoints(const std::string& filename) {
  std::vector<Waypoint> waypoints;
  std::ifstream file(filename);
  
  if (!file.is_open()) {
    throw std::runtime_error("Could not open waypoints file: " + filename);
  }
  
  std::string line;
  while (std::getline(file, line)) {
    // Skip empty lines and comments
    if (line.empty() || line[0] == '#') continue;
    
    std::istringstream iss(line);
    double duration, x, y, z;
    
    if (!(iss >> duration >> x >> y >> z)) {
      throw std::runtime_error("Invalid waypoint format: " + line);
    }
    
    Waypoint wp;
    wp.max_duration = duration;
    wp.position = Eigen::Vector3d(x, y, z);
    waypoints.push_back(wp);
  }
  
  file.close();
  
  if (waypoints.empty()) {
    throw std::runtime_error("No valid waypoints found in file: " + filename);
  }
  
  return waypoints;
}

int main(int argc, char** argv) {
  // Check whether the required arguments were passed
  if (argc != 3) {
    std::cerr << "Usage: " << argv[0] << " <robot-hostname> <waypoints-file>" << std::endl;
    std::cerr << "Waypoints file format (each line): duration_in_seconds x y z" << std::endl;
    return -1;
  }
  
  // Parse waypoints from file
  std::vector<Waypoint> waypoints;
  try {
    waypoints = parseWaypoints(argv[2]);
    std::cout << "Loaded " << waypoints.size() << " waypoints from " << argv[2] << std::endl;
    for (size_t i = 0; i < waypoints.size(); ++i) {
      std::cout << "  Waypoint " << i << ": duration=" << waypoints[i].max_duration 
                << "s, position=[" << waypoints[i].position.transpose() << "]" << std::endl;
    }
  } catch (const std::exception& ex) {
    std::cerr << "Error parsing waypoints: " << ex.what() << std::endl;
    return -1;
  }

  // Compliance parameters
  const double translational_stiffness{200.0};
  const double rotational_stiffness{100.0};
  Eigen::MatrixXd stiffness(6, 6), damping(6, 6);
  stiffness.setZero();
  stiffness.topLeftCorner(3, 3) << translational_stiffness * Eigen::MatrixXd::Identity(3, 3);
  stiffness.bottomRightCorner(3, 3) << rotational_stiffness * Eigen::MatrixXd::Identity(3, 3);
  damping.setZero();
  damping.topLeftCorner(3, 3) << 1.0 * sqrt(translational_stiffness) *
                                     Eigen::MatrixXd::Identity(3, 3);
  damping.bottomRightCorner(3, 3) << 1.0 * sqrt(rotational_stiffness) *
                                         Eigen::MatrixXd::Identity(3, 3);

  try {
    // connect to robot
    franka::Robot robot(argv[1]);
    setDefaultBehavior(robot);
    // load the kinematics and dynamics model
    franka::Model model = robot.loadModel();

    franka::RobotState initial_state = robot.readOnce();

    // equilibrium point is the initial position
    Eigen::Affine3d initial_transform(Eigen::Matrix4d::Map(initial_state.O_T_EE.data()));
    std::cout << "Initial EE pose: \n" << initial_transform.matrix() << std::endl;
    Eigen::Vector3d position_d(initial_transform.translation());
    Eigen::Quaterniond orientation_d(initial_transform.rotation());

    // ADD START TIME
    auto start_time = std::chrono::steady_clock::now();

    // set collision behavior
    robot.setCollisionBehavior({{100.0, 100.0, 100.0, 100.0, 100.0, 100.0, 100.0}},
                               {{100.0, 100.0, 100.0, 100.0, 100.0, 100.0, 100.0}},
                               {{100.0, 100.0, 100.0, 100.0, 100.0, 100.0}},
                               {{100.0, 100.0, 100.0, 100.0, 100.0, 100.0}});

    // define callback for the torque control loop
    std::function<franka::Torques(const franka::RobotState&, franka::Duration)>
        impedance_control_callback = [&](const franka::RobotState& robot_state,
                                        franka::Duration /*duration*/) -> franka::Torques {
      // ADD TIME-BASED WAYPOINT SWITCHING
      auto current_time = std::chrono::steady_clock::now();
      double elapsed = std::chrono::duration<double>(current_time - start_time).count();
      
      const double distance_threshold = 0.001;  // Distance threshold to consider "reached"
      const double step_size = 0.0001;           // Step size for movement
      
      // Determine current waypoint based on elapsed time
      int current_waypoint_idx = -1;
      for (size_t i = 0; i < waypoints.size(); ++i) {
        if (elapsed < waypoints[i].max_duration) {
          current_waypoint_idx = i;
          std::cout << "Following waypoint " << current_waypoint_idx << std::endl;
          break;
        }
      }
      
      // Check if all waypoints have been completed
      if (current_waypoint_idx == -1) {
        franka::Torques output = {{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
        output.motion_finished = true;
        return output;
      }
      
      Eigen::Vector3d target_waypoint = waypoints[current_waypoint_idx].position;
      
      // get state variables
      std::array<double, 7> coriolis_array = model.coriolis(robot_state);
      std::array<double, 7> gravity_array = model.gravity(robot_state);
      std::array<double, 42> jacobian_array =
          model.zeroJacobian(franka::Frame::kEndEffector, robot_state);

      // convert to Eigen
      Eigen::Map<const Eigen::Matrix<double, 7, 1>> coriolis(coriolis_array.data());
      Eigen::Map<const Eigen::Matrix<double, 7, 1>> gravity(gravity_array.data());
      Eigen::Map<const Eigen::Matrix<double, 6, 7>> jacobian(jacobian_array.data());
      Eigen::Map<const Eigen::Matrix<double, 7, 1>> q(robot_state.q.data());
      Eigen::Map<const Eigen::Matrix<double, 7, 1>> dq(robot_state.dq.data());
      Eigen::Affine3d transform(Eigen::Matrix4d::Map(robot_state.O_T_EE.data()));
      Eigen::Vector3d position(transform.translation());
      Eigen::Quaterniond orientation(transform.rotation());

      std::cout << "Desired EE position: " << position_d.transpose() << ", ";
      std::cout << "Current EE position: " << position.transpose() << std::endl;
      // std::cout << "Gravity torques: " << gravity.transpose() << std::endl;

      double distance = (position - target_waypoint).norm();
      if (distance > distance_threshold) {
        Eigen::Vector3d direction = (target_waypoint - position_d).normalized();
        position_d += direction * step_size;
      }

      // compute error to desired equilibrium pose
      // position error
      Eigen::Matrix<double, 6, 1> error;
      error.head(3) << position - position_d;
      // std::cout << "Double check position:" << position.transpose() << " - " << position_d.transpose() << std::endl;

      // orientation error
      // "difference" quaternion
      if (orientation_d.coeffs().dot(orientation.coeffs()) < 0.0) {
        orientation.coeffs() << -orientation.coeffs();
      }
      // "difference" quaternion
      Eigen::Quaterniond error_quaternion(orientation.inverse() * orientation_d);
      error.tail(3) << error_quaternion.x(), error_quaternion.y(), error_quaternion.z();
      // Transform to base frame
      error.tail(3) << -transform.rotation() * error.tail(3);

      std::cout << "Position error: " << error.head(3).transpose()
                << ", Orientation error: " << error.tail(3).transpose() << std::endl;

      // compute control
      Eigen::VectorXd tau_task(7), tau_d(7);

      // Spring damper system with damping ratio=1
      tau_task << jacobian.transpose() * (-stiffness * error - damping * (jacobian * dq));
      tau_d << tau_task + coriolis;

      std::array<double, 7> tau_d_array{};
      Eigen::VectorXd::Map(&tau_d_array[0], 7) = tau_d;
      
      return tau_d_array;
    };

    // start real-time control loop
    std::cout << "WARNING: Collision thresholds are set to high values. "
              << "Make sure you have the user stop at hand!" << std::endl
              << "After starting try to push the robot and see how it reacts." << std::endl
              << "Press Enter to continue..." << std::endl;
    std::cin.ignore();
    robot.control(impedance_control_callback);

  } catch (const franka::Exception& ex) {
    // print exception
    std::cout << ex.what() << std::endl;
  }

  return 0;
}