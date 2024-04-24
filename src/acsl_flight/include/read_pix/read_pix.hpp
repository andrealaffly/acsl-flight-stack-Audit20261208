/**************************************************************************
 * File:        read_pix.cpp
 * Author:      girimugundankumar
 * Email:       girimugundan@vt.edu
 * Date:        April 12, 2024
 * 
 * Description: Class declaration for reading pixhawk data.
 * 
 * GitHub:      https://github.com/girimugundankumar/acsl-flight-stack.git
 **************************************************************************/

#ifndef READ_PIX_HPP_
#define READ_PIX_HPP_

#include <chrono>
#include <memory>
#include <string>
#include <utility>
#include <vector>
#include <algorithm>
#include <functional>
#include <atomic>

#include "rclcpp/rclcpp.hpp"   // ROS2 Client Library C++ header
#include "std_msgs/msg/int32.hpp"
#include "px4_msgs/msg/vehicle_odometry.hpp"
#include "vehicle_class.hpp"

namespace _read_pix_
{

/***********************************************************************************************/
/*                                  READ ODOMETRY CLASS                                        */
/***********************************************************************************************/
class read_odometryNode : public rclcpp::Node
{
public:
  /// rclcpp::Node needs a default constructor. 
  /// Therefore we implement passing of the vehicle states like so
  read_odometryNode(vehicle_states* d);

  virtual ~read_odometryNode() = default;

private:
  /// Odometry Subcriber pointer
  rclcpp::Subscription<px4_msgs::msg::VehicleOdometry>::SharedPtr odometry_subscription_;

  /// Odometry callback function to process and save data to vehicle obejct in flight_bridge.cpp
  void odometry_callback_(const px4_msgs::msg::VehicleOdometry::UniquePtr msg);

  /// Instance of the vehicle_ptr to point to the vehicle state object in
  /// flight_bridge.cpp
  vehicle_states* vehicle_ptr;


  // Prototype function for calculating the euler angles from quaternions
  std::array<float, 3> quaternionToEulerAnglesRPY(float q0, float q1, float q2, float q3);
};

}  // namespace read_pix

#endif  // READ_PIX_HPP_