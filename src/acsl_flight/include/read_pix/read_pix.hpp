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


#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int32.hpp"
#include "px4_msgs/msg/vehicle_odometry.hpp"

namespace _read_pix_
{

class read_odometryNode : public rclcpp::Node
{
public:
  read_odometryNode();

  virtual ~read_odometryNode() = default;

private:
  rclcpp::Subscription<px4_msgs::msg::VehicleOdometry>::SharedPtr odometry_subscription_;
  void odometry_callback_(const px4_msgs::msg::VehicleOdometry::UniquePtr msg);

};

}  // namespace read_pix

#endif  // READ_PIX_HPP_