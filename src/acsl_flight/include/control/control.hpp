/**************************************************************************
 * File:        control.cpp
 * Author:      girimugundankumar
 * Email:       girimugundan@vt.edu
 * Date:        April 12, 2024
 * 
 * Description: Class declaration for computing and publishing the control.
 * 
 * GitHub:      https://github.com/girimugundankumar/acsl-flight-stack.git
 **************************************************************************/

#ifndef CONTROL_HPP_
#define CONTROL_HPP_


#include "rclcpp/rclcpp.hpp"


namespace _control_
{

class controlNode : public rclcpp::Node
{
public:
  /// rclcpp::Node needs a default constructor. 
  /// Therefore we implement passing of the vehicle states like so
  controlNode(vehicle_states* d);

  virtual ~controlNode() = default;

private:
  rclcpp::Subscription<px4_msgs::msg::VehicleOdometry>::SharedPtr timer_subscription_;
  void timer_callback_(const px4_msgs::msg::VehicleOdometry::UniquePtr msg);

  /// Instance of the vehicle_ptr to point to the vehicle state object in
  /// flight_bridge.cpp
  vehicle_states* vehicle_ptr;
};
}



#endif  // CONTROL_HPP_