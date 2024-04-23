/**************************************************************************
 * File:        mocap.cpp
 * Author:      girimugundankumar
 * Email:       girimugundan@vt.edu
 * Date:        April 20, 2024
 * 
 * Description: Node definition for UDP socket as a lifecycle node.
 *              Writes messages to pixhawk mocap_odometry topic for 
 *              EFK2 fusion.
 * 
 * GitHub:      https://github.com/girimugundankumar/acsl-flight-stack.git
 * Referenced:  https://github.com/ros-drivers/transport_drivers/tree/main
 **************************************************************************/
#include "mocap.hpp"

namespace lc = rclcpp_lifecycle;
using LNI = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface;
using lifecycle_msgs::msg::State;

namespace _drivers_
{
namespace _udp_driver_
{
    
UdpReceiverNode::UdpReceiverNode()
: lc::LifecycleNode("udp_receiver_node"),
  m_owned_ctx{new IoContext(1,-1)},   // Creating a single thread by default with no cpu pinning.
  m_udp_driver{new UdpDriver(*m_owned_ctx)}
{
  get_params();
}

UdpReceiverNode::UdpReceiverNode(
  const IoContext & ctx)
: lc::LifecycleNode("udp_receiver_node"),
  m_udp_driver{new UdpDriver(ctx)}
{
  get_params();
}

UdpReceiverNode::~UdpReceiverNode()
{
  if (m_owned_ctx) {
    m_owned_ctx->waitForExit();
  }
}

LNI::CallbackReturn UdpReceiverNode::on_configure(const lc::State & state)
{
  (void)state;

  // Check if m_udp_driver is not null
  if (m_udp_driver) {
    RCLCPP_INFO(get_logger(), "UDP driver is initialized.");
  }

  mocap_publisher_ = this->create_publisher<px4_msgs::msg::VehicleOdometry>(
    "udp_read", rclcpp::QoS(100));

  try {
    
    m_udp_driver->init_receiver(m_ip, m_port);
    m_udp_driver->receiver()->open();
    m_udp_driver->receiver()->bind();
    m_udp_driver->receiver()->asyncReceive(
      std::bind(&UdpReceiverNode::receiver_callback, this, std::placeholders::_1));
  } catch (const std::exception & ex) {
    RCLCPP_ERROR(
      get_logger(), "Error creating UDP receiver: %s:%i - %s",
      m_ip.c_str(), m_port, ex.what());
    return LNI::CallbackReturn::FAILURE;
  }

  RCLCPP_DEBUG(get_logger(), "UDP receiver successfully configured.");

  return LNI::CallbackReturn::SUCCESS;
}

LNI::CallbackReturn UdpReceiverNode::on_activate(const lc::State & state)
{
  (void)state;
  mocap_publisher_->on_activate();
  RCLCPP_DEBUG(get_logger(), "UDP receiver activated.");
  return LNI::CallbackReturn::SUCCESS;
}

LNI::CallbackReturn UdpReceiverNode::on_deactivate(const lc::State & state)
{
  (void)state;
  mocap_publisher_->on_deactivate();
  RCLCPP_DEBUG(get_logger(), "UDP receiver deactivated.");
  return LNI::CallbackReturn::SUCCESS;
}

LNI::CallbackReturn UdpReceiverNode::on_cleanup(const lc::State & state)
{
  (void)state;
  m_udp_driver->receiver()->close();
  mocap_publisher_.reset();
  RCLCPP_DEBUG(get_logger(), "UDP receiver cleaned up.");
  return LNI::CallbackReturn::SUCCESS;
}

LNI::CallbackReturn UdpReceiverNode::on_shutdown(const lc::State & state)
{
  (void)state;
  RCLCPP_DEBUG(get_logger(), "UDP receiver shutting down.");
  return LNI::CallbackReturn::SUCCESS;
}

void UdpReceiverNode::get_params()
{
  m_ip = GROUND_STATION_IP; // For testing
  // m_ip = ODROID_M1S_IP;

  m_port = ODROID_M1S_PORT;

  RCLCPP_INFO(get_logger(), "ip: %s", m_ip.c_str());
  RCLCPP_INFO(get_logger(), "port: %i", m_port);
}

void UdpReceiverNode::receiver_callback(const std::vector<uint8_t> & buffer)
{
  px4_msgs::msg::VehicleOdometry out;

  out.timestamp = this->get_clock()->now().nanoseconds() / 1000;

  // Convert the buffer to a string
  std::string buffer_str(buffer.begin(), buffer.end());

  // Check if the message format is valid
  if (buffer_str.size() < 2 || buffer_str[0] != 'R' || buffer_str[1] != ',') {
      std::cerr << "Invalid message format!" << std::endl;
      return; // Exit the function or handle the error accordingly
  }

  // Declare variables to store parsed data
  double x, y, z, q0, q1, q2, q3, vx, vy, vz, rollspeed, pitchspeed, yawspeed;

  // Parse the data from the string
  std::istringstream iss(buffer_str.substr(2)); // Skip "R," prefix
  char comma;
  iss >> x >> comma >> y >> comma >> z >> comma
      >> q0 >> comma >> q1 >> comma >> q2 >> comma >> q3 >> comma
      >> vx >> comma >> vy >> comma >> vz >> comma
      >> rollspeed >> comma >> pitchspeed >> comma >> yawspeed;

  // Output the parsed data
  std::cout << "Position (x, y, z): " << x << ", " << y << ", " << z << std::endl;
  std::cout << "Quaternion (q0, q1, q2, q3): " << q0 << ", " << q1 << ", " << q2 << ", " << q3 << std::endl;
  std::cout << "Velocity (vx, vy, vz): " << vx << ", " << vy << ", " << vz << std::endl;
  std::cout << "Angular velocities (rollspeed, pitchspeed, yawspeed): " << rollspeed << ", " << pitchspeed << ", " << yawspeed << std::endl;

}


} // namespace _udp_driver_    
} // namespace _drivers_

