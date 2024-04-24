/**************************************************************************
 * File:        mocap.hpp
 * Author:      girimugundankumar
 * Email:       girimugundan@vt.edu
 * Date:        April 20, 2024
 * 
 * Description: Class declaration for UDP socket as a lifecycle node.
 * 
 * GitHub:      https://github.com/girimugundankumar/acsl-flight-stack.git
 * Referenced:  https://github.com/ros-drivers/transport_drivers/tree/main
 **************************************************************************/

#ifndef MOCAP_HPP_
#define MOCAP_HPP_

#include "udp_driver.hpp"

#include <chrono>
#include <memory>
#include <string>
#include <vector>
#include <sstream>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <lifecycle_msgs/msg/state.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>

#include "vehicle_class.hpp"

// -> IP of the Odroid M1s
inline constexpr const char* GROUND_STATION_IP = "127.0.0.1"; // For testing 
inline constexpr const char* ODROID_M1S_IP = "192.168.12.1";
// -> PORT of the Odroid M1s
inline constexpr uint16_t ODROID_M1S_PORT = 52000;

namespace lc = rclcpp_lifecycle;
using LNI = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface;

namespace _drivers_
{
namespace _udp_driver_
{

/// \brief UdpReceiverNode class which can receive UDP datagrams
class UdpReceiverNode final
  : public lc::LifecycleNode
{
public:
    /// \brief Constructor which accepts IoContext
    /// \param[in] ctx A shared IoContext
    /// \param[in] pointer to vehicle states in flight_bridge
    UdpReceiverNode(const IoContext & ctx, vehicle_states* d);

    /// \brief Destructor - required to manage owned IoContext
    ~UdpReceiverNode();

    /// \brief Callback from transition to "configuring" state.
    /// \param[in] state The current state that the node is in.
    LNI::CallbackReturn on_configure(const lc::State & state) override;

    /// \brief Callback from transition to "activating" state.
    /// \param[in] state The current state that the node is in.
    LNI::CallbackReturn on_activate(const lc::State & state) override;

    /// \brief Callback from transition to "deactivating" state.
    /// \param[in] state The current state that the node is in.
    LNI::CallbackReturn on_deactivate(const lc::State & state) override;

    /// \brief Callback from transition to "unconfigured" state.
    /// \param[in] state The current state that the node is in.
    LNI::CallbackReturn on_cleanup(const lc::State & state) override;

    /// \brief Callback from transition to "shutdown" state.
    /// \param[in] state The current state that the node is in.
    LNI::CallbackReturn on_shutdown(const lc::State & state) override;

    /// \brief Callback for receiving a UDP datagram
    void receiver_callback(const std::vector<uint8_t> & buffer);

private:
    void get_params();

    std::unique_ptr<IoContext> m_owned_ctx{};
    std::string m_ip{};
    uint16_t m_port{};
    std::unique_ptr<UdpDriver> m_udp_driver;
    lc::LifecyclePublisher<px4_msgs::msg::VehicleOdometry>::SharedPtr mocap_publisher_;

    /// Instance of the vehicle_ptr to point to the vehicle state object in
    /// flight_bridge.cpp
    vehicle_states* vehicle_ptr;
};  

}   // namespace _udp_driver_
}   // namesapce _drivers_

#endif  // CONTROL_HPP_