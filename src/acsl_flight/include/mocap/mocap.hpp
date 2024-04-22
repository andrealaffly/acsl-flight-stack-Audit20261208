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

#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "lifecycle_msgs/msg/state.hpp"

#include "udp_driver.hpp"


namespace lc  = rclcpp_lifecycle;
using LNI = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface;
using namespace _drivers_;
using namespace _udp_driver_;

namespace _mocap_
{

/// UdpReceiverNode class which can receive UDP datagrams from the VICON system.
class UdpReceiveNode final
    : public lc::LifecycleNode
{
    public:
        /// @brief Default constructor 
        /// @param[in] options Options for the node
        explicit UdpReceiveNode(const rclcpp::NodeOptions & options);

        /// @brief Constructor which accepts IoContext
        /// @param[in] options Options for the node
        /// @param[in] ctx A shared IoContext
        UdpReceiveNode(const rclcpp::NodeOptions &, const IoContext & ctx);

        /// @brief Destructor - required to manage the owned IoContext
        ~UdpReceiveNode();


    private:
        void get_params();

        std::unique_ptr<IoContext> m_owned_ctx{};
        std::string m_ip{};
        uint16_t m_port{};
        std::unique_ptr<UdpDriver> m_udp_driver;
        // lc::LifecyclePublisher<udp_msgs::msg::UdpPacket>::SharedPtr m_publisher;

};  // class UdpReceiveNode

}   // namespace _mocap_


#endif  // CONTROL_HPP_