/**************************************************************************
 * File:        read_pix.cpp
 * Author:      girimugundankumar
 * Email:       girimugundan@vt.edu
 * Date:        April 12, 2024
 * 
 * Description: Class definition for reading pixhawk data.
 * 
 * GitHub:      https://github.com/girimugundankumar/acsl-flight-stack.git
 **************************************************************************/

#include "read_pix.hpp"

namespace _read_pix_
{
    read_odometryNode::read_odometryNode()
    : rclcpp::Node("read_odometry_node")
    {
        using std::placeholders::_1;

        odometry_subscription_ = this->create_subscription<px4_msgs::msg::VehicleOdometry>(
            "/fmu/out/vehicle_odometry", rclcpp::SensorDataQoS(), std::bind(&read_odometryNode::odometry_callback_,this, _1));

    }

    void read_odometryNode::odometry_callback_(const px4_msgs::msg::VehicleOdometry::UniquePtr msg)
    {
        
        std::cout << "\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n";
        std::cout << "RECEIVED ODOMETRY DATA"   << std::endl;
        std::cout << "======================="   << std::endl;
        std::cout << "timestamp: " << msg->timestamp << std::endl;
        std::cout << "x: " << msg->position[0]  << std::endl;
        std::cout << "y: " << msg->position[1]  << std::endl;
        std::cout << "z: " << msg->position[2]  << std::endl;
        std::cout << "q0: " << msg->q[0]  << std::endl;
        std::cout << "q1: " << msg->q[1]  << std::endl;
        std::cout << "q2: " << msg->q[2]  << std::endl;
        std::cout << "q3: " << msg->q[3]  << std::endl;
        std::cout << "vx: " << msg->velocity[0] << std::endl;
        std::cout << "vy: " << msg->velocity[1] << std::endl;
        std::cout << "vz: " << msg->velocity[2] << std::endl;						
        std::cout << "rollspeed: " << msg->angular_velocity[0] << std::endl;
        std::cout << "pitchspeed: " << msg->angular_velocity[1] << std::endl;
        std::cout << "yawspeed: " << msg->angular_velocity[2] << std::endl;
        
    }

}  // namespace read_pix