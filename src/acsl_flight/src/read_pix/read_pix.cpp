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
    /***********************************************************************************************/
    /*                                  NODE CONSTRUCTOR                                           */
    /***********************************************************************************************/
    read_odometryNode::read_odometryNode(vehicle_states* d)
    : rclcpp::Node("read_odometry_node"), vehicle_ptr(d)
    {
        using std::placeholders::_1;

        /// Create the odometry subscription
        odometry_subscription_ = this->create_subscription<px4_msgs::msg::VehicleOdometry>(
            "/fmu/out/vehicle_odometry", rclcpp::SensorDataQoS(), 
            std::bind(&read_odometryNode::odometry_callback_,this, 
            _1));

    }

    /***********************************************************************************************/
    /*                                  CALLBACK FUNCTION                                          */
    /***********************************************************************************************/
    void read_odometryNode::odometry_callback_(const px4_msgs::msg::VehicleOdometry::UniquePtr msg)
    {
        // Modify the data in the vehicle object in flight_bride atomically
        vehicle_ptr->set_x(msg->position[0]);
        vehicle_ptr->set_y(msg->position[1]);
        vehicle_ptr->set_z(msg->position[2]);
        vehicle_ptr->set_q0(msg->q[0]);
        vehicle_ptr->set_q1(msg->q[1]);
        vehicle_ptr->set_q2(msg->q[2]);
        vehicle_ptr->set_q3(msg->q[3]);
        vehicle_ptr->set_vx(msg->velocity[0]);
        vehicle_ptr->set_vy(msg->velocity[1]);
        vehicle_ptr->set_vz(msg->velocity[2]);
        vehicle_ptr->set_rollspeed(msg->angular_velocity[0]);
        vehicle_ptr->set_pitchspeed(msg->angular_velocity[1]);
        vehicle_ptr->set_yawspeed(msg->angular_velocity[2]);
        vehicle_ptr->quaternionToEulerAnglesRPY();              // Convert and set the Euler RPY last
        
    }

}  // namespace read_pix