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
            "/fmu/out/vehicle_odometry", rclcpp::SensorDataQoS(), std::bind(&read_odometryNode::odometry_callback_,this, _1));

    }

    /***********************************************************************************************/
    /*                                  CALLBACK FUNCTION                                          */
    /***********************************************************************************************/
    void read_odometryNode::odometry_callback_(const px4_msgs::msg::VehicleOdometry::UniquePtr msg)
    {
        // Modify the data in the vehicle object in flight_bride atomically
        vehicle_ptr->x.store(msg->position[0], std::memory_order_relaxed);
        vehicle_ptr->y.store(msg->position[1], std::memory_order_relaxed);
        vehicle_ptr->z.store(msg->position[2], std::memory_order_relaxed);
        vehicle_ptr->q0.store(msg->q[0], std::memory_order_relaxed);
        vehicle_ptr->q1.store(msg->q[1], std::memory_order_relaxed);
        vehicle_ptr->q2.store(msg->q[2], std::memory_order_relaxed);
        vehicle_ptr->q3.store(msg->q[3], std::memory_order_relaxed);
        vehicle_ptr->vx.store(msg->velocity[0], std::memory_order_relaxed);
        vehicle_ptr->vy.store(msg->velocity[1], std::memory_order_relaxed);
        vehicle_ptr->vz.store(msg->velocity[2], std::memory_order_relaxed);
        vehicle_ptr->rollspeed.store(msg->angular_velocity[0], std::memory_order_relaxed);
        vehicle_ptr->pitchspeed.store(msg->angular_velocity[1], std::memory_order_relaxed);
        vehicle_ptr->yawspeed.store(msg->angular_velocity[2], std::memory_order_relaxed);
        

        /// Left here for debugging purposes. TODO : Remove in final release
        // // Debug by outputting the values from the pixhawk directly
        // std::cout << "\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n";
        // std::cout << "RECEIVED ODOMETRY DATA"   << std::endl;
        // std::cout << "======================="   << std::endl;
        // std::cout << "timestamp: " << msg->timestamp << std::endl;
        // std::cout << "x: " << msg->position[0]  << std::endl;
        // std::cout << "y: " << msg->position[1]  << std::endl;
        // std::cout << "z: " << msg->position[2]  << std::endl;
        // std::cout << "q0: " << msg->q[0]  << std::endl;
        // std::cout << "q1: " << msg->q[1]  << std::endl;
        // std::cout << "q2: " << msg->q[2]  << std::endl;
        // std::cout << "q3: " << msg->q[3]  << std::endl;
        // std::cout << "vx: " << msg->velocity[0] << std::endl;
        // std::cout << "vy: " << msg->velocity[1] << std::endl;
        // std::cout << "vz: " << msg->velocity[2] << std::endl;						
        // std::cout << "rollspeed: " << msg->angular_velocity[0] << std::endl;
        // std::cout << "pitchspeed: " << msg->angular_velocity[1] << std::endl;
        // std::cout << "yawspeed: " << msg->angular_velocity[2] << std::endl;

        // // Debug by outputting the values in vehicle object in flight_bridge.cpp
        // std::cout << "\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n";
        // std::cout << "OUTPUT SAVED DATA"   << std::endl;
        // std::cout << "======================="   << std::endl;
        // std::cout << "x: " << vehicle_ptr->x  << std::endl;
        // std::cout << "y: " << vehicle_ptr->y  << std::endl;
        // std::cout << "z: " << vehicle_ptr->z  << std::endl;
        // std::cout << "q0: " << vehicle_ptr->q0  << std::endl;
        // std::cout << "q1: " << vehicle_ptr->q1  << std::endl;
        // std::cout << "q2: " << vehicle_ptr->q2  << std::endl;
        // std::cout << "q3: " << vehicle_ptr->q3  << std::endl;
        // std::cout << "vx: " << vehicle_ptr->vx << std::endl;
        // std::cout << "vy: " << vehicle_ptr->vy << std::endl;
        // std::cout << "vz: " << vehicle_ptr->vz << std::endl;						
        // std::cout << "rollspeed: " << vehicle_ptr->rollspeed << std::endl;
        // std::cout << "pitchspeed: " << vehicle_ptr->pitchspeed << std::endl;
        // std::cout << "yawspeed: " << vehicle_ptr->yawspeed << std::endl;
        
    }

}  // namespace read_pix