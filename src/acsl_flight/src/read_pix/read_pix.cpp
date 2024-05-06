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
    read_odometryNode::read_odometryNode(vehicle_states* d, flight_params* p)
    : rclcpp::Node("read_odometry_node"), vehicle_ptr(d), flight_params_ptr(p)
    {
        using std::placeholders::_1;

        /// Create the odometry subscription
        odometry_subscription_ = this->create_subscription<px4_msgs::msg::VehicleOdometry>(
            "/fmu/out/vehicle_odometry", rclcpp::SensorDataQoS(), 
            std::bind(&read_odometryNode::odometry_callback_,this, 
            _1));

    }


    /***********************************************************************************************/
    /*                                  HELPER FUNCTIONS                                           */
    /***********************************************************************************************/
    // Function for calculating the euler angles
    // Computing Euler Angles from the unit quaternion following a 3-2-1 rotation sequence
    //   The Euler Angles are ordered as: roll, pitch, yaw
    //   For reference:
    //     - https://github.com/PX4/PX4-Matrix/blob/master/matrix/Euler.hpp
    //     - https://github.com/PX4/PX4-Matrix/blob/master/matrix/Dcm.hpp
    std::array<float, 3> read_odometryNode::quaternionToEulerAnglesRPY(float q0, float q1, float q2, float q3)
    {
        std::array<float, 3> output;
        
        // Compute elements of Direction Cosine Matrix (DCM) from quaternion
        float a = q0;
        float b = q1;
        float c = q2;
        float d = q3;
        float aa = a * a;
        float ab = a * b;
        float ac = a * c;
        float ad = a * d;
        float bb = b * b;
        float bc = b * c;
        float bd = b * d;
        float cc = c * c;
        float cd = c * d;
        float dd = d * d;

        // Compute DCM elements
        float dcm00 = aa + bb - cc - dd;
        // float dcm01 = 2 * (bc - ad); // not needed by the algorithm
        float dcm02 = 2 * (ac + bd);
        float dcm10 = 2 * (bc + ad);
        // float dcm11 = aa - bb + cc - dd; // not needed by the algorithm
        float dcm12 = 2 * (cd - ab);
        float dcm20 = 2 * (bd - ac);
        float dcm21 = 2 * (ab + cd);
        float dcm22 = aa - bb - cc + dd;

        // Compute the Euler angles from DCM
        output[1] = asinf(-dcm20);

        if (fabs(output[1] - M_PI / 2) < 1.0e-3) {
            output[0] = 0.0;
            output[2] = atan2f(dcm12, dcm02);
        }   else if (fabs(output[1] + M_PI / 2) < 1.0e-3) {
            output[0] = 0.0;
            output[2] = atan2f(-dcm12, -dcm02);
        } else {
            output[0] = atan2f(dcm21, dcm22);
            output[2] = atan2f(dcm10, dcm00);
        }

        return output;
        
    }

    /***********************************************************************************************/
    /*                                  CALLBACK FUNCTION                                          */
    /***********************************************************************************************/
    void read_odometryNode::odometry_callback_(const px4_msgs::msg::VehicleOdometry::UniquePtr msg)
    {
        // If lesser than controller start time.
        if (!initvals.init && vehicle_ptr->get_controltime() < flight_params_ptr->start_time) {
            
            // ------------------------------------------------------------- > Calculations < --
            // Store the intial values.
            initvals.x = msg->position[0];
            initvals.y = msg->position[1];
            initvals.z = msg->position[2];

            // Get initial oritentation
            initvals.EulerRPY = quaternionToEulerAnglesRPY(msg->q[0],
                                                           msg->q[1],
                                                           msg->q[2],
                                                           msg->q[3]);
            // Store the inital orientation
            initvals.roll = initvals.EulerRPY[0];
            initvals.pitch = initvals.EulerRPY[1];
            initvals.yaw = initvals.EulerRPY[2];

            // Compute the quaternion offset in yaw
            initvals.yaw_quaternion = Quaternionf(cos(initvals.yaw/2),
                                                  0,
                                                  0,
                                                  sin(initvals.yaw/2));

            // Load in the quaternion from the pixhawk
            quaternion_pix = Quaternionf(msg->q[0],
                                         msg->q[1],
                                         msg->q[2],
                                         msg->q[3]);

            // Zero the quaternion in yaw by post-multiplying with inverse of yaw quaternion
            zeroed_quaternion = quaternion_pix*initvals.yaw_quaternion.inverse();

            // ------------------------------------------------------------- > Set Values < --
            // Set the initial values as zero in the vehicle class where needed.
            vehicle_ptr->set_pixhawktime(msg->timestamp);
            vehicle_ptr->set_x(0);                      // We zero in the position in x 
            vehicle_ptr->set_y(0);                      // We zero in the position in y
            vehicle_ptr->set_z(0);                      // We zero in the position in z
            vehicle_ptr->set_vx(0);                     // We zero in the velocity in x
            vehicle_ptr->set_vy(0);                     // We zero in the velocity in y
            vehicle_ptr->set_vz(0);                     // We zero in the velocity in z
            vehicle_ptr->set_q0(zeroed_quaternion.w()); // We zero in the yaw of the quaternion
            vehicle_ptr->set_q1(zeroed_quaternion.x()); // We zero in the yaw of the quaternion
            vehicle_ptr->set_q2(zeroed_quaternion.y()); // We zero in the yaw of the quaternion
            vehicle_ptr->set_q3(zeroed_quaternion.z()); // We zero in the yaw of the quaternion
            vehicle_ptr->set_rollspeed(0);              // We zero in the rollspeed
            vehicle_ptr->set_pitchspeed(0);             // We zero in the pitchspeed
            vehicle_ptr->set_yawspeed(0);               // We zero in the yawspeed
            vehicle_ptr->set_roll(initvals.roll);       // We still pass the roll onto the state
            vehicle_ptr->set_pitch(initvals.pitch);     // We still pass the pitch onto the state
            vehicle_ptr->set_yaw(0);                    // We zero in the heading. 

            
            
        }
        else {
            // Set that the desired values have been zeroed in and the controller has started.
            initvals.init = true;

            // ------------------------------------------------------------- > Calculations < --
            // Load in the quaternion from the pixhawk
            quaternion_pix = Quaternionf(msg->q[0],
                                         msg->q[1],
                                         msg->q[2],
                                         msg->q[3]);

            // Zero the quaternion in yaw by post-multiplying with inverse of yaw quaternion
            zeroed_quaternion = quaternion_pix*initvals.yaw_quaternion.inverse();
            
            // Convert quaternions to euler
            EulerRPY = quaternionToEulerAnglesRPY(zeroed_quaternion.w(),
                                                  zeroed_quaternion.x(),
                                                  zeroed_quaternion.y(),
                                                  zeroed_quaternion.z());

            // ------------------------------------------------------------- > Set Values < --
            // Modify the data in the vehicle object in flight_bride atomically
            vehicle_ptr->set_pixhawktime(msg->timestamp);
            vehicle_ptr->set_x(msg->position[0]  - initvals.x); // We zero in the position in x 
            vehicle_ptr->set_y(msg->position[1]  - initvals.y); // We zero in the position in y
            vehicle_ptr->set_z(msg->position[2]  - initvals.z); // We zero in the position in z
            vehicle_ptr->set_vx(msg->velocity[0]);
            vehicle_ptr->set_vy(msg->velocity[1]);
            vehicle_ptr->set_vz(msg->velocity[2]);
            vehicle_ptr->set_q0(zeroed_quaternion.w());         // We zero in the yaw of the quaternion
            vehicle_ptr->set_q1(zeroed_quaternion.x());         // We zero in the yaw of the quaternion
            vehicle_ptr->set_q2(zeroed_quaternion.y());         // We zero in the yaw of the quaternion
            vehicle_ptr->set_q3(zeroed_quaternion.z());         // We zero in the yaw of the quaternion
            vehicle_ptr->set_rollspeed(msg->angular_velocity[0]);
            vehicle_ptr->set_pitchspeed(msg->angular_velocity[1]);
            vehicle_ptr->set_yawspeed(msg->angular_velocity[2]);
            vehicle_ptr->set_roll(EulerRPY[0]);
            vehicle_ptr->set_pitch(EulerRPY[1]);
            vehicle_ptr->set_yaw(EulerRPY[2]);   // We zero in the heading using the quaternion. 
        }
        
    }

}  // namespace read_pix