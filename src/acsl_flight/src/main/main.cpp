/**************************************************************************
 * File:        main.cpp
 * Author:      girimugundankumar
 * Email:       girimugundan@vt.edu
 * Date:        April 16, 2024
 * 
 * Description: Main function to initiate ros2.
 * 
 * GitHub:      https://github.com/girimugundankumar/acsl-flight-stack.git
 **************************************************************************/

#include "main.hpp"

int main(int argc, char * argv[])
{
    // Initialize ROS2
    rclcpp::init(argc, argv);

    std::cout << "===================== STARTING ACSL FLIGHTSTACK ===================== " << std::endl;

    rclcpp::shutdown();
}