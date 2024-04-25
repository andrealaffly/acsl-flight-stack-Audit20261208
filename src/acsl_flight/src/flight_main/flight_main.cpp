/**************************************************************************
 * File:        main.cpp
 * Author:      girimugundankumar
 * Email:       girimugundan@vt.edu
 * Date:        April 16, 2024
 * 
 * Description: Main function to initiate ROS2.
 * 
 * GitHub:      https://github.com/girimugundankumar/acsl-flight-stack.git
 **************************************************************************/

#include "flight_main.hpp"

using namespace _flight_bridge_;

int main(int argc, char * argv[])
{
    // Initialize ROS2
    rclcpp::init(argc, argv);

     std::cout << "===================== STARTING ACSL FLIGHTSTACK ===================== " << std::endl;

    // Initialize flight_bridge
    flight_bridge flight;

    // Intialize the nodes
    flight.init();
   
    rclcpp::shutdown();
}