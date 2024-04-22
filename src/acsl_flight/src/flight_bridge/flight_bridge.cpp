/**************************************************************************
 * File:        flight_bridge.cpp
 * Author:      girimugundankumar
 * Email:       girimugundan@vt.edu
 * Date:        April 12, 2024
 * 
 * Description: Utilities for multithreading.
 * 
 * GitHub:      https://github.com/girimugundankumar/acsl-flight-stack.git
 **************************************************************************/

#include "flight_bridge.hpp"

namespace _flight_bridge_
{
    flight_bridge::flight_bridge()
    {
        std::cout << "Starting Flight Bridge" << std::endl;
    }

    void flight_bridge::init()
    {

         /// ---------------------------------- USER DEFINED ---------------------------------- ///
            
        // Create Executors -------------------------------------------------------------------- >>
        // -> High priority odometry callback executor.
        rclcpp::executors::StaticSingleThreadedExecutor high_prio_odometry_executor;
        // -> High priority control publisher executor.
        rclcpp::executors::StaticSingleThreadedExecutor high_prio_control_executor;
        // -> High priority mocap callback executor.
        rclcpp::executors::SingleThreadedExecutor high_prio_mocap_executor;

        
        // Create the node instances ----------------------------------------------------------- >>
        // create read_odometry node and pass the pointer to the vehicle object in flight_bridge.hpp
        auto read_odometry_node = std::make_shared<_read_pix_::read_odometryNode>(&vehicle);
        auto control_node = std::make_shared<_control_::controlNode>(&vehicle);
        
        
        // Add the nodes instances to the executor --------------------------------------------- >>
        high_prio_odometry_executor.add_node(read_odometry_node);
        high_prio_control_executor.add_node(control_node);
        
        

        // Create a thread for each of the executors ------------------------------------------- >>
        auto high_prio_odometry_executor_thread = std::thread(
            [&]() {
                high_prio_odometry_executor.spin();
            });
        auto high_prio_control_executor_thread = std::thread(
            [&]() {
                high_prio_control_executor.spin();
            });
        auto high_prio_mocap_executor_thread = std::thread(
            [&]() {
                high_prio_mocap_executor.spin();
            });

        // Pin the threads to each CPU core ---------------------------------------------------- >>
        // Attempt to create odometry read thread
        ret = configure_thread(high_prio_odometry_executor_thread, ThreadPriority::HIGH, CPU_ZERO);
        if (!ret) {
            std::cout << "Odometry executor thread failed to create" << std::endl;
        }
        else {
            nanoseconds high_prio_odometry_executor_thread_begin_time = get_thread_time(high_prio_odometry_executor_thread);
            std::cout << "Odometry executor thread created at:" << high_prio_odometry_executor_thread_begin_time.count() << "ns" << std::endl;
        }
        // Attempt to create control publisher thread
        ret = configure_thread(high_prio_control_executor_thread, ThreadPriority::HIGH, CPU_ONE);
        if (!ret) {
            std::cout << "Control executor thread failed to create" << std::endl;
        }
        else {
            nanoseconds high_prio_control_executor_thread_begin_time = get_thread_time(high_prio_control_executor_thread);
            std::cout << "Control executor thread created at:" << high_prio_control_executor_thread_begin_time.count() << "ns" << std::endl;
        }
        // Attempt to create mocap publisher thread
        ret = configure_thread(high_prio_mocap_executor_thread, ThreadPriority::HIGH, CPU_TWO);
        if (!ret) {
            std::cout << "Mocap executor thread failed to create" << std::endl;
        }
        else {
            nanoseconds high_prio_mocap_executor_thread_begin_time = get_thread_time(high_prio_odometry_executor_thread);
            std::cout << "Mocap executor thread created at:" << high_prio_mocap_executor_thread_begin_time.count() << "ns" << std::endl;
        }
       

        // Join the threads.
        high_prio_odometry_executor_thread.join();
        high_prio_control_executor_thread.join();
        high_prio_mocap_executor_thread.join();

    }
}