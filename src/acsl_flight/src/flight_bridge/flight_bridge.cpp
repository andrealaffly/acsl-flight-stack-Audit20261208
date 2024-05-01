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
    flight_bridge::flight_bridge(flight_params* p) : flight_params_ptr(p)
    {
        std::cout << "Starting Flight Bridge" << std::endl;
    }

    void flight_bridge::init()
    {

        /// ---------------------------------- MOCAP EKF VISION FUSION MODE ---------------------------------------- ///
        if (flight_params_ptr->mocap)
        {
            // Boolean for the mocap node
            bool receiver_started{false};

            // Create Executors -------------------------------------------------------------------- >>
            // -> High priority odometry callback executor.
            rclcpp::executors::StaticSingleThreadedExecutor high_prio_odometry_executor;
            // -> High priority control publisher executor.
            rclcpp::executors::StaticSingleThreadedExecutor high_prio_control_executor;
            // -> High priority mocap callback executor.
            rclcpp::executors::SingleThreadedExecutor high_prio_mocap_executor;

            
            // Create the node instances ----------------------------------------------------------- >>
            // create read_odometry node and pass the address to the vehicle object in flight_bridge.hpp and the pointer
            // to the flight_params in flight_bridge.hpp which points to the run_params object in flight_main.cpp
            auto read_odometry_node = std::make_shared<_read_pix_::read_odometryNode>(&vehicle, flight_params_ptr);
            // create control  node and pass the address to the vehicle object in flight_bridge.hpp and the pointer
            // to the flight_params in flight_bridge.hpp which points to the run_params object in flight_main.cpp
            auto control_node = std::make_shared<_control_::controlNode>(&vehicle, flight_params_ptr);
            
            // Create IO context thread on cpu_three and then pass it to the UdpReceiverNode
            // Create a single IoContext and pin it on cpu 3.
            _drivers_::_common_::IoContext ctx{1,CPU_THREE}; 
            auto mocap_node = std::make_shared<_drivers_::_udp_driver_::UdpReceiverNode>(ctx, &vehicle);
                    
            // Add the nodes instances to the executor --------------------------------------------- >>
            // Add the odometry node to the odometry executor
            high_prio_odometry_executor.add_node(read_odometry_node);
            // Add the control node to the control executor
            high_prio_control_executor.add_node(control_node);
            // Add the udp receiver node tot the mocap executor
            high_prio_mocap_executor.add_node(mocap_node->get_node_base_interface());


            // Check for Lifecycle Node Starts ----------------------------------------------------- >>
            if (mocap_node->configure().id() == State::PRIMARY_STATE_INACTIVE) {
                if (mocap_node->activate().id() == State::PRIMARY_STATE_ACTIVE) {
                receiver_started = true;
                } else {
                throw std::runtime_error{"Failed to activate UDP receiver."};
                }
            } else {
                throw std::runtime_error{"Failed to configure UDP receiver."};
            }
                    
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
                    // Spin the thread only if Lifecycle Node is configured
                    if (receiver_started) { high_prio_mocap_executor.spin(); }
                });

            // Pin the threads to each CPU core ---------------------------------------------------- >>
            // Attempt to create odometry read thread
            ret = configure_thread(high_prio_odometry_executor_thread, ThreadPriority::HIGH, CPU_ZERO);
            if (!ret) {
                std::cout << "Odometry executor thread failed to create" << std::endl;
            }
            else {
                nanoseconds high_prio_odometry_executor_thread_begin_time = 
                    get_thread_time(high_prio_odometry_executor_thread);
                
                std::cout << "Odometry executor thread created at:" << 
                    high_prio_odometry_executor_thread_begin_time.count() << "ns" << std::endl;
            }
            // Attempt to create control publisher thread
            
            ret = configure_thread(high_prio_control_executor_thread, ThreadPriority::HIGH, CPU_ONE);
            if (!ret) {
                std::cout << "Control executor thread failed to create" << std::endl;
            }
            else {
                nanoseconds high_prio_control_executor_thread_begin_time = 
                    get_thread_time(high_prio_control_executor_thread);

                std::cout << "Control executor thread created at:" << 
                    high_prio_control_executor_thread_begin_time.count() << "ns" << std::endl;
            }
            
            // Attempt to create mocap publisher thread
            ret = configure_thread(high_prio_mocap_executor_thread, ThreadPriority::HIGH, CPU_TWO);
            if (!ret) {
                std::cout << "Mocap executor thread failed to create" << std::endl;
            }
            else {
                nanoseconds high_prio_mocap_executor_thread_begin_time = 
                    get_thread_time(high_prio_odometry_executor_thread);
                
                std::cout << "Mocap executor thread created at:" << 
                    high_prio_mocap_executor_thread_begin_time.count() << "ns" << std::endl;
            }
        

            // Join the threads.
            high_prio_odometry_executor_thread.join();
            high_prio_control_executor_thread.join();
            high_prio_mocap_executor_thread.join();
        }
        /// ---------------------------------- GPS RTK EKF  FUSION MODE -------------------------------------------- ///
        else
        {
            // Create Executors -------------------------------------------------------------------- >>
            // -> High priority odometry callback executor.
            rclcpp::executors::StaticSingleThreadedExecutor high_prio_odometry_executor;
            // -> High priority control publisher executor.
            rclcpp::executors::StaticSingleThreadedExecutor high_prio_control_executor;

            
            // Create the node instances ----------------------------------------------------------- >>
            // create read_odometry node and pass the address to the vehicle object in flight_bridge.hpp and the pointer
            // to the flight_params in flight_bridge.hpp which points to the run_params object in flight_main.cpp
            auto read_odometry_node = std::make_shared<_read_pix_::read_odometryNode>(&vehicle, flight_params_ptr);
            // create control  node and pass the address to the vehicle object in flight_bridge.hpp and the pointer
            // to the flight_params in flight_bridge.hpp which points to the run_params object in flight_main.cpp
            auto control_node = std::make_shared<_control_::controlNode>(&vehicle, flight_params_ptr);
                    
            // Add the nodes instances to the executor --------------------------------------------- >>
            // Add the odometry node to the odometry executor
            high_prio_odometry_executor.add_node(read_odometry_node);
            // Add the control node to the control executor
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

            // Pin the threads to each CPU core ---------------------------------------------------- >>
            // Attempt to create odometry read thread
            ret = configure_thread(high_prio_odometry_executor_thread, ThreadPriority::HIGH, CPU_ZERO);
            if (!ret) {
                std::cout << "Odometry executor thread failed to create" << std::endl;
            }
            else {
                nanoseconds high_prio_odometry_executor_thread_begin_time = 
                    get_thread_time(high_prio_odometry_executor_thread);
                
                std::cout << "Odometry executor thread created at:" << 
                    high_prio_odometry_executor_thread_begin_time.count() << "ns" << std::endl;
            }
            // Attempt to create control publisher thread
            
            ret = configure_thread(high_prio_control_executor_thread, ThreadPriority::HIGH, CPU_ONE);
            if (!ret) {
                std::cout << "Control executor thread failed to create" << std::endl;
            }
            else {
                nanoseconds high_prio_control_executor_thread_begin_time = 
                    get_thread_time(high_prio_control_executor_thread);

                std::cout << "Control executor thread created at:" << 
                    high_prio_control_executor_thread_begin_time.count() << "ns" << std::endl;
            }        

            // Join the threads.
            high_prio_odometry_executor_thread.join();
            high_prio_control_executor_thread.join();
        }
    }
}