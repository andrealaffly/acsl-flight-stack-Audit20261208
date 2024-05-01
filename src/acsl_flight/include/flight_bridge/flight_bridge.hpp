/**************************************************************************
 * File:        flight_bridge.hpp
 * Author:      girimugundankumar
 * Email:       girimugundan@vt.edu
 * Date:        April 12, 2024
 * 
 * Description: Utilities for multithreading.
 * 
 * GitHub:      https://github.com/girimugundankumar/acsl-flight-stack.git
 **************************************************************************/

#ifndef FLIGHT_BRIDGE_HPP_
#define FLIGHT_BRIDGE_HPP_

#include <chrono>
#include <string>
#include <thread>
#include <cinttypes>
#include <cstdlib>
#include <ctime>
#include <atomic>

#include <condition_variable>
#include <functional>
#include <iostream>
#include <memory>
#include <mutex>
#include <vector>

#include <pthread.h> // For Linux

#include "rclcpp/rclcpp.hpp"   // ROS2 Client Library C++ header
#include "rclcpp/executor.hpp" // For executors
#include "lifecycle_msgs/msg/state.hpp"
#include "lifecycle_msgs/msg/transition.hpp"

/// ------------- USER DEFINED ------------- ///
#include "read_pix.hpp"
#include "vehicle_class.hpp"
#include "control.hpp"
#include "mocap.hpp"
#include "flight_params.hpp"


using namespace std::chrono_literals; // For creating executors
using std::chrono::seconds;
using std::chrono::milliseconds;
using std::chrono::nanoseconds;
using lifecycle_msgs::msg::State;
using lifecycle_msgs::msg::Transition;

namespace _flight_bridge_
{
    /***********************************************************************************************/
    /*                                  HELPER FUNCTIONS                                           */
    /***********************************************************************************************/
    /// Retrieves the value of the given seconds parameter in std::chrono nanoseconds.
    inline std::chrono::milliseconds get_millis_from_secs_parameter(
        const rclcpp::Node * node,
        const std::string & name)
    {
        double seconds = 0.0;
        node->get_parameter(name, seconds);
        auto millis = std::chrono::milliseconds(static_cast<int64_t>(seconds * 1000000.0));
        return millis;
    }

    /// Enum for simple configuration of threads in two priority classes.
    enum class ThreadPriority
    {
        LOW,
        HIGH
    };

    /// Sets the priority of the given native thread to max or min as given.
    /// The exact priority value depends on the operating system. On Linux,
    /// this requires elevated privileges.
    /// Furthermore, if a non-negative CPU id is given, the thread is pinned
    /// to that CPU.
    template<typename T>
    bool configure_native_thread(T native_handle, ThreadPriority priority, int cpu_id)
    {
        bool success = true;
        sched_param params;
        int policy;
        success &= (pthread_getschedparam(native_handle, &policy, &params) == 0);
        if (priority == ThreadPriority::HIGH) {
        params.sched_priority = sched_get_priority_max(SCHED_FIFO);
        } else {
        params.sched_priority = sched_get_priority_min(SCHED_FIFO);
        }
        success &= (pthread_setschedparam(native_handle, SCHED_FIFO, &params) == 0);
        if (cpu_id >= 0) {
        cpu_set_t cpuset;
        CPU_ZERO(&cpuset);
        CPU_SET(cpu_id, &cpuset);
        success &= (pthread_setaffinity_np(native_handle, sizeof(cpu_set_t), &cpuset) == 0);
        }

        return success;
    }

    /// Sets the priority of the given thread to max or min as given. The exact
    /// scheduler priority depends on the operating system. On Linux, this
    /// requires elevated privileges.
    /// Furthermore, if a non-negative CPU id is given, the thread is pinned
    /// to that CPU.
    inline bool configure_thread(std::thread & thread, ThreadPriority priority, int cpu_id)
    {
        return configure_native_thread(thread.native_handle(), priority, cpu_id);
    }

    /// Returns the time of the given native thread handle as std::chrono
    /// timestamp. This allows measuring the execution time of this thread.
    template<typename T>
    std::chrono::nanoseconds get_native_thread_time(T native_handle)
    {
        // i.e., Linux platform.
        clockid_t id;
        pthread_getcpuclockid(native_handle, &id);
        timespec spec;
        clock_gettime(id, &spec);
        return std::chrono::seconds{spec.tv_sec} + std::chrono::nanoseconds{spec.tv_nsec};

    }

    /// Returns the time of the given thread as std::chrono timestamp.
    /// This allows measuring the execution time of this thread.
    inline std::chrono::nanoseconds get_thread_time(std::thread & thread)
    {
        return get_native_thread_time(thread.native_handle());
    }

    /// Returns the time of the current thread as std::chrono timestamp.
    /// This allows measuring the execution time of this thread.
    inline std::chrono::nanoseconds get_current_thread_time()
    {
        return get_native_thread_time(pthread_self());
    }

    /***********************************************************************************************/
    /*                                  FLIGHT BRIDGE CLASS                                        */
    /***********************************************************************************************/
    class flight_bridge
    {
        public:

            /// Constructor
            flight_bridge(flight_params* p);

            /// Destructor

            // Add Callback Group
            void init();

        private:

            /// Thread creation boolean
            bool ret;

            /// CPU numbers
            // -> Here the ODroid M1s with an rk3566 is used. IT has 4 CPU cores and 4 threads.
            // -> You can specify the more cpu cores if you do possess more cores.
            const int CPU_ZERO = 0;
            const int CPU_ONE = 1;
            const int CPU_TWO = 2;
            const int CPU_THREE = 3;

            // Create an instance of vehicle_state as object vehicle
            vehicle_states vehicle;

            /// Instance of the flight_params_ptr to point to the flight_parameter object in
            /// flight_main.cpp
            flight_params* flight_params_ptr;
    };

}





#endif  // FLIGHT_BRIDGE_HPP_