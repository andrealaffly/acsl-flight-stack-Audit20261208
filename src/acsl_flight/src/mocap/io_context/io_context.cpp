/**************************************************************************
 * File:        io_context.cpp
 * Author:      girimugundankumar
 * Email:       girimugundan@vt.edu
 * Date:        April 21, 2024
 * 
 * Description: Class definition for IoContext to manage thread for udp.
 * 
 * GitHub:      https://github.com/girimugundankumar/acsl-flight-stack.git
 * Referenced:  https://github.com/ros-drivers/transport_drivers/tree/main
 **************************************************************************/

#include "io_context.hpp"


namespace _drivers_
{
namespace _common_
{

// Delegating to the modified constructor with -1 for default CPU
IoContext::IoContext()
: IoContext(std::thread::hardware_concurrency(), -1) {}

IoContext::IoContext(size_t threads_count, int cpu)
: m_ios(new asio::io_service()),
  m_work(new asio::io_service::work(ios())),
  m_ios_thread_workers(new _drivers_::_common_::thread_group())
{
  for (size_t i = 0; i < threads_count; ++i) {
    m_ios_thread_workers->create_thread(
      [this]() {
        ios().run();
      });
  }

  // Pin all threads to the specified CPU if a valid CPU number is provided
    if (cpu >= 0) {
        m_ios_thread_workers->pin_all_to_cpu(cpu);
    }

    if (cpu >= 0) {
        RCLCPP_INFO_STREAM(
            rclcpp::get_logger("IoContext::IoContext"),
            "Thread(s) Created: " << serviceThreadCount() << ". Pinned to CPU: " << cpu);
    } else {
        RCLCPP_INFO_STREAM(
            rclcpp::get_logger("IoContext::IoContext"),
            "Thread(s) Created: " << serviceThreadCount() << ". No CPU pinning.");
    }
}

IoContext::~IoContext()
{
  waitForExit();
}

asio::io_service & IoContext::ios() const
{
  return *m_ios;
}

bool IoContext::isServiceStopped()
{
  return ios().stopped();
}

uint32_t IoContext::serviceThreadCount()
{
  return m_ios_thread_workers->size();
}

void IoContext::waitForExit()
{
  if (!ios().stopped()) {
    ios().post([&]() {m_work.reset();});
  }

  ios().stop();
  m_ios_thread_workers->join_all();
}

}   // namespace _common_
}   // namespace _drivers_