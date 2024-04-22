/**************************************************************************
 * File:        udp_socket.cpp
 * Author:      girimugundankumar
 * Email:       girimugundan@vt.edu
 * Date:        April 21, 2024
 * 
 * Description: Class definition for UDP socket creation using IoContext.
 * 
 * GitHub:      https://github.com/girimugundankumar/acsl-flight-stack.git
 * Referenced:  https://github.com/ros-drivers/transport_drivers/tree/main
 **************************************************************************/

#include "udp_socket.hpp"

namespace _drivers_
{
namespace _udp_driver_
{

/// @brief Class constructor for the udp socket
UdpSocket::UdpSocket(
    const IoContext & ctx,
    const std::string & host_ip,
    const uint16_t host_port)
: m_ctx(ctx),
  m_udp_socket(ctx.ios()),
  m_host_endpoint(address::from_string(host_ip), host_port)
{
  m_host_endpoint = host_ip.empty() ?
    udp::endpoint{udp::v4(), host_port} : 
  udp::endpoint{address::from_string(host_ip), host_port};
  m_recv_buffer.resize(m_recv_buffer_size);
}

/// @brief Constructor overload for simplifying creation with the same IP and port for both host and remote
UdpSocket::UdpSocket(
  const IoContext & ctx,
  const std::string & ip,
  const uint16_t port)
: UdpSocket{ctx, ip, port}
{}

/// @brief Destructor - close the port
UdpSocket::~UdpSocket()
{
  close();
}

std::size_t UdpSocket::receive(std::vector<uint8_t> & buff)
{
    asio::error_code error;
    asio::ip::udp::endpoint sender_endpoint;

    std::size_t len = m_udp_socket.receive_from(
        asio::buffer(buff),
        m_host_endpoint,
        0,
        error);

    if (error && error != asio::error::message_size) {
        RCLCPP_ERROR_STREAM(rclcpp::get_logger("UdpSocket::receive"), error.message());
        return -1;
    }
    return len;
}

void UdpSocket::asyncReceive(Functor func)
{
  m_func = std::move(func);
  m_udp_socket.async_receive_from(
    asio::buffer(m_recv_buffer),
    m_host_endpoint,
    [this](std::error_code error, std::size_t bytes_transferred)
    {
      asyncReceiveHandler(error, bytes_transferred);
    });
}

void UdpSocket::asyncReceiveHandler(
  const asio::error_code & error,
  std::size_t bytes_transferred)
{
  (void)bytes_transferred;
  if (error) {
    RCLCPP_ERROR_STREAM(rclcpp::get_logger("UdpSocket::asyncReceiveHandler"), error.message());
    return;
  }

  if (bytes_transferred > 0 && m_func) {
    m_recv_buffer.resize(bytes_transferred);
    m_func(m_recv_buffer);
    m_recv_buffer.resize(m_recv_buffer_size);
    m_udp_socket.async_receive_from(
      asio::buffer(m_recv_buffer),
      m_host_endpoint,
      [this](std::error_code error, std::size_t bytes_tf)
      {
        m_recv_buffer.resize(bytes_tf);
        asyncReceiveHandler(error, bytes_tf);
      });
  }
}

std::string UdpSocket::host_ip() const
{
  return m_host_endpoint.address().to_string();
}

uint16_t UdpSocket::host_port() const
{
  return m_host_endpoint.port();
}

void UdpSocket::open()
{
  m_udp_socket.open(udp::v4());
  m_udp_socket.set_option(udp::socket::reuse_address(true));
}

void UdpSocket::close()
{
  asio::error_code error;
  m_udp_socket.close(error);
  if (error) {
    RCLCPP_ERROR_STREAM(rclcpp::get_logger("UdpSocket::close"), error.message());
  }
}

bool UdpSocket::isOpen() const
{
  return m_udp_socket.is_open();
}

void UdpSocket::bind()
{
  m_udp_socket.bind(m_host_endpoint);
}

}   // _drivers_
}   // _udp_driver_