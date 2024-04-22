/**************************************************************************
 * File:        udp_socket.hpp
 * Author:      girimugundankumar
 * Email:       girimugundan@vt.edu
 * Date:        April 21, 2024
 * 
 * Description: Class declaration for UDP socket creation using IoContext.
 * 
 * GitHub:      https://github.com/girimugundankumar/acsl-flight-stack.git
 * Referenced:  https://github.com/ros-drivers/transport_drivers/tree/main
 **************************************************************************/

#ifndef UDP_SOCKET_HPP_
#define UDP_SOCKET_HPP_

#include <array>
#include <string>
#include <vector>
#include <iostream>
#include <utility>
#include <system_error>

#include "asio.hpp"
#include "rclcpp/logging.hpp"

#include "io_context.hpp"

using asio::ip::udp;
using asio::ip::address;
using _drivers_::_io_context_::IoContext;

namespace _drivers_
{
namespace _udp_driver_
{
    using Functor = std::function<void (const std::vector<uint8_t> &)>;

    class UdpSocket
    {
        public:
            /// @brief Socket created only for receiving on host ip and port. 
            /// @param[in] ip - ip of the host; Odroid M1s ip - 192.168.12.1
            /// @param[in] port - port of the host; Odroid M1s - 52000
            UdpSocket( const IoContext & ctx, const std::string & ip, uint16_t port);
            
            ~UdpSocket();

            UdpSocket(const UdpSocket &) = delete;
            UdpSocket & operator=(const UdpSocket &) = delete;

            std::string host_ip() const;
            uint16_t host_port() const;
            

            void open();
            void close();
            bool isOpen() const;
            void bind();

            /*Blocking Receive Operation*/
            size_t receive(std::vector<uint8_t> & buff);

            /*NonBlocking Receive Operation*/
            void asyncReceive(Functor func);

        private:
            void asyncReceiveHandler(
            const asio::error_code & error,
            std::size_t bytes_transferred);

        private:
            const IoContext & m_ctx;
            udp::socket m_udp_socket;
            udp::endpoint m_host_endpoint;
            Functor m_func;
            static const size_t m_recv_buffer_size{2048};
            std::vector<uint8_t> m_recv_buffer;

    };
}   // _drivers_
}   // _udp_driver_



#endif  // UDP_SOCKET_HPP_