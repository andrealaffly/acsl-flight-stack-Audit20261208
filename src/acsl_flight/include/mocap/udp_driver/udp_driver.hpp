/**************************************************************************
 * File:        udp_driver.hpp
 * Author:      girimugundankumar
 * Email:       girimugundan@vt.edu
 * Date:        April 21, 2024
 * 
 * Description: Class declaration for UDP driver.
 * 
 * GitHub:      https://github.com/girimugundankumar/acsl-flight-stack.git
 * Referenced:  https://github.com/ros-drivers/transport_drivers/tree/main
 **************************************************************************/

#ifndef UDP_DRIVER_HPP_
#define UDP_DRIVER_HPP_

#include <iostream>
#include <memory>
#include <string>

#include "io_context.hpp"
#include "udp_socket.hpp"

namespace _drivers_
{
namespace _udp_driver_
{

class UdpDriver
{
    public:
        explicit UdpDriver(const IoContext & ctx);

        void init_receiver(const std::string & ip, uint16_t port);

        std::shared_ptr<UdpSocket> receiver() const;

    private:
        const IoContext & m_ctx;
        std::shared_ptr<UdpSocket> m_receiver;
};

}   // _drivers_
}   // _udp_driver_

#endif  // UDP_DRIVER_HPP_