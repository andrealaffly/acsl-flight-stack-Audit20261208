/**************************************************************************
 * File:        flight_log.hpp
 * Author:      girimugundankumar
 * Email:       girimugundan@vt.edu
 * Date:        April 25, 2024
 * 
 * Description: Utilities for logging flight data. Virtual class with fixed
 *              members that needs to be utilized with all the functions
 *              in each control algorithm.
 * 
 * GitHub:      https://github.com/girimugundankumar/acsl-flight-stack.git
 **************************************************************************/

#ifndef FLIGHT_LOG_HPP_
#define FLIGHT_LOG_HPP_

#include <atomic>
#include <chrono>
#include <iomanip>
#include <sstream>
#include <filesystem>
#include <fstream>
#include <ctime>

/// ------------- Boost Includes ------------- /// 
#include <boost/log/core.hpp>
#include <boost/log/trivial.hpp>
#include <boost/log/expressions.hpp>
#include <boost/log/utility/setup/file.hpp>
#include <boost/log/utility/setup/common_attributes.hpp>


namespace logging = boost::log;
namespace keywords = boost::log::keywords;

namespace _flight_log_
{
    class blackbox
    {
        public:
            // Constructor
            blackbox() {}

            // Virutal Desctuctor
            virtual ~blackbox() {}

            virtual void logInitHeaders() = 0; 
            virtual bool logInitLogging() = 0;
            virtual void logLogData() = 0;
    };

} // namespace _flight_log_

#endif  // FLIGHT_LOG_HPP_