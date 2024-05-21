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
#include <boost/date_time/posix_time/posix_time.hpp>
#include <boost/date_time/posix_time/posix_time_types.hpp>
#include <boost/log/attributes.hpp>
#include <boost/log/attributes/scoped_attribute.hpp>
#include <boost/log/core.hpp>
#include <boost/log/expressions.hpp>
#include <boost/log/sinks/sync_frontend.hpp>
#include <boost/log/sinks/text_ostream_backend.hpp>
#include <boost/log/sources/basic_logger.hpp>
#include <boost/log/sources/logger.hpp>
#include <boost/log/sources/record_ostream.hpp>
#include <boost/log/sources/severity_channel_logger.hpp>
#include <boost/log/sources/severity_logger.hpp>
#include <boost/log/support/date_time.hpp>
#include <boost/log/trivial.hpp>
#include <boost/log/utility/setup/common_attributes.hpp>
#include <boost/log/utility/setup/file.hpp>
#include <boost/log/utility/value_ref.hpp>
#include <boost/phoenix/bind.hpp>
#include <boost/smart_ptr/make_shared_object.hpp>
#include <boost/smart_ptr/shared_ptr.hpp>


namespace logging = boost::log;
namespace sinks = boost::log::sinks;
namespace src = boost::log::sources;
namespace expr = boost::log::expressions;
namespace attrs = boost::log::attributes;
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

        protected:
            // Define the logger for LogData
            src::logger logger_logdata;

            // Define the logger for MocapData
            src::logger logger_mocapdata;
    };

} // namespace _flight_log_

#endif  // FLIGHT_LOG_HPP_