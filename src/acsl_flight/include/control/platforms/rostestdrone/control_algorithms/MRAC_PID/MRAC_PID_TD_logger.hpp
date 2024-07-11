/**************************************************************************
 * File:        MRAC_PID_logger.hpp
 * Author:      girimugundankumar
 * Email:       girimugundan@vt.edu
 * Date:        June 26, 2024
 * 
 * Description: logging for the MRAC_PID controller. Inherits the Blackbox 
 *              class for logging and takes in the internal members for 
 *              MRAC_PID.
 * 
 * GitHub:      https://github.com/girimugundankumar/acsl-flight-stack.git
 **************************************************************************/

/*
               _           _      _                      
 _ __ ___  ___| |_ ___ ___| |_ __| |_ __ ___  _ __   ___ 
| '__/ _ \/ __| __/ _ / __| __/ _` | '__/ _ \| '_ \ / _ \
| | | (_) \__ | ||  __\__ | || (_| | | | (_) | | | |  __/
|_|  \___/|___/\__\___|___/\__\__,_|_|  \___/|_| |_|\___|
                                                         
*/

#ifndef CONTROLLERS_MRAC_PID_TD_LOGGER_HPP_
#define CONTROLLERS_MRAC_PID_TD_LOGGER_HPP_

#include "rostestdrone.hpp"                   // Header file for vehicle specific information and some other functions
#include "MRAC_PID_TD_members.hpp"            // Include for all the members of the PID class
#include "flight_log.hpp"             // Include for the virtual class for logging

using namespace _flight_log_;

namespace _rostestdrone_{
namespace _mrac_pid_{

class mrac_pid_logger : public blackbox
{
public:
    // Constructor
    mrac_pid_logger(controller_internal_members* cim, controller_integrated_state_members* csm, Eigen::Vector<float, 8>* control_input);

    // Implementing functions from blackbox
    void logInitHeaders();
    bool logInitLogging();
    void logLogData();

private:
    // Pointers to store the address of internal members of the controller
    controller_internal_members* CIM;   

    // Pointers to store the address of internal integrated state members of the controller
    controller_integrated_state_members* CSM; 

    // Control input vector
    Eigen::Vector<float, 8>* cntrl_input;
};

} // namespace _mrac_pid_
} // namespace _rostestdrone_

#endif  // CONTROLLERS_PID_TD_LOGGER_HPP_