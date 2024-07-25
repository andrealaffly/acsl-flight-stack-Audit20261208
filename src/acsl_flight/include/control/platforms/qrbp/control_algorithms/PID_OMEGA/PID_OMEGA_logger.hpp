/**************************************************************************
 * File:        PID_OMEGA_logger.hpp
 * Author:      girimugundankumar
 * Email:       girimugundan@vt.edu
 * Date:        July 25, 2024
 * 
 * Description: logging for the PID controller. Inherits the Blackbox class 
 *              for logging and takes in the internal members for the PID.
 * 
 * GitHub:      https://github.com/girimugundankumar/acsl-flight-stack.git
 **************************************************************************/

/*
  ______      .______      .______   .______   
 /  __  \     |   _  \     |   _  \  |   _  \  
|  |  |  |    |  |_)  |    |  |_)  | |  |_)  | 
|  |  |  |    |      /     |   _  <  |   ___/  
|  `--'  '--. |  |\  \----.|  |_)  | |  |      
 \_____\_____\| _| `._____||______/  | _|      
                                               
*/


#ifndef CONTROLLERS_PID_OMEGA_LOGGER_HPP_
#define CONTROLLERS_PID_OMEGA_LOGGER_HPP_

#include "PID_OMEGA_members.hpp"    // Include for all the members of the PID OMEGA class
#include "flight_log.hpp"           // Include for the virutal class for logging


using namespace _flight_log_;

namespace _qrbp_{
namespace _pid_omega_{

class pid_omega_logger : public blackbox
{
    public:
        // Constructor
        pid_omega_logger(controller_internal_members* cim, controller_integrated_state_members* csm, Eigen::Vector<float, 8>* control_input);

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

} // namespace _pid_omega_
} // namespace _qrbp_


#endif  // CONTROLLERS_PID_OMEGA_LOGGER_HPP_