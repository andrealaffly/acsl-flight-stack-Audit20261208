/**************************************************************************
 * File:        config.hpp
 * Author:      girimugundankumar
 * Email:       girimugundan@vt.edu
 * Date:        June 20, 2024
 * 
 * Description: Just a header file for configuring which controller to pick
 *              during compilation
 * 
 * GitHub:      https://github.com/girimugundankumar/acsl-flight-stack.git
 **************************************************************************/

/// ------- DEFINE CONTROLLER NUMBERS -------- ///
enum ControllerType {
    PID,        // 0
    MRAC_PID    // 1
};

/// ------- SELECT THE CONTROLLER -------- ///
const ControllerType PICKED_CONTROLLER = PID;


/// ------- INITIALIZING THE CONTROLLER -------- ///
#if PICKED_CONTROLLER == PID

    #include "PID.hpp"
    using _picked_controller_ = _pid_::pid;    // Remember the class name you used in control_algorithms
    

#elif PICKED_CONTROLLER == MRAC_PID

    #include "MRAC_PID.hpp"
    using _picked_controller_ = _mrac_pid_::mrac_pid;    // Remember the class name you used in control_algorithms

#else 

    #error "ERROR: Unsupported controller type selected"

#endif