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

    using _picked_controller_ = pid;    // Remember the class name you used in control_algorithms
    #include "PID.hpp"
    using namespace _pid_;

#elif PICKED_CONTROLLER == MRAC_PID

    using _picked_controller_ = mrac_pid;
    #include "MRAC_PID.hpp"
    using namespace _mrac_pid;

#else 

    #error "ERROR: Unsupported controller type selected"

#endif