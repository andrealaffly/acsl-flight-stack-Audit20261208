/**************************************************************************
 * File:        config.hpp
 * Author:      girimugundankumar
 * Email:       girimugundan@vt.edu
 * Date:        June 20, 2024
 * 
 * Description: Just a header file for configuring which platform and 
 *              controller to pick during compilation.
 * 
 * GitHub:      https://github.com/girimugundankumar/acsl-flight-stack.git
 **************************************************************************/

/// ------- DEFINE THE PLATFORM -------------- ///
enum Platform {
    QRBP      // 0
};

/// ------- DEFINE THE CONTROLLER ------------ ///
enum ControllerType {
    PID,        // 0
    MRAC_PID    // 1
};


/// ------- SELECT THE PLATFORM ---------- ///
const Platform PICKED_PLATFORM = QRBP;

/// ------- SELECT THE CONTROLLER -------- ///
const ControllerType PICKED_CONTROLLER = PID;


/// ------- INITIALIZING THE CONTROLLER -------- ///
#if PICKED_PLATFORM == QRBP
    #if PICKED_CONTROLLER == PID

        #include "PID.hpp"
        // Remember the class name you used in control_algorithms
        using _picked_controller_ = _qrbp_::_pid_::pid;    
        

    #elif PICKED_CONTROLLER == MRAC_PID

        #include "MRAC_PID.hpp"
        // Remember the class name you used in control_algorithms
        using _picked_controller_ = _qrbp_::_mrac_pid_::mrac_pid;    

    #else 

        #error "ERROR: Unsupported controller type selected"

    #endif

// #elif PICKED_PLATFORM == X8COPTER  --- just an example


#else 

    #error "ERROR: Platform not defined"

#endif