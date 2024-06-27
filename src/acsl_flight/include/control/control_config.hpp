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

/*********************************************************************************************************************
  PLATFORM selection
**********************************************************************************************************************
*/
// Define named constants for controller types
#define __QRBP__ 1
#define __X8COPTER__ 2


/*********************************************************************************************************************
  CONTROLLER selection
**********************************************************************************************************************
*/
// Define named constants for controller types
#define __PID__ 1
#define __MRAC_PID__ 2

// SELECT here the PLATFORM you are using ---------------------------------------------------------------------------
#define SELECTED_PLATFORM __QRBP__

// SELECT here the CONTROLLER you want to run -----------------------------------------------------------------------
#define SELECTED_CONTROLLER __MRAC_PID__


/// ------- INITIALIZING THE CONTROLLER -------- ///
#if SELECTED_PLATFORM == __QRBP__
    // Define ControlType based on SELECTED_CONTROLLER using type aliasing
    #if SELECTED_CONTROLLER == __PID__ 

        #include "PID.hpp"
        // Remember the class name you used in control_algorithms
        using _picked_controller_ = _qrbp_::_pid_::pid;    
        

    #elif  SELECTED_CONTROLLER == __MRAC_PID__ 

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