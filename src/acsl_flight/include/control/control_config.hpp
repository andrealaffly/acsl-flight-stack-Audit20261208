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

#ifndef CONTROL_CONFIG_HPP_
#define CONTROL_CONFIG_HPP_

/*********************************************************************************************************************
  PLATFORM selection
**********************************************************************************************************************
*/
// Define named constants for controller types
#define __QRBP__ 1
#define __ROSTESTDRONE__ 2

/*********************************************************************************************************************
  CONTROLLER selection
**********************************************************************************************************************
*/
// Define named constants for controller types
#define __PID__ 1
#define __MRAC_PID__ 2
#define __PID_OMEGA__ 3

// SELECT here the PLATFORM you are using ---------------------------------------------------------------------------
#define SELECTED_PLATFORM __QRBP__

// SELECT here the CONTROLLER you want to run -----------------------------------------------------------------------
#define SELECTED_CONTROLLER __PID_OMEGA__


/// ------- INITIALIZING THE CONTROLLER -------- ///
#if SELECTED_PLATFORM == __QRBP__

    // Define the platform of choice for sending to the mocap file.
    // This directory name should be used in the logger for all your controllers! - DO NOT FORGET
    constexpr const char* platform_of_choice = "qrbp"; 

    // Define ControlType based on SELECTED_CONTROLLER using type aliasing
    #if SELECTED_CONTROLLER == __PID__ 

        #include "PID.hpp"
        // Remember the class name you used in control_algorithms
        using _picked_controller_ = _qrbp_::_pid_::pid;    
        

    #elif  SELECTED_CONTROLLER == __MRAC_PID__ 

        #include "MRAC_PID.hpp"
        // Remember the class name you used in control_algorithms
        using _picked_controller_ = _qrbp_::_mrac_pid_::mrac_pid;    

    #elif SELECTED_CONTROLLER == __PID_OMEGA__

        #include "PID_OMEGA.hpp"
        // Remember the class name you used in control_algorithms
        using _picked_controller_ = _qrbp_::_pid_omega_::pid_omega;    

    #else 

        #error "ERROR: Unsupported controller type selected"

    #endif

#elif SELECTED_PLATFORM == __ROSTESTDRONE__

    // Define the platform of choice for sending to the mocap file.
    // This directory name should be used in the logger for all your controllers! - DO NOT FORGET
    constexpr const char* platform_of_choice = "rostestdrone";

    // Define ControlType based on SELECTED_CONTROLLER using type aliasing
    #if SELECTED_CONTROLLER == __PID__ 

        #include "PID_TD.hpp"
        // Remember the class name you used in control_algorithms
        using _picked_controller_ = _rostestdrone_::_pid_::pid;    
        

    #elif  SELECTED_CONTROLLER == __MRAC_PID__ 

        #include "MRAC_PID_TD.hpp"
        // Remember the class name you used in control_algorithms
        using _picked_controller_ = _rostestdrone_::_mrac_pid_::mrac_pid;    

    #else 

        #error "ERROR: Unsupported controller type selected"

    #endif

#else 

    #error "ERROR: Platform not defined"

#endif


#endif  // CONTROL_CONFIG_HPP_