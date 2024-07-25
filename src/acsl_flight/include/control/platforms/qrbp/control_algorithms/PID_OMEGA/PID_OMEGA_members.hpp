/**************************************************************************
 * File:        PID_OMEGA_members.hpp
 * Author:      girimugundankumar
 * Email:       girimugundan@vt.edu
 * Date:        July 25, 2024
 * 
 * Description: PID with angular velocities controller class members.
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

#ifndef CONTROLLERS_PID_OMEGA_MEMBERS_HPP_
#define CONTROLLERS_PID_OMEGA_MEMBERS_HPP_

#include "Eigen/Dense"
#include <chrono>
#include "qrbp.hpp"                   // Header file for vehicle specific information and some other functions

using namespace Eigen;
namespace _qrbp_{
namespace _pid_omega_{

// Structure for all parameter members of the controller
struct controller_internal_parameters
{
        // Proportional Gains for translational
    Matrix<double, 3, 3> Kp_tran;

    // Integral Gains for translational
    Matrix<double, 3, 3> Ki_tran;

    // Differential Gains for translational
    Matrix<double, 3, 3> Kd_tran;

    // Proportional Gains for rotational
    Matrix<double, 3, 3> Kp_rot;

    // Integral Gains for rotational
    Matrix<double, 3, 3> Ki_rot;

    // Differential Gains for rotational
    Matrix<double, 3, 3> Kd_rot;
};


// Structure for the members that are mapped tot he rk4 vector after integration
struct controller_integrated_state_members
{
    // Translational Integral error
    Matrix<double, 3, 1> e_tran_pos_I;

    // Integral error in Euler Angles
    Matrix<double, 3, 1> e_rot_eta_I;

    // States for filter
    Matrix<double, 2, 1> state_roll_d_filter;
    Matrix<double, 2, 1> state_pitch_d_filter;

    Matrix<double, 2, 1> state_omega_x_d_filter;
    Matrix<double, 2, 1> state_omega_y_d_filter;
    Matrix<double, 2, 1> state_omega_z_d_filter;
};

// Structure for the internal members of the controller
struct controller_internal_members
{
    // Time
    double t;

    // COntrol execution duration
    double alg_duration;
    std::chrono::high_resolution_clock::time_point alg_start_time;
    std::chrono::high_resolution_clock::time_point alg_end_time;

    // Rotation matrices
    Matrix<double, 3,3> R_I_J;

    // Jacobian matrices
    Matrix<double, 3,3> Jacobian_d;

    // Tranlational User Commands
    Matrix<double, 3, 1> r_user;
    Matrix<double, 3, 1> r_dot_user;
    Matrix<double, 3, 1> r_ddot_user;

    // Position in I
    Matrix<double, 3, 1> x_tran_pos;

    // Translational velocities in I
    Matrix<double, 3, 1> x_tran_vel;

    // Translational error
    Matrix<double, 3, 1> e_tran_pos;
    Matrix<double, 3, 1> e_tran_vel;

    // Translational baseline control input
    Matrix<double, 3, 1> mu_tran_baseline;

    // Total Translational control input
    Matrix<double, 3, 1> mu_tran_I;

    // Translational control input in the body frame
    Matrix<double, 3, 1> mu_tran_J;

    // Desired Euler Angles
    Matrix<double, 3, 1> eta_rot_d;

    // Desired Euler Rates
    Matrix<double, 3, 1> eta_rot_rate_d;

    // Desired Angular Velocities
    Matrix<double, 3, 1> omega_rot_d;

    // Desired Angular Acceleration
    Matrix<double, 3, 1> alpha_rot_d;

    // Internal States for filter
    Matrix<double, 2, 1> internal_state_roll_d_filter;
    Matrix<double, 2, 1> internal_state_pitch_d_filter;

    Matrix<double, 2, 1> internal_state_omega_x_d_filter;
    Matrix<double, 2, 1> internal_state_omega_y_d_filter;
    Matrix<double, 2, 1> internal_state_omega_z_d_filter;

    // Euler Angles 
    Matrix<double, 3, 1> eta_rot;

    // Angular velocities 
    Matrix<double, 3, 1> omega_rot;

    // Rotational Errors
    Matrix<double, 3, 1> e_rot_eta;
    Matrix<double, 3, 1> e_rot_omega;

    // Rotational baseline control input
    Matrix<double, 3, 1> tau_rot_baseline;

    // Total rotational control input
    Matrix<double, 3, 1> tau_rot;

    // Final Control input
    Matrix<double, 4, 1> u;

    // Thrust
    Matrix<double, 4, 1> Thrust;

    // Thrust after Saturation
    Matrix<double, 4, 1> Sat_Thrust;
};

}   // namespace _pid_omega_
}   // namespace _qrbp_

#endif  // CONTROLLERS_PID_OMEGA_MEMBERS_HPP_