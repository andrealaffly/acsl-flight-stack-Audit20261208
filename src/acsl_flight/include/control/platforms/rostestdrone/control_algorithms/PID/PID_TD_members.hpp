/**************************************************************************
 * File:        PID_TD_members.hpp
 * Author:      girimugundankumar
 * Email:       girimugundan@vt.edu
 * Date:        July 10, 2024
 * 
 * Description: PID controller class members.
 * 
 * GitHub:      https://github.com/girimugundankumar/acsl-flight-stack.git
 **************************************************************************/

/*               _           _      _                      
 _ __ ___  ___| |_ ___ ___| |_ __| |_ __ ___  _ __   ___ 
| '__/ _ \/ __| __/ _ / __| __/ _` | '__/ _ \| '_ \ / _ \
| | | (_) \__ | ||  __\__ | || (_| | | | (_) | | | |  __/
|_|  \___/|___/\__\___|___/\__\__,_|_|  \___/|_| |_|\___|
                                                         
*/

#ifndef CONTROLLERS_PID_TD_MEMBERS_HPP_
#define CONTROLLERS_PID_TD_MEMBERS_HPP_

#include "Eigen/Dense"
#include <chrono>

using namespace Eigen;
namespace _rostestdrone_{
namespace _pid_{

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


// Structure for the members that are mapped to the rk4 vector after integration
struct controller_integrated_state_members
{
  // Translational Integral error
  Matrix<double, 3, 1> e_tran_pos_I;

  // States for filter
  Matrix<double, 2, 1> state_roll_d_filter;
  Matrix<double, 2, 1> state_pitch_d_filter;

  Matrix<double, 2, 1> state_roll_dot_d_filter;
  Matrix<double, 2, 1> state_pitch_dot_d_filter;

  // Integral error in Euler angles
  Matrix<double, 3, 1> e_eta_I;

};

// Structure for the internal members of the controller
struct controller_internal_members
{
  // Time
  double t; 

  // Control execution duration
  double alg_duration;
  std::chrono::high_resolution_clock::time_point alg_start_time;
  std::chrono::high_resolution_clock::time_point alg_end_time;

  // Rotation matrices
  Matrix<double, 3,3> R_J_I;
  Matrix<double, 3,3> R_I_J;
  Matrix<double, 3,3> R_W_J;

  // Jacobian matrices
  Matrix<double, 3,3> Jacobian;
  Matrix<double, 3,3> Jacobian_inv;
  
  // Translational User Commands
  Matrix<double, 3, 1> r_user;
  Matrix<double, 3, 1> r_dot_user;
  Matrix<double, 3, 1> r_ddot_user;

  // Quaternion
  Quaterniond q;

  // Position in I
  Matrix<double, 3, 1> x_tran_pos;

  // Velocity in I
  Matrix<double, 3, 1> x_tran_vel;

  // Translational velocities in J
  Matrix<double, 3,1> x_tran_vel_J;

  // Translational error
  Matrix<double, 3, 1> e_tran_pos;
  Matrix<double, 3, 1> e_tran_vel;

  // Translational baseline control input 
  Matrix<double, 3, 1> mu_tran_baseline;

  // Translational control input in the inertial frame
  Matrix<double, 3, 1> mu_tran_I;

  // Translational control input in the body frame
  Matrix<double, 3, 1> mu_tran_J;

  // Desired Euler Angles
  Matrix<double, 3, 1> eta_rot_d;

  // Desired Euler Rates
  Matrix<double, 3, 1> eta_rot_rate_d;

  // Desired Euler Acceleration
  Matrix<double, 3, 1> eta_rot_acceleration_d;

  // Internal States for filter
  Matrix<double, 2, 1> internal_state_roll_d_filter;
  Matrix<double, 2, 1> internal_state_pitch_d_filter;

  Matrix<double, 2, 1> internal_state_roll_dot_d_filter;
  Matrix<double, 2, 1> internal_state_pitch_dot_d_filter;
  
  // Euler Angles
  Matrix<double, 3, 1> eta_rot;

  // Angular rates
  Matrix<double, 3, 1> eta_rot_rate;

  // Angular velocities
  Matrix<double, 3, 1> omega_rot;

  // Error in Euler angles and rates
  Matrix<double, 3, 1> e_eta;
  Matrix<double, 3, 1> e_eta_rate;

  // Rotational Baseline control input
  Matrix<double, 3, 1> tau_rot_baseline;

  // Rotational control input
  Matrix<double, 3, 1> tau_rot;
  
  // Final Control Input
  Matrix<double, 4, 1> u;

  // Thrust 
  Matrix<double, 4,1> Thrust;

  // Thrust after Saturation
  Matrix<double, 4,1> Sat_Thrust;

};

} // namespace _pid_
} // namespace _rostestdrone_

#endif // CONTROLLERS_PID_TD_MEMBERS_HPP_