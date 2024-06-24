/**************************************************************************
 * File:        PID.hpp
 * Author:      girimugundankumar
 * Email:       girimugundan@vt.edu
 * Date:        May 06, 2024
 * 
 * Description: PID for the QRBP. Inherts the virtual class Blackbox for
 *              logging and the the virtual class controller_base for the
 *              basic functionality that is to be used for all control 
 *              algorithms.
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

#ifndef CONTROLLERS_PID_HPP_
#define CONTROLLERS_PID_HPP_

#include "qrbp.hpp"                   // Header file for vehicle specific information and some other functions
#include "flight_log.hpp"             // Include for the virtual class for logging
#include "control_algorithm_base.hpp" // Include for the virtual class for the basis of control algoritms

using namespace _control_algorithm_base_;
using namespace _flight_log_;
using namespace _qrbp_;

namespace _qrbp_{
namespace _pid_{

// Structure for all parameter members of the controller
struct controller_interal_parameters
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

// Structure for all the aerodynamic members of the controller
struct controller_internal_members_aero
{
  // Square of the norm of velocity
  double v_norm_sq;

  AeroAngles angles;

  // Aerodynamic lift coefficient for upper wing
  double Cl_up;

  // Aerodynamic lift coefficient for lower wing
  double Cl_lw;

  // Aerodynamic lift coefficeint for left stabilizer
  double Cl_lt;

  // Aerodynamic lift coefficient for right stabilizer
  double Cl_rt;

  // Aerodynamic drag coefficient for upper wing
  double Cd_up;

  // Aerodynamic drag coefficient for lower wing
  double Cd_lw;

  // Aerodynamic drag coefficeint for left stabilizer
  double Cd_lt;

  // Aerodynamic drag coefficient for right stabilizer
  double Cd_rt;

  // Aerodynamic moment coefficient for upper wing
  double Cm_up;

  // Aerodynamic moment coefficient for lower wing
  double Cm_lw;

  // Aerodynamic moment coefficeint for left stabilizer
  double Cm_lt;

  // Aerodynamic moment coefficient for right stabilizer
  double Cm_rt;

  // Aerodynamic Forces
  Matrix<double, 3,1> F_aero;

  // Aero Baseline dynamic inversion
  Matrix<double, 3,1> dyn_inv_a;

  // Aerodynamic Moments
  Matrix<double, 3,1> M_aero;
};

// Structure for the members that are mapped to the rk4 vector after integration
struct controller_integrated_state_members
{
  // Translational Integral error
  Matrix<double, 3, 1> e_tran_pos_I;

  // States for filter
  Matrix<double, 2, 1> state_roll_d_filter;
  Matrix<double, 2, 1> state_pitch_d_filter;

  // Integral error in Euler angles
  Matrix<double, 3, 1> e_eta_I;

};


// Structure for the interal members of the controller
struct controller_interal_members
{
  // Time
  double t; 

  // Control execution duration
  double alg_duration;
  std::chrono::high_resolution_clock::time_point alg_start_time;
  std::chrono::high_resolution_clock::time_point alg_end_time;

  controller_internal_members_aero aero;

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

  // Desired Euler Accelration
  Matrix<double, 3, 1> eta_rot_acceleration_d;

  // Internal States for filter
  Matrix<double, 2, 1> internal_state_roll_d_filter;
  Matrix<double, 2, 1> internal_state_pitch_d_filter;
  
  // Euler Angles
  Matrix<double, 3, 1> eta_rot;

  // Angular rates
  Matrix<double, 3, 1> eta_rot_rate;

  // Angular velocities
  Matrix<double, 3, 1> omega_rot;

  // Error in Euler angles and rates
  Matrix<double, 3, 1> e_eta;
  Matrix<double, 3, 1> e_eta_rate;

  // Roataional Baseline control input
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

class pid : public controller_base, public blackbox 
{
  public:
    // Constructor
    pid();

    // Destructor
    ~ pid();

    // Implementing virtual functions from controller_base
    void run(const double time_step_rk4_) override;
    void update(double time, 
                double start_time,
                double end_time,
                double x,
                double y,
                double z,
                double vx,
                double vy,
                double vz,
                double q0,
                double q1,
                double q2,
                double q3,
                double roll,
                double pitch,
                double yaw,
                double w_x,
                double w_y,
                double w_z) override;

    // Implementing getter functions from controller_base
    float get_t1() const override;
    float get_t2() const override;
    float get_t3() const override;
    float get_t4() const override;
    float get_t5() const override;
    float get_t6() const override;
    float get_t7() const override;
    float get_t8() const override;
    
  private:     
    // Implementing virtual functions from controller_base
    void read_params(const std::string& jsonFile) override; 
    void init() override;
    
    // Implementing virtual functions from blackbox
    void logInitHeaders() override;
    bool logInitLogging() override;
    void logLogData() override;  

  private:
    // Define the state vector
    rk4_array<double, 10> y;
    rk4_array<double, 10> dy;

    // Define the model
    void model(const rk4_array<double, 10> &y, rk4_array<double, 10> &dy, double t);

    // Create a RungeKutta object.
    boost::numeric::odeint::runge_kutta4<rk4_array<double, 10>> rk4;

    // Define the internal parameter members of the controller 
    controller_interal_parameters cip;

    // Define the internal members of the controller
    controller_interal_members cim;   

    // Define the internal integrated state members of the controller
    controller_integrated_state_members csm; 

  private:
    // // Functions to estimate the aerodynamic coefficients
    // double compute_cl(double angle);
    // double compute_cd(double angle);
    // double compute_cm(double angle);

    // // Function to compute the aerodynamic coeffiecients 
    // void compute_aero_coefficients();

    // // Function to compute the aerodynamic forces in the wind frame
    // void compute_aerodynamic_forces();

    // Function to compute the aerodynamic moments in the body frame
    // void compute_aerodynamic_moments(double alpha, double beta);

    // Function to compute the translational control in the inertial frame
    void compute_translational_control_in_I();

    // Function to compute the thrust (u1) and the desired angles
    void compute_u1_eta_d();

    // Function to compute the rotational control input
    void compute_rotational_control();

    // Function to compute the normalized thrust
    void compute_normalized_thrusts();

    // Assign the values from rk4 to controller internal members
    void assign_from_rk4();

    // Function to print to terminal
    void debug2terminal();

};

} // namespace _pid_
} // namespace _qrbp_

#endif  // CONTROLLERS_PID_HPP_

