/**************************************************************************
 * File:        MRAC_PID.hpp
 * Author:      girimugundankumar
 * Email:       girimugundan@vt.edu
 * Date:        May 06, 2024
 * 
 * Description: MRAC output tracking controller for the QRBP. Inherts the 
 *              virtual class Blackbox for logging and the the virtual 
 *              class controller_base for the basic functionality that is
 *              to be used for all control algorithms.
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

#ifndef CONTROLLERS_MRAC_PID_HPP_
#define CONTROLLERS_MRAC_PID_HPP_

#include "flight_log.hpp"             // Include for the virtual class for logging
#include "control_algorithm_base.hpp" // Include for the virtual class for the basis of control algoritms

using namespace _control_algorithm_base_;
using namespace _flight_log_;

namespace _mrac_pid_{


// Constants
inline constexpr float G = 9.81;
inline constexpr float RHO_HAT = 1.225;
inline constexpr float PI = 3.1415;
inline constexpr float PIHALF = (PI/2);
inline constexpr float DEG2RAD = (PI/180);
inline constexpr float RAD2DEG = (180/PI);


// Vehicle and Environment Defines
inline constexpr float MASS = 1;                                                  // mass of vehicle                [Kg]                                      
inline constexpr float LX = 1;                                                    // dist to motor along x^J         [m]
inline constexpr float LY = 1;                                                    // dist to motor along y^J         [m]
inline constexpr float LZ_S = 1;                                                  // dist to aero center of stabs    [m]
inline constexpr float SPAN_W = 1;                                                // span of wings                   [m]
inline constexpr float CHORD_W = 1;                                               // chord of wings                  [m]
inline constexpr float SPAN_S = 1;                                                // span of stabs                   [m]
inline constexpr float CHORD_S = 1;                                               // chord of stabs                  [m]
inline constexpr float PLANFORM_AREA_W = (2 * SPAN_W * CHORD_S);                  // planform area of wings        [m^2]
inline constexpr float PLANFORM_AREA_S = (2 * SPAN_S * CHORD_S);                  // planform area of stabs        [m^2]
inline constexpr float DYN_PRESS_COEFF_W = (0.5 * RHO_HAT * PLANFORM_AREA_W);     
inline constexpr float DYN_PRESS_COEFF_S = (0.5 * RHO_HAT * PLANFORM_AREA_S);
inline constexpr float CT_MOTOR = 1;                                              // motor torque coeff              [-]
inline constexpr float MAX_NORMALIZED_THRUST = 0.95;                              // max allowed normalized thrust   [-]


// Structure for all parameter members of the controller
struct controller_interal_parameters
{
  // Proportional Gains for translational
  Eigen::Matrix<float, 3, 3> Kp_tran = Eigen::Matrix<float, 3, 3>::Zero();

  // Differential Gains for translational
  Eigen::Matrix<float, 3, 3> Kd_tran = Eigen::Matrix<float, 3, 3>::Zero();

  // Integral Gains for translational
  Eigen::Matrix<float, 3, 3> Ki_tran = Eigen::Matrix<float, 3, 3>::Zero();

  // Proportional Gains for rotational
  Eigen::Matrix<float, 3, 3> Kp_rot = Eigen::Matrix<float, 3, 3>::Zero();

  // Integral Gains for rotational
  Eigen::Matrix<float, 3, 3> Ki_rot = Eigen::Matrix<float, 3, 3>::Zero();

  // Adaptive rates for translational
  Eigen::Matrix<float, 7, 7> Gamma_tran = Eigen::Matrix<float, 7, 7>::Zero();

  // Adaptive rates for rotational
  Eigen::Matrix<float, 12, 12> Gamma_rot = Eigen::Matrix<float, 12, 12>::Zero();

  // Filter Matrcies for roll
  Eigen::Matrix<float, 2, 2> A_filter_roll_ref = Eigen::Matrix<float, 2, 2>::Zero();
  Eigen::Matrix<float, 2, 1> B_filter_roll_ref = Eigen::Matrix<float, 2, 1>::Zero();
  Eigen::Matrix<float, 2, 1> C_filter_roll_ref = Eigen::Matrix<float, 2, 1>::Zero();
  Eigen::Matrix<float, 1, 1> D_filter_roll_ref = Eigen::Matrix<float, 1, 1>::Zero();

  // Filter Matrices for pitch  
  Eigen::Matrix<float, 2, 2> A_filter_pitch_ref = Eigen::Matrix<float, 2, 2>::Zero();
  Eigen::Matrix<float, 2, 1> B_filter_pitch_ref = Eigen::Matrix<float, 2, 1>::Zero();
  Eigen::Matrix<float, 2, 1> C_filter_pitch_ref = Eigen::Matrix<float, 2, 1>::Zero();
  Eigen::Matrix<float, 1, 1> D_filter_pitch_ref = Eigen::Matrix<float, 1, 1>::Zero();


  // B_tran
  Eigen::Matrix<float, 6, 3> B_tran = Eigen::Matrix<float, 6, 3>::Zero();

  // B_rot
  Eigen::Matrix<float, 3, 3> B_rot = Eigen::Matrix<float, 3, 3>::Zero();

  // P_tran
  Eigen::Matrix<float, 6, 6> P_tran = Eigen::Matrix<float, 6, 6>::Zero();

  // P_rot
  Eigen::Matrix<float, 3, 3> P_rot = Eigen::Matrix<float, 3, 3>::Zero();
};

// Structure for the interal members of the controller
struct controller_interal_members
{
  // Time
  double t; 

  // Angular rates 
  float phi_dot;
  float theta_dot;
  float psi_dot;

  // Translational velocities in J
  float vx_J;
  float vy_J;
  float vz_J;

  // Square of the norm of velocity
  float v_norm_sq;

  // Angle of attack at the c.o.m
  float alpha;

  // Angle of atatck of the upper wing
  float alpha_up;

  // Angle of attack of the lower wing
  float alpha_lw;

  // Sideslip angle at the c.o.m
  float beta;

  // Sideslip angle of the left stabilizer
  float beta_lt;

  // Sideslip angle of the right stabilizer
  float beta_rt;

  // Aerodynamic lift coefficient for upper wing
  float Cl_up;

  // Aerodynamic lift coefficient for lower wing
  float Cl_lw;

  // Aerodynamic lift coefficeint for left stabilizer
  float Cl_lt;

  // Aerodynamic lift coefficient for right stabilizer
  float Cl_rt;

  // Aerodynamic drag coefficient for upper wing
  float Cd_up;

  // Aerodynamic drag coefficient for lower wing
  float Cd_lw;

  // Aerodynamic drag coefficeint for left stabilizer
  float Cd_lt;

  // Aerodynamic drag coefficient for right stabilizer
  float Cd_rt;

  // Aerodynamic moment coefficient for upper wing
  float Cm_up;

  // Aerodynamic moment coefficient for lower wing
  float Cm_lw;

  // Aerodynamic moment coefficeint for left stabilizer
  float Cm_lt;

  // Aerodynamic moment coefficient for right stabilizer
  float Cm_rt;

  // Rotation matrices
  Eigen::Matrix<float, 3,3> R_J_I = Eigen::Matrix<float, 3,3>::Zero();
  Eigen::Matrix<float, 3,3> R_I_J = Eigen::Matrix<float, 3,3>::Zero();
  Eigen::Matrix<float, 3,3> R_W_J = Eigen::Matrix<float, 3,3>::Zero();

  // Jacobian matrices
  Eigen::Matrix<float, 3,3> Jacobain = Eigen::Matrix<float, 3,3>::Zero();
  Eigen::Matrix<float, 3,3> Jacobain_inv = Eigen::Matrix<float, 3,3>::Zero();
  Eigen::Matrix<float, 3,3> Jacobain_inv_dot = Eigen::Matrix<float, 3,3>::Zero();

  // Aerodynamic Forces
  Eigen::Matrix<float, 3,1> F_aero = Eigen::Matrix<float, 3,1>::Zero();

  // Aerodynamic Moments
  Eigen::Matrix<float, 3,1> M_aero = Eigen::Matrix<float, 3,1>::Zero();
  
  // Translational States
  Eigen::Matrix<float, 6, 1> x_tran_p = Eigen::Matrix<float, 6, 1>::Zero();

  // Translational Reference
  Eigen::Matrix<float, 6, 1> x_tran_ref = Eigen::Matrix<float, 6, 1>::Zero();
  Eigen::Matrix<float, 3, 1> r_tran_ref = Eigen::Matrix<float, 3, 1>::Zero();
  Eigen::Matrix<float, 6, 1> x_dot_tran_ref = Eigen::Matrix<float, 6, 1>::Zero();

  // Translational User Commands
  Eigen::Matrix<float, 3, 1> r_user = Eigen::Matrix<float, 3, 1>::Zero();
  Eigen::Matrix<float, 3, 1> r_dot_user = Eigen::Matrix<float, 3, 1>::Zero();
  Eigen::Matrix<float, 3, 1> r_ddot_user = Eigen::Matrix<float, 3, 1>::Zero();

  // Translational Error
  Eigen::Matrix<float, 6, 1> e_tran = Eigen::Matrix<float, 6, 1>::Zero();

  // Baseline Translational Virtual Control Input in I
  Eigen::Matrix<float, 3, 1> mu_I_tran = Eigen::Matrix<float, 3, 1>::Zero();

  // Baseline Translational Virtual Control Input in J
  Eigen::Matrix<float, 3, 1> mu_J_tran = Eigen::Matrix<float, 3, 1>::Zero();

  // Rotational States
  Eigen::Matrix<float, 3, 1> omega_rot_p = Eigen::Matrix<float, 3, 1>::Zero();
  Eigen::Matrix<float, 3, 1> eta_rot_p = Eigen::Matrix<float, 3, 1>::Zero();

  // Command for rotational omega
  Eigen::Matrix<float, 3, 1> omega_rot_cmd = Eigen::Matrix<float, 3, 1>::Zero();
  Eigen::Matrix<float, 3, 1> omega_dot_rot_cmd = Eigen::Matrix<float, 3, 1>::Zero();

  // Reference for rotational omega
  Eigen::Matrix<float, 3, 1> omega_rot_ref = Eigen::Matrix<float, 3, 1>::Zero();
  Eigen::Matrix<float, 3, 1> omega_dot_rot_ref = Eigen::Matrix<float, 3, 1>::Zero();

  // Final Control Input
  Eigen::Matrix<float, 4, 1> u = Eigen::Matrix<float, 4, 1>::Zero();
};

class mrac_pid : public controller_base, public blackbox 
{
  public:
    // Constructor
    mrac_pid();

    // Destructor
    ~ mrac_pid();

    // Implementing virtual functions from controller_base
    void run(const double time_step_rk4_) override;
    void update(double time, 
                float x,
                float y,
                float z,
                float vx,
                float vy,
                float vz,
                float q0,
                float q1,
                float q2,
                float q3,
                float roll,
                float pitch,
                float yaw,
                float w_x,
                float w_y,
                float w_z) override;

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
    rk4_array<float, 20> y;
    rk4_array<float, 20> dy;

    // Define the internal parameter members of the controller 
    controller_interal_parameters cip;

    // Define the internal members of the controller
    controller_interal_members cim;

    // Define the model
    void model(const rk4_array<float, 20> &y, rk4_array<float, 20> &dy, double t);

    // Create a RungeKutta object.
    runge_kutta4<rk4_array<float, 20>> rk4;

  private: 
    // Function to compute R_J_I and R_I_J
    void compute_rotation_matrices(float phi, float theta, float psi);

    // Function to compute the Jacobian, inverse Jacobian, first derivative of the inverse Jacobian
    void compute_jacobians(float phi, float theta);

    // Function to compute the first derivative of the inverse Jacobain
    void compute_jacobian_inv_d(float phi, float theta, float phi_dot, float theta_dot);

    // Function to compute the aerodynamic angles of the qrbp
    void compute_aero_angles(float u, float v, float w, float w_x, float w_y, float w_z);

    // Function to compute the aerodynamic rotation matrix
    void compute_rotation_matrix_aero(float alpha, float beta);

    // Functions to estimate the aerodynamic coefficients
    float compute_cl(float angle);
    float compute_cd(float angle);
    float compute_cm(float angle);

    // Function to compute the aerodynamic coeffiecients 
    void compute_aero_coefficients();

    // Function to compute the aerodynamic forces in the wind frame
    void compute_aerodynamic_forces();

    // FUnction to compute the aerodynamic moments in the body frame
    void compute_aerodynamic_moments(float alpha, float beta);

    // Assign the values from rk4 to controller internal members
    void assign_from_rk4();

};

} // namespace _mrac_pid_

#endif  // CONTROLLERS_MRAC_PID_HPP_

