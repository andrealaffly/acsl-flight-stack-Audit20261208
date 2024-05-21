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

class mrac_pid : public controller_base, public blackbox 
{
  public:
    // Constructor
    mrac_pid();

    // Destructor
    ~ mrac_pid();

    // Implementing virtual functions from controller_base
    void run() override;
    void update_state_and_trajectory(double time, 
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
    void read_params() override; 
    
    // Implementing virtual functions from blackbox
    void logInitHeaders() override;
    bool logInitLogging() override;
    void logLogData() override;  

  private:
    // Time
    double t; 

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
    Eigen::Matrix<float, 3, 1> mu_I_baseline = Eigen::Matrix<float, 3, 1>::Zero();

    // Baseline Translational Virtual Control Input in J
    Eigen::Matrix<float, 3, 1> mu_J_baseline = Eigen::Matrix<float, 3, 1>::Zero();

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
    Eigen::Matrix<float, 3, 1> u = Eigen::Matrix<float, 3, 1>::Zero();


};

} // namespace _mrac_pid_

#endif  // CONTROLLERS_MRAC_PID_HPP_

