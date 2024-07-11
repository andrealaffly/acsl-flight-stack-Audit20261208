/**************************************************************************
 * File:        MRAC_PID.hpp
 * Author:      girimugundankumar
 * Email:       girimugundan@vt.edu
 * Date:        May 06, 2024
 * 
 * Description: MRAC_PID for the QRBP. Inherits the controller_base class 
 *              for the basic functionality that is to be used for all 
 *              control algorithms.
 * 
 * GitHub:      https://github.com/girimugundankumar/acsl-flight-stack.git
 **************************************************************************/

/*               _           _      _                      
 _ __ ___  ___| |_ ___ ___| |_ __| |_ __ ___  _ __   ___ 
| '__/ _ \/ __| __/ _ / __| __/ _` | '__/ _ \| '_ \ / _ \
| | | (_) \__ | ||  __\__ | || (_| | | | (_) | | | |  __/
|_|  \___/|___/\__\___|___/\__\__,_|_|  \___/|_| |_|\___|
                                                         
*/

#ifndef CONTROLLERS_MRAC_PID_TD_HPP_
#define CONTROLLERS_MRAC_PID_TD_HPP_

#include "rostestdrone.hpp"                 // Header file for vehicle specific information and some other functions
#include "control_algorithm_base.hpp"       // Include for the base class for the basis of control algorithms
#include "MRAC_PID_TD_members.hpp"             // Include for all the members of the PID class
#include "MRAC_PID_TD_logger.hpp"              // Include for the logging.

#include "piecewise_polynomial_trajectory.hpp" // Include for the piecwise polynomial trajectory

using namespace _control_algorithm_base_;
using namespace _piecewise_polynomial_trajectory_;

namespace _rostestdrone_{
namespace _mrac_pid_{

// class pid : public controller_base, public blackbox 
class mrac_pid : public controller_base
{
  public:
    // Constructor
    mrac_pid(flight_params* p);

    // Destructor
    ~mrac_pid();

    // Implementing functions from controller_base
    void run(const double time_step_rk4_);
    void update(double time, 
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
                double w_z);

    // Implementing getter functions from controller_base
    float get_t1() const;
    float get_t2() const;
    float get_t3() const;
    float get_t4() const;
    float get_t5() const;
    float get_t6() const;
    float get_t7() const;
    float get_t8() const;
  
  private:     
    // Implementing functions from controller_base
    void read_params(const std::string& jsonFile); 
    void init();
    
    // Implementing functions from blackbox
    // void logInitHeaders();
    // bool logInitLogging();
    // void logLogData();  

    // Initialize the logger
    mrac_pid_logger logger;

  private:
    // Define the state vector
    rk4_array<double, 10> y;
    rk4_array<double, 10> dy;

    // Define the model
    void model(const rk4_array<double, 10> &y, rk4_array<double, 10> &dy, double t);

    // Create a RungeKutta object.
    boost::numeric::odeint::runge_kutta4<rk4_array<double, 10>> rk4;

    // Define the internal parameter members of the controller 
    controller_internal_parameters cip;

    // Define the internal members of the controller
    controller_internal_members cim;   

    // Define the internal integrated state members of the controller
    controller_integrated_state_members csm; 

    // Piecewise polynomial trajectory object
    piecewise_polynomial_trajectory ud;

  private:
    // // Functions to estimate the aerodynamic coefficients
    // double compute_cl(double angle);
    // double compute_cd(double angle);
    // double compute_cm(double angle);

    // // Function to compute the aerodynamic coefficients 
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

} // namespace _mrac_pid_
} // namespace _rostestdrone_

#endif  // CONTROLLERS_MRAC_PID_TD_HPP_
