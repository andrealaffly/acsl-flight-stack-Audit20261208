/**************************************************************************
 * File:        control_algorithm_base.hpp
 * Author:      girimugundankumar
 * Email:       girimugundan@vt.edu
 * Date:        April 25, 2024
 * 
 * Description: Utilities for Controller Base Definition. Class with
 *              fixed members that needs to be utilized with all the functions
 *              in each control algorithm.
 * 
 * GitHub:      https://github.com/girimugundankumar/acsl-flight-stack.git
 **************************************************************************/

#ifndef CONTROL_ALGORITHM_BASE_HPP_
#define CONTROL_ALGORITHM_BASE_HPP_

#include "vehicle_class.hpp"
#include "flight_params.hpp"
#include "helper_functions.hpp"

using namespace _utilities_;

namespace _control_algorithm_base_{  

/*******************************************************************************************/
//                                     CLASS DEFINITION
/*******************************************************************************************/

class controller_base
{
    public:
        // Constructor
        controller_base(flight_params* p) : control_input(Eigen::Vector<float, 8>::Zero()), flight_params_ptr(p){}

        // Destructor
        ~controller_base() {}

        // Read parameters
        void read_params(const std::string& jsonFile) {
            // Default implementation or leave empty if to be overridden
        }

        // Initialize initial conditions
        void init() {
            // Default implementation or leave empty if to be overridden
        }

        // Controller Update state and trajectory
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
                    double w_z) {
            // Default implementation or leave empty if to be overridden
        }

        // Controller run
        void run(const double time_step_rk4_) {
            // Default implementation or leave empty if to be overridden
        }

        // Getter functions for the thrust values
        float get_t1() const { return control_input(0);}
        float get_t2() const { return control_input(1);}
        float get_t3() const { return control_input(2);}
        float get_t4() const { return control_input(3);}
        float get_t5() const { return control_input(4);}
        float get_t6() const { return control_input(5);}
        float get_t7() const { return control_input(6);}
        float get_t8() const { return control_input(7);}

        
    protected:
        // Thrust values - Control Input from the controller.
        Eigen::Vector<float, 8> control_input;      

        // Instance of the flight_params_ptr to point to the flight_parameter object in
        // flight_main.cpp
        flight_params* flight_params_ptr;      

};

} // namespace _control_algorithm_base_

#endif  // CONTROL_ALGORITHM_BASE_HPP_
