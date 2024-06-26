/**************************************************************************
 * File:        control_algorithm_base.hpp
 * Author:      girimugundankumar
 * Email:       girimugundan@vt.edu
 * Date:        April 25, 2024
 * 
 * Description: Utilities for Controller Base Definition. Virtual class with
 *              fixed members that needs to be utilized with all the functions
 *              in each control algorithm.
 * 
 * GitHub:      https://github.com/girimugundankumar/acsl-flight-stack.git
 **************************************************************************/

#ifndef CONTROL_ALGORITHM_BASE_HPP_
#define CONTROL_ALGORITHM_BASE_HPP_

#include "vehicle_class.hpp"
#include "helper_functions.hpp"
#include <chrono>

using namespace _utilities_;

namespace _control_algorithm_base_
{  

    /*******************************************************************************************/
    //                                     CLASS DEFINITION
    /*******************************************************************************************/

    class controller_base
    {
        public:
            // Constructor
            controller_base() : control_input(Eigen::Vector<float, 8>::Zero()){}

            // Virutal Desctuctor
            virtual ~controller_base() {}

            // Read parameters
            virtual void read_params(const std::string& jsonFile) = 0;

            // Initialize intial conditions
            virtual void init() = 0;

            // Controller Update state and trajectory
            virtual void update(double time,
                                double star_time,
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
                                double w_z) = 0;

            // Controller run
            virtual void run(const double time_step_rk4_) = 0;

            // Getter functions for the thrust values
            virtual float get_t1() const { return control_input(0);}
            virtual float get_t2() const { return control_input(1);}
            virtual float get_t3() const { return control_input(2);}
            virtual float get_t4() const { return control_input(3);}
            virtual float get_t5() const { return control_input(4);}
            virtual float get_t6() const { return control_input(5);}
            virtual float get_t7() const { return control_input(6);}
            virtual float get_t8() const { return control_input(7);}

            
        protected:
            // Thrust values - Control Input from the controller.
            Eigen::Vector<float, 8> control_input;             

    };

} // namespace _control_algorithm_base_

#endif  // CONTROL_ALGORITHM_BASE_HPP_