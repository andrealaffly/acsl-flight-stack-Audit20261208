/**************************************************************************
 * File:        MRAC_output_tracking.hpp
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

#ifndef CONTROLLERS_MRAC_OUTPUT_TRACKING_HPP_
#define CONTROLLERS_MRAC_OUTPUT_TRACKING_HPP_

#include "flight_log.hpp"             // Include for the virtual class for logging
#include "control_algorithm_base.hpp" // Include for the virtual class for the basis of control algoritms

using namespace _control_algorithm_base_;
using namespace _flight_log_;


class mrac_output_tracking : public controller_base, public blackbox 
{
  public:
    // Constructor
    mrac_output_tracking();

    // Destructor
    ~ mrac_output_tracking();

    // Implementing virtual functions from controller_base
    void run() override;
    void update_state_and_trajectory() override;
    
  private:
    // Implementing virtual functions from controller_base
    void read_params() override; 
    

    // Implementing virtual functions from blackbox
    void logInitHeaders() override;
    bool logInitLogging() override;
    void logLogData() override;
    void logReferences() override;

    // Implementing getter functions from controller_base
    float get_t1() const override;
    float get_t2() const override;
    float get_t3() const override;
    float get_t4() const override;
    float get_t5() const override;
    float get_t6() const override;
    float get_t7() const override;
    float get_t8() const override;
};


#endif  // CONTROLLERS_MRAC_OUTPUT_TRACKING_HPP_

