/**************************************************************************
 * File:        MRAC_output_tracking.hpp
 * Author:      girimugundankumar
 * Email:       girimugundan@vt.edu
 * Date:        May 14, 2024
 * 
 * Description: MRAC output tracking controller for the QRBP. Inherts the 
 *              virtual class Blackbox for logging and the the virtual 
 *              class controller_base for the basic functionality that is
 *              to be used for all control algorithms.
 * 
 * GitHub:      https://github.com/girimugundankumar/acsl-flight-stack.git
 **************************************************************************/

#include "MRAC_output_tracking.hpp"

// Constructor
mrac_output_tracking::mrac_output_tracking() {
    
    // Reading in the parameters
    read_params();

    // Initilize the logging from blackbox class.
    
}

// Destructor
mrac_output_tracking::~mrac_output_tracking() {
    // Destructor implementation
}

// Implementing virtual functions from controller_base
void mrac_output_tracking::read_params() {
    // Implementation here
}

// Implementing virtual functions from Blackbox
void mrac_output_tracking::logInitHeaders() {
    // Implementation here
}

bool mrac_output_tracking::logInitLogging() {
    // Implementation here
    return true; // Placeholder return statement, replace with actual implementation
}

void mrac_output_tracking::logLogData() {
    // Implementation here
}

void mrac_output_tracking::logReferences() {
    // Implementation here
}




void mrac_output_tracking::run() {
    // Implementation here
}

void mrac_output_tracking::update_state_and_trajectory() {
    // Implementation here
}




// Implementing getter functions from controller_base
float mrac_output_tracking::get_t1() const {
    return control_input(0);
}

float mrac_output_tracking::get_t2() const {
    return control_input(1);
}

float mrac_output_tracking::get_t3() const {
    return control_input(2);
}

float mrac_output_tracking::get_t4() const {
    return control_input(3);
}

float mrac_output_tracking::get_t5() const {
    return control_input(4);
}

float mrac_output_tracking::get_t6() const {
    return control_input(5);
}

float mrac_output_tracking::get_t7() const {
    return control_input(6);
}

float mrac_output_tracking::get_t8() const {
    return control_input(7);
}
