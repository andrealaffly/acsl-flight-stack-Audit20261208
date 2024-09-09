/***********************************************************************************************************************
 * Copyright (c) 2024 Giri M. Kumar, Mattia Gramuglia, Andrea L'Afflitto. All rights reserved.
 * 
 * Redistribution and use in source and binary forms, with or without modification, are permitted provided that the
 * following conditions are met:
 * 
 * 1. Redistributions of source code must retain the above copyright notice, this list of conditions and the following
 *    disclaimer.
 * 
 * 2. Redistributions in binary form must reproduce the above copyright notice, this list of conditions and the
 *    following disclaimer in the documentation and/or other materials provided with the distribution.
 * 
 * 3. Neither the name of the copyright holder nor the names of its contributors may be used to endorse or promote
 *    products derived from this software without specific prior written permission.
 * 
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS “AS IS” AND ANY EXPRESS OR IMPLIED WARRANTIES,
 * INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 * SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 **********************************************************************************************************************/

/***********************************************************************************************************************
 * File:        MRAC_OMEGA_logger.cpp
 * Author:      Giri Mugundan Kumar
 * Date:        August 09, 2024
 * For info:    Andrea L'Afflitto 
 *              a.lafflitto@vt.edu
 * 
 * Description: logging for the MRAC with angular velocities controller. 
 *              Inherits the Blackbox class for logging and takes in the
 *              internal members for the MRAC_OMEGA.
 * 
 * GitHub:    https://github.com/andrealaffly/ACSL-flightstack-winged
 **********************************************************************************************************************/

/*
________/\\\__________/\\\\\\\\\______/\\\\\\\\\\\\\____/\\\\\\\\\\\\\___        
 _____/\\\\/\\\\_____/\\\///////\\\___\/\\\/////////\\\_\/\\\/////////\\\_       
  ___/\\\//\////\\\__\/\\\_____\/\\\___\/\\\_______\/\\\_\/\\\_______\/\\\_      
   __/\\\______\//\\\_\/\\\\\\\\\\\/____\/\\\\\\\\\\\\\\__\/\\\\\\\\\\\\\/__     
    _\//\\\______/\\\__\/\\\//////\\\____\/\\\/////////\\\_\/\\\/////////____    
     __\///\\\\/\\\\/___\/\\\____\//\\\___\/\\\_______\/\\\_\/\\\_____________   
      ____\////\\\//_____\/\\\_____\//\\\__\/\\\_______\/\\\_\/\\\_____________  
       _______\///\\\\\\__\/\\\______\//\\\_\/\\\\\\\\\\\\\/__\/\\\_____________ 
        _________\//////___\///________\///__\/////////////____\///______________
*/

#include <MRAC_OMEGA_logger.hpp>

namespace _qrbp_{
namespace _mrac_omega_{

mrac_omega_logger::mrac_omega_logger(controller_internal_members* cim, controller_integrated_state_members* csm, 
                                     Eigen::Vector<float, 8>* control_input) : 
                                     CIM(cim), CSM(csm), cntrl_input(control_input)
{
	// Initialize the logging from blackbox class.
	if(logInitLogging()) {std::cout << "mrac omega Logger Created" << std::endl;};
}		

// Implementing virtual functions from Blackbox
void mrac_omega_logger::logInitHeaders() {
	std::ostringstream oss;

	oss << ", "
	    << "Controller Time [s], "
		<< "Algorithm Execution Time [us], "
		<< "Coefficient of Lift Upper wing [-], "
        << "Coefficient of Lift Lower wing [-], "
        << "Coefficient of Lift Left stabilizer [-], "
        << "Coefficient of Lift Right stabilizer [-], "
        << "Coefficient of Drag Upper wing [-], "
        << "Coefficient of Drag Lower wing [-], "
        << "Coefficient of Drag Left stabilizer [-], "
        << "Coefficient of Drag Right stabilizer [-], "
        << "Coefficient of Aero Moment Upper wing [-], "
        << "Coefficient of Aero Moment Lower wing [-], "
        << "Coefficient of Aero Moment Left stabilizer [-], "
        << "Coefficient of Aero Moment Right stabilizer [-], "
		<< "Squared Norm of Velocity [-], "
		<< "Aero F_x [N], "
        << "Aero F_y [N], "
        << "Aero F_z [N], "
        << "Aero M_x [Nm], "
        << "Aero M_y [Nm], "
        << "Aero M_z [Nm], "
		<< "outer_loop_dyn_inv F_x [N], "
		<< "outer_loop_dyn_inv F_y [N], "
		<< "outer_loop_dyn_inv F_z [N], "
        << "inner_loop_dyn_inv M_x [Nm], "
		<< "inner_loop_dyn_inv M_y [Nm], "
		<< "inner_loop_dyn_inv M_z [Nm], "
		<< "Position x [m], "
        << "Position y [m], "
        << "Position z [m], "
        << "Velocity x [m/s], "
        << "Velocity y [m/s], "
        << "Velocity z [m/s], "
		<< "Reference Position x [m], "
        << "Reference Position y [m], "
        << "Reference Position z [m], "
        << "Reference Velocity x [m/s], "
        << "Reference Velocity y [m/s], "
        << "Reference Velocity z [m/s], "
		<< "Reference Acceleration x [m/s^2], "
        << "Reference Acceleration y [m/s^2], "
        << "Reference Acceleration z [m/s^2], "
        << "User Position x [m], "
        << "User Position y [m], "
        << "User Position z [m], "
        << "User Velocity x [m/s], "
        << "User Velocity y [m/s], "
        << "User Velocity z [m/s], "
        << "User Acceleration x [m/s^2], "
        << "User Acceleration y [m/s^2], "
        << "User Acceleration z [m/s^2], "
		<< "Error in x [m], "
        << "Error in y [m], "
        << "Error in z [m], "
        << "Error in vx [m/s], "
        << "Error in vy [m/s], "
        << "Error in vz [m/s], "
        << "Integral Error in x [m], "
        << "Integral Error in y [m], "
        << "Integral Error in z [m], "
        << "Reference Error in x [m], "
        << "Reference Error in y [m], "
        << "Reference Error in z [m], "
        << "Integral Reference Error in x [m], "
        << "Integral Reference Error in y [m], "
        << "Integral Reference Error in z [m], "
        << "Reference Command in x [-], "
        << "Reference Command in y [-], "
        << "Reference Command in z [-], "
        << "mu_baseline x [N], " 
        << "mu_baseline y [N], " 
        << "mu_baseline z [N], " 
        << "mu_adaptive x [N], "
        << "mu_adaptive y [N], "
        << "mu_adaptive z [N], "
        << "mu in Body x [N], "
        << "mu in Body y [N], "
        << "mu in Body z [N], "
		;

		BOOST_LOG(logger_logdata) << oss.str();
}

// Implementing virtual functions from Blackbox
bool mrac_omega_logger::logInitLogging() {
    try {
        // Get the current time and date
        auto now = std::chrono::system_clock::now();
        std::time_t now_c = std::chrono::system_clock::to_time_t(now);

        // Get the current date in the desired format
        std::stringstream date_ss;
        date_ss << std::put_time(std::localtime(&now_c), "%Y_%m_%d");   // Current date
        std::string current_date = date_ss.str();

        // Create the directory path for the logs
        std::string log_directory = "./src/acsl_flight/flight_log/qrbp/" + current_date;

        // Check if the directory exists, and create it if it doesn't
        if (!std::filesystem::exists(log_directory)) {
          std::filesystem::create_directories(log_directory);
        }

        // Get the current time in the desired format
        std::stringstream time_ss;
        time_ss << std::put_time(std::localtime(&now_c), "%H_%M_%S"); // Current time in hours and minutes
        std::string current_time = time_ss.str();

        // Create the directory path for the flight run logs
        std::string flight_run_log_directory = log_directory + "/" + "flight_run_" + current_time;

        // Check if the directory exits, and create it if it doesn't
        if (!std::filesystem::exists(flight_run_log_directory)) {
          std::filesystem::create_directories(flight_run_log_directory);
        }

        // Create the directory path for the controller specific flight run logs
        std::string flight_run_controller_specific_directory = flight_run_log_directory + "/" + "MRAC_OMEGA";

        // Check if the directory exits, and create it if it doesn't
        if (!std::filesystem::exists(flight_run_controller_specific_directory))
        {
            std::filesystem::create_directories(flight_run_controller_specific_directory);
        }

        // Generate the log file name with a timestamp
        std::stringstream log_ss;
        log_ss << flight_run_controller_specific_directory << "/controller_log" << ".log";
        std::string log_filename = log_ss.str();

        // Add the "Tag" attribute with a constant value of "LogDataTag" to the logger
        logger_logdata.add_attribute("Tag", attrs::constant<std::string>("LogDataTag"));

        // Define a synchronous sink with a text ostream backend
        typedef sinks::synchronous_sink<sinks::text_ostream_backend> text_sink;
        boost::shared_ptr<text_sink> logdata_sink = boost::make_shared<text_sink>();

        // Add a stream to the backend (in this case, a file stream)
        logdata_sink->locked_backend()->add_stream(boost::make_shared<std::ofstream>(log_filename));

        // Set the formatter for the sink
        logdata_sink->set_formatter(
            expr::stream
            << "[" << expr::format_date_time<boost::posix_time::ptime>("TimeStamp", "%Y-%m-%d %H:%M:%S.%f") << "] " // Format date and time
            << "[" << expr::attr<boost::log::attributes::current_thread_id::value_type>("ThreadID") << "] " // Current thread ID
            << "[" << expr::attr<std::string>("Tag") << "] " // Tag attribute value
            << "[" << expr::attr<boost::log::attributes::current_process_id::value_type>("ProcessID") << "] " // Current process ID
            << "[" << expr::attr<unsigned int>("LineID") << "] " // Line ID
            << expr::smessage // Log message
        );

        // Add the sink to the logging core
        logging::core::get()->add_sink(logdata_sink);

        // Set a filter for the sink
        logdata_sink->set_filter(expr::has_attr("Tag") && expr::attr<std::string>("Tag") == "LogDataTag");

        logging::add_common_attributes(); // Add attributes like timestamp

        // Initilaize the logging headers
        logInitHeaders();

        // Create the directory path for the controller specific flight run for parameters and gains used
        std::string flight_run_controller_specific_parameter_directory = flight_run_controller_specific_directory + "/" + "params";

        // Check if the direcotry exits, and create it if it doesn't
        if (!std::filesystem::exists(flight_run_controller_specific_parameter_directory))
        {
            std::filesystem::create_directories(flight_run_controller_specific_parameter_directory);
        }

        // Copy the flight parameters over
        std::string params_source_file = "./src/acsl_flight/params/flight_params/flight_main_params.json";
        std::stringstream params_target_ss;
        params_target_ss << flight_run_controller_specific_parameter_directory << "/flight_main_params.json" ;
        std::string params_target_file = params_target_ss.str();

        if (!std::filesystem::exists(params_source_file)) {
            std::cout << "MAIN PARAMS FILE NOT PRESENT" << std::endl;
        }

        if (std::filesystem::exists(params_source_file)) {
            // std::cout << "MAIN PARAMS FILE PRESENT" << std::endl;
            std::filesystem::copy(params_source_file, params_target_file);
        }

        // Copy the gains parameters over
        std::string gains_source_file = "./src/acsl_flight/params/control_algorithms/qrbp/MRAC_OMEGA/gains_MRAC_OMEGA.json";
        std::stringstream gains_target_ss;
        gains_target_ss << flight_run_controller_specific_parameter_directory << "/gains_MRAC_OMEGA.json" ;
        std::string gains_target_file = gains_target_ss.str();

        if (!std::filesystem::exists(gains_source_file)) {
            std::cout << "GAINS FILE NOT PRESENT" << std::endl;
        }

        if (std::filesystem::exists(gains_source_file)) {
            // std::cout << "GAINS FILE PRESENT" << std::endl;
            std::filesystem::copy(gains_source_file, gains_target_file);
        }

        // Return true if all successful
        return true;       

    } catch (const std::filesystem::filesystem_error& e) {
        std::cerr << "Filesystem error: " << e.what() << '\n';
    } catch (const std::exception& e) {
        std::cerr << "Exception: " << e.what() << '\n';
    } 

    return false; // IF there are errors
}

// Implementing virtual functions from Blackbox
void mrac_omega_logger::logLogData() {
    // Log the data
    std::ostringstream oss;

    oss << ", "
        << CIM->t << ", "
        << CIM->alg_duration << ", "
        ;

    BOOST_LOG(logger_logdata) << oss.str();
}

} // namespace _mrac_omega_
} // namespace _qrbp_