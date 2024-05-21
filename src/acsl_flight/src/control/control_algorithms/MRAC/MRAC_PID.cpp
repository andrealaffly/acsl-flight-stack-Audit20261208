/**************************************************************************
 * File:        MRAC_PID.hpp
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

#include "MRAC_PID.hpp"

namespace _mrac_pid_{

// Constructor
mrac_pid::mrac_pid() {
    
    // Reading in the parameters
    read_params();

    // Initilize the logging from blackbox class.
    if(logInitLogging()) {std::cout << "MRAC_PID Logger Created" << std::endl;};
    
}

// Destructor
mrac_pid::~mrac_pid() {
    // Destructor implementation
}

// Implementing virtual functions from controller_base
void mrac_pid::read_params() {
    // Implementation here
}

// Implementing virtual functions from Blackbox
void mrac_pid::logInitHeaders() {
    std::ostringstream oss;

    oss << "Controller Time [s], "
        << "Position x [m], "
        << "Position y [m], "
        << "Position z [m], "
        << "Velocity x [m/s], "
        << "Velocity y [m/s], "
        << "Velocity z [m/s], "
        << "Angle roll [rad], "
        << "Angle pitch [rad], "
        << "Angle yaw [rad], "
        << "Angular velocity x [rad/s], "
        << "Angular velocity y [rad/s], "
        << "Angular velocity z [rad/s], ";

    BOOST_LOG(logger_logdata) << oss.str();
}

// Implementing virtual functions from Blackbox
bool mrac_pid::logInitLogging() {
    try {
        // Get the current time and date
        auto now = std::chrono::system_clock::now();
        std::time_t now_c = std::chrono::system_clock::to_time_t(now);

        // Get the current date in the desired format
        std::stringstream date_ss;
        date_ss << std::put_time(std::localtime(&now_c), "%Y_%m_%d");   // Current date
        std::string current_date = date_ss.str();

        // Create the directory path for the logs
        std::string log_directory = "./src/acsl_flight/flight_log/" + current_date;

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
        std::string flight_run_controller_specific_directory = flight_run_log_directory + "/" + "MRAC_PID";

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
        std::string source_file = "./src/acsl_flight/params/flight_params/flight_main_params.json";
        std::stringstream target_ss;
        target_ss << flight_run_controller_specific_parameter_directory << "flight_main_params.json" ;
        std::string target_file = target_ss.str();

        if (!std::filesystem::exists(source_file)) {
            std::cout << "MAIN PARAMS FILE NOT PRESENT" << std::endl;
        }

        if (std::filesystem::exists(source_file)) {
            std::cout << "MAIN PARAMS FILE PRESENT" << std::endl;
            std::filesystem::copy(source_file, target_file);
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
void mrac_pid::logLogData() {
    // Log the data
    std::ostringstream oss;

    oss << t << ", "
        << x_tran_p(0) << ", "
        << x_tran_p(1) << ", "
        << x_tran_p(2) << ", "
        << x_tran_p(3) << ", "
        << x_tran_p(4) << ", "
        << x_tran_p(5) << ", "
        << eta_rot_p(0) << ", "
        << eta_rot_p(1) << ", "
        << eta_rot_p(2) << ", "
        << omega_rot_p(0) << ", "
        << omega_rot_p(0) << ", "
        << omega_rot_p(0) << ", ";

    BOOST_LOG(logger_logdata) << oss.str();
}




void mrac_pid::run() {
    
    
    
    
    
    // Log the Data after all the calculataions
    logLogData();
}

void mrac_pid::update_state_and_trajectory(double time, 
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
                                           float w_z)                                           
{                                           

    // Assign the time
    t = time;

    // Assign the Translational States
    x_tran_p << x,y,z,vx,vy,vz;

    // Assign the Rotational States
    omega_rot_p << w_x, w_y, w_z;
    eta_rot_p << roll, pitch, yaw; 
}




// Implementing getter functions from controller_base
float mrac_pid::get_t1() const {
    return control_input(0);
}

float mrac_pid::get_t2() const {
    return control_input(1);
}

float mrac_pid::get_t3() const {
    return control_input(2);
}

float mrac_pid::get_t4() const {
    return control_input(3);
}

float mrac_pid::get_t5() const {
    return control_input(4);
}

float mrac_pid::get_t6() const {
    return control_input(5);
}

float mrac_pid::get_t7() const {
    return control_input(6);
}

float mrac_pid::get_t8() const {
    return control_input(7);
}

} // namespace _mrac_pid_