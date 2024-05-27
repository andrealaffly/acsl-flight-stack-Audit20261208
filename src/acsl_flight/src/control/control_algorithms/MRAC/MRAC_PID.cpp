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

/*
  ______      .______      .______   .______   
 /  __  \     |   _  \     |   _  \  |   _  \  
|  |  |  |    |  |_)  |    |  |_)  | |  |_)  | 
|  |  |  |    |      /     |   _  <  |   ___/  
|  `--'  '--. |  |\  \----.|  |_)  | |  |      
 \_____\_____\| _| `._____||______/  | _|      
                                               
*/

#include "MRAC_PID.hpp"

namespace _mrac_pid_{

// Constructor
mrac_pid::mrac_pid() {
    
    // Reading in the parameters
    read_params("./src/acsl_flight/params/control_algorithms/MRAC_PID/gains_MRAC_PID.json");

    // Initial Conditions
    init();

    // Initilize the logging from blackbox class.
    if(logInitLogging()) {std::cout << "MRAC_PID Logger Created" << std::endl;};
    
}

// Destructor
mrac_pid::~mrac_pid() {
    // Destructor implementation
}

// Implementing virtual functions from controller_base
void mrac_pid::read_params(const std::string& jsonFile) {
    // Implementation here
    
    std::ifstream file(jsonFile);
	nlohmann::json j;
	file >> j;

    cip.Kp_tran = jsonToMatrix<float, 3, 3>(j["KP_translational"]);
    cip.Kd_tran = jsonToMatrix<float, 3, 3>(j["KD_translational"]);
    cip.Ki_tran = jsonToMatrix<float, 3, 3>(j["KI_translational"]);
    cip.Kp_rot = jsonToMatrix<float, 3, 3>(j["KP_rotational"]);
    cip.Ki_rot = jsonToMatrix<float, 3, 3>(j["KI_rotational"]);
    cip.Gamma_tran = jsonToMatrix<float, 7, 7>(j["Gamma_translational"]);
    cip.Gamma_rot = jsonToMatrix<float, 12, 12>(j["Gamma_rotational"]);
    
    cip.A_filter_roll_ref =jsonToMatrix<float, 2,2>(j["A_filter_roll_ref"]);
    cip.B_filter_roll_ref =jsonToMatrix<float, 2,1>(j["B_filter_roll_ref"]);
    cip.C_filter_roll_ref =jsonToMatrix<float, 2,1>(j["C_filter_roll_ref"]);
    cip.D_filter_roll_ref =jsonToMatrix<float, 1,1>(j["D_filter_roll_ref"]);
    cip.A_filter_pitch_ref =jsonToMatrix<float, 2,2>(j["A_filter_pitch_ref"]);
    cip.B_filter_pitch_ref =jsonToMatrix<float, 2,1>(j["B_filter_pitch_ref"]);
    cip.C_filter_pitch_ref =jsonToMatrix<float, 2,1>(j["C_filter_pitch_ref"]);
    cip.D_filter_pitch_ref =jsonToMatrix<float, 1,1>(j["D_filter_pitch_ref"]);

    cip.B_tran = jsonToMatrix<float, 6,3>(j["B_tran"]);
    cip.B_rot = jsonToMatrix<float, 3,3>(j["B_rot"]);
    cip.P_tran = jsonToMatrix<float, 6,6>(j["P_tran"]);
    cip.P_rot = jsonToMatrix<float, 3,3>(j["P_rot"]);
    
    cip.A_tran_ref = jsonToMatrix<float, 6,6>(j["A_tran_ref"]);
    cip.B_tran_ref = jsonToMatrix<float, 6,3>(j["B_tran_ref"]);

    cip.A_rot_ref = jsonToMatrix<float, 3,3>(j["A_rot_ref"]);
    cip.B_rot_ref = jsonToMatrix<float, 3,3>(j["B_rot_ref"]);

}

// Implementing virtual functions from controller_base
void mrac_pid::init(){
    // Implementation here
    y.fill(0.0);
    dy.fill(0.0);

    // Weight vector
    cip.weight_vect << 0, 
                       0, 
                       MASS*G;

    // Inertia matrix of the QRBP
    cip.I << 0.051121,  0.000023,  0.000035,
             0.000023,  0.038007, -0.000028,
             0.000035, -0.000028,  0.073081;


    // Mixer Matrix
    cip.Mixer << 1.0/4.0, -1.0/(4.0*LY),  1.0/(4.0*LX),  1.0/(4.0*CT_MOTOR),
                 1.0/4.0,  1.0/(4.0*LY), -1.0/(4.0*LX),  1.0/(4.0*CT_MOTOR),
                 1.0/4.0,  1.0/(4.0*LY),  1.0/(4.0*LX), -1.0/(4.0*CT_MOTOR),
                 1.0/4.0, -1.0/(4.0*LY), -1.0/(4.0*LX), -1.0/(4.0*CT_MOTOR);
}

// Implementing virtual functions from Blackbox
void mrac_pid::logInitHeaders() {
    std::ostringstream oss;

    oss << ", "
        << "Controller Time [s], "
        << "Position x [m], "
        << "Position y [m], "
        << "Position z [m], "
        << "Velocity x [m/s], "
        << "Velocity y [m/s], "
        << "Velocity z [m/s], "
        << "Body Velocity x [m/s], "
        << "Body Velocity y [m/s], "
        << "Body Velocity z [m/s], "
        << "Angle roll [rad], "
        << "Angle pitch [rad], "
        << "Angle yaw [rad], "
        << "Angular velocity x [rad/s], "
        << "Angular velocity y [rad/s], "
        << "Angular velocity z [rad/s], "
        << "Angular rates x [rad/s], "
        << "Angular rates y [rad/s], "
        << "Angular rates z [rad/s], "
        << "Alpha [rad], "
        << "Alpha upper wing [rad], "
        << "Alpha lower wing [rad], "
        << "Beta [rad], "
        << "Beta left stabilizer [rad], "
        << "Beta right stabilizer [rad], "
        << "Square Norm of Body Velocity [m^2/s^4], " 
        << "Cl upper wing [-], "
        << "Cl lower wing [-], "
        << "Cl left stabilizer [-], "
        << "Cl right stabilizer [-], "
        << "Cd upper wing [-], "
        << "Cd lower wing [-], "
        << "Cd left stabilizer [-], "
        << "Cd right stabilizer [-], "
        << "Cm upper wing [-], "
        << "Cm lower wing [-], "
        << "Cm left stabilizer [-], "
        << "Cm right stabilizer [-], "
        << "User Position x [m], "
        << "User Position y [m], "
        << "User Position z [m], "
        << "User Velocity x [m/s], "
        << "User Velocity y [m/s], "
        << "User Velocity z [m/s], "
        << "User Acceleration x [m/s^2], "
        << "User Acceleration y [m/s^2], "
        << "User Acceleration z [m/s^2], "
        << "User yaw [rad], "
        << "User yaw rate [rad/s], "
        << "User yaw acceleration [rad/s^2], "
        << "Error reference - user in x [m], "
        << "Error reference - user in y [m], "
        << "Error reference - user in z [m], "
        << "Translational rho cmd  in x [m], "
        << "Translational rho cmd  in y [m], "
        << "Translational rho cmd  in z [m], "
        << "Reference x [m], "
        << "Reference y [m], "
        << "Reference z [m], "
        << "Reference vx [m], "
        << "Reference vy [m], "
        << "Reference vz [m], "
        << "Error in position x [m], "
        << "Error in position y [m], "
        << "Error in position z [m], "
        << "Error in velocity x [m], "
        << "Error in velocity y [m], "
        << "Error in velocity z [m], "
        << "Virutal control baseline mu_x [N], "
        << "Virutal control baseline mu_y [N], "
        << "Virutal control baseline mu_z [N], "
        << "Drag in wind frame [N], "
        << "Sideforce in wind frame [N], "
        << "Lift in wind frame [N], "
        << "Virutal control adaptive mu_x [N], "
        << "Virutal control adaptive mu_y [N], "
        << "Virutal control adaptive mu_z [N], "
        << "Virtual control in body x [N], "
        << "Virtual control in body y [N], "
        << "Virtual control in body z [N], "
        << "Desired phi [rad], "
        << "Desired theta [rad], "
        << "Desired psi [rad], "
        << "Desired phi dot [rad/s], "
        << "Desired theta dot [rad/s], "
        << "Desired psi dot [rad/s], "
        << "Desired phi ddot [rad/s^2], "
        << "Desired theta ddot [rad/s^2], "
        << "Desired psi ddot [rad/s^2], "
        << "Angular velocity reference x [rad/s], "
        << "Angular velocity reference y [rad/s], "
        << "Angular velocity reference z [rad/s], "
        << "Error in Euler phi [rad], "
        << "Error in Euler theta [rad], "
        << "Error in Euler psi [rad], "
        << "Error in Euler phi rate [rad/s], "
        << "Error in Euler theta rate [rad/s], "
        << "Error in Euler psi rate [rad/s], "
        << "Omega command x [rad/s], "
        << "Omega command y [rad/s], "
        << "Omega command z [rad/s], "
        << "Omega dot command x [rad/s], "
        << "Omega dot command y [rad/s], "
        << "Omega dot command z [rad/s], "
        << "tau x baseline [Nm], "
        << "tau y baseline [Nm], "
        << "tau z baseline [Nm], "
        << "tau x adaptive [Nm], "
        << "tau y adaptive [Nm], "
        << "tau z adaptive [Nm], "
        << "Control input u1 [N], "
        << "Control input u2 [Nm], "
        << "Control input u3 [Nm], "
        << "Control input u4 [Nm], "
        << "Thrust Motor 1 [N], "
        << "Thrust Motor 2 [N], "
        << "Thrust Motor 3 [N], "
        << "Thrust Motor 4 [N], "
        << "Thrust Motor 1 Normalized [N], "
        << "Thrust Motor 2 Normalized [N], "
        << "Thrust Motor 3 Normalized [N], "
        << "Thrust Motor 4 Normalized [N], "
        << "Aero moment x [Nm], "
        << "Aero moment y [Nm], "
        << "Aero moment z [Nm], "
        << "Integral Error in x [m], "
        << "Integral Error in y [m], "
        << "Integral Error in z [m], "
        << "Integral Error in wx [rad/s], "
        << "Integral Error in wy [rad/s], "
        << "Integral Error in wz [rad/s], ";     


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
        std::string gains_source_file = "./src/acsl_flight/params/control_algorithms/MRAC_PID/gains_MRAC_PID.json";
        std::stringstream gains_target_ss;
        gains_target_ss << flight_run_controller_specific_parameter_directory << "/gains_MRAC_PID.json" ;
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
void mrac_pid::logLogData() {
    // Log the data
    std::ostringstream oss;

    oss << ", "
        << cim.t << ", "
        << cim.x_tran_pos(0) << ", "
        << cim.x_tran_pos(1) << ", "
        << cim.x_tran_pos(2) << ", "
        << cim.x_tran_vel(0) << ", "
        << cim.x_tran_vel(1) << ", "
        << cim.x_tran_vel(2) << ", "
        << cim.vx_J << ", "
        << cim.vy_J << ", "
        << cim.vz_J << ", "
        << cim.eta_rot(0) << ", "
        << cim.eta_rot(1) << ", "
        << cim.eta_rot(2) << ", "
        << cim.omega_rot(0) << ", "
        << cim.omega_rot(1) << ", "
        << cim.omega_rot(2) << ", "
        << cim.phi_dot << ", "
        << cim.theta_dot << ", "
        << cim.psi_dot << ", "
        << cim.alpha << ", "
        << cim.alpha_up << ", "
        << cim.alpha_lw << ", "
        << cim.beta << ", "
        << cim.beta_lt << ", "
        << cim.beta_rt << ", "
        << cim.v_norm_sq << ", " 
        << cim.Cl_up << ", "
        << cim.Cl_lw << ", "
        << cim.Cl_lt << ", "
        << cim.Cl_rt << ", "
        << cim.Cd_up << ", "
        << cim.Cd_lw << ", "
        << cim.Cd_lt << ", "
        << cim.Cd_rt << ", "
        << cim.Cm_up << ", "
        << cim.Cm_lw << ", "
        << cim.Cm_lt << ", "
        << cim.Cm_rt << ", "
        << cim.r_user(0) << ", "
        << cim.r_user(1) << ", "
        << cim.r_user(2) << ", "
        << cim.r_dot_user(0) << ", "
        << cim.r_dot_user(1) << ", "
        << cim.r_dot_user(2) << ", "
        << cim.r_ddot_user(0) << ", "
        << cim.r_ddot_user(1) << ", "
        << cim.r_ddot_user(2) << ", "
        << cim.psi_user << ", "
        << cim.psi_user_dot << ", "
        << cim.psi_user_ddot << ", "
        << cim.e_tran_rho(0) << ", "
        << cim.e_tran_rho(1) << ", "
        << cim.e_tran_rho(2) << ", "
        << cim.rho_tran_ref(0) << ", "
        << cim.rho_tran_ref(1) << ", "
        << cim.rho_tran_ref(2) << ", "
        << cim.x_tran_ref(0) << ", "
        << cim.x_tran_ref(1) << ", "
        << cim.x_tran_ref(2) << ", "
        << cim.x_tran_ref(3) << ", "
        << cim.x_tran_ref(4) << ", "
        << cim.x_tran_ref(5) << ", "
        << cim.e_tran_pos(0) << ", "
        << cim.e_tran_pos(1) << ", "
        << cim.e_tran_pos(2) << ", "
        << cim.e_tran_vel(0) << ", "
        << cim.e_tran_vel(1) << ", "
        << cim.e_tran_vel(2) << ", "
        << cim.mu_tran_baseline(0) << ", "
        << cim.mu_tran_baseline(1) << ", "
        << cim.mu_tran_baseline(2) << ", "
        << cim.F_aero(0) << ", "
        << cim.F_aero(1) << ", "
        << cim.F_aero(2) << ", "
        << cim.mu_tran_adaptive(0) << ", "
        << cim.mu_tran_adaptive(1) << ", "
        << cim.mu_tran_adaptive(2) << ", "
        << cim.mu_tran_J(0) << ", "
        << cim.mu_tran_J(1) << ", "
        << cim.mu_tran_J(2) << ", "
        << cim.eta_rot_d(0) << ", "
        << cim.eta_rot_d(1) << ", "
        << cim.eta_rot_d(2) << ", "
        << cim.eta_rot_rate_d(0) << ", "
        << cim.eta_rot_rate_d(1) << ", "
        << cim.eta_rot_rate_d(2) << ", "
        << cim.eta_rot_acceleration_d(0) << ", "
        << cim.eta_rot_acceleration_d(1) << ", "
        << cim.eta_rot_acceleration_d(2) << ", "
        << cim.omega_rot_ref(0) << ", "
        << cim.omega_rot_ref(1) << ", "
        << cim.omega_rot_ref(2) << ", "
        << cim.e_eta(0) << ", "
        << cim.e_eta(1) << ", "
        << cim.e_eta(2) << ", "
        << cim.e_eta_rate(0) << ", "
        << cim.e_eta_rate(1) << ", "
        << cim.e_eta_rate(2) << ", "
        << cim.omega_rot_cmd(0) << ", "
        << cim.omega_rot_cmd(1) << ", "
        << cim.omega_rot_cmd(2) << ", "
        << cim.omega_rot_cmd_dot(0) << ", "
        << cim.omega_rot_cmd_dot(1) << ", "
        << cim.omega_rot_cmd_dot(2) << ", "
        << cim.tau_rot_baseline(0) << ", "
        << cim.tau_rot_baseline(1) << ", "
        << cim.tau_rot_baseline(2) << ", "
        << cim.tau_rot_adaptive(0) << ", "
        << cim.tau_rot_adaptive(1) << ", "
        << cim.tau_rot_adaptive(2) << ", "
        << cim.u(0) << ", "
        << cim.u(1) << ", "
        << cim.u(2) << ", "
        << cim.u(3) << ", "
        << cim.Thrust(0) << ", "
        << cim.Thrust(1) << ", "
        << cim.Thrust(2) << ", "
        << cim.Thrust(3) << ", "
        << control_input(0) << ", "
        << control_input(1) << ", "
        << control_input(2) << ", "
        << control_input(3) << ", "
        << cim.M_aero(0) << ", "
        << cim.M_aero(1) << ", "
        << cim.M_aero(2) << ", "
        << cim.e_tran_pos_I(0) << ", "
        << cim.e_tran_pos_I(1) << ", "
        << cim.e_tran_pos_I(2) << ", "
        << cim.e_omega_rot_I(0) << ", "
        << cim.e_omega_rot_I(1) << ", "
        << cim.e_omega_rot_I(2) << ", ";

    BOOST_LOG(logger_logdata) << oss.str();
}


void mrac_pid::compute_rotation_matrices(float phi, float theta, float psi)
{
    float cphi = cos(phi);
    float sphi = sin(phi);

    float ctheta = cos(theta);
    float stheta = sin(theta);

    float cpsi = cos(psi);
    float spsi = sin(phi);

    // Rotation matrix for inertial to body frame
    cim.R_I_J(0,0) = cpsi*ctheta;
    cim.R_I_J(0,1) = ctheta*spsi;
    cim.R_I_J(0,2) = -stheta;

    cim.R_I_J(1,0) = cpsi*sphi*stheta - cphi*spsi;
    cim.R_I_J(1,1) = cphi*cpsi + sphi*spsi*stheta;
    cim.R_I_J(1,2) = ctheta*sphi;

    cim.R_I_J(2,0) = sphi*spsi + cphi*cpsi*stheta;
    cim.R_I_J(2,1) = cphi*spsi*stheta - cpsi*sphi;
    cim.R_I_J(2,2) = cphi*ctheta;

    // Rotation matrix for body to inertial frame
    cim.R_J_I(0,0) = cpsi*ctheta;
    cim.R_J_I(0,1) = cpsi*sphi*stheta;
    cim.R_J_I(0,2) = sphi*spsi + cphi*cpsi*stheta;

    cim.R_J_I(1,0) = ctheta*spsi;
    cim.R_J_I(1,1) = cphi*cpsi + sphi*spsi*stheta;
    cim.R_J_I(1,2) = cphi*spsi*stheta - cpsi*sphi;

    cim.R_J_I(2,0) = -stheta;
    cim.R_J_I(2,1) = ctheta*sphi;
    cim.R_J_I(2,2) = cphi*ctheta;
}

void mrac_pid::compute_rotation_matrix_aero(float alpha, float beta)
{
    float calpha = cos(alpha);
    float salpha = sin(alpha);

    float cbeta = cos(beta);
    float sbeta = sin(beta);
    
    // Rotation matrix for wind to body frame
    cim.R_W_J(0,0) = -cbeta*salpha;
    cim.R_W_J(0,1) = salpha*sbeta;
    cim.R_W_J(0,2) = -calpha;

    cim.R_W_J(1,0) = sbeta;
    cim.R_W_J(1,1) = cbeta;
    cim.R_W_J(1,2) = 0;

    cim.R_W_J(2,0) = calpha*cbeta;
    cim.R_W_J(2,1) = -calpha*sbeta;
    cim.R_W_J(2,2) = -salpha;
}

void mrac_pid::compute_jacobians(float phi, float theta)
{
    float cphi = cos(phi);
    float sphi = sin(phi);

    float ctheta = cos(theta);
    float stheta = sin(theta);

    // Ensure pitch is not near +/- pi/2 to avoid division by zero
    if (fabs(ctheta) < 1e-6){throw std::invalid_argument("Pitch value results in div by 0.");}

    // Jacobian
    cim.Jacobain(0,0) = 1;
    cim.Jacobain(0,1) = 0;
    cim.Jacobain(0,2) = -stheta;

    cim.Jacobain(1,0) = 0;
    cim.Jacobain(1,1) = cphi;
    cim.Jacobain(1,2) = ctheta*sphi;

    cim.Jacobain(2,0) = 0;
    cim.Jacobain(2,1) = -sphi;
    cim.Jacobain(2,2) = ctheta*cphi;

    // Inverse Jacobian
    cim.Jacobain_inv(0,0) = 1;
    cim.Jacobain_inv(0,1) = (sphi*stheta)/ctheta;
    cim.Jacobain_inv(0,2) = (cphi*stheta)/ctheta;

    cim.Jacobain_inv(1,0) = 0;
    cim.Jacobain_inv(1,1) = cphi;
    cim.Jacobain_inv(1,2) = -sphi;

    cim.Jacobain_inv(2,0) = 0;
    cim.Jacobain_inv(2,1) = sphi/ctheta;
    cim.Jacobain_inv(2,2) = cphi/ctheta;
}

void mrac_pid::compute_jacobian_inv_d(float phi, float theta, float phi_dot, float theta_dot)
{
    float cphi = cos(phi);
    float sphi = sin(phi);

    float ctheta = cos(theta);
    float stheta = sin(theta);

    // First derivative of Inverse Jacobian
    cim.Jacobain_inv_dot(0,0) = 0;
    cim.Jacobain_inv_dot(0,1) = 0;
    cim.Jacobain_inv_dot(0,2) = -ctheta*theta_dot;

    cim.Jacobain_inv_dot(1,0) = 0;
    cim.Jacobain_inv_dot(1,1) = -sphi*phi_dot;
    cim.Jacobain_inv_dot(1,2) = cphi*ctheta*phi_dot - sphi*stheta*theta_dot;

    cim.Jacobain_inv_dot(1,0) = 0;
    cim.Jacobain_inv_dot(1,1) = -cphi*phi_dot;
    cim.Jacobain_inv_dot(1,2) = -ctheta*sphi*phi_dot - cphi*stheta*theta_dot;
}

void mrac_pid::compute_aero_angles(float u, float v, float w, float w_x, float w_y, float w_z)
{
    float c2 = -(w - LX*w_y);
    float c3 = -(w + LX*w_y);
    float c4 = sqrt(u * u + w * w);
    float c5 = sqrt( (u + LY*w_z)*(u + LY*w_z) + (w - LY*w_x)*(w - LY*w_x) );
    float c6 = sqrt( (u - LY*w_z)*(u - LY*w_z) + (w + LY*w_x)*(w + LY*w_x) );

    float n1 = sqrt(u*u + w*w);
    float n2 = sqrt(u*u + c2*c2);
    float n3 = sqrt(u*u + c3*c3);
    float n4 = sqrt(v*v + c4*c4);
    float n5 = sqrt(v*v + c5*c5);
    float n6 = sqrt(v*v + c6*c6);

    // Compute the angle of attack at the center of mass
    if(n1 <= 0.01) {cim.alpha = 0.0;} else { cim.alpha = atan2(u, -w);}

    // Compute the angle of attact of the upper wing
    if(n2 <= 0.01) {cim.alpha_up = 0.0;} else {cim.alpha_up = atan2(u, c2);}

    // Compute the angle of attack of the lower wing
    if(n3 <= 0.01) {cim.alpha_lw = 0.0;} else {cim.alpha_lw = atan2(u, c3);}

    // Compute the side slip angle at the center of mass
    if(n4 <= 0.01) {cim.beta = 0.0;} else {cim.beta = atan2(v, c4);}

    // Compute the side slip angle for the left stabilizer
    if(n5 <= 0.01) {cim.beta_lt = 0.0;} else {cim.beta_lt = atan2(v, c5);}

    // Compute the side slip angle for the right stabilizer
    if(n6 <= 0.01) {cim.beta_rt = 0.0;} else {cim.beta_rt = atan2(v, c6);}

}

float mrac_pid::compute_cl(float angle)
{
    Eigen::Matrix<float, 3, 1> Cl_alpha_coeff = Eigen::Matrix<float, 3, 1>::Zero();

    // Picking the Regime of lift w.r.t \alpha. This numbers were taken from XFOIL data of NACA 0012
	// at 10^6 Reynold's number.
	if ((angle >= -18*DEG2RAD) && (angle < -15*DEG2RAD)) 
	{
		Cl_alpha_coeff << -2.016727473, -0.040687912, 0.0;
	}
	else if ((angle >= -15*DEG2RAD) && (angle < -7*DEG2RAD)) 
	{
		Cl_alpha_coeff << -0.339043494, 0.073185027, 0.0;
	}
	else if ((angle >= -7*DEG2RAD) && (angle < 7*DEG2RAD)) 
	{
		Cl_alpha_coeff << 0.0, 0.113305266, 0.0;
	}
	else if ((angle >= 7*DEG2RAD) && (angle < 15*DEG2RAD)) 
	{
		Cl_alpha_coeff << 0.344930022, 0.073338904, 0.0;
	}
	else if ((angle >= 15*DEG2RAD) && (angle < 17*DEG2RAD)) 
	{
		Cl_alpha_coeff << 2.007250549, -0.39995604, 0.0;
	}
	else if ((angle >= 17*DEG2RAD) && (angle < 27*DEG2RAD)) 
	{
		Cl_alpha_coeff << 4.98, -0.378, 0.0087;
	}
	else if ((angle >= 27*DEG2RAD) && (angle < 95*DEG2RAD)) 
	{
		Cl_alpha_coeff << 0.43, 0.0303, -0.000382;
	}
	else if ((angle >= 95*DEG2RAD) && (angle < 155*DEG2RAD)) 
	{
		Cl_alpha_coeff << 8.91, -0.143, 0.000519;
	}
	else if ((angle >= 155*DEG2RAD) && (angle <= 180*DEG2RAD)) 
	{
		Cl_alpha_coeff << 139, -1.67, 0.00499;
	}
	else if ((angle >= -27*DEG2RAD) && (angle < -18*DEG2RAD))
	{
		Cl_alpha_coeff << -4.98, -0.378, -0.0087;
	}
	else if ((angle >= -95*DEG2RAD) && (angle < -27*DEG2RAD))
	{
		Cl_alpha_coeff << -0.43, 0.0303, 0.000382;
	}
	else if ((angle >= -155*DEG2RAD) && (angle < -95*DEG2RAD)) 
	{
		Cl_alpha_coeff << -8.91, -0.143, -0.000519;
	}
	else if ((angle >= -180*DEG2RAD) && (angle < -155*DEG2RAD)) 
	{
		Cl_alpha_coeff << -139, -1.67, -0.00499;
	}

    return (Cl_alpha_coeff(0) + Cl_alpha_coeff(1)*angle + Cl_alpha_coeff(2)*angle*angle);
}

float mrac_pid::compute_cd(float angle)
{

    Eigen::Matrix<float, 3, 1> Cd_alpha_coeff = Eigen::Matrix<float, 3, 1>::Zero();

    // Picking the Regime of lift w.r.t \alpha. This numbers were taken from XFOIL data of NACA 0012
	// at 10^6 Reynold's number.
	if ((angle >= -18*DEG2RAD) && (angle < 18*DEG2RAD))
	{
		Cd_alpha_coeff << 0.004705434, 0.0, 0.000199101;
	}
	else if ((angle >= 18*DEG2RAD) && (angle < 180*DEG2RAD))
	{
		Cd_alpha_coeff << -0.82, 0.0574, -0.000319;
	}
	else if ((angle >= -180*DEG2RAD) && (angle < -18*DEG2RAD))
	{
		Cd_alpha_coeff << -0.82, -0.0574, -0.000319;
	}

    return (Cd_alpha_coeff(0) + Cd_alpha_coeff(1)*angle + Cd_alpha_coeff(2)*angle*angle);
}

float mrac_pid::compute_cm(float angle)
{
     Eigen::Matrix<float, 2, 1> Cm_alpha_coeff = Eigen::Matrix<float, 2, 1>::Zero();

    // Picking the Regime of moment due to aerodynamic forces w.r.t \alpha. This numbers 
	// were taken from XFOIL data of NACA 0012 at 10^6 Reynold's number.
	if ((angle >= -18*DEG2RAD) && (angle < -15*DEG2RAD)) 
	{
		Cm_alpha_coeff << -0.154623077, -0.007923077;
	}
	else if ((angle >= -15*DEG2RAD) && (angle < -6.75*DEG2RAD)) 
	{
		Cm_alpha_coeff << 0.043910573, 0.004934576;
	}
	else if ((angle >= -6.75*DEG2RAD) && (angle < -4*DEG2RAD)) 
	{
		Cm_alpha_coeff << -0.029656624,-0.005647643;
	}
	else if ((angle >= -4*DEG2RAD) && (angle < 4*DEG2RAD)) 
	{
		Cm_alpha_coeff << 0.0, 0.001556935;
	}
	else if ((angle >= 4*DEG2RAD) && (angle < 7*DEG2RAD)) 
	{
		Cm_alpha_coeff << 0.027566825, -0.005293839;
	}
	else if ((angle >= 7*DEG2RAD) && (angle < 15*DEG2RAD)) 
	{
		Cm_alpha_coeff << -0.044215508, 0.004953476;
	}
	else if ((angle >= 15*DEG2RAD) && (angle < 18*DEG2RAD)) 
	{
		Cm_alpha_coeff << 0.168665618, -0.008760839;
	}
	else
	{
		Cm_alpha_coeff << -0.3, 0.0;
	}

    return (Cm_alpha_coeff(0) + Cm_alpha_coeff(1)*angle);
}

void mrac_pid::compute_aero_coefficients()
{
    cim.Cl_up = compute_cl(cim.alpha_up);
    cim.Cl_lw = compute_cl(cim.alpha_lw);
    cim.Cl_lt = compute_cl(cim.beta_lt);
    cim.Cl_rt = compute_cl(cim.beta_rt);

    cim.Cd_up = compute_cd(cim.alpha_up);
    cim.Cd_lw = compute_cd(cim.alpha_lw);
    cim.Cd_lt = compute_cd(cim.beta_lt);
    cim.Cd_rt = compute_cd(cim.beta_rt);

    cim.Cm_up = compute_cm(cim.alpha_up);
    cim.Cm_lw = compute_cm(cim.alpha_lw);
    cim.Cm_lt = compute_cm(cim.beta_lt);
    cim.Cm_rt = compute_cm(cim.beta_rt);
}

void mrac_pid::compute_aerodynamic_forces()
{
    float dynamic_pressure_wings = DYN_PRESS_COEFF_W*cim.v_norm_sq;
    float dynamic_pressure_stabs = DYN_PRESS_COEFF_S*cim.v_norm_sq;

    cim.F_aero(0) =  -1*(dynamic_pressure_wings*(cim.Cl_up + cim.Cl_lw));
    cim.F_aero(1) = -1*(dynamic_pressure_wings*(cim.Cd_up + cim.Cd_lw)
                        + dynamic_pressure_stabs*(cim.Cd_lt  +cim.Cd_rt));
    cim.F_aero(2) = -1*(dynamic_pressure_stabs*(cim.Cl_lt + cim.Cl_rt));

    cim.dyn_inv_a(0) = cim.F_aero(0);
    cim.dyn_inv_a(1) = cim.F_aero(1);
    cim.dyn_inv_a(1) = 0.0;
}

void mrac_pid::compute_aerodynamic_moments(float alpha, float beta)
{
    float dynamic_pressure_mom_wings = DYN_PRESS_COEFF_W*CHORD_W*cim.v_norm_sq;
    float dynamic_pressure_mom_stabs = DYN_PRESS_COEFF_S*CHORD_S*cim.v_norm_sq;

    float calpha = cos(alpha);
    float salpha = sin(alpha);

    float cbeta = cos(beta);
    float sbeta = sin(beta);

    cim.M_aero(0) = dynamic_pressure_mom_stabs*(cim.Cm_lt + cim.Cm_rt) 
                    - 2*LZ_S*(cim.F_aero(1)*cbeta + cim.F_aero(0)*sbeta);
    cim.M_aero(1) = dynamic_pressure_mom_wings*(cim.Cm_lw + cim.Cm_up)
                    - 2*LZ_S*(cim.F_aero(2)*calpha + cim.F_aero(0)*cbeta*salpha - cim.F_aero(1)*salpha*sbeta);

}

void mrac_pid::update(double time, 
                      double start_time,
                      double end_time,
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
    // 1. Compute the rotation matrices
    compute_rotation_matrices(roll, pitch, yaw);

    // 2. Compute the jacobian
    compute_jacobians(roll, pitch);

    // 3. Compute the angular rates from the angular velocities
    cim.phi_dot = cim.Jacobain_inv(0,0)*w_x + cim.Jacobain_inv(0,1)*w_y + cim.Jacobain_inv(0,2)*w_z;
    cim.theta_dot = cim.Jacobain_inv(1,0)*w_x + cim.Jacobain_inv(1,1)*w_y + cim.Jacobain_inv(1,2)*w_z;
    cim.psi_dot = cim.Jacobain_inv(2,0)*w_x + cim.Jacobain_inv(2,1)*w_y + cim.Jacobain_inv(2,2)*w_z;;

    // 4. Compute the first derivative of the inverse of Jacobian
    compute_jacobian_inv_d(roll, pitch, cim.phi_dot, cim.theta_dot);

    // 5. Compute the body velocities from the inertial velocities
    cim.vx_J = cim.R_I_J(0,0)*vx + cim.R_I_J(0,1)*vy + cim.R_I_J(0,2)*vz;
    cim.vy_J = cim.R_I_J(1,0)*vx + cim.R_I_J(1,1)*vy + cim.R_I_J(1,2)*vz;
    cim.vz_J = cim.R_I_J(2,0)*vx + cim.R_I_J(2,1)*vy + cim.R_I_J(2,2)*vz;

    // 6. Compute the square of the norm of velocity
    cim.v_norm_sq = fabs(cim.vx_J * cim.vx_J + cim.vy_J * cim.vy_J + cim.vz_J * cim.vz_J);

    // 7. Compute the aerodynamic angles
    compute_aero_angles(cim.vx_J, cim.vy_J, cim.vz_J, w_x, w_y, w_z);

    // 8. Compute the aerodynamic coefficeints
    compute_aero_coefficients();

    // 9. Assign all the state matrices ------------------------------------------
    // Assign the time
    cim.t = time;

    // Assign the Translational States 
    cim.x_tran_pos << x,y,z;
    cim.x_tran_vel << vx,vy,vz;

    // Assign the Rotational States
    cim.eta_rot << roll,pitch,yaw;
    cim.omega_rot << w_x,w_y,w_z;
    cim.eta_rot_rate << cim.phi_dot,
                        cim.theta_dot,
                        cim.psi_dot;

    // 10. Get the reference trajectory ------------------------------------------
    if (cim.t <= start_time)
    {
        cim.r_user << 0,0,0;
        cim.r_dot_user << 0,0,0;
        cim.r_ddot_user << 0,0,0;
        cim.psi_user = 0.0;
        cim.psi_user_dot = 0.0;
        cim.psi_user_ddot = 0.0;
    }
    else if (cim.t > start_time && cim.t <= start_time + 5)
    {
        cim.r_user << 0,0,-0.04*(cim.t - start_time)*(cim.t - start_time);
        cim.r_dot_user << 0,0,-0.08*(cim.t - start_time);
        cim.r_ddot_user << 0,0,-0.08;
        cim.psi_user = 0.0;
        cim.psi_user_dot = 0.0;
        cim.psi_user_ddot = 0.0;
    }
    else if (cim.t > start_time + 5 && cim.t <= start_time + 20)
    {
        cim.r_user << 0,0,-1;
        cim.r_dot_user << 0,0,0;
        cim.r_ddot_user << 0,0,0;
        cim.psi_user = 0.0;
        cim.psi_user_dot = 0.0;
        cim.psi_user_ddot = 0.0;
    }
    else if (cim.t > start_time + 20 && cim.t <= start_time + 30)
    {
        cim.r_user << 0,0, -1 + 0.01*(cim.t - start_time - 20)*(cim.t - start_time - 20);
        cim.r_dot_user << 0,0,0.02*(cim.t - start_time - 20);
        cim.r_ddot_user << 0,0,0.02;
        cim.psi_user = 0.0;
        cim.psi_user_dot = 0.0;
        cim.psi_user_ddot = 0.0;
    }
    else if (cim.t > start_time + 30 && cim.t <= start_time + 40)
    {
        cim.r_user << 0,0,0;
        cim.r_dot_user << 0,0,0;
        cim.r_ddot_user << 0,0,0;
        cim.psi_user = 0.0;
        cim.psi_user_dot = 0.0;
        cim.psi_user_ddot = 0.0;
    }
    else 
    {
        cim.r_user << 0,0,0;
        cim.r_dot_user << 0,0,0;
        cim.r_ddot_user << 0,0,0;
        cim.psi_user = 0.0;
        cim.psi_user_dot = 0.0;
        cim.psi_user_ddot = 0.0;
    }

    // 11. Assign the values from the integrator ---------------------------------
    assign_from_rk4();
}

void mrac_pid::assign_from_rk4()
{
    // Assign the variables from rk4
    // Integral error translational
    cim.e_tran_pos_I << y[0],
                        y[1],
                        y[2];

    // Integral error user and reference translatiaionl
    cim.e_tran_rho_I << y[3],
                        y[4],
                        y[5];

    // Translatiaionl Reference model
    cim.x_tran_ref << y[6],
                      y[7],
                      y[8],
                      y[9],
                      y[10],
                      y[11];

    // Translational Adaptive Gains
    cim.K_hat_tran << y[12], y[19], y[26],
                      y[13], y[20], y[27],
                      y[14], y[21], y[28],
                      y[15], y[22], y[29],
                      y[16], y[23], y[30],
                      y[17], y[24], y[31],
                      y[18], y[25], y[32];

    // States of rotational refrence filter
    cim.state_roll_d_filter << y[33],
                               y[34];

    cim.state_pitch_d_filter << y[35],
                                y[36];


    // Angular velocity reference model
    cim.omega_rot_ref << y[37],
                         y[38],
                         y[39];

    // Integral error in the angular velocities
    cim.e_omega_rot_I << y[40],
                         y[41],
                         y[42];

    // Translational Adaptive Gains
    cim.K_hat_rot << y[43], y[55], y[67],
                     y[44], y[56], y[68],
                     y[45], y[57], y[69],
                     y[46], y[58], y[70],
                     y[47], y[59], y[71],
                     y[48], y[60], y[72],
                     y[49], y[61], y[73],
                     y[50], y[62], y[74],
                     y[51], y[63], y[75],
                     y[52], y[64], y[76],
                     y[53], y[65], y[77],
                     y[54], y[66], y[78];
}

void mrac_pid::model(const rk4_array<float, 79> &y, rk4_array<float, 79> &dy, double t)
{
    //------------ Fill up the dy for integration  ------------//

    // Integral error translational
    dy[0] = cim.e_tran_pos(0);
    dy[1] = cim.e_tran_pos(1);
    dy[2] = cim.e_tran_pos(2);

    // Integral error user and reference translatiaionl
    dy[3] = cim.e_tran_rho(0);
    dy[4] = cim.e_tran_rho(1);
    dy[5] = cim.e_tran_rho(2);

    // Reference model
    dy[6] = cim.x_tran_ref_dot(0);
    dy[7] = cim.x_tran_ref_dot(1);
    dy[8] = cim.x_tran_ref_dot(2);
    dy[9] = cim.x_tran_ref_dot(3);
    dy[10] = cim.x_tran_ref_dot(4);
    dy[11] = cim.x_tran_ref_dot(5);

    // Translational Adaptive Gains
    dy[12] = cim.K_hat_tran_dot(0,0);
    dy[13] = cim.K_hat_tran_dot(1,0);
    dy[14] = cim.K_hat_tran_dot(2,0);
    dy[15] = cim.K_hat_tran_dot(3,0);
    dy[16] = cim.K_hat_tran_dot(4,0);
    dy[17] = cim.K_hat_tran_dot(5,0);
    dy[18] = cim.K_hat_tran_dot(6,0);

    dy[19] = cim.K_hat_tran_dot(0,1);
    dy[20] = cim.K_hat_tran_dot(1,1);
    dy[21] = cim.K_hat_tran_dot(2,1);
    dy[22] = cim.K_hat_tran_dot(3,1);
    dy[23] = cim.K_hat_tran_dot(4,1);
    dy[24] = cim.K_hat_tran_dot(5,1);
    dy[25] = cim.K_hat_tran_dot(6,1);

    dy[26] = cim.K_hat_tran_dot(0,2);
    dy[27] = cim.K_hat_tran_dot(1,2);
    dy[28] = cim.K_hat_tran_dot(2,2);
    dy[29] = cim.K_hat_tran_dot(3,2);
    dy[30] = cim.K_hat_tran_dot(4,2);
    dy[31] = cim.K_hat_tran_dot(5,2);
    dy[32] = cim.K_hat_tran_dot(6,2);

    dy[33] = cim.internal_state_roll_d_filter(0);
    dy[34] = cim.internal_state_roll_d_filter(1);

    dy[35] = cim.internal_state_pitch_d_filter(0);
    dy[36] = cim.internal_state_pitch_d_filter(1);

    dy[37] = cim.omega_rot_ref_dot(0);
    dy[38] = cim.omega_rot_ref_dot(1);
    dy[39] = cim.omega_rot_ref_dot(2);

    dy[40] = cim.e_omega_rot(0);
    dy[41] = cim.e_omega_rot(1);
    dy[42] = cim.e_omega_rot(2);

    dy[43] = cim.K_hat_rot_dot(0,0);
    dy[44] = cim.K_hat_rot_dot(1,0);
    dy[45] = cim.K_hat_rot_dot(2,0);
    dy[46] = cim.K_hat_rot_dot(3,0);
    dy[47] = cim.K_hat_rot_dot(4,0);
    dy[48] = cim.K_hat_rot_dot(5,0);
    dy[49] = cim.K_hat_rot_dot(6,0);
    dy[50] = cim.K_hat_rot_dot(7,0);
    dy[51] = cim.K_hat_rot_dot(8,0);
    dy[52] = cim.K_hat_rot_dot(9,0);
    dy[53] = cim.K_hat_rot_dot(10,0);
    dy[54] = cim.K_hat_rot_dot(11,0);
    
    dy[55] = cim.K_hat_rot_dot(0,1);
    dy[56] = cim.K_hat_rot_dot(1,1);
    dy[57] = cim.K_hat_rot_dot(2,1);
    dy[58] = cim.K_hat_rot_dot(3,1);
    dy[59] = cim.K_hat_rot_dot(4,1);
    dy[60] = cim.K_hat_rot_dot(5,1);
    dy[61] = cim.K_hat_rot_dot(6,1);
    dy[62] = cim.K_hat_rot_dot(7,1);
    dy[63] = cim.K_hat_rot_dot(8,1);
    dy[64] = cim.K_hat_rot_dot(9,1);
    dy[65] = cim.K_hat_rot_dot(10,1);
    dy[66] = cim.K_hat_rot_dot(11,1);
    
    dy[67] = cim.K_hat_rot_dot(0,2);
    dy[68] = cim.K_hat_rot_dot(1,2);
    dy[69] = cim.K_hat_rot_dot(2,2);
    dy[70] = cim.K_hat_rot_dot(3,2);
    dy[71] = cim.K_hat_rot_dot(4,2);
    dy[72] = cim.K_hat_rot_dot(5,2);
    dy[73] = cim.K_hat_rot_dot(6,2);
    dy[74] = cim.K_hat_rot_dot(7,2);
    dy[75] = cim.K_hat_rot_dot(8,2);
    dy[76] = cim.K_hat_rot_dot(9,2);
    dy[77] = cim.K_hat_rot_dot(10,2);
    dy[78] = cim.K_hat_rot_dot(11,2);
}


void mrac_pid::compute_phi_tran()
{
    float rs1 = 0;
    float rs2 = 0;
    float rs3 = 0;

    for (int j = 0; j < 3; ++j) {
        for (int i = 0; i < 3; ++i) {
            rs1 += cim.R_J_I(i,j)*cim.R_W_J(j,0);
            rs2 += cim.R_J_I(i,j)*cim.R_W_J(j,2);
            rs3 += cim.R_J_I(i,j)*cim.R_W_J(j,1);
        }
    }

    cim.phi_tran(0) = cim.v_norm_sq*(rs1);
    cim.phi_tran(1) = cim.v_norm_sq*(rs2);
    cim.phi_tran(2) = cim.v_norm_sq*(rs3);
    cim.phi_tran(3) = G;

}


void mrac_pid::compute_phi_rot(float alpha, float beta)
{
    float calpha = cos(alpha);
    float salpha = sin(alpha);

    float cbeta = cos(beta);
    float sbeta = sin(beta);

    cim.phi_rot(0) = cim.omega_rot(2)*cim.omega_rot(1);
    cim.phi_rot(1) = cim.omega_rot(2)*cim.omega_rot(0);
    cim.phi_rot(2) = cim.omega_rot(1)*cim.omega_rot(0);
    cim.phi_rot(3) = cim.v_norm_sq;
    cim.phi_rot(4) = cim.v_norm_sq*calpha;
    cim.phi_rot(5) = cim.v_norm_sq*sbeta;
    cim.phi_rot(6) = cim.v_norm_sq*cbeta;
    cim.phi_rot(7) = cim.v_norm_sq*salpha*sbeta;
    cim.phi_rot(8) = cim.v_norm_sq*salpha*cbeta;
}

void mrac_pid::compute_translational_control_in_I()
{ 
    // Compute the error between the reference model and the user command
    cim.e_tran_rho << cim.x_tran_pos_ref - cim.r_user;

    // Compute rho_tran_ref
    cim.rho_tran_ref << cip.Kp_tran*cim.r_user + cip.Kd_tran*cim.r_dot_user
                       -cip.Ki_tran*cim.e_tran_rho_I + cim.r_ddot_user;

    // Compute the reference model to be itegrated
    cim.x_tran_ref_dot << cip.A_tran_ref*cim.x_tran_ref + cip.B_tran_ref*cim.rho_tran_ref;

    // Compute the reference position and velocity
    cim.x_tran_pos_ref << cim.x_tran_ref(0,0),
                          cim.x_tran_ref(1,0),
                          cim.x_tran_ref(2,0);
    cim.x_tran_vel_ref << cim.x_tran_ref(3,0),
                          cim.x_tran_ref(4,0),
                          cim.x_tran_ref(5,0);

    // Compute the error in translational
    cim.e_tran_pos << cim.x_tran_pos - cim.x_tran_pos_ref;
    cim.e_tran_vel << cim.x_tran_vel - cim.x_tran_vel_ref;
    cim.e_tran << cim.e_tran_pos,
                  cim.e_tran_vel;

    // Compute the baseline control input
    cim.mu_tran_baseline << -cip.Kp_tran*cim.e_tran_pos - cip.Kd_tran*cim.e_tran_vel
                            -cip.Ki_tran*cim.e_tran_pos_I - cip.weight_vect
                            -cim.R_J_I*cim.R_W_J*cim.dyn_inv_a;
    
    // Compute the translational regressor vector
    compute_phi_tran();

    // Compute the adaptive state vector
    cim.pi_tran << cim.mu_tran_baseline,
                   -cim.phi_tran;

    // Compute the adaptive law
    cim.K_hat_tran_dot << -cip.Gamma_tran*cim.pi_tran*cim.e_tran.transpose()*cip.P_tran*cip.B_tran;  

    // Compute the adaptive control input
    cim.mu_tran_adaptive << cim.K_hat_tran.transpose()*cim.pi_tran;

    checkNaN(cim.mu_tran_baseline, "mu_tran_baseline");
    checkNaN(cim.mu_tran_adaptive, "mu_tran_adaptive");

    // Compute the translational control input in the inertial frame
    cim.mu_tran_I << cim.mu_tran_baseline + cim.mu_tran_adaptive;
}

void mrac_pid::compute_u1_eta_d()
{
    // Rotate the forces from I to J
    cim.mu_tran_J << cim.R_I_J*cim.mu_tran_I; 

    // Compute u1
    cim.u(0) = sqrt(cim.mu_tran_J(0)*cim.mu_tran_J(0) 
                    + cim.mu_tran_J(1)*cim.mu_tran_J(1) 
                    + cim.mu_tran_J(2)*cim.mu_tran_J(2) );

    float cpsiu = cos(cim.psi_user);
    float spsiu = sin(cim.psi_user);

    float phi_d = 0.0;
    float p1 = -( 1/cim.u(0) )*( cim.mu_tran_J(0)*spsiu - cim.mu_tran_J(1)*cpsiu );
    float p2 = sqrt(1 - p1*p1);
    phi_d = atan2(p1,p2);

    float theta_d = 0.0;
    float t1 = (-cim.mu_tran_J(0)*cpsiu - cim.mu_tran_J(1)*spsiu);
    float t2 = -cim.mu_tran_J(2);
    theta_d = atan2(t1,t2);

    // Compute the desired angles - WE always want 0 yaw, therefore 
    cim.eta_rot_d << phi_d,
                     theta_d,
                     cim.psi_user;


    // Compute the internal states of the filters
    cim.internal_state_roll_d_filter << cip.A_filter_roll_ref*cim.state_roll_d_filter 
                                      + cip.B_filter_roll_ref*cim.eta_rot_d(0);

    cim.internal_state_pitch_d_filter << cip.A_filter_pitch_ref*cim.state_pitch_d_filter
                                          + cip.B_filter_pitch_ref*cim.eta_rot_d(1);

    // Compute the desired euler rate
    cim.eta_rot_rate_d << cip.C_filter_roll_ref.transpose()*cim.state_roll_d_filter,
                          cip.C_filter_pitch_ref.transpose()*cim.state_pitch_d_filter,
                          cim.psi_user_dot;
    
    // Compute the desired euler acceleration
    cim.eta_rot_acceleration_d << cip.C_filter_roll_ref.transpose()*cim.internal_state_roll_d_filter,
                                  cip.C_filter_pitch_ref.transpose()*cim.internal_state_pitch_d_filter,
                                  cim.psi_user_ddot;
}

void mrac_pid::compute_rotational_control()
{
    // Compute error in angular velocity
    cim.e_omega_rot << cim.omega_rot - cim.omega_rot_ref;

    // Compute the error in Euler angles
    cim.e_eta(0) = cim.eta_rot(0) - cim.eta_rot_d(0);
    cim.e_eta(1) = cim.eta_rot(1) - cim.eta_rot_d(1);
    cim.e_eta(2) = std::fmod((cim.eta_rot(2) - cim.eta_rot_d(2) + PI), 2*PI) - PI;

    // Compute the error in Euler rates
    cim.e_eta_rate = cim.eta_rot_rate - cim.eta_rot_rate_d;

    // Compute omega_cmd
    cim.omega_rot_cmd << cim.Jacobain_inv*(-cip.Kp_rot*cim.e_eta + cim.eta_rot_rate_d);

    cim.omega_rot_cmd_dot << cim.Jacobain_inv_dot*(-cip.Kp_rot*cim.e_eta + cim.eta_rot_rate_d) 
                             + cim.Jacobain_inv*(-cip.Kp_rot*cim.e_eta_rate + cim.eta_rot_acceleration_d);

    // Compute the reference model
    cim.omega_rot_ref_dot << cip.A_rot_ref*cim.omega_rot_ref 
                             + cip.B_rot_ref*cip.Kp_rot*cim.omega_rot_cmd 
                             + cim.omega_rot_cmd_dot;

    // Compute the rotational control input Tau
    cim.tau_rot_baseline << -cip.I*( cip.Kp_rot*cim.e_omega_rot 
                                    + cip.Ki_rot*cim.e_omega_rot_I 
                                    - cim.omega_rot_ref_dot 
                                    - cim.M_aero ) + cim.omega_rot.cross(cip.I * cim.omega_rot); 

    // Compute the rotational regressor vector
    compute_phi_rot(cim.alpha, cim.beta);

    // Compute the adaptive state vector
    cim.pi_rot << cim.tau_rot_baseline,
                  -cim.phi_rot;

    // Compute the adaptive law
    cim.K_hat_rot_dot << -cip.Gamma_rot*cim.pi_rot*cim.e_omega_rot.transpose()*cip.P_rot*cip.B_rot;

    // Compute the adaptive control input
    cim.tau_rot_adaptive << cim.K_hat_rot.transpose()*cim.pi_rot;

    // Compute the rotational control input in the body frame
    cim.tau_rot << cim.tau_rot_baseline + cim.tau_rot_adaptive;

    // Assign the final control input
    cim.u(1) = cim.tau_rot(0);
    cim.u(2) = cim.tau_rot(1);
    cim.u(3) = cim.tau_rot(2);
    
}

float mrac_pid::normalize(float N)
{
    float N1 = 0.0;
    if (N >= MAX_THRUST) {N1 = MAX_THRUST;} 
    else if (N <= MIN_THRUST) {N1 = MIN_THRUST;}
    else {N1 = N;}    
    
    double output =  p0 + p1*N1 
                  + p2*std::pow(N1,2) 
                  + p3*std::pow(N1,3)
                  + p4*std::pow(N1,4) 
                  + p5*std::pow(N1,5) 
                  + p6*std::pow(N1,6) 
                  + p7*std::pow(N1,7);

    return (float) output;
}

void mrac_pid::compute_normalized_thrusts()
{
    cim.Thrust << cip.Mixer*cim.u;

    control_input(0) = normalize(cim.Thrust(0));
    control_input(1) = normalize(cim.Thrust(1));
    control_input(2) = normalize(cim.Thrust(2));
    control_input(3) = normalize(cim.Thrust(3));
}

void mrac_pid::debug2terminal()
{
    // Debug to screen
    std::cout << "alpha: " << cim.alpha 
              << ", alpha_up: " << cim.alpha_up 
              << ", alpha_lw: " << cim.alpha_lw 
              << ", beta: " << cim.beta 
              << ", beta_lt: " << cim.beta_lt 
              << ", beta_rt: " << cim.beta_rt << std::endl;

    std::cout << "D: " << cim.F_aero(0) 
              << ", S: " << cim.F_aero(1) 
              << ", L: " << cim.F_aero(2) << std::endl;

    std::cout << "u1: " << cim.u(0) 
              << ", u2: " << cim.u(1) 
              << ", u3: " << cim.u(2) 
              << ", u4: " << cim.u(3) << std::endl;
              
    std::cout << "t1(N): " << cim.Thrust(0) 
              << ", t2(N): " << cim.Thrust(1) 
              << ", t3(N): " << cim.Thrust(2) 
              << ", t4(N): " << cim.Thrust(3) << std::endl;


    std::cout << "omega_x_ref: " << cim.omega_rot_ref(0) 
              << ", omega_y_ref: " << cim.omega_rot_ref(1) 
              << ", omega_z_ref: " << cim.omega_rot_ref(1) << std::endl;

}

void mrac_pid::run(const double time_step_rk4_) {
    
    // Process the dynamics --------------------------------------------------------
    // 1. Compute the aerodynamic forces in the wind frame
    compute_aerodynamic_forces();

    // 2. Compute the translational control input
    compute_translational_control_in_I();

    // 3. Compute the thrust needed and the desired angles
    compute_u1_eta_d();

    // 4. Compute the aerodynamic moments in the body frame
    compute_aerodynamic_moments(cim.alpha, cim.beta);
   
    // 5. Compute the rotational control input
    compute_rotational_control();

    // 6. Compute the normalized thrust - Final Step
    compute_normalized_thrusts();

    // 7. Do the integration
    rk4.do_step(std::bind(&mrac_pid::model, this, _1, _2, _3), y, cim.t, time_step_rk4_);
    
    // 8. Log the Data after all the calculataions
    logLogData();

    // optional debug
    debug2terminal();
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