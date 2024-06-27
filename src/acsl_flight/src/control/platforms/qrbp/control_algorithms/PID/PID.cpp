/**************************************************************************
 * File:        PID.cpp
 * Author:      girimugundankumar
 * Email:       girimugundan@vt.edu
 * Date:        May 14, 2024
 * 
 * Description: PID for the QRBP. Inherts the virtual class Blackbox for
 *              logging and the the virtual class controller_base for the
 *              basic functionality that is to be used for all control 
 *              algorithms.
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

#include "PID.hpp"

namespace _qrbp_{
namespace _pid_{

// Constructor
pid::pid() {
    
    // Reading in the parameters
    read_params("./src/acsl_flight/params/control_algorithms/PID/gains_PID.json");

    // Initial Conditions
    init();

    // Initilize the logging from blackbox class.
    if(logInitLogging()) {std::cout << "pid Logger Created" << std::endl;};
    
}

// Destructor
pid::~pid() {
    // Destructor implementation
}

// Implementing virtual functions from controller_base
void pid::read_params(const std::string& jsonFile) {
    // Implementation here
    
    std::ifstream file(jsonFile);
	nlohmann::json j;
	file >> j;

    cip.Kp_tran = jsonToMatrix<double, 3, 3>(j["KP_translational"]);
    cip.Ki_tran = jsonToMatrix<double, 3, 3>(j["KI_translational"]);
    cip.Kd_tran = jsonToMatrix<double, 3, 3>(j["KD_translational"]);
    
    cip.Kp_rot = jsonToMatrix<double, 3, 3>(j["KP_rotational"]);
    cip.Ki_rot = jsonToMatrix<double, 3, 3>(j["KI_rotational"]);
    cip.Kd_rot = jsonToMatrix<double, 3, 3>(j["KD_rotational"]);

}

// Implementing virtual functions from controller_base
void pid::init(){
    // Implementation here
    y.fill(0.0);
    dy.fill(0.0);

    // Map the boost array to the Eigen Matrices
    // Create Eigen Maps to directly map segments of y to the matrices in csm
    // Eigen::Map<Eigen::Matrix<double, 3, 1>>(csm.e_tran_pos_I.data()) = 
    // Eigen::Map<Eigen::Matrix<double, 3, 1>>(y.data());
    
    // Eigen::Map<Eigen::Matrix<double, 2, 1>>(csm.state_roll_d_filter.data()) = 
    // Eigen::Map<Eigen::Matrix<double, 2, 1>>(y.data() + 3);

    // Eigen::Map<Eigen::Matrix<double, 2, 1>>(csm.state_pitch_d_filter.data()) = 
    // Eigen::Map<Eigen::Matrix<double, 2, 1>>(y.data() + 5);

    // Eigen::Map<Eigen::Matrix<double, 3, 1>>(csm.e_eta_I.data()) = 
    // Eigen::Map<Eigen::Matrix<double, 3, 1>>(y.data() + 7);
    // int index = 0;
    // assignElementsToMembers(csm.e_tran_pos_I, y, index);
    // assignElementsToMembers(csm.state_roll_d_filter, y, index);
    // assignElementsToMembers(csm.state_pitch_d_filter, y, index);
    // assignElementsToMembers(csm.e_eta_I, y, index);
}

// Implementing virtual functions from Blackbox
void pid::logInitHeaders() {
    std::ostringstream oss;

    oss << ", "
        << "Controller Time [s], "
        << "Algorithm Execution Time [us], "
        << "Position x [m], "
        << "Position y [m], "
        << "Position z [m], "
        << "Velocity x [m/s], "
        << "Velocity y [m/s], "
        << "Velocity z [m/s], "
        << "Phi [rad], "
        << "Theta [rad], "
        << "Psi [rad], "
        << "Phi rate [rad/s], "
        << "Theta rate [rad/s], "
        << "Psi rate [rad/s], "
        << "User Position x [m], "
        << "User Position y [m], "
        << "User Position z [m], "
        << "User Velocity x [m], "
        << "User Velocity y [m], "
        << "User Velocity z [m], "
        << "Desired Phi [rad], "
        << "Desired Theta [rad], "
        << "Desired Psi [rad], "
        << "Deisred Phi rate [rad/s], "
        << "Deisred Theta rate [rad/s], "
        << "Deisred Psi rate [rad/s], "
        << "Error in x [m], "
        << "Error in y [m], "
        << "Error in z [m], "
        << "Integral Error in x [m], "
        << "Integral Error in y [m], "
        << "Integral Error in z [m], "
        << "Error in vx [m/s], "
        << "Error in vy [m/s], "
        << "Error in vz [m/s], "
        << "Error in Phi [rad], "
        << "Error in Theta [rad], "
        << "Error in Psi [rad], "
        << "Integral Error in Phi [rad], "
        << "Integral Error in Theta [rad], "
        << "Integral Error in Psi [rad], "
        << "Error in Phi rate [rad/s], "
        << "Error in Theta rete [rad/s], "
        << "Error in Psi rate [rad/s], "
        << "Virtual Mu x I [N], "
        << "Virtual Mu y I [N], "
        << "Virtual Mu z I [N], "
        << "Virtual Mu x J [N], "
        << "Virtual Mu y J [N], "
        << "Virtual Mu z J [N], "
        << "u1 [N], "
        << "u2 [Nm], "
        << "u3 [Nm], "
        << "u4 [Nm], "
        << "Thrust Motor 1 [N], "
        << "Thrust Motor 2 [N], "
        << "Thrust Motor 3 [N], "
        << "Thrust Motor 4 [N], "
        << "Normalized Thrust Motor 1 [-], "
        << "Normalized Thrust Motor 2 [-], "
        << "Normalized Thrust Motor 3 [-], "
        << "Normalized Thrust Motor 4 [-], "
        ;     


    BOOST_LOG(logger_logdata) << oss.str();
}

// Implementing virtual functions from Blackbox
bool pid::logInitLogging() {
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
        std::string flight_run_controller_specific_directory = flight_run_log_directory + "/" + "PID";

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
        std::string gains_source_file = "./src/acsl_flight/params/control_algorithms/PID/gains_PID.json";
        std::stringstream gains_target_ss;
        gains_target_ss << flight_run_controller_specific_parameter_directory << "/gains_PID.json" ;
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
void pid::logLogData() {
    // Log the data
    std::ostringstream oss;

    oss << ", "
        << cim.t << ", "
        << cim.alg_duration << ", "
        << cim.x_tran_pos(0) << ", "
        << cim.x_tran_pos(1) << ", "
        << cim.x_tran_pos(2) << ", "
        << cim.x_tran_vel(0) << ", "
        << cim.x_tran_vel(1) << ", "
        << cim.x_tran_vel(2) << ", "
        << cim.eta_rot(0) << ", "
        << cim.eta_rot(1) << ", "
        << cim.eta_rot(2) << ", "
        << cim.eta_rot_rate(0) << ", "
        << cim.eta_rot_rate(1) << ", "
        << cim.eta_rot_rate(2) << ", "
        << cim.r_user(0) << ", "
        << cim.r_user(1) << ", "
        << cim.r_user(2) << ", "
        << cim.r_dot_user(0) << ", "
        << cim.r_dot_user(1) << ", "
        << cim.r_dot_user(2) << ", "
        << cim.eta_rot_d(0) << ", "
        << cim.eta_rot_d(1) << ", "
        << cim.eta_rot_d(2) << ", "
        << cim.eta_rot_rate_d(0) << ", "
        << cim.eta_rot_rate_d(1) << ", "
        << cim.eta_rot_rate_d(2) << ", "
        << cim.e_tran_pos(0) << ", "
        << cim.e_tran_pos(1) << ", "
        << cim.e_tran_pos(2) << ", "
        << csm.e_tran_pos_I(0) << ", "
        << csm.e_tran_pos_I(1) << ", "
        << csm.e_tran_pos_I(2) << ", "
        << cim.e_tran_vel(0) << ", "
        << cim.e_tran_vel(1) << ", "
        << cim.e_tran_vel(2) << ", "
        << cim.e_eta(0) << ", "
        << cim.e_eta(1) << ", "
        << cim.e_eta(2) << ", "
        << csm.e_eta_I(0) << ", "
        << csm.e_eta_I(1) << ", "
        << csm.e_eta_I(2) << ", "
        << cim.e_eta_rate(0) << ", "
        << cim.e_eta_rate(1) << ", "
        << cim.e_eta_rate(2) << ", "
        << cim.mu_tran_I(0) << ", "
        << cim.mu_tran_I(1) << ", "
        << cim.mu_tran_I(2) << ", "
        << cim.mu_tran_J(0) << ", "
        << cim.mu_tran_J(1) << ", "
        << cim.mu_tran_J(2) << ", "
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
        ;

    BOOST_LOG(logger_logdata) << oss.str();
}


// double pid::compute_cl(double angle)
// {
//     Eigen::Matrix<double, 3, 1> Cl_alpha_coeff = Eigen::Matrix<double, 3, 1>::Zero();

//     // Picking the Regime of lift w.r.t \alpha. This numbers were taken from XFOIL data of NACA 0012
// 	// at 10^6 Reynold's number.
// 	if ((angle >= -18*DEG2RAD) && (angle < -15*DEG2RAD)) 
// 	{
// 		Cl_alpha_coeff << -2.016727473, -0.040687912, 0.0;
// 	}
// 	else if ((angle >= -15*DEG2RAD) && (angle < -7*DEG2RAD)) 
// 	{
// 		Cl_alpha_coeff << -0.339043494, 0.073185027, 0.0;
// 	}
// 	else if ((angle >= -7*DEG2RAD) && (angle < 7*DEG2RAD)) 
// 	{
// 		Cl_alpha_coeff << 0.0, 0.113305266, 0.0;
// 	}
// 	else if ((angle >= 7*DEG2RAD) && (angle < 15*DEG2RAD)) 
// 	{
// 		Cl_alpha_coeff << 0.344930022, 0.073338904, 0.0;
// 	}
// 	else if ((angle >= 15*DEG2RAD) && (angle < 17*DEG2RAD)) 
// 	{
// 		Cl_alpha_coeff << 2.007250549, -0.39995604, 0.0;
// 	}
// 	else if ((angle >= 17*DEG2RAD) && (angle < 27*DEG2RAD)) 
// 	{
// 		Cl_alpha_coeff << 4.98, -0.378, 0.0087;
// 	}
// 	else if ((angle >= 27*DEG2RAD) && (angle < 95*DEG2RAD)) 
// 	{
// 		Cl_alpha_coeff << 0.43, 0.0303, -0.000382;
// 	}
// 	else if ((angle >= 95*DEG2RAD) && (angle < 155*DEG2RAD)) 
// 	{
// 		Cl_alpha_coeff << 8.91, -0.143, 0.000519;
// 	}
// 	else if ((angle >= 155*DEG2RAD) && (angle <= 180*DEG2RAD)) 
// 	{
// 		Cl_alpha_coeff << 139, -1.67, 0.00499;
// 	}
// 	else if ((angle >= -27*DEG2RAD) && (angle < -18*DEG2RAD))
// 	{
// 		Cl_alpha_coeff << -4.98, -0.378, -0.0087;
// 	}
// 	else if ((angle >= -95*DEG2RAD) && (angle < -27*DEG2RAD))
// 	{
// 		Cl_alpha_coeff << -0.43, 0.0303, 0.000382;
// 	}
// 	else if ((angle >= -155*DEG2RAD) && (angle < -95*DEG2RAD)) 
// 	{
// 		Cl_alpha_coeff << -8.91, -0.143, -0.000519;
// 	}
// 	else if ((angle >= -180*DEG2RAD) && (angle < -155*DEG2RAD)) 
// 	{
// 		Cl_alpha_coeff << -139, -1.67, -0.00499;
// 	}

//     return (Cl_alpha_coeff(0) + Cl_alpha_coeff(1)*angle + Cl_alpha_coeff(2)*angle*angle);
// }

// double pid::compute_cd(double angle)
// {

//     Eigen::Matrix<double, 3, 1> Cd_alpha_coeff = Eigen::Matrix<double, 3, 1>::Zero();

//     // Picking the Regime of lift w.r.t \alpha. This numbers were taken from XFOIL data of NACA 0012
// 	// at 10^6 Reynold's number.
// 	if ((angle >= -18*DEG2RAD) && (angle < 18*DEG2RAD))
// 	{
// 		Cd_alpha_coeff << 0.004705434, 0.0, 0.000199101;
// 	}
// 	else if ((angle >= 18*DEG2RAD) && (angle < 180*DEG2RAD))
// 	{
// 		Cd_alpha_coeff << -0.82, 0.0574, -0.000319;
// 	}
// 	else if ((angle >= -180*DEG2RAD) && (angle < -18*DEG2RAD))
// 	{
// 		Cd_alpha_coeff << -0.82, -0.0574, -0.000319;
// 	}

//     return (Cd_alpha_coeff(0) + Cd_alpha_coeff(1)*angle + Cd_alpha_coeff(2)*angle*angle);
// }

// double pid::compute_cm(double angle)
// {
//     Eigen::Matrix<double, 2, 1> Cm_alpha_coeff = Eigen::Matrix<double, 2, 1>::Zero();

//     // Picking the Regime of moment due to aerodynamic forces w.r.t \alpha. This numbers 
// 	// were taken from XFOIL data of NACA 0012 at 10^6 Reynold's number.
// 	if ((angle >= -18*DEG2RAD) && (angle < -15*DEG2RAD)) 
// 	{
// 		Cm_alpha_coeff << -0.154623077, -0.007923077;
// 	}
// 	else if ((angle >= -15*DEG2RAD) && (angle < -6.75*DEG2RAD)) 
// 	{
// 		Cm_alpha_coeff << 0.043910573, 0.004934576;
// 	}
// 	else if ((angle >= -6.75*DEG2RAD) && (angle < -4*DEG2RAD)) 
// 	{
// 		Cm_alpha_coeff << -0.029656624,-0.005647643;
// 	}
// 	else if ((angle >= -4*DEG2RAD) && (angle < 4*DEG2RAD)) 
// 	{
// 		Cm_alpha_coeff << 0.0, 0.001556935;
// 	}
// 	else if ((angle >= 4*DEG2RAD) && (angle < 7*DEG2RAD)) 
// 	{
// 		Cm_alpha_coeff << 0.027566825, -0.005293839;
// 	}
// 	else if ((angle >= 7*DEG2RAD) && (angle < 15*DEG2RAD)) 
// 	{
// 		Cm_alpha_coeff << -0.044215508, 0.004953476;
// 	}
// 	else if ((angle >= 15*DEG2RAD) && (angle < 18*DEG2RAD)) 
// 	{
// 		Cm_alpha_coeff << 0.168665618, -0.008760839;
// 	}
// 	else
// 	{
// 		Cm_alpha_coeff << -0.3, 0.0;
// 	}

//     return (Cm_alpha_coeff(0) + Cm_alpha_coeff(1)*angle);
// }

// void pid::compute_aero_coefficients()
// {
//     cim.aero.Cl_up = compute_cl(cim.aero.alpha_up);
//     cim.aero.Cl_lw = compute_cl(cim.aero.alpha_lw);
//     cim.aero.Cl_lt = compute_cl(cim.aero.beta_lt);
//     cim.aero.Cl_rt = compute_cl(cim.aero.beta_rt);

//     cim.aero.Cd_up = compute_cd(cim.aero.alpha_up);
//     cim.aero.Cd_lw = compute_cd(cim.aero.alpha_lw);
//     cim.aero.Cd_lt = compute_cd(cim.aero.beta_lt);
//     cim.aero.Cd_rt = compute_cd(cim.aero.beta_rt);

//     cim.aero.Cm_up = compute_cm(cim.aero.alpha_up);
//     cim.aero.Cm_lw = compute_cm(cim.aero.alpha_lw);
//     cim.aero.Cm_lt = compute_cm(cim.aero.beta_lt);
//     cim.aero.Cm_rt = compute_cm(cim.aero.beta_rt);
// }

// void pid::compute_aerodynamic_forces()
// {
//     double dynamic_pressure_wings = DYN_PRESS_COEFF_W*cim.aero.v_norm_sq;
//     double dynamic_pressure_stabs = DYN_PRESS_COEFF_S*cim.aero.v_norm_sq;

//     cim.aero.F_aero(0) =  -1*(dynamic_pressure_wings*(cim.aero.Cl_up + cim.aero.Cl_lw));
//     cim.aero.F_aero(1) = -1*(dynamic_pressure_wings*(cim.aero.Cd_up + cim.aero.Cd_lw)
//                         + dynamic_pressure_stabs*(cim.aero.Cd_lt  +cim.aero.Cd_rt));
//     cim.aero.F_aero(2) = -1*(dynamic_pressure_stabs*(cim.aero.Cl_lt + cim.aero.Cl_rt));

//     cim.aero.dyn_inv_a(0) = cim.aero.F_aero(0);
//     cim.aero.dyn_inv_a(1) = cim.aero.F_aero(1);
//     cim.aero.dyn_inv_a(1) = 0.0;
// }

// void pid::compute_aerodynamic_moments(double alpha, double beta)
// {
//     double dynamic_pressure_mom_wings = DYN_PRESS_COEFF_W*CHORD_W*cim.aero.v_norm_sq;
//     double dynamic_pressure_mom_stabs = DYN_PRESS_COEFF_S*CHORD_S*cim.aero.v_norm_sq;

//     double calpha = cos(alpha);
//     double salpha = sin(alpha);

//     double cbeta = cos(beta);
//     double sbeta = sin(beta);

//     cim.aero.M_aero(0) = dynamic_pressure_mom_stabs*(cim.aero.Cm_lt + cim.aero.Cm_rt) 
//                     - 2*LZ_S*(cim.aero.F_aero(1)*cbeta + cim.aero.F_aero(0)*sbeta);
//     cim.aero.M_aero(1) = dynamic_pressure_mom_wings*(cim.aero.Cm_lw + cim.aero.Cm_up)
//                     - 2*LZ_S*(cim.aero.F_aero(2)*calpha + cim.aero.F_aero(0)*cbeta*salpha 
//                     - cim.aero.F_aero(1)*salpha*sbeta);

// }

void pid::update(double time, 
                 double start_time,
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
                 double w_z)                                           
{                                           
    // 1. Compute the rotation matrices
    cim.R_J_I = rotationMatrix321LocalToGlobal(roll, pitch, yaw);
    cim.R_I_J = rotationMatrix321GlobalToLocal(roll, pitch, yaw);

    // 2. Compute the jacobian    
    cim.Jacobian_inv = jacobianMatrixInverse(roll, pitch);

    // 3. Compute the angular rates from the angular velocities
    cim.omega_rot << w_x, w_y, w_z;
    cim.eta_rot = cim.R_J_I*cim.omega_rot;
    
    // 4. Compute the body velocities from the inertial velocities

    // 6. Compute the square of the norm of velocity

    // 7. Compute the aerodynamic angles

    // 8. Compute the aerodynamic coefficeints

    // 9. Assign all the state matrices ------------------------------------------
    // Assign the time
    cim.t = time;

    // Assign the Translational States 
    cim.x_tran_pos << x,y,z;
    cim.x_tran_vel << vx,vy,vz;

    // Assign the Rotational States
    cim.eta_rot << roll,pitch,yaw;
    
    cim.q.w() = q0;
    cim.q.z() = q1;
    cim.q.y() = q2;
    cim.q.z() = q3;
    
    // 10. Get the reference trajectory ------------------------------------------
    if (cim.t <= start_time)
    {
        cim.r_user << 0.0,0.0,0.0;
        cim.r_dot_user << 0.0,0.0,0.0;
        cim.r_ddot_user << 0.0,0.0,0.0;
    }
    else if (cim.t > start_time && cim.t <= start_time + 5)
    {
        cim.r_user << 0.0,0.0,-0.04*(cim.t - start_time)*(cim.t - start_time);
        cim.r_dot_user << 0.0,0.0,-0.08*(cim.t - start_time);
        cim.r_ddot_user << 0.0,0.0,-0.08;
    }
    else if (cim.t > start_time + 5 && cim.t <= start_time + 20)
    {
        cim.r_user << 0.0,0.0,-1.0;
        cim.r_dot_user << 0.0,0.0,0.0;
        cim.r_ddot_user << 0.0,0.0,0.0;
    }
    else if (cim.t > start_time + 20 && cim.t <= start_time + 30)
    {
        cim.r_user << 0.0,0.0, -1.0 + 0.01*(cim.t - start_time - 20)*(cim.t - start_time - 20);
        cim.r_dot_user << 0.0,0.0,0.02*(cim.t - start_time - 20);
        cim.r_ddot_user << 0.0,0.0,0.02;
    }
    else if (cim.t > start_time + 30 && cim.t <= end_time)
    {
        cim.r_user << 0.0,0.0,0.0;
        cim.r_dot_user << 0.0,0.0,0.0;
        cim.r_ddot_user << 0.0,0.0,0.0;
    }
    else 
    {
        cim.r_user << 0.0,0.0,0.0;
        cim.r_dot_user << 0.0,0.0,0.0;
        cim.r_ddot_user << 0.0,0.0,0.0;
    }
    

    // 11. Assign the values from the integrator ---------------------------------
    assign_from_rk4();
}

void pid::assign_from_rk4()
{
    // csm.e_tran_pos_I << y[0],y[1],y[2];

    // csm.state_roll_d_filter << y[3], y[4];

    // csm.state_pitch_d_filter << y[5], y[6];

    // csm.e_eta_I << y[7], y[8], y[9];

    int index = 0;
    assignElementsToMembers(csm.e_tran_pos_I, y, index);
    assignElementsToMembers(csm.state_roll_d_filter, y, index);
    assignElementsToMembers(csm.state_pitch_d_filter, y, index);
    assignElementsToMembers(csm.e_eta_I, y, index);
}

void pid::model([[maybe_unused]] const rk4_array<double, 10> &y, rk4_array<double, 10> &dy, [[maybe_unused]] const double t)
{
    //------------ Fill up the dy for integration  ------------//
    // dy[0] = cim.e_tran_pos(0);
    // dy[1] = cim.e_tran_pos(1);
    // dy[2] = cim.e_tran_pos(2);

    // dy[3] = cim.internal_state_roll_d_filter(0);
    // dy[4] = cim.internal_state_roll_d_filter(1);

    // dy[5] = cim.internal_state_pitch_d_filter(0);
    // dy[6] = cim.internal_state_pitch_d_filter(1);

    // dy[7] = cim.e_eta(0);
    // dy[8] = cim.e_eta(1);
    // dy[9] = cim.e_eta(2);    

    int index = 0;
    assignElementsToDxdt(cim.e_tran_pos, dy, index);
    assignElementsToDxdt(cim.internal_state_roll_d_filter, dy, index);
    assignElementsToDxdt(cim.internal_state_pitch_d_filter, dy, index);
    assignElementsToDxdt(cim.e_eta, dy, index);
}





void pid::compute_translational_control_in_I()
{ 
    // Compute the error in the states
    cim.e_tran_pos << cim.x_tran_pos - cim.r_user;
    cim.e_tran_vel << cim.x_tran_vel - cim.r_dot_user;

    // Compute the baseline control input
    cim.mu_tran_baseline << MASS*( - cip.Kp_tran * cim.e_tran_pos 
                                   - cip.Kd_tran * cim.e_tran_vel
                                   - cip.Ki_tran * csm.e_tran_pos_I
                                   + cim.r_ddot_user );

    // Compute with the dynamic inversion
    cim.mu_tran_I << cim.mu_tran_baseline - weight_vect;
}

void pid::compute_u1_eta_d()
{
    // Compute the virtual forces in J
    cim.mu_tran_J << cim.R_I_J * cim.mu_tran_I;

    // Compute u1 - Total Thrust
    cim.u(0) = sqrt( pow(cim.mu_tran_J(0), 2)
                    + pow(cim.mu_tran_J(1), 2)
                    + pow(cim.mu_tran_J(2), 2)
                    );

    // Set the desired yaw, yaw rate and yaw acceleration
    cim.eta_rot_d(2) = 0.0;
    cim.eta_rot_rate_d(2) = 0.0;
    cim.eta_rot_acceleration_d(2) = 0.0;

    // Compute the desired roll
    double r1 = cim.mu_tran_J(1) / cim.u(0);
    cim.eta_rot_d(0) = atan2(r1, sqrt(1 - pow(r1,2)));

    // Compute the desired pitch
    cim.eta_rot_d(1) = atan2( -cim.mu_tran_J(0), -cim.mu_tran_J(2) );

    // Compute the internal state
    cim.internal_state_roll_d_filter << A_filter_roll_ref * csm.state_roll_d_filter
                                      + B_filter_roll_ref * cim.eta_rot_d(0);

    cim.internal_state_pitch_d_filter << A_filter_pitch_ref * csm.state_pitch_d_filter
                                       + B_filter_pitch_ref * cim.eta_rot_d(1);

    // Compute the desired pitch and roll rates
    cim.eta_rot_rate_d(0) = C_filter_roll_ref * csm.state_roll_d_filter;    
    cim.eta_rot_rate_d(1) = C_filter_pitch_ref * csm.state_pitch_d_filter;

    // Compute the desired pitch and roll acceleration
    cim.eta_rot_acceleration_d(0) = C_filter_roll_ref * cim.internal_state_roll_d_filter;
    cim.eta_rot_acceleration_d(1) = C_filter_pitch_ref * cim.internal_state_pitch_d_filter;


}

void pid::compute_rotational_control()
{
    // Compute the error in the rotational states
    cim.e_eta << cim.eta_rot - cim.eta_rot_d;
    cim.e_eta_rate << cim.eta_rot_rate - cim.eta_rot_rate_d;

    // Compute the baseline control input
    cim.tau_rot_baseline << inertia_matrix * ( - cip.Kp_rot * cim.e_eta 
                                               - cip.Kd_rot * cim.e_eta_rate
                                               - cip.Ki_rot * csm.e_eta_I
                                               + cim.eta_rot_acceleration_d   
                                             );

    // Compute with dynamic inversion
    cim.tau_rot << cim.tau_rot_baseline + cim.omega_rot.cross(inertia_matrix * cim.omega_rot);

    // Assign the control inputs
    cim.u(1) = cim.tau_rot(0);
    cim.u(2) = cim.tau_rot(1);
    cim.u(3) = cim.tau_rot(2);

}

void pid::compute_normalized_thrusts()
{
    // Compute the individual thrusts in Newtons
    cim.Thrust << mixer_matrix_qrbp * cim.u;

    // Saturate each element of the Thrust vector between MIN_THRUST and MAX_THRUST
    cim.Sat_Thrust(0) = std::min(std::max(cim.Thrust(0), MIN_THRUST), MAX_THRUST);
    cim.Sat_Thrust(1) = std::min(std::max(cim.Thrust(1), MIN_THRUST), MAX_THRUST);
    cim.Sat_Thrust(2) = std::min(std::max(cim.Thrust(2), MIN_THRUST), MAX_THRUST);
    cim.Sat_Thrust(3) = std::min(std::max(cim.Thrust(3), MIN_THRUST), MAX_THRUST);

    // Compute the final control inputs
    control_input(0) = evaluatePolynomial(thrust_polynomial_coeff_qrbp, cim.Sat_Thrust(0));
    control_input(1) = evaluatePolynomial(thrust_polynomial_coeff_qrbp, cim.Sat_Thrust(1));
    control_input(2) = evaluatePolynomial(thrust_polynomial_coeff_qrbp, cim.Sat_Thrust(2));
    control_input(3) = evaluatePolynomial(thrust_polynomial_coeff_qrbp, cim.Sat_Thrust(3));
}

void pid::debug2terminal()
{
    // for(int i = 0; i < 10; i ++)
    // {
    //     std::cout << "y(" << i << "): " << y[i]  << std::endl;
    // }

    // std::cout << "e_tran_pos_I: " << csm.e_tran_pos_I << std::endl;
    // std::cout << "state_roll_d_filter: " << csm.state_roll_d_filter << std::endl;
    // std::cout << "state_pitch_d_filter: " << csm.state_pitch_d_filter << std::endl;
    // std::cout << "e_eta_I: " << csm.e_eta_I << std::endl;

    // for(int i = 0; i < 10; i ++)
    // {
    //     std::cout << "dy(" << i << "): " << dy[i]  << std::endl;
    // }   

    std::cout << "Execution Time: " << cim.alg_duration << std::endl; 
    
}

void pid::run(const double time_step_rk4_) {
    
    // Capture the time before the execution of the controller
    cim.alg_start_time = std::chrono::high_resolution_clock::now();

    // Process the dynamics --------------------------------------------------------
    // 1. Compute the aerodynamic forces in the wind frame

    // 2. Compute the translational control input
    compute_translational_control_in_I();

    // 3. Compute the thrust needed and the desired angles
    compute_u1_eta_d();

    // 4. Compute the aerodynamic moments in the body frame
   
    // 5. Compute the rotational control input
    compute_rotational_control();

    // 6. Compute the normalized thrust - Final Step
    compute_normalized_thrusts();

    // 7. Do the integration
    rk4.do_step(boost::bind(&pid::model, this, bph::_1, bph::_2, bph::_3),
                y, cim.t, time_step_rk4_);
    
    // Capture the time after the execution of the controller
    cim.alg_end_time = std::chrono::high_resolution_clock::now();
    
    // Calculate the duration of the execution 
    cim.alg_duration = std::chrono::duration_cast<std::chrono::microseconds>(
                            cim.alg_end_time - cim.alg_start_time).count();

    // 8. Log the Data after all the calculataions
    logLogData();

    // optional debug
    debug2terminal();
}

// Implementing getter functions from controller_base
float pid::get_t1() const {
    return control_input(0);
}

float pid::get_t2() const {
    return control_input(1);
}

float pid::get_t3() const {
    return control_input(2);
}

float pid::get_t4() const {
    return control_input(3);
}

float pid::get_t5() const {
    return control_input(4);
}

float pid::get_t6() const {
    return control_input(5);
}

float pid::get_t7() const {
    return control_input(6);
}

float pid::get_t8() const {
    return control_input(7);
}



} // namespace _pid_
} // namespace _qrbp_