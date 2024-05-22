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
}

// Implementing virtual functions from controller_base
void mrac_pid::init(){
    // Implementation here
    y.fill(0.0);
    dy.fill(0.0);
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
        << "Beta right stabilizer [rad], ";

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

    oss << cim.t << ", "
        << cim.x_tran_p(0) << ", "
        << cim.x_tran_p(1) << ", "
        << cim.x_tran_p(2) << ", "
        << cim.x_tran_p(3) << ", "
        << cim.x_tran_p(4) << ", "
        << cim.x_tran_p(5) << ", "
        << cim.vx_J << ", "
        << cim.vy_J << ", "
        << cim.vz_J << ", "
        << cim.eta_rot_p(0) << ", "
        << cim.eta_rot_p(1) << ", "
        << cim.eta_rot_p(2) << ", "
        << cim.omega_rot_p(0) << ", "
        << cim.omega_rot_p(0) << ", "
        << cim.omega_rot_p(0) << ", "
        << cim.phi_dot << ", "
        << cim.theta_dot << ", "
        << cim.psi_dot << ", "
        << cim.alpha << ", "
        << cim.alpha_up << ", "
        << cim.alpha_lw << ", "
        << cim.beta << ", "
        << cim.beta_lt << ", "
        << cim.beta_rt << ", ";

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
    // Compute the angle of attack at the center of mass
    cim.alpha = atan2(u, -w);

    // Compute the angle of attact of the upper wing
    cim.alpha_up = atan2(u, -(w - LX*w_y));

    // Compute the angle of attack of the lower wing
    cim.alpha_lw = atan2(u, -(w + LX*w_y));

    // Compute the side slip angle at the center of mass
    cim.beta = atan2(v, sqrt(u * u + w * w));

    // Compute the side slip angle for the left stabilizer
    cim.beta_lt = atan2(v, sqrt( (u + LY*w_z)*(u + LY*w_z) + (w - LY*w_x)*(w - LY*w_x) ));

    // Compute the side slip angle for the right stabilizer
    cim.beta_rt = atan2(v, sqrt( (u - LY*w_z)*(w - LY*w_z) + (w + LY*w_x)*(w + LY*w_x) ));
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
                    - 2*LZ_S*(cim.F_aero(2)*cbeta + cim.F_aero(1)*sbeta);
    cim.M_aero(1) = dynamic_pressure_mom_wings*(cim.Cm_lw + cim.Cm_up)
                    - 2*LZ_S*(cim.F_aero(3)*calpha + cim.F_aero(1)*cbeta*salpha - cim.F_aero(2)*salpha*sbeta);

}

void mrac_pid::assign_from_rk4()
{

}

void mrac_pid::update(double time, 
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
    cim.x_tran_p << x,y,z,vx,vy,vz;

    // Assign the Rotational States
    cim.omega_rot_p << w_x, w_y, w_z;
    cim.eta_rot_p << roll, pitch, yaw; 

    // 10. Get the reference trajectory ------------------------------------------

    // 11. Assign the values from the integrator ---------------------------------
    assign_from_rk4();
}

void mrac_pid::model(const rk4_array<float, 20> &y, rk4_array<float, 20> &dy, double t)
{
    //------------ Fill up the dy for integration  ------------//

}

void mrac_pid::run(const double time_step_rk4_) {
    
    // Process the dynamics --------------------------------------------------------
    // 1. Compute the aerodynamic forces in the wind frame
    compute_aerodynamic_forces();

    // 2. Compute the translational control input

    // 3. Compute the thrust needed and the desired angles

    // 4. Compute the aerodynamic moments in the body frame
    compute_aerodynamic_moments(cim.alpha, cim.beta);
   
    // 5. Compute the rotational contorl input

    // 6. Compute the normalized thrust - Final Step

    // 7. Do the integration
    rk4.do_step(std::bind(&mrac_pid::model, this, _1, _2, _3), y, cim.t, time_step_rk4_);
    
    // 8. Log the Data after all the calculataions
    logLogData();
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