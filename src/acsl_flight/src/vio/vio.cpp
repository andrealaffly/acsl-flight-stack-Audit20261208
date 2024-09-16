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

/**********************************************************************************************************************  
 * Part of the code in this file leverages the following material.
 *
 * Referenced:  https://github.com/IntelRealSense/librealsense/blob/v2.53.1
 *              Copyright 2017 Intel Corporation.
 *            
 *              Licensed under the Apache License, Version 2.0 (the "License");
 *              you may not use this file except in compliance with the License.
 *              You may obtain a copy of the License at
 *               
 *                  http://www.apache.org/licenses/LICENSE-2.0
 *              
 *              Unless required by applicable law or agreed to in writing, software
 *              distributed under the License is distributed on an "AS IS" BASIS,
 *              WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 *              See the License for the specific language governing permissions and
 *              limitations under the License.
 **********************************************************************************************************************/

/***********************************************************************************************************************
 * File:        vio.cpp
 * Author:      Giri Mugundan Kumar
 * Date:        September 05, 2024
 * For info:    Andrea L'Afflitto 
 *              a.lafflitto@vt.edu
 * 
 * Description: Node definition for Intel Realsense T265 tracking camera as a lifecycle node.
 *              Writes messages to pixhawk mocap_odometry topic for EKF2 fusion.
 * 
 * GitHub:    https://github.com/andrealaffly/ACSL-flightstack-winged
 **********************************************************************************************************************/

#include "vio.hpp"

namespace lc = rclcpp_lifecycle;
using LNI = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface;
using lifecycle_msgs::msg::State;

// Namespace for the Intel Realsense T265 Cameras
namespace _t265_
{

// Written for tracking with stereo camera images and feature recognition
namespace _vio_
{
// Implementing virtual functions from Blackbox
void VioT265Node::logInitHeaders() {
	std::ostringstream oss;

	oss << ", "
			<< "Controller time [s], "
			<< "VIO Position x [m], "
			<< "VIO Position y [m], "
			<< "VIO Position z [m], "
			<< "VIO velocity x [m/s], "
			<< "VIO velocity y [m/s], "
			<< "VIO velocity z [m/s], "
			<< "VIO acceleration x [m/s^2], "
			<< "VIO acceleration y [m/s^2], "
			<< "VIO acceleration z [m/s^2], "
			<< "VIO Quaternion q0 [-], "
			<< "VIO Quaternion q1 [-], "
			<< "VIO Quaternion q2 [-], "
			<< "VIO Quaternion q3 [-], "
			<< "VIO Angular velocity x [rad/s], "
			<< "VIO Angular velocity y [rad/s], "
			<< "VIO Angular velocity z [rad/s], "
			<< "VIO Angular acceleration x [rad/s], "
			<< "VIO Angular acceleration y [rad/s], "
			<< "VIO Angular acceleration z [rad/s], "
			<< "VIO pose confidence level [-], "
			<< "VIO map confidence level [-], ";

	BOOST_LOG(logger_viodata) << oss.str();
}

// Implementing virtual functions from Blackbox
bool VioT265Node::logInitLogging() {
	try {
		// Get the current time and date
		auto now = std::chrono::system_clock::now();
		std::time_t now_c = std::chrono::system_clock::to_time_t(now);

		// Get the current date in the desired format
		std::stringstream date_ss;
		date_ss << std::put_time(std::localtime(&now_c), "%Y_%m_%d");   // Current date
		std::string current_date = date_ss.str();

		// Create the directory path for the logs
		std::string log_directory = "./src/acsl_flight/flight_log/" + std::string(platform_of_choice) 
                                + "/" + current_date;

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

		// Generate the log file name		
		std::stringstream log_ss;
		log_ss << flight_run_log_directory << "/vio_log" << ".log";
		std::string vio_log_filename = log_ss.str();

		// Add the "Tag" attribute with a constant value of "LogDataTag" to the logger
		logger_viodata.add_attribute("Tag", attrs::constant< std::string >("VioTag"));

		// Define a synchronous sink wiht a text ostream backend
		typedef sinks::synchronous_sink<sinks::text_ostream_backend> text_sink;
		boost::shared_ptr<text_sink> vio_sink = boost::make_shared<text_sink>();

		// Add a stream to the backend (in this case, a file stream)
		vio_sink->locked_backend()->add_stream(boost::make_shared<std::ofstream>(vio_log_filename));

		// Set the formatter for the sink
		vio_sink->set_formatter(
			expr::stream
			<< "[" << expr::format_date_time<boost::posix_time::ptime>("TimeStamp", "%Y-%m-%d %H:%M:%S.%f") << "] " // Format date and time
          << "[" << expr::attr<boost::log::attributes::current_thread_id::value_type>("ThreadID") << "] " // Current thread ID
          << "[" << expr::attr<std::string>("Tag") << "] " // Tag attribute value
          << "[" << expr::attr<boost::log::attributes::current_process_id::value_type>("ProcessID") << "] " // Current process ID
          << "[" << expr::attr<unsigned int>("LineID") << "] " // Line ID
          << expr::smessage // Log message
        );

		// Add the sink to the logging core
		logging::core::get()->add_sink(vio_sink);

		// Set a filter for the sink
		vio_sink->set_filter(expr::has_attr("Tag") && expr::attr<std::string>("Tag") == "VioTag");

		logging::add_common_attributes(); // Add attributes like timestamp

		// Initilaize the logging headers
		logInitHeaders();

		// Return true if all successful
		return true;
	} catch (const std::filesystem::filesystem_error& e) {
			FLIGHTSTACK_ERROR("Filesystem error:", e.what());
	} catch (const std::exception& e) {
			FLIGHTSTACK_ERROR("Exeption: ", e.what());
	}

	return false; // IF there are errors
}

// Implementing virtual function from Blackbox
void VioT265Node::logLogData() {
	// Log the data
	std::ostringstream oss;

	oss << ", "
			<< vio_im.control_time << ", "
			<< vio_im.x << ", "
			<< vio_im.y << ", "
			<< vio_im.z << ", "
			<< vio_im.vx << ", "
			<< vio_im.vy << ", "
			<< vio_im.vz << ", "
			<< vio_im.ax << ", "
			<< vio_im.ay << ", "
			<< vio_im.az << ", "
			<< vio_im.q0 << ", "
			<< vio_im.q1 << ", "
			<< vio_im.q2 << ", "
			<< vio_im.q3 << ", "
			<< vio_im.rollspeed << ", "
			<< vio_im.pitchspeed << ", "
			<< vio_im.yawspeed << ", "
			<< vio_im.rollacceleration << ", "
			<< vio_im.pitchacceleration << ", "
			<< vio_im.yawacceleration << ", "
			<< vio_im.tracker_conf << ", "
			<< vio_im.mapper_conf << ", ";

	BOOST_LOG(logger_viodata) << oss.str();
}

/// \brief Constructor which accepts pointers for the vio node
/// \param[in] pointer to vehicle states in flight_bridge
VioT265Node::VioT265Node(vehicle_states* d)
: lc::LifecycleNode("vio_node"),
	vehicle_ptr(d)
{
	// Initialize the logging
	if(logInitLogging()) {RCLCPP_INFO(this->get_logger(), "VIO LOGGER CREATED");};	
}

/// \brief Get the parameters for the serial number of the T265 in use
char* VioT265Node::return_serial()
{

	// Assign the serial number to an internal member
	t265_serial = SERIAL_NUMBER;

	// Reutrn the serial number
	return const_cast<char*>(t265_serial.c_str());
}

/// \brief Destructor - management at quit time
VioT265Node::~VioT265Node()
{
	// Try shutting down the stream
	try 
	{
			pipeline.stop();				// Stop the pipline and release the resources

			// Inform that the device piepline is setup
			RCLCPP_INFO(this->get_logger(), "STOPPED T265 PIPELINE - %s", return_serial());
	}
	catch (const rs2::error& e)
	{
			// Catch RealSense-specific errors
			RCLCPP_ERROR(this->get_logger(), "Failed to configure T265: %s", e.what());
			RCLCPP_ERROR(this->get_logger(), "Error occurred in function: %s", e.get_failed_function().c_str());
			RCLCPP_ERROR(this->get_logger(), "Error occurred with arguments: %s", e.get_failed_args().c_str());
	}
	catch (const std::exception& e)
	{
			// Catch other exceptions
			RCLCPP_ERROR(this->get_logger(), "An unexpected error occurred: %s", e.what());
	}
}

/// \brief Callback from transition to "configuring" state.
/// \param[in] state The current state that the node is in.
LNI::CallbackReturn VioT265Node::on_configure(const lc::State & state)
{
	(void)state;

	vio_publisher_ = this->create_publisher<px4_msgs::msg::VehicleOdometry>(
		"/fmu/in/vehicle_visual_odometry", rclcpp::QoS(100));


	// Setup the pipeline for the T265 ----------------------------------
	rs2::config cfg_t265;																				// Setup the configuration for the camera

	// Try configuring the camera
	try
	{
		cfg_t265.enable_device(return_serial());										// Enable the device
		cfg_t265.enable_stream(RS2_STREAM_POSE,RS2_FORMAT_6DOF);		// Enable the streaming of data
		cfg_t265.disable_stream(RS2_STREAM_FISHEYE, CAMERA_ONE);		// Disable the fisheye stream	1
		cfg_t265.disable_stream(RS2_STREAM_FISHEYE, CAMERA_TWO);		// Disable the fisheye stream 2

		RCLCPP_INFO(this->get_logger(), "CONFIGURED DEVICE - %s", return_serial());
	}
	catch (const rs2::error& e)
	{
			// Catch RealSense-specific errors
			RCLCPP_ERROR(this->get_logger(), "Failed to configure T265: %s", e.what());
			RCLCPP_ERROR(this->get_logger(), "Error occurred in function: %s", e.get_failed_function().c_str());
			RCLCPP_ERROR(this->get_logger(), "Error occurred with arguments: %s", e.get_failed_args().c_str());

			// Return error
			return LNI::CallbackReturn::ERROR;
	}
	catch (const std::exception& e)
	{
			// Catch other exceptions
			RCLCPP_ERROR(this->get_logger(), "An unexpected error occurred: %s", e.what());

			// Return error
			return LNI::CallbackReturn::ERROR;
	}

	// Try setting up the callback lamba
	try
	{
		auto callback_set = set_callback();

		if (callback_set) {
    // If the callback was successfully set, log the success message
				RCLCPP_INFO(this->get_logger(), "CALLBACK FOR T265 SETUP");
		} else {
				// If the callback setup failed, log an error and throw an exception
				RCLCPP_ERROR(this->get_logger(), "CALLBACK FOR T265 FAILED");
				throw std::runtime_error("Callback setup failed.");
		}
	}
	catch (const rs2::error& e)
	{
			// Catch RealSense-specific errors
			RCLCPP_ERROR(this->get_logger(), "Failed to configure T265: %s", e.what());
			RCLCPP_ERROR(this->get_logger(), "Error occurred in function: %s", e.get_failed_function().c_str());
			RCLCPP_ERROR(this->get_logger(), "Error occurred with arguments: %s", e.get_failed_args().c_str());

			// Return error
			return LNI::CallbackReturn::ERROR;
	}
	catch (const std::exception& e)
	{
			// Catch other exceptions
			RCLCPP_ERROR(this->get_logger(), "An unexpected error occurred: %s", e.what());

			// Return error
			return LNI::CallbackReturn::ERROR;
	}
	
	
	// Try strating the pipeline
	try
	{
		profiles = pipeline.start(cfg_t265, callback);														// Start the pipeline

		// Inform that the device piepline is setup
		RCLCPP_INFO(this->get_logger(), "STARTED T265 PIPELINE - %s", return_serial());

		// Get the streams
		for (auto p : profiles.get_streams()) 
		{
			// Inform the streams that are available in the pipeline
			RCLCPP_INFO(this->get_logger(), "STREAMING T265 - [%s]", p.stream_name().c_str());
		}

		// Return success for the node
		return LNI::CallbackReturn::SUCCESS;
	}
	catch (const rs2::error& e)
	{
			// Catch RealSense-specific errors
			RCLCPP_ERROR(this->get_logger(), "Failed to configure T265: %s", e.what());
			RCLCPP_ERROR(this->get_logger(), "Error occurred in function: %s", e.get_failed_function().c_str());
			RCLCPP_ERROR(this->get_logger(), "Error occurred with arguments: %s", e.get_failed_args().c_str());

			// Return error
			return LNI::CallbackReturn::ERROR;
	}
	catch (const std::exception& e)
	{
			// Catch other exceptions
			RCLCPP_ERROR(this->get_logger(), "An unexpected error occurred: %s", e.what());

			// Return error
			return LNI::CallbackReturn::ERROR;
	}
}

/// \brief Callback from transition to "activating" state.
/// \param[in] state The current state that the node is in.
LNI::CallbackReturn VioT265Node::on_activate(const lc::State & state)
{
  (void)state;
  vio_publisher_->on_activate();
  RCLCPP_DEBUG(this->get_logger(), "VIO node activated.");
  return LNI::CallbackReturn::SUCCESS;
}


/// \brief Callback from transition to "deactivating" state.
/// \param[in] state The current state that the node is in.
LNI::CallbackReturn VioT265Node::on_deactivate(const lc::State & state)
{
  (void)state;
  vio_publisher_->on_deactivate();
  RCLCPP_DEBUG(this->get_logger(), "VIO node deactivated.");
  return LNI::CallbackReturn::SUCCESS;
}


/// \brief Callback from transition to "unconfigured" state.
/// \param[in] state The current state that the node is in.
LNI::CallbackReturn VioT265Node::on_cleanup(const lc::State & state)
{
  (void)state;	
  vio_publisher_.reset();
  RCLCPP_DEBUG(this->get_logger(), "VIO node cleaned up.");
  return LNI::CallbackReturn::SUCCESS;
}

/// \brief Callback from transition to "shutdown" state.
/// \param[in] state The current state that the node is in.
LNI::CallbackReturn VioT265Node::on_shutdown(const lc::State & state)
{
  (void)state;
  RCLCPP_DEBUG(this->get_logger(), "VIO node shutting down.");
	return LNI::CallbackReturn::SUCCESS;
}

/// \brief Debugger function to output the mocap data.
void VioT265Node::debugVioData2screen()
{
	// Output any parsed data
}

/// \brief Function to setup the callback for the frames from the T265
bool VioT265Node::set_callback()
{
    // Try setting up the callback for the frames
    try
    {
			// Lambda Function implementation
			callback = [&](const rs2::frame& frame)
			{   
					// Check if the frame is a pose frame
					if (frame.is<rs2::pose_frame>()) {
							// Pass it onto the process and publish function
							process_and_publish(frame.as<rs2::pose_frame>());
					}
			};

			return true;  // Successful callback setup
    }
    catch(const std::exception& e)
    {
        FLIGHTSTACK_ERROR("Error settup up callback:", e.what());
        return false;  // Return false if an exception occurs
    }
}

/// \brief Funtion to process and publish the pose data for fustion to the Pixhawk
void VioT265Node::process_and_publish(const rs2::pose_frame & pose)
{
	rs2_pose data = pose.get_pose_data();
	
}


}	// namespace _vio_
}	// namespace _t265_