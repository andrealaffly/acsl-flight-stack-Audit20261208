/**************************************************************************
 * File:        control.cpp
 * Author:      girimugundankumar
 * Email:       girimugundan@vt.edu
 * Date:        April 12, 2024
 * 
 * Description: Contorl node definition. Runs all the control algorithms.
 * 
 * GitHub:      https://github.com/girimugundankumar/acsl-flight-stack.git
 **************************************************************************/

#include "control.hpp"

namespace _control_
{
    /***********************************************************************************************/
    /*                                  NODE CONSTRUCTOR                                           */
    /***********************************************************************************************/
    controlNode::controlNode(vehicle_states* d)
    : rclcpp::Node("control_node"), vehicle_ptr(d)
    {
        /// Set offboard flag to 0;
        offboard_flag_ = 0; 
        
        using std::placeholders::_1;
        
        /// Declare the parameter for the control period in nanoseconds
        // -> TODO: Make it a readable from JSON file.  
        // this->declare_parameter<double>("control_period", CONTROL_RATE);
        // std::chrono::milliseconds control_period = 
        //  _flight_bridge_::get_millis_from_secs_parameter(this, "control_period");

        /// Create the timer for the controller and declare it to run at the CONTROL_RATE 
        /// specified in the control.hpp file.
        // -> Bind it to the run function
        control_timer_ = this->create_wall_timer(10ms, std::bind(&controlNode::run, this));

        /// Creation of the actuator motors publisher
        publisher_actuator_motors_ = create_publisher<px4_msgs::msg::ActuatorMotors>(
            "/fmu/in/actuator_motors",
            rclcpp::SensorDataQoS());

        /// Creation of the vehicle command publisher
        publisher_vehicle_command_ = create_publisher<px4_msgs::msg::VehicleCommand>(
            "/fmu/in/vehicle_command",
            rclcpp::ServicesQoS());

        /// Creation of the offboard control mode publisher
        publisher_offboard_control_mode_ = create_publisher<px4_msgs::msg::OffboardControlMode>(
            "/fmu/in/offboard_control_mode",
            rclcpp::ServicesQoS());


        /// Get the initial time stamp after the setup is done for more accuracy
        timestamp_initial_ = this->get_clock()->now().seconds(); 
        
        /// Print that control node started at initial timestamp
         RCLCPP_INFO(this->get_logger(), "Control Node Started at ROS2 Node time: %lu", timestamp_initial_.load());
    }

    /***********************************************************************************************/
    /*                                  HELPER FUNCTIONS                                           */
    /***********************************************************************************************/
    /// Getter for timestamp_initial
    const std::atomic<uint64_t>& controlNode::getInitialTimestamp() const {
        return timestamp_initial_;
    }

    /// Funtion that updates the current timewhen called.
    void controlNode::updateCurrentTime(){
        time_current_ = this->get_clock()->now().seconds() - timestamp_initial_;
    }

    void controlNode::publish_vehicle_command(uint16_t command, float param1, float param2)
    {
        /// Construct the message
        px4_msgs::msg::VehicleCommand msg{};

        // -> Package the vehicle command 
        // -> defines for this are found in control.hpp
        msg.param1 = param1;
        msg.param2 = param2;
        msg.command = command;
        msg.target_system = TARGET_SYSTEM;
        msg.target_component = TARGET_COMPONENT;
        msg.source_system = SOURCE_SYSTEM;
        msg.source_component = SOURCE_COMPONENT;
        msg.from_external = FROM_EXTERNAL_BOOL;
        msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;

        // -> Publish the message
        publisher_vehicle_command_->publish(msg);
    }

    /// Function to arm the vehicle
    void controlNode::arm()
    {
        publish_vehicle_command(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, ARM_ACSL_VEH);

        RCLCPP_INFO(this->get_logger(), "Arm command sent");
    }

    /// Function to disarm the vehicle
    void controlNode::disarm()
    {
        publish_vehicle_command(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, DISARM_ACSL_VEH);

        RCLCPP_INFO(this->get_logger(), "Disarm command send");
    }

    /// Function to publish offboard control mode
    void controlNode::publish_offboard_control_mode()
    {
        /// Construct the message
        px4_msgs::msg::OffboardControlMode msg{};

        // -> Package the offboard control mode
        // -> defines for this are found in control.hpp
        msg.position = OFFBOARD_POS_CTRL_BOOL;
        msg.velocity = OFFBOARD_VEL_CTRL_BOOL;
        msg.acceleration = OFFBOARD_ACCEL_CTRL_BOOL;
        msg.attitude = OFFBOARD_ATT_CTRL_BOOL;
        msg.body_rate = OFFBOARD_BODY_RATE_CTRL_BOOL;
        msg.thrust_and_torque = OFFBOARD_THRST_TRQ_CTRL_BOOL;
        msg.direct_actuator = OFFBOARD_DIRECT_ACT_CTRL_BOOL;
        msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;

        // -> publish the message
        publisher_offboard_control_mode_->publish(msg);
    }

    /// Function to publish motor thrust commands
    // -> TODO: make it publish actual commands
    void controlNode::publish_actuator_motors()
    {
        /// Construct the message
        px4_msgs::msg::ActuatorMotors msg{};
        
        // -> Package the message
        msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;        
        msg.control[0] = 0.5;
        msg.control[1] = 0.5;
        msg.control[2] = 0.5;
        msg.control[3] = 0.5;
        msg.control[4] = 0.0;
        msg.control[5] = 0.0;
        msg.control[6] = 0.0;
        msg.control[7] = 0.0;        
        msg.reversible_flags = 0;
        
        // -> publish the message   
        publisher_actuator_motors_->publish(msg);
    }

    /// Function to print the vehicle states values to the screen
    void controlNode::debug2screen()
    {
        std::cout << "\n\n";
        std::cout << "OUTPUT SAVED DATA"   << std::endl;
        std::cout << "======================="   << std::endl;
        std::cout << "time:" << time_current_ << std::endl;
        std::cout << "x: " << this->vehicle_ptr->get_x()  << std::endl;
        std::cout << "y: " << this->vehicle_ptr->get_y()  << std::endl;
        std::cout << "z: " << this->vehicle_ptr->get_z()  << std::endl;
        std::cout << "q0: " << this->vehicle_ptr->get_q0()  << std::endl;
        std::cout << "q1: " << this->vehicle_ptr->get_q1()  << std::endl;
        std::cout << "q2: " << this->vehicle_ptr->get_q2()  << std::endl;
        std::cout << "q3: " << this->vehicle_ptr->get_q3()  << std::endl;
        std::cout << "vx: " << this->vehicle_ptr->get_vx() << std::endl;
        std::cout << "vy: " << this->vehicle_ptr->get_vy() << std::endl;
        std::cout << "vz: " << this->vehicle_ptr->get_vy() << std::endl;						
        std::cout << "rollspeed: " << this->vehicle_ptr->get_rollspeed() << std::endl;
        std::cout << "pitchspeed: " << this->vehicle_ptr->get_pitchspeed() << std::endl;
        std::cout << "yawspeed: " << this->vehicle_ptr->get_yawspeed() << std::endl;
        std::cout << "Euler roll" << this->vehicle_ptr->get_roll() << std::endl; 
        std::cout << "Euler pitch" << this->vehicle_ptr->get_pitch() << std::endl;
        std::cout << "Euler yaw" << this->vehicle_ptr->get_yaw() << std::endl;
    }

    /***********************************************************************************************/
    /*                                  MAIN CONTROL LOOP                                          */
    /***********************************************************************************************/
    /// Definition of the run loop
    void controlNode::run()
    {
        /// Update the current time at the beginning of every loop
        updateCurrentTime();

        // Debug to screen function
        debug2screen();

        /// Arm after 0.5 s once the controlNode starts
        if (time_current_ > 0.5 && offboard_flag_ == 0) {
            /// Change to Offboard mode
            this->publish_vehicle_command(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 
                                                    ENABLE_CUSTOM_MODE, CUSTOM_MAIN_MODE_OFFBOARD);

            // Arm the vehicle
            this->arm();

            offboard_flag_ = 1;            
        }

        /// TODO: Pick the controll algorithm. GETTER FUNCTIONS FOR THE CONTROL ALGORITHM

        // offboard_control_mode needs to be paired with actuator_motors commands
        publish_offboard_control_mode();
        publish_actuator_motors();

        // Disarm after the exeperiment is over. TODO: Pick experiment time from the JSON
        if (time_current_ > 10 && offboard_flag_ == 1){
            this->disarm();

            offboard_flag_ = 2;
        }


    }

}   // namespace _control_