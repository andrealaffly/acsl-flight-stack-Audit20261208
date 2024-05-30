/**************************************************************************
 * File:        flight_params.hpp
 * Author:      girimugundankumar
 * Email:       girimugundan@vt.edu
 * Date:        April 30, 2024
 * 
 * Description: Header file for the main flight parameters that will be
 *              used for the entire controller.
 * 
 * GitHub:      https://github.com/girimugundankumar/acsl-flight-stack.git
 **************************************************************************/
#ifndef FLIGHT_PARAMS_HPP_
#define FLIGHT_PARAMS_HPP_

#include <string>
#include <fstream>
#include "nlohmann/json.hpp"  // For parsing json for the flight parameters

using json = nlohmann::json;

// If you are adding more parameters to your flight in /src/acsl_flight/params/flight_params.json,
// please include it here and modify as needed in the flight_main.cpp/hpp.
struct flight_params {
    // 1. Flight Arm time
    double arm_time;

    // 2. Minimum thrust to motors after arm
    double min_thrust_after_arm;

    // 3. Flight Start time
    double start_time;

    // 4. Flight End time
    double end_time;

    // 5. Type of State Estimation
    bool mocap;

    // 6. Type of Controller used in flight
    int controller;

    // 7. Controller rate - Specified as per loop run value in ms.
    int controller_rate;
};

namespace _flight_params_
{
// Class for handling flight parameters
class FlightConfigReader {
public:
    // Constructor
    FlightConfigReader() {}

    // Method to read flight parameters from a JSON file
    flight_params readFlightConfig(const std::string& jsonFile);
};

}   // namespace _flight_params_

#endif  // FLIGHT_PARAMS_HPP_