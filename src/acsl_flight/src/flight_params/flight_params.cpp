/**************************************************************************
 * File:        flight_params.cpp
 * Author:      girimugundankumar
 * Email:       girimugundan@vt.edu
 * Date:        April 30, 2024
 * 
 * Description: Define file for the main flight parameters that will be
 *              used for the entire controller.
 * 
 * GitHub:      https://github.com/girimugundankumar/acsl-flight-stack.git
 **************************************************************************/

#include "flight_params.hpp"

namespace _flight_params_
{
    // Define the parameter reader function
    flight_params FlightConfigReader::readFlightConfig(const std::string& jsonFile)
    {
        std::ifstream file(jsonFile);
        json j;
        file >> j;

        flight_params read;
        read.arm_time = j["FlightMainParams"]["arm_time"];
        read.min_thrust_after_arm = j["FlightMainParams"]["min_thrust_after_arm"];
        read.start_time = j["FlightMainParams"]["start_time"];
        read.end_time = j["FlightMainParams"]["end_time"];
        read.mocap = j["FlightMainParams"]["mocap"];
        read.controller = j["FlightMainParams"]["controller"];
        read.controller_rate = j["FlightMainParams"]["controller_rate"];

        return read;
    }
}