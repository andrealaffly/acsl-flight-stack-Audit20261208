/**************************************************************************
 * File:        vehicle_class.cpp
 * Author:      girimugundankumar
 * Email:       girimugundan@vt.edu
 * Date:        April 12, 2024
 * 
 * Description: Header for the vehicle class object.
 * 
 * GitHub:      https://github.com/girimugundankumar/acsl-flight-stack.git
 **************************************************************************/
#ifndef VEHICLE_CLASS_HPP_
#define VEHICLE_CLASS_HPP_

#include <atomic>

class vehicle_states {
public:
    std::atomic<float> x;            // position along x-axis in I
    std::atomic<float> y;            // position along y-axis in I
    std::atomic<float> z;            // position along z-axis in I
    std::atomic<float> q0;           // in I
    std::atomic<float> q1;           // in I
    std::atomic<float> q2;           // in I
    std::atomic<float> q3;           // in I
    std::atomic<float> vx;           // speed along x-axis in I
    std::atomic<float> vy;           // speed along y-axis in I
    std::atomic<float> vz;           // speed along z-axis in I
    std::atomic<float> rollspeed;    // angular velocity about the x-axis in J
    std::atomic<float> pitchspeed;   // angular velocity about the y-axis in J
    std::atomic<float> yawspeed;     // angular velocity about the z-axis in J
};

#endif  // VEHICLE_CLASS_HPP_