/**************************************************************************
 * File:        vehicle_class.hpp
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
#include <cmath>

class vehicle_states {
public:
    // Constructor with default values.
    vehicle_states(uint64_t intial_pix_time = 0, double initital_control_time = 0,
                   float initial_x = 0.0f, float initial_y = 0.0f, float initial_z = 0.0f,
                   float initial_q0 = 1.0f, float initial_q1 = 0.0f, float initial_q2 = 0.0f, float initial_q3 = 0.0f,
                   float initial_vx = 0.0f, float initial_vy = 0.0f, float initial_vz = 0.0f,
                   float initial_rollspeed = 0.0f, float initial_pitchspeed = 0.0f, float initial_yawspeed = 0.0f) :
                   pixtime(intial_pix_time), control_time(initital_control_time),
                   x(initial_x), y(initial_y), z(initial_z),
                   q0(initial_q0), q1(initial_q1), q2(initial_q2), q3(initial_q3),
                   vx(initial_vx), vy(initial_vy), vz(initial_vz),
                   rollspeed(initial_rollspeed), pitchspeed(initial_pitchspeed), yawspeed(initial_yawspeed) {}

    // Getter and setter function for pixhawk timestamp
    uint64_t get_pixhawktime() const;
    void set_pixhawktime(uint64_t value);

    // Getter and setter function for contol node time
    double get_controltime() const;
    void set_controltime(double value);

    // Getter and setter functions for x
    float get_x() const;
    void set_x(float value);

    // Getter and setter functions for y
    float get_y() const;
    void set_y(float value);

    // Getter and setter functions for z
    float get_z() const;
    void set_z(float value);

    // Getter and setter functions for q0
    float get_q0() const;
    void set_q0(float value);

    // Getter and setter functions for q1
    float get_q1() const;
    void set_q1(float value);

    // Getter and setter functions for q2
    float get_q2() const;
    void set_q2(float value);

    // Getter and setter functions for q3
    float get_q3() const;
    void set_q3(float value);

    // Getter and setter functions for vx
    float get_vx() const;
    void set_vx(float value);

    // Getter and setter functions for vy
    float get_vy() const;
    void set_vy(float value);

    // Getter and setter functions for vz
    float get_vz() const;
    void set_vz(float value);

    // Getter and setter functions for rollspeed
    float get_rollspeed() const;
    void set_rollspeed(float value);

    // Getter and setter functions for pitchspeed
    float get_pitchspeed() const;
    void set_pitchspeed(float value);

    // Getter and setter functions for yawspeed
    float get_yawspeed() const;
    void set_yawspeed(float value);    

    // Getter and setter function for roll
    float get_roll() const;
    void set_roll(float value);

    // Getter and setter function for pitch
    float get_pitch() const;
    void set_pitch(float value);

    // Getter and setter function for yaw
    float get_yaw() const;
    void set_yaw(float value);    

private:
    // Member variables
    std::atomic<uint64_t> pixtime;      // Timestamp of the data coming in.
    std::atomic<double> control_time;   // Time in the control node.
    std::atomic<float> x;               // position along x-axis in I - NED earth-fixed frame [m]
    std::atomic<float> y;               // position along y-axis in I - NED earth-fixed frame [m]
    std::atomic<float> z;               // position along z-axis in I - NED earth-fixed frame [m]
    std::atomic<float> q0;              // in I - NED earth-fixed frame [-]
    std::atomic<float> q1;              // in I - NED earth-fixed frame [-]
    std::atomic<float> q2;              // in I - NED earth-fixed frame [-]
    std::atomic<float> q3;              // in I - NED earth-fixed frame [-]
    std::atomic<float> vx;              // speed along x-axis in I - NED earth-fixed frame [m/s]
    std::atomic<float> vy;              // speed along y-axis in I - NED earth-fixed frame [m/s]
    std::atomic<float> vz;              // speed along z-axis in I - NED earth-fixed frame [m/s]
    std::atomic<float> rollspeed;       // angular velocity about the x-axis in J - FRD body-fixed frame [rad/s]
    std::atomic<float> pitchspeed;      // angular velocity about the y-axis in J - FRD body-fixed frame [rad/s]
    std::atomic<float> yawspeed;        // angular velocity about the z-axis in J - FRD body-fixed frame [rad/s]
    std::atomic<float> roll;            // Euler Roll  [rad]
    std::atomic<float> pitch;           // Euler Pitch [rad]
    std::atomic<float> yaw;             // Euler Yaw   [rad]
};

#endif  // VEHICLE_CLASS_HPP_