/**************************************************************************
 * File:        vehicle_class.cpp
 * Author:      girimugundankumar
 * Email:       girimugundan@vt.edu
 * Date:        April 12, 2024
 * 
 * Description: Getter and setter functions for the vehicle class object.
 * 
 * GitHub:      https://github.com/girimugundankumar/acsl-flight-stack.git
 **************************************************************************/

#include "vehicle_class.hpp"

// Getter and setter functions for x
float vehicle_states::get_x() const { return x.load(std::memory_order_acquire); }
void vehicle_states::set_x(float value) { x.store(value, std::memory_order_release); }

// Getter and setter functions for y
float vehicle_states::get_y() const { return y.load(std::memory_order_acquire); }
void vehicle_states::set_y(float value) { y.store(value, std::memory_order_release); }

// Getter and setter functions for z
float vehicle_states::get_z() const { return z.load(std::memory_order_acquire); }
void vehicle_states::set_z(float value) { z.store(value, std::memory_order_release); }

// Getter and setter functions for q0
float vehicle_states::get_q0() const { return q0.load(std::memory_order_acquire); }
void vehicle_states::set_q0(float value) { q0.store(value, std::memory_order_release); }

// Getter and setter functions for q1
float vehicle_states::get_q1() const { return q1.load(std::memory_order_acquire); }
void vehicle_states::set_q1(float value) { q1.store(value, std::memory_order_release); }

// Getter and setter functions for q2
float vehicle_states::get_q2() const { return q2.load(std::memory_order_acquire); }
void vehicle_states::set_q2(float value) { q2.store(value, std::memory_order_release); }

// Getter and setter functions for q3
float vehicle_states::get_q3() const { return q3.load(std::memory_order_acquire); }
void vehicle_states::set_q3(float value) { q3.store(value, std::memory_order_release); }

// Getter and setter functions for vx
float vehicle_states::get_vx() const { return vx.load(std::memory_order_acquire); }
void vehicle_states::set_vx(float value) { vx.store(value, std::memory_order_release); }

// Getter and setter functions for vy
float vehicle_states::get_vy() const { return vy.load(std::memory_order_acquire); }
void vehicle_states::set_vy(float value) { vy.store(value, std::memory_order_release); }

// Getter and setter functions for vz
float vehicle_states::get_vz() const { return vz.load(std::memory_order_acquire); }
void vehicle_states::set_vz(float value) { vz.store(value, std::memory_order_release); }

// Getter and setter functions for rollspeed
float vehicle_states::get_rollspeed() const { return rollspeed.load(std::memory_order_acquire); }
void vehicle_states::set_rollspeed(float value) { rollspeed.store(value, std::memory_order_release); }

// Getter and setter functions for pitchspeed
float vehicle_states::get_pitchspeed() const { return pitchspeed.load(std::memory_order_acquire); }
void vehicle_states::set_pitchspeed(float value) { pitchspeed.store(value, std::memory_order_release); }

// Getter and setter functions for yawspeed
float vehicle_states::get_yawspeed() const { return yawspeed.load(std::memory_order_acquire); }
void vehicle_states::set_yawspeed(float value) { yawspeed.store(value, std::memory_order_release); }

// Getter and setter function for roll
float vehicle_states::get_roll() const { return roll.load(std::memory_order_acquire); }
void vehicle_states::set_roll(float value) { roll.store(value, std::memory_order_release); }

// Getter and setter function for pitch
float vehicle_states::get_pitch() const { return pitch.load(std::memory_order_acquire); }
void vehicle_states::set_pitch(float value) { pitch.store(value, std::memory_order_release); }

// Getter and setter function for yaw
float vehicle_states::get_yaw() const { return yaw.load(std::memory_order_acquire); }
void vehicle_states::set_yaw(float value) { yaw.store(value, std::memory_order_release); }


// Function for calculating the euler angles
// Computing Euler Angles from the unit quaternion following a 3-2-1 rotation sequence
//   The Euler Angles are ordered as: roll, pitch, yaw
//   For reference:
//     - https://github.com/PX4/PX4-Matrix/blob/master/matrix/Euler.hpp
//     - https://github.com/PX4/PX4-Matrix/blob/master/matrix/Dcm.hpp
void vehicle_states::quaternionToEulerAnglesRPY()
{
    // Compute elements of Direction Cosine Matrix (DCM from quaternion)
    double a = get_q0();
    double b = get_q1();
    double c = get_q2();
    double d = get_q3();
    double aa = a * a;
    double ab = a * b;
    double ac = a * c;
    double ad = a * d;
    double bb = b * b;
    double bc = b * c;
    double bd = b * d;
    double cc = c * c;
    double cd = c * d;
    double dd = d * d;

    // Compute DCM elements
    double dcm00 = aa + bb - cc - dd;
    // double dcm01 = 2 * (bc - ad); // not needed by the algorithm
    double dcm02 = 2 * (ac + bd);
    double dcm10 = 2 * (bc + ad);
    // double dcm11 = aa - bb + cc - dd; // not needed by the algorithm
    double dcm12 = 2 * (cd - ab);
    double dcm20 = 2 * (bd - ac);
    double dcm21 = 2 * (ab + cd);
    double dcm22 = aa - bb - cc + dd;

    // Compute the Euler angles from DCM
    double asin_neg_dcm20 = asin(-dcm20);
    set_pitch(asin_neg_dcm20);

    if (fabs(asin_neg_dcm20 - M_PI / 2) < 1.0e-3) {
        set_roll(0.0);
        set_yaw(atan2(dcm12, dcm02));
    }   else if (fabs(asin_neg_dcm20 + M_PI / 2) < 1.0e-3) {
        set_roll(0.0);
        set_yaw(atan2(-dcm12, -dcm02));
    } else {
        set_roll(atan2(dcm21, dcm22));
        set_yaw(atan2(dcm10, dcm00));
    }
    
}