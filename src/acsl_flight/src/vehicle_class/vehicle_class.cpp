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

// Getter and setter functions for Pixhawk timestamp
uint64_t vehicle_states::get_pixhawktime() const { return pixtime.load(std::memory_order_acquire); }
void vehicle_states::set_pixhawktime(uint64_t value) { pixtime.store(value, std::memory_order_release); }

// Getter and setter functions for control Node time
double vehicle_states::get_controltime() const { return control_time.load(std::memory_order_acquire); }
void vehicle_states::set_controltime(double value) { control_time.store(value, std::memory_order_release); }

// Getter and setter functions for x
double vehicle_states::get_x() const { return x.load(std::memory_order_acquire); }
void vehicle_states::set_x(double value) { x.store(value, std::memory_order_release); }

// Getter and setter functions for y
double vehicle_states::get_y() const { return y.load(std::memory_order_acquire); }
void vehicle_states::set_y(double value) { y.store(value, std::memory_order_release); }

// Getter and setter functions for z
double vehicle_states::get_z() const { return z.load(std::memory_order_acquire); }
void vehicle_states::set_z(double value) { z.store(value, std::memory_order_release); }

// Getter and setter functions for q0
double vehicle_states::get_q0() const { return q0.load(std::memory_order_acquire); }
void vehicle_states::set_q0(double value) { q0.store(value, std::memory_order_release); }

// Getter and setter functions for q1
double vehicle_states::get_q1() const { return q1.load(std::memory_order_acquire); }
void vehicle_states::set_q1(double value) { q1.store(value, std::memory_order_release); }

// Getter and setter functions for q2
double vehicle_states::get_q2() const { return q2.load(std::memory_order_acquire); }
void vehicle_states::set_q2(double value) { q2.store(value, std::memory_order_release); }

// Getter and setter functions for q3
double vehicle_states::get_q3() const { return q3.load(std::memory_order_acquire); }
void vehicle_states::set_q3(double value) { q3.store(value, std::memory_order_release); }

// Getter and setter functions for vx
double vehicle_states::get_vx() const { return vx.load(std::memory_order_acquire); }
void vehicle_states::set_vx(double value) { vx.store(value, std::memory_order_release); }

// Getter and setter functions for vy
double vehicle_states::get_vy() const { return vy.load(std::memory_order_acquire); }
void vehicle_states::set_vy(double value) { vy.store(value, std::memory_order_release); }

// Getter and setter functions for vz
double vehicle_states::get_vz() const { return vz.load(std::memory_order_acquire); }
void vehicle_states::set_vz(double value) { vz.store(value, std::memory_order_release); }

// Getter and setter functions for rollspeed
double vehicle_states::get_rollspeed() const { return rollspeed.load(std::memory_order_acquire); }
void vehicle_states::set_rollspeed(double value) { rollspeed.store(value, std::memory_order_release); }

// Getter and setter functions for pitchspeed
double vehicle_states::get_pitchspeed() const { return pitchspeed.load(std::memory_order_acquire); }
void vehicle_states::set_pitchspeed(double value) { pitchspeed.store(value, std::memory_order_release); }

// Getter and setter functions for yawspeed
double vehicle_states::get_yawspeed() const { return yawspeed.load(std::memory_order_acquire); }
void vehicle_states::set_yawspeed(double value) { yawspeed.store(value, std::memory_order_release); }

// Getter and setter function for roll
double vehicle_states::get_roll() const { return roll.load(std::memory_order_acquire); }
void vehicle_states::set_roll(double value) { roll.store(value, std::memory_order_release); }

// Getter and setter function for pitch
double vehicle_states::get_pitch() const { return pitch.load(std::memory_order_acquire); }
void vehicle_states::set_pitch(double value) { pitch.store(value, std::memory_order_release); }

// Getter and setter function for yaw
double vehicle_states::get_yaw() const { return yaw.load(std::memory_order_acquire); }
void vehicle_states::set_yaw(double value) { yaw.store(value, std::memory_order_release); }


