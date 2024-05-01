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


