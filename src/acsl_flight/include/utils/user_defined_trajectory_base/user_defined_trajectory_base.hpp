/**************************************************************************
 * File:        user_defined_trajectory_base.hpp
 * Author:      girimugundankumar
 * Email:       girimugundan@vt.edu
 * Date:        June 27, 2024
 * 
 * Description: User Defined Trajectory Base Definition. Class with fixed 
 *              members that needs to be utilized with all the functions
 *              in each user defined trajectory.
 * 
 * GitHub:      https://github.com/girimugundankumar/acsl-flight-stack.git
 **************************************************************************/

#ifndef USER_DEFINED_TRAJECTORY_BASE_HPP_
#define USER_DEFINED_TRAJECTORY_BASE_HPP_

#include <Eigen/Dense>                   // Include the Eigen library
#include "helper_functions.hpp"          // Include the helper functions library for the polynomial methods

using namespace Eigen;
using namespace _utilities_;

namespace _user_defined_trajectory_base_{

class trajectory_base
{
    public:

        // Constructor 
        trajectory_base() : ud_pos(Vector3d::Zero()),
                            ud_vel(Vector3d::Zero()),
                            ud_acc(Vector3d::Zero()),
                            ud_angle(Vector3d::Zero()),
                            ud_angular_rate(Vector3d::Zero()),
                            ud_angular_rate_dot(Vector3d::Zero()),
                            ud_angular_vel(Vector3d::Zero()),
                            ud_angular_acc(Vector3d::Zero()){}

        // Getter and setter functions for user_defined_position
        inline const Vector3d& getUserDefinedPosition() const { return ud_pos; }
        inline void setUserDefinedPosition(const Vector3d& pos) { ud_pos = pos; }

        // Getter and setter functions for user_defined_velocity
        inline const Vector3d& getUserDefinedVelocity() const { return ud_vel; }
        inline void setUserDefinedVelocity(const Vector3d& vel) { ud_vel = vel; }

        // Getter and setter functions for user_defined_acceleration
        inline const Vector3d& getUserDefinedAcceleration() const { return ud_acc; }
        inline void setUserDefinedAcceleration(const Vector3d& acc) { ud_acc = acc; }

        // Getter and setter functions for user_defined_angle
        inline const Vector3d& getUserDefinedAngle() const { return ud_angle; }
        inline void setUserDefinedAngle(const Vector3d& angle) { ud_angle = angle; }

        // Getter and setter functions for user_defined_angular_rate
        inline const Vector3d& getUserDefinedAngularRate() const { return ud_angular_rate; }
        inline void setUserDefinedAngularRate(const Vector3d& angular_rate) { ud_angular_rate = angular_rate; }

        // Getter and setter functions for user_defined_angular_rate_dot
        inline const Vector3d& getUserDefinedAngularRateDot() const { return ud_angular_rate_dot; }
        inline void setUserDefinedAngularRateDot(const Vector3d& ang_rt_dot) { ud_angular_rate_dot = ang_rt_dot; }

        // Getter and setter functions for user_defined_angular_velocity
        inline const Vector3d& getUserDefinedAngularVelocity() const { return ud_angular_vel; }
        inline void setUserDefinedAngularVelocity(const Vector3d& angular_vel) { ud_angular_vel = angular_vel; }

        // Getter and setter functions for user_defined_angular_acceleration
        inline const Vector3d& getUserDefinedAngularAcceleration() const { return ud_angular_acc; }
        inline void setUserDefinedAngularAcceleration(const Vector3d& angular_acc) { ud_angular_acc = angular_acc; }



    protected:

        // Encapusulated members of the trajectory. 
        // It is set up in a way that you can provide a twice differentiable trajectory. 
        // If you want to add more you can do so.

        // x, y, z in the inertial frame
        Vector3d ud_pos;   

        // vx, vy, vz in the inertial frame
        Vector3d ud_vel;

        // \ddot{x}, \ddot{y}, \ddot{z} in the inertial frame
        Vector3d ud_acc;

        // \phi, \theta, \psi w.r.t inertial frame
        Vector3d ud_angle;

        // \dot{\phi}, \dot{\theta}, \dot{\psi} w.r.t. inertial frame 
        Vector3d ud_angular_rate;

        // \ddot{\phi}, \ddot{\theta}, \ddot{\psi} w.r.t. inertial frame
        Vector3d ud_angular_rate_dot;

        // \omega_x, \omega_y, \omega_z in the body frame
        Vector3d ud_angular_vel;

        // \alpha_x, \alpha_y, \alpha_z in the body frame
        Vector3d ud_angular_acc;

};


} // namespace _user_defined_trajectory_base_

#endif // USER_DEFINED_TRAJECTORY_BASE_HPP_