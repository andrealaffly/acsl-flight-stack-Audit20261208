/**************************************************************************
 * File:        qrbp.hpp
 * Author:      girimugundankumar
 * Email:       girimugundan@vt.edu
 * Date:        May 29, 2024
 * 
 * Description: Vehicle Information of the QRBP with the NACA 0012 wings 
 *              and the Velox V2808 kv1300 motors used in all the control
 *              algorithms
 * 
 * GitHub:      https://github.com/girimugundankumar/acsl-flight-stack.git
 **************************************************************************/

/*               _           _      _                      
 _ __ ___  ___| |_ ___ ___| |_ __| |_ __ ___  _ __   ___ 
| '__/ _ \/ __| __/ _ / __| __/ _` | '__/ _ \| '_ \ / _ \
| | | (_) \__ | ||  __\__ | || (_| | | | (_) | | | |  __/
|_|  \___/|___/\__\___|___/\__\__,_|_|  \___/|_| |_|\___|
                                                         
*/

#ifndef ROSTESTDRONE_HPP_
#define ROSTESTDRONE_HPP_

#include <Eigen/Dense>           // Include the Eigen library
#include <cmath>
#include <math.h>

namespace _rostestdrone_{
        
    // Constants
    inline constexpr double G = 9.81;
    inline constexpr double RHO_HAT = 1.225;
    inline constexpr double PI = 3.1415;
    inline constexpr double PIHALF = (PI/2);
    inline constexpr double DEG2RAD = (PI/180);
    inline constexpr double RAD2DEG = (180/PI);

    // Vehicle and Environment Defines
    inline constexpr double MASS = 0.970;                                    // mass of vehicle                [Kg]                                      
    inline constexpr double LX = 0.097509;                                   // dist to motor along x^J         [m]
    inline constexpr double LY = 0.110688;                                   // dist to motor along y^J         [m]

    // Switch over angle of QRBP
    inline constexpr double AoS = 70*DEG2RAD;

    // vairbales for switching mechanism
    inline bool is_biplane;        // Boolean to tell the controller if it is in biplane mode
    inline bool momentary_button;  // Boolean to tell the controller to reset conditions

    // Thrust Normalizeing polynomials are hardcoded!
    // Take care coding this from matlab. check the documentation for the polyval function.
    // The polynomails are reversed!.
    inline constexpr double CT_MOTOR =  0.01;                                      // motor torque coeff              [-]
    inline constexpr double MAX_THRUST = 9.5;                                      // max allowed thrust per motor    [N]
    inline constexpr double MIN_THRUST = 0.3;                                      // min allowed thrust per motor    [N]

    // A matrix of the roll_ref filter
    const Eigen::Matrix2d A_filter_roll_ref = (Eigen::Matrix2d() << 
                                                    -15.0, -225.0, 
                                                      1.0,    0.0 
                                                ).finished(); 

    // B matrix of the roll_ref filter
    const Eigen::Vector2d B_filter_roll_ref = Eigen::Vector2d(1.0, 0); 

    // C matrix of the roll_ref filter
    const Eigen::RowVector2d C_filter_roll_ref = Eigen::RowVector2d(225.0, 0); 

    // D matrix of the roll_ref filter
    const double D_filter_roll_ref = 0.0; 

    // A matrix of the pitch_ref filter
    const Eigen::Matrix2d A_filter_pitch_ref = (Eigen::Matrix2d() << 
                                                    -15.0, -225.0, 
                                                      1.0,    0.0
                                                ).finished(); 

    // B matrix of the pitch_ref filter
    const Eigen::Vector2d B_filter_pitch_ref = Eigen::Vector2d(1.0, 0); 

    // C matrix of the pitch_ref filter
    const Eigen::RowVector2d C_filter_pitch_ref = Eigen::RowVector2d(225.0, 0); 

    // D matrix of the pitch_ref filter
    const double D_filter_pitch_ref = 0.0; 

    // A matrix of the roll_ref filter
    const Eigen::Matrix2d A_filter_roll_dot_ref = (Eigen::Matrix2d() << 
                                                    -15.0, -225.0, 
                                                      1.0,    0.0 
                                                ).finished(); 

    // B matrix of the roll_ref filter
    const Eigen::Vector2d B_filter_roll_dot_ref = Eigen::Vector2d(1.0, 0); 

    // C matrix of the roll_ref filter
    const Eigen::RowVector2d C_filter_roll_dot_ref = Eigen::RowVector2d(225.0, 0); 

    // D matrix of the roll_ref filter
    const double D_filter_roll_dot_ref = 0.0; 

    // A matrix of the pitch_ref filter
    const Eigen::Matrix2d A_filter_pitch_dot_ref = (Eigen::Matrix2d() << 
                                                    -15.0, -225.0, 
                                                      1.0,    0.0
                                                ).finished(); 

    // B matrix of the pitch_ref filter
    const Eigen::Vector2d B_filter_pitch_dot_ref = Eigen::Vector2d(1.0, 0); 

    // C matrix of the pitch_ref filter
    const Eigen::RowVector2d C_filter_pitch_dot_ref = Eigen::RowVector2d(225.0, 0); 

    // D matrix of the pitch_ref filter
    const double D_filter_pitch_dot_ref = 0.0; 
    
    // Polynomial coefficients vector to evaluate the Commanded Thrust [-] based on the Thrust in Newton
    // TMotor F35A - Velox V2808 Kv1300
    const Eigen::VectorXd thrust_polynomial_coeff_qrbp = (Eigen::VectorXd(8) << 
                                                            0.00000318912344541255,
                                                             -0.000107583270223678,
                                                               0.00147671457913486,
                                                               -0.0107666934546496,
                                                                0.0459838527842087,
                                                                -0.121504752465409,
                                                                 0.285725583084306,
                                                               -0.0118110779377008
                                                        ).finished();

    // Weight vector of the qrbp
    static inline const Eigen::Vector3d e3_basis = Eigen::Vector3d(0.0, 0.0, 1.0);

    
    // Mixer Matrix - This captures the necessary constants within the lambda function and initializes the
    // mixer_matrix_quadcopter with the resulting matrix.
    // [1/4, -1/(4*l_y),  1/(4*l_x),  1/(4*c_t)]
    // [1/4,  1/(4*l_y), -1/(4*l_x),  1/(4*c_t)]
    // [1/4,  1/(4*l_y),  1/(4*l_x), -1/(4*c_t)]
    // [1/4, -1/(4*l_y), -1/(4*l_x), -1/(4*c_t)]
    const Eigen::Matrix4d mixer_matrix_qrbp = []() {
        Eigen::Matrix4d mat; // 4 rows, 4 columns
            
        // Assign values element-by-element
        mat(0, 0) =  1.0 / 4.0;
        mat(0, 1) = -1.0 / (4.0 * LY);
        mat(0, 2) =  1.0 / (4.0 * LX);
        mat(0, 3) =  1.0 / (4.0 * CT_MOTOR); 

        mat(1, 0) =  1.0 / 4.0;
        mat(1, 1) =  1.0 / (4.0 * LY);
        mat(1, 2) = -1.0 / (4.0 * LX);
        mat(1, 3) =  1.0 / (4.0 * CT_MOTOR); 

        mat(2, 0) =  1.0 / 4.0;
        mat(2, 1) =  1.0 / (4.0 * LY);
        mat(2, 2) =  1.0 / (4.0 * LX);
        mat(2, 3) = -1.0 / (4.0 * CT_MOTOR); 

        mat(3, 0) =  1.0 / 4.0;
        mat(3, 1) = -1.0 / (4.0 * LY);
        mat(3, 2) = -1.0 / (4.0 * LX);
        mat(3, 3) = -1.0 / (4.0 * CT_MOTOR); 

        return mat; 
    }();



    // Matrix of inertia of the quadcopter frame
    // [kg*m^2] inertia matrix of the vehicle system (drone frame + box + propellers) expressed in
    // Pixhawk coordinate system (FRD - x-Front, y-Right, z-Down), computed at the vehicle center of mass
    const Eigen::Matrix3d inertia_matrix_q = (Eigen::Matrix3d() << 
                                                0.00394755, -0.00000472, 0.00030746,
                                                -0.00000472,  0.00444911, 0.00000207,
                                                0.00030746,  0.00000207, 0.00722994
                                             ).finished(); 

    // Matrix of inertia of the biplane frame
    // [kg*m^2] inertia matrix of the vehicle system (drone frame + box + propellers) expressed in
    // Pixhawk coordinate system (FRD - x-Front, y-Right, z-Down), computed at the vehicle center of mass
    // const Eigen::Matrix3d inertia_matrix_b = (Eigen::Matrix3d() << 
    //                                              0.03676930,  0.00000339, -0.00005560,
    //                                              0.00000339,  0.01964797, -0.00000662,
    //                                             -0.00005560, -0.00000662,  0.03093953
    //                                          ).finished();                                     

    // Inline function to compute the switch from Quadcopter mode to Biplane Mode and vice versa
    inline void QRBPswitchFun(double pitch, bool& is_biplane, bool& mnt_btn)
    {
        double abs_pitch = abs(pitch);

        if (abs_pitch >= AoS && !is_biplane)
        {
            is_biplane = true;
            mnt_btn = true;
        }
        else if (abs_pitch < AoS && is_biplane)
        {
            is_biplane = false;
            mnt_btn = true;
        }
        else
        {
            mnt_btn = false;
        }
    }


} // namespace _rostestdrone_

#endif  // ROSTESTDRONE_HPP_