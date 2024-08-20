/***********************************************************************************************************************
 * Copyright (c) 2024 Giri M. Kumar, Mattia Gramuglia, Andrea L'Afflitto. All rights reserved.
 * 
 * Redistribution and use in source and binary forms, with or without modification, are permitted provided that the
 * following conditions are met:
 * 
 * 1. Redistributions of source code must retain the above copyright notice, this list of conditions and the following
 *    disclaimer.
 * 
 * 2. Redistributions in binary form must reproduce the above copyright notice, this list of conditions and the
 *    following disclaimer in the documentation and/or other materials provided with the distribution.
 * 
 * 3. Neither the name of the copyright holder nor the names of its contributors may be used to endorse or promote
 *    products derived from this software without specific prior written permission.
 * 
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS “AS IS” AND ANY EXPRESS OR IMPLIED WARRANTIES,
 * INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 * SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 **********************************************************************************************************************/

/***********************************************************************************************************************
 * File:        aero_qrbp.hpp
 * Author:      Giri Mugundan Kumar
 * Date:        August 8, 2024
 * For info:    Andrea L'Afflitto 
 *              a.lafflitto@vt.edu
 * 
 * Description: Aerodynamics class for all the algorithms to use with the qrbp platform 
 *              of ACSL.
 * 
 * GitHub:    https://github.com/andrealaffly/ACSL-flightstack-winged
 **********************************************************************************************************************/

/*
________/\\\__________/\\\\\\\\\______/\\\\\\\\\\\\\____/\\\\\\\\\\\\\___        
 _____/\\\\/\\\\_____/\\\///////\\\___\/\\\/////////\\\_\/\\\/////////\\\_       
  ___/\\\//\////\\\__\/\\\_____\/\\\___\/\\\_______\/\\\_\/\\\_______\/\\\_      
   __/\\\______\//\\\_\/\\\\\\\\\\\/____\/\\\\\\\\\\\\\\__\/\\\\\\\\\\\\\/__     
    _\//\\\______/\\\__\/\\\//////\\\____\/\\\/////////\\\_\/\\\/////////____    
     __\///\\\\/\\\\/___\/\\\____\//\\\___\/\\\_______\/\\\_\/\\\_____________   
      ____\////\\\//_____\/\\\_____\//\\\__\/\\\_______\/\\\_\/\\\_____________  
       _______\///\\\\\\__\/\\\______\//\\\_\/\\\\\\\\\\\\\/__\/\\\_____________ 
        _________\//////___\///________\///__\/////////////____\///______________
*/

#ifndef AERO_QRBP_
#define AERO_QRBP_

#include "qrbp.hpp"

namespace _qrbp_{

// Structure for all the aerodynamic members of the controller
struct controller_internal_members_aero
{
  // Square of the norm of velocity
  double v_norm_sq;

  // Aero angles 
  AeroAngles angles;

  // Aerodynamic lift coefficient for upper wing
  double Cl_up;

  // Aerodynamic lift coefficient for lower wing
  double Cl_lw;

  // Aerodynamic lift coefficient for left stabilizer
  double Cl_lt;

  // Aerodynamic lift coefficient for right stabilizer
  double Cl_rt;

  // Aerodynamic drag coefficient for upper wing
  double Cd_up;

  // Aerodynamic drag coefficient for lower wing
  double Cd_lw;

  // Aerodynamic drag coefficient for left stabilizer
  double Cd_lt;

  // Aerodynamic drag coefficient for right stabilizer
  double Cd_rt;

  // Aerodynamic moment coefficient for upper wing
  double Cm_up;

  // Aerodynamic moment coefficient for lower wing
  double Cm_lw;

  // Aerodynamic moment coefficient for left stabilizer
  double Cm_lt;

  // Aerodynamic moment coefficient for right stabilizer
  double Cm_rt;

  // Aerodynamic Forces
  Matrix<double, 3,1> F_aero;

  // Aero Baseline dynamic inversion - outer loop
  Matrix<double, 3,1> outer_loop_dynamic_inv;

  // Aerodynamic Moments
  Matrix<double, 3,1> M_aero;

  // Aero Baseline dynamic inversion - inner loop
  Matrix<double, 3,1> inner_loop_dynamic_inv;
};


class aero_qrbp
{
  public: 
    // Constructor
    aero_qrbp(){};

    // Destructor
    ~aero_qrbp(){};

    // Function to compute the aerodynamic coefficients
    void compute_aero_coefficients(double vx, double vy, double vz,
                                   double wx, double wy, double wz);

    // Function to compute the aerodynamic forces in the inertial frame
    void compute_aerodynamic_forces();

    // Function to compute the aerodynamic moments in the body frame
    void compute_aerodynamic_moments();

};


} // namespace _qrbp_

#endif // AERO_QRBP_