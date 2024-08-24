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
 * File:        MRAC_OMEGA.cpp
 * Author:      Giri Mugundan Kumar
 * Date:        August 07, 2024
 * For info:    Andrea L'Afflitto 
 *              a.lafflitto@vt.edu
 * 
 * Description: MRAC with angular velocities for the QRBP. Inherts the
 *              class controller_base for the basic functionality that 
 *              is to be used for all control algorithms.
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

#include "MRAC_OMEGA.hpp"

namespace _qrbp_{
namespace _mrac_omega_{

// Concstructor - Take care to initilaize the logger
mrac_omega::mrac_omega(flight_params* p) : logger(&cim, &csm, &control_input), controller_base(p), ud(p) {

	// Reading in the paramters
	read_params("./src/acsl_flight/params/control_algorithms/qrbp/MRAC_OMEGA/gains_MRAC_OMEGA.json");

	// Initial Conditions 
	init();
	
}

// Destructor 
mrac_omega::~mrac_omega() {
	// Destructor implementation
}

// Implementing virtual functions from controller_base
void mrac_omega::read_params(const std::string& jsonFile) {
	
	// Create the file stream
	std::ifstream file(jsonFile);
	nlohmann::json j;
	file >> j;

	// Translational Parameters
	cip.Kp_refmod_tran = jsonToScaledMatrix<double, 3, 3>(j["TRANSLATIONAL"]["KP_refmod_translational"]);
    cip.Ki_refmod_tran = jsonToScaledMatrix<double, 3, 3>(j["TRANSLATIONAL"]["KI_refmod_translational"]);
    cip.Kd_refmod_tran = jsonToScaledMatrix<double, 3, 3>(j["TRANSLATIONAL"]["KD_refmod_translational"]);
    cip.Kp_tran = jsonToScaledMatrix<double, 3, 3>(j["TRANSLATIONAL"]["KP_translational"]);
    cip.Ki_tran = jsonToScaledMatrix<double, 3, 3>(j["TRANSLATIONAL"]["KI_translational"]);
    cip.Kd_tran = jsonToScaledMatrix<double, 3, 3>(j["TRANSLATIONAL"]["KD_translational"]);
    cip.Gamma_x_tran = jsonToScaledMatrix<double, 6, 6>(j["TRANSLATIONAL"]["Gamma_x_translational"]);
    cip.Gamma_r_tran = jsonToScaledMatrix<double, 3, 3>(j["TRANSLATIONAL"]["Gamma_r_translational"]);
    cip.Gamma_Theta_tran = jsonToScaledMatrix<double, 30, 30>(j["TRANSLATIONAL"]["Gamma_Theta_translational"]);
    cip.Q_tran = jsonToScaledMatrix<double, 6, 6>(j["TRANSLATIONAL"]["Q_translational"]);

	// Rotational Parameters
	
}

// Implementing virtual functions from controller_base
void mrac_omega::init() {
	// Initial conditions for rk4 integrator
	y.fill(0.0);
	dy.fill(0.0);

	/// Translational - Initialize matrices
	// Initialize to zero the 6x6 matrix and set the top-right 3x3 block as follows
	initMat(cip.A_tran);
	cip.A_tran.block<3, 3>(0, 3) = Matrix3d::Identity();

	// Initialize to zero the 6x3 matrix and set the bottom 3x3 block as follows
	initMat(cip.B_tran);
	cip.B_tran.block<3, 3>(3, 0) = Matrix3d::Identity();

	// Initialize to zero the 6x6 matrix
	initMat(cip.A_ref_tran);
	// Set the top-right 3x3 block as follows
	cip.A_ref_tran.block<3, 3>(0, 3) = Matrix3d::Identity();
	// Set the bottom-left 3x3 block as follows
	cip.A_ref_tran.block<3, 3>(3, 0) = -cip.Kp_refmod_tran;
	// Set the bottom-right 3x3 block as follows
	cip.A_ref_tran.block<3, 3>(3, 3) = -cip.Kd_refmod_tran;

	// Initialize to zero the 6x3 matrix and set the bottom 3x3 block as follows
	initMat(cip.B_ref_tran);
	cip.B_ref_tran.block<3, 3>(3, 0) = (1 / MASS) * Matrix3d::Identity();

	// Solve the continuous Lyapunov equation to compute P_translational
	cip.P_tran = RealContinuousLyapunovEquation(cip.A_ref_tran, cip.Q_tran);


	/// Rotational - Initialize matrices
}


} // namesapce _mrac_omega_
} // namespace _qrbp_