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
 * File:        hybrid_functions.hpp       \n 
 * Author:      Giri Mugundan Kumar        \n 
 * Date:        February 17, 2025          \n 
 * For info:    Andrea L'Afflitto          \n 
 *              a.lafflitto@vt.edu
 * 
 * Description: Implementation of functions for hybrid MRAC.
 * 
 * GitHub:    https://github.com/andrealaffly/ACSL-flightstack-winged.git
 **********************************************************************************************************************/

 /**
 * @file hybrid_functions.hpp
 * @brief Implementation of functions for hybrid MRAC.
 */
#ifndef HYBRID_FUNCTIONS_HPP_
#define HYBRID_FUNCTIONS_HPP_

#include "helper_functions.hpp"
#include "global_helpers.hpp"

using namespace _utilities_;
using namespace _flightstack_;

// Tolerances and defines for hybrid functionality
inline constexpr double S_HYBRID_BOUND =  1e9;
inline constexpr double TOLLERANCE_TIME_RESET_SERIES = 5e-1;

namespace _hybrid_variables_
{

// Definition fo the hybrid struct 
template <typename T, typename D1>
struct hybrid_internal_variables
{
  T s, s_prev, weighted_e_squared;

  bool verified_P_summation_check, resetting_series, resetting_series_successfull;
  int index_ref_traj, index_int_eQe;
  Eigen::MatrixBase<D1> e_prev;
  double summation_ePe, s_hybrid, integral_eQe;
  double trajectory_reset_time;
};

template <typename T>
struct hybrid_internal_parameters
{
  T alpha;
};



} // namespace _hybrid_variables_


namespace _hybrid_functions_
{ 

// Function to compute the output of the series
template <typename T>
inline T series_element(T s, T alpha)
{
  /**
   * Computes the s-th term in the series used to determine reference resetting events.
   * See Algorithm 2 - (1) in Adaptive control for hybrid dynamical systems with user-defined
   * rate of convergence - Mattia Gramuglia, Giri Mugundan Kumar, Andrea L'Afflitto.
   *
   * @param s The index of the term in the series.
   * @param alpha \alpha > 1.
   * @return The computed series element.
   */
  return static_cast<T>(1.0) / std::pow(s, alpha);
}

// Function to compute s such that \sum s is convergent
template <typename T>
inline T find_s(T s_prev, T weighted_e_squared, T alpha)
{
  /**
   * This function computes s such that the sum of s is convergent.
   * See Algorithm 2 - (2) in Adaptive control for hybrid dynamical systems with user-defined
   * rate of convergence - Mattia Gramuglia, Giri Mugundan Kumar, Andrea L'Afflitto.
   *
   * weighted_e_squared = e^T(t_j) P e(t_j)
   * 
   * @param s_prev The previous index of the term in the series.
   * @param alpha \alpha > 1.
   * @return The computed series element.
   */

  T s = std::max(std::pow(weighted_e_squared, (-static_cast<T>(1.0) / alpha)), s_prev + static_cast<T>(1.0));

  return s;
}

// Function that stores the previous errors
template <typename D1, typename D2, typename D3, typename D4>
inline void cache_error(Eigen::MatrixBase<D1>& e_tran_previous, const Eigen::MatrixBase<D2>& e_tran,
                        Eigen::MatrixBase<D3>& e_rot_previous, const Eigen::MatrixBase<D4>& e_rot)
{
    static_assert(D1::RowsAtCompileTime == D2::RowsAtCompileTime &&
                  D1::ColsAtCompileTime == D2::ColsAtCompileTime,
                  "e_tran_previous and e_tran must have the same dimensions");

    static_assert(D3::RowsAtCompileTime == D4::RowsAtCompileTime &&
                  D3::ColsAtCompileTime == D4::ColsAtCompileTime,
                  "e_rot_previous and e_rot must have the same dimensions");

    e_tran_previous = e_tran;
    e_rot_previous = e_rot;
}


// Function that updates the hybrid summation
template <typename D1, typename D2, typename D3>
inline void update_hybrid_P_summation(const Eigen::MatrixBase<D1>& e, 
                                      const Eigen::MatrixBase<D2>& e_prev, 
                                      const Eigen::MatrixBase<D3>& P, 
                                      double& summation, bool& verified,
                                      const std::optional<std::string>& msg = std::nullopt)
{
    // Set verified to false initially
    verified = false;

    double current_value = (e.transpose() * P * e).value();
    double previous_value = (e_prev.transpose() * P * e_prev).value();

    // Ensure that the number of elements in e corresponds to the square root of the total elements in P
    static_assert(D3::RowsAtCompileTime * D3::ColsAtCompileTime / D1::RowsAtCompileTime == D3::RowsAtCompileTime, 
                  "Error: The dimensions of P and e are incompatible.");

    if (current_value > previous_value)
    {
        summation += (current_value - previous_value);
        verified = true;
    }

    // Print message if provided
    if (msg)
    {
        FLIGHTSTACK_INFO(*msg);
    }
}

// 

// Function that checks the hybrid time dependant resetting events
template<typename D1, typename D2, typename D3, typename D4, typename D5,
         typename D6, typename D7, typename D8, typename T, std::size_t N>
inline void update_hybrid_trajectory(double& time_now, 
                                     double& s_hybrid_tran, double& reset_time_trajectory_tran, bool& verified_tran,
                                     double& s_hybrid_rot,  double& reset_time_trajectory_rot,  bool& verified_rot,
                                     double& integral_eQe_tran, double& summation_tran, 
                                     const Eigen::MatrixBase<D1>& e_tran, 
                                     const Eigen::MatrixBase<D2>& e_prev_tran, 
                                     const Eigen::MatrixBase<D3>& P_tran,
                                     double& integral_eQe_rot, double& summation_rot,
                                     const Eigen::MatrixBase<D4>& e_rot,
                                     const Eigen::MatrixBase<D5>& e_prev_rot,
                                     const Eigen::MatrixBase<D6>& P_rot,
                                     const Eigen::MatrixBase<D1>& x_ref_traj_tran, const Eigen::MatrixBase<D7> Q_tran,
                                     const Eigen::MatrixBase<D4>& x_ref_traj_rot, const Eigen::MatrixBase<D8> Q_rot,
                                     boost::array<T, N>& boostarray, 
                                     int index_ref_traj_tran, int index_int_eQe_tran,
                                     int index_ref_traj_rot, int index_int_eQe_rot)
{
  // Initiate a static boolean that will be changed on the first run at the very end of this function
  static bool first_run_flag = false; // State of this boolean will be kept in memory

  // Call the series conditions - translational
  verified_tran = check_hybrid_reset_cond(time_now, s_hybrid_tran, reset_time_trajectory_tran, "RESETTING TRAN SERIES");;

  // Call the series conditions - rotational
  verified_rot = check_hybrid_reset_cond(time_now, s_hybrid_rot, reset_time_trajectory_rot, "RESETTING ROT SERIES");

  // Reset the trajectory - translational
  hybrid_reset_event(integral_eQe_tran, summation_tran, reset_time_trajectory_tran, s_hybrid_tran, e_tran, e_prev_tran, 
  P_tran, "RESETTING TRAN, SUCCESSFUL", x_ref_traj_tran, Q_tran, boostarray, index_ref_traj_tran, index_int_eQe_tran);

  // Reset the trajectory - rotational 
  hybrid_reset_event(integral_eQe_rot, summation_rot, reset_time_trajectory_rot, s_hybrid_rot, e_rot, e_prev_rot,
  P_rot, "RESETTING ROT, SUCCESSFUL", x_ref_traj_rot, Q_rot, boostarray, index_ref_traj_rot, index_int_eQe_rot);

  // Set to true after the first run. Memory will be persistent due to the static boolean functionality.
  if (!first_run_flag) {first_run_flag = true;}

}

// Function that checks the reset condition
inline bool check_hybrid_reset_cond(double& time_now, double& s_hybrid, double& reset_time_trajectory, 
                                    const std::optional<std::string>& msg = std::nullopt)
{
  if (s_hybrid > S_HYBRID_BOUND || (s_hybrid > 0 && (time_now - reset_time_trajectory > TOLLERANCE_TIME_RESET_SERIES)))
  {
    // Reset s_series
    s_hybrid = 0.0;

    // Print message if provided
    if (msg)
    {
        FLIGHTSTACK_INFO(*msg);
    }

    return true;  // Indicate that the reset condition is met
  }
  return false;   // If the condition is not met
}

// Function that does the resetting event
template<typename D1, typename D2, typename D3, typename D4, typename T, std::size_t N>
inline void hybrid_reset_event(double& integral_eQe, double& summation, double& reset_time_trajectory, double& s_hybrid,
                               const Eigen::MatrixBase<D1>& e, const Eigen::MatrixBase<D2>& e_prev, 
                               const Eigen::MatrixBase<D3>& P, const std::optional<std::string>& msg = std::nullopt,
                               const Eigen::MatrixBase<D1>& x_ref_traj, const Eigen::MatrixBase<D4> Q,
                               boost::array<T, N>& boostarray, int index_ref_traj, int index_int_eQe)                              
{
  if (integral_eQe >= summation) 
  {
    reset_time_trajectory = time_now;

    s_hybrid = find_s(s_hybrid, e.transpose() * P * e);

    Eigen::MatrixBase<D1> jump_map = (1 - std::sqrt(((e.transpose() * P * e).value() 
                - series_element(s_hybrid)) / (e.transpose() * P * e).value())) * e;

    double new_integral_eQe = integral_eQe + (e.transpose() * Q * e - e_prev.transpose() * Q * e_prev);

    assignElementsToX(jump_map + x_ref_traj, boostarray, index_ref_traj);
    assignElementsToX(new_integral_eQe, boostarray, index_int_eQe);

    // Print message if provided
    if (msg)
    {
        FLIGHTSTACK_INFO(*msg);
    }

  }
}

} // namespace _hybrid_functions_

#endif  // HYBRID_FUNCTIONS_HPP_