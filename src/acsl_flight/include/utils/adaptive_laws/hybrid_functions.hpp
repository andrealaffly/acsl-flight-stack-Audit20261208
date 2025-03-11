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

using namespace _utilities_;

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



} // namespace _hybrid_functions_

#endif  // HYBRID_FUNCTIONS_HPP_