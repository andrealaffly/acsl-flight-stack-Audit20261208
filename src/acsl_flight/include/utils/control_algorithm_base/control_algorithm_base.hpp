/**************************************************************************
 * File:        flight_log.hpp
 * Author:      girimugundankumar
 * Email:       girimugundan@vt.edu
 * Date:        April 25, 2024
 * 
 * Description: Utilities for Controller Base Definition. Virtual class with
 *              fixed members that needs to be utilized with all the functions
 *              in each control algorithm.
 * 
 * GitHub:      https://github.com/girimugundankumar/acsl-flight-stack.git
 **************************************************************************/

#ifndef CONTROL_ALGORITHM_BASE_HPP_
#define CONTROL_ALGORITHM_BASE_HPP_

#include "vehicle_class.hpp"
#include <array>        // Include the header for std::array
#include <Eigen/Dense>  // Include the Eigen library
#include <nlohmann/json.hpp> // Include the nlohmann JSON library
#include <boost/array.hpp>
#include <boost/numeric/odeint.hpp>
#include <boost/numeric/interval.hpp>
#include <boost/numeric/odeint/stepper/runge_kutta4.hpp>
#include <boost/numeric/ublas/matrix.hpp>
#include <boost/numeric/ublas/io.hpp>
#include <boost/math/tools/polynomial.hpp>
#include <iostream>
#include <stdio.h>
#include <stdlib.h>
#include <cmath>
#include <math.h>
#include <time.h>
#include <ctime>
#include <iomanip>
#include <fstream>
#include <string>
#include <vector>
#include <chrono>
#include <functional>

using namespace boost::numeric::odeint;
using namespace std::placeholders;

namespace _control_algorithm_base_
{

    // Helper function to extract matrices from json files.
    // Example usage : Eigen::Matrix<double, 3, 3> matrix3x3_double = jsonToMatrix<double, 3, 3>(jsonMatrix);
    // Example usage : Eigen::Matrix<float, 4, 4> matrix4x4_float = jsonToMatrix<float, 4, 4>(jsonMatrix);
    template<typename Scalar, int Rows, int Cols>
    inline Eigen::Matrix<Scalar, Rows, Cols> jsonToMatrix(const nlohmann::json& jsonMatrix) {
        Eigen::Matrix<Scalar, Rows, Cols> matrix;
        for (int i = 0; i < Rows; ++i) {
            for (int j = 0; j < Cols; ++j) {
                matrix(i, j) = jsonMatrix[i][j];
            }
        }
        return matrix;
    }
    
    // Inline template function to check NaN for scalar values
    template <typename T>
    void checkNaN(T value, const char* message) {
        if (std::isnan(value)) {
            throw std::runtime_error(message);
        }
    }

    // Inline template function to check NaN for Eigen matrices
    template <typename Derived>
    void checkNaN(const Eigen::MatrixBase<Derived>& matrix, const char* message) {
        if (!matrix.allFinite()) {
            throw std::runtime_error(message);
        }
    }

    // Define the state vector as a template
    // Example usage : state_int<double, 78> state_vector_double;
    // Example usage : state_int<float, 100> state_vector_float;
    template<typename T, std::size_t N>
    using rk4_array = boost::array<T, N>;

    class controller_base
    {
        public:
            // Constructor
            controller_base() : control_input(Eigen::Vector<float, 8>::Zero()){}

            // Virutal Desctuctor
            virtual ~controller_base() {}

            // Read parameters
            virtual void read_params(const std::string& jsonFile) = 0;

            // Initialize intial conditions
            virtual void init() = 0;

            // Controller Update state and trajectory
            virtual void update(double time,
                                double star_time,
                                double end_time, 
                                float x,
                                float y,
                                float z,
                                float vx,
                                float vy,
                                float vz,
                                float q0,
                                float q1,
                                float q2,
                                float q3,
                                float roll,
                                float pitch,
                                float yaw,
                                float w_x,
                                float w_y,
                                float w_z) = 0;

            // Controller run
            virtual void run(const double time_step_rk4_) = 0;

            // Getter functions for the thrust values
            virtual float get_t1() const { return control_input(0);}
            virtual float get_t2() const { return control_input(1);}
            virtual float get_t3() const { return control_input(2);}
            virtual float get_t4() const { return control_input(3);}
            virtual float get_t5() const { return control_input(4);}
            virtual float get_t6() const { return control_input(5);}
            virtual float get_t7() const { return control_input(6);}
            virtual float get_t8() const { return control_input(7);}

            
        protected:
            // Inline virtual method to check NaN for scalar values
            virtual void checkNaN(double value, const char* message) const {
                if (std::isnan(value)) {
                    throw std::runtime_error(message);
                }
            }

            // Inline template method to check NaN for Eigen matrices
            template <typename Derived>
            void checkNaN(const Eigen::MatrixBase<Derived>& matrix, const char* message) const {
                if (!matrix.allFinite()) {
                    throw std::runtime_error(message);
                }
            }

            // Thrust values - Control Input from the controller.
            Eigen::Vector<float, 8> control_input;             

    };

} // namespace _control_algorithm_base_

#endif  // CONTROL_ALGORITHM_BASE_HPP_