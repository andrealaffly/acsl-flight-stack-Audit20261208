/**************************************************************************
 * File:        piecewise_polynomial_trajectory.cpp
 * Author:      girimugundankumar
 * Email:       girimugundan@vt.edu
 * Date:        June 27, 2024
 * 
 * Description: Implementation of the piecewise polynomial trajectory. The 
 *              code to generate this was written in Matlab by Matti called
 *              minimum jerk trajectory.
 * 
 * GitHub:      https://github.com/girimugundankumar/acsl-flight-stack.git
 **************************************************************************/

#include "piecewise_polynomial_trajectory.hpp"

namespace _piecewise_polynomial_trajectory_{

    // Constructor
    piecewice_polynomial_trajectory::piecewice_polynomial_trajectory(flight_params* p) : flight_params_ptr(p)
    {
        // Setup the polynomial coefficeient matrices
        setPolynomialCoefficientMatrices();

    }

    // Function to assign polynomial coefficients to designated variables
    std::vector<Eigen::MatrixXd> piecewice_polynomial_trajectory::polyCoefAssigning
    (const std::vector<std::vector<double>>& poly_coeff_matrix_in) 
    {
        // Get the size of the input matrix
        int rows = poly_coeff_matrix_in.size();
        int cols = poly_coeff_matrix_in[0].size();
        
        // Calculate the size of the output matrices
        int out_rows = rows / 3;
        
        // Initialize output matrices for x, y, and z variables
        Eigen::MatrixXd poly_coeff_matrix_out_x(out_rows, cols);
        Eigen::MatrixXd poly_coeff_matrix_out_y(out_rows, cols);
        Eigen::MatrixXd poly_coeff_matrix_out_z(out_rows, cols);
        
        // Assign polynomial coefficients to designated variables
        for (int i = 0; i < out_rows; ++i) {
            for (int j = 0; j < cols; ++j) {
            poly_coeff_matrix_out_x(i, j) = poly_coeff_matrix_in[3 * i][j];
            poly_coeff_matrix_out_y(i, j) = poly_coeff_matrix_in[3 * i + 1][j];
            poly_coeff_matrix_out_z(i, j) = poly_coeff_matrix_in[3 * i + 2][j];
            }
        }
        
        // Return the output matrices
        return {poly_coeff_matrix_out_x, poly_coeff_matrix_out_y, poly_coeff_matrix_out_z};
    }

    void piecewice_polynomial_trajectory::setPolynomialCoefficientMatrices()
    {
        const auto& pp_coefficients = flight_params_ptr->traj_params.piecewise_polynomial_coefficients_;
        
        // Call polyCoefAssigning to assign polynomial coefficients to designated variables
        auto position_coefs = polyCoefAssigning(pp_coefficients);

        // Extract coefficients for x, y, and z components
        position_coef_x_ = position_coefs[0];
        position_coef_y_ = position_coefs[1];
        position_coef_z_ = position_coefs[2];

        // Compute velocity coefficients
        velocity_coef_x_ = polyDerMatrix(position_coef_x_);
        velocity_coef_y_ = polyDerMatrix(position_coef_y_);
        velocity_coef_z_ = polyDerMatrix(position_coef_z_);

        // Compute acceleration coefficients
        acceleration_coef_x_ = polyDerMatrix(velocity_coef_x_);
        acceleration_coef_y_ = polyDerMatrix(velocity_coef_y_);
        acceleration_coef_z_ = polyDerMatrix(velocity_coef_z_);

        // Compute jerk coefficients
        jerk_coef_x_ = polyDerMatrix(acceleration_coef_x_);
        jerk_coef_y_ = polyDerMatrix(acceleration_coef_y_);
        jerk_coef_z_ = polyDerMatrix(acceleration_coef_z_);

    }

    // Adjusts the time to be fed to the various polynomials and identifies the segment of the trajectory
    std::pair<double, int> piecewice_polynomial_trajectory::polynomialTimeAdjusted(double time)
    {
        int segment = 0;
        double time_adjusted = 0.0;

        for (int i = 0; i < flight_params_ptr->traj_params.num_waypts - 1; ++ i)
        {
            if (time >= flight_params_ptr->traj_params.waypoint_times_[i] 
                && time <= flight_params_ptr->traj_params.waypoint_times_[i + 1])
            {
                segment = i;
                time_adjusted = time - flight_params_ptr->traj_params.waypoint_times_[segment];
                return {time_adjusted, segment};        
            }
        }

        return {time_adjusted, segment};
    }



    void piecewice_polynomial_trajectory::updateUserDefinedTrajectory(double controller_time)
    {
        // Adjust the current controller time so that the piecewise polynomial trajectory starts at 0s. 
        // The coefffiecnts are generated in matlab assuming we start at 0.
        internal_time = controller_time - flight_params_ptr->start_time;

        // Adjust time and identify segment
        // NOTE: If the current time has passed the last waypoint time, then segment_ = 0;
        std::tie(internal_time_adjusted, segment_) = polynomialTimeAdjusted(internal_time);

        // If the internal time has passed the last waypoint time but it is lesser than the landing start time,
        // Set the trajectory to perform HOVER in the last position of the trajectory
        if(internal_time >= flight_params_ptr->traj_params.waypoint_times_.back() && 
           controller_time < flight_params_ptr->landing_start_time)
        {
            setUserDefinedPosition(user_defined_position_previous_);
            setUserDefinedVelocity(Vector3d::Zero());
            setUserDefinedAcceleration(Vector3d::Zero());
        }
        // If the controller_time has passed the landing start time but not the landing end time,
        // perform the LANDING maneuver
        else if (controller_time >= flight_params_ptr->landing_start_time && 
                 controller_time < flight_params_ptr->landing_end_time)
        {
            setUserDefinedPosition(Vector3d(user_defined_position_previous_[0],
                                            user_defined_position_previous_[1],
                                            evaluatePolynomial(landing_position_coef_z_,
                                            controller_time - flight_params_ptr->landing_start_time )));

            // Evaluate and update user_defined_velocity_
            setUserDefinedVelocity(Vector3d(0.0,
                                            0.0,
                                            evaluatePolynomial(landing_velocity_coef_z_,
                                            controller_time - flight_params_ptr->landing_start_time )));

            // Evaluate and update user_defined_acceleration_
            setUserDefinedAcceleration(Vector3d(0.0,
                                                0.0,
                                                evaluatePolynomial(landing_velocity_coef_z_,
                                                controller_time - flight_params_ptr->landing_start_time )));
        }    
        // If the current time has passed the landing end time, stay at the origin       
        else if (controller_time >= flight_params_ptr->landing_end_time)
        {
            setUserDefinedPosition(Vector3d::Zero());
            setUserDefinedVelocity(Vector3d::Zero());
            setUserDefinedAcceleration(Vector3d::Zero());
        }
        // If any of the above conditions are not met, follow the user defined trajectory
        else 
        {
            // Evaluate and update user_defined_position_
            setUserDefinedPosition(Vector3d(
            evaluatePolynomial(position_coef_x_.row(segment_), internal_time_adjusted),
            evaluatePolynomial(position_coef_y_.row(segment_), internal_time_adjusted),
            evaluatePolynomial(position_coef_z_.row(segment_), internal_time_adjusted)));

            // Evaluate and update user_defined_velocity_
            setUserDefinedVelocity(Vector3d(
            evaluatePolynomial(velocity_coef_x_.row(segment_), internal_time_adjusted),
            evaluatePolynomial(velocity_coef_y_.row(segment_), internal_time_adjusted),
            evaluatePolynomial(velocity_coef_z_.row(segment_), internal_time_adjusted)));

            // Evaluate and update user_defined_acceleration_
            setUserDefinedAcceleration(Vector3d(
            evaluatePolynomial(acceleration_coef_x_.row(segment_), internal_time_adjusted),
            evaluatePolynomial(acceleration_coef_y_.row(segment_), internal_time_adjusted),
            evaluatePolynomial(acceleration_coef_z_.row(segment_), internal_time_adjusted)));
        }

        // Update user_defined_position_previous_
        user_defined_position_previous_ = getUserDefinedPosition();
    }


} // namespace _piecewise_polynomial_trajectory_