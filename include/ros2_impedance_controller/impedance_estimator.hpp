// Copyright (c) 2026, qleonardolp
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef ROS2_IMPEDANCE_CONTROLLER__IMPEDANCE_ESTIMATOR_HPP_
#define ROS2_IMPEDANCE_CONTROLLER__IMPEDANCE_ESTIMATOR_HPP_

#include <sys/types.h>
#include <cstdint>

#include "ros2_impedance_controller/common_definitions.hpp"

namespace ros2_impedance_controller
{
const double kDeviationThreshold = 0.002;
const double kTwistDevThreshold = 0.030;
const double kAccelDevThreshold = 0.300;
const double kIntEffortThreshold = 2.00;

const uint8_t kParamsDim = 4;  // [k d m b]

/**
 * @brief Finite State Machine enumeration.
 *
 * Classify the system dynamics between five (5) options:
 *
 * NULLSPACE: `e`, `de`, and `dde` (or `f_int`) = 0
 *
 * FREE_MOTION: `f_int` = 0
 *
 * DYNAMIC_INT: none = 0 (fallback for most of combinations)
 *
 * STATIC_INT: `de` and `dde` = 0
 *
 * EQUILIBRIUM: `e` and `de` = 0
 */
enum class State : uint_fast8_t
{
  NULLSPACE = 0,
  FREE_MOTION,
  DYNAMIC_INT,
  STATIC_INT,
  EQUILIBRIUM
};

/**
 * FSM Look Up Table (LUT)
 */
constexpr State StateLUT[16] = {
  State::DYNAMIC_INT,  // 0000
  State::FREE_MOTION,  // 0001
  State::DYNAMIC_INT,  // 0010
  State::FREE_MOTION,  // 0011
  State::DYNAMIC_INT,  // 0100
  State::FREE_MOTION,  // 0101
  State::STATIC_INT,   // 0110
  State::FREE_MOTION,  // 0111
  State::DYNAMIC_INT,  // 1000
  State::FREE_MOTION,  // 1001
  State::DYNAMIC_INT,  // 1010
  State::FREE_MOTION,  // 1011
  State::EQUILIBRIUM,  // 1100
  State::EQUILIBRIUM,  // 1101
  State::NULLSPACE,    // 1110: NULLSPACE
  State::NULLSPACE     // 1111: NULLSPACE (highest priority)
};

/**
 * \brief Concurrent Learning-based Z Estimator for Adaptive Control.
 */
class ImpedanceEstimator
{
public:
  ImpedanceEstimator(uint window_size, uint axis, double delta_t);

  /**
   * @brief Update FSM state according with thresholds.
   */
  int update_state(
    const Vector6d deviation, const Vector6d twist, const Vector6d accel, const Vector6d wrench);

  int update();

  int update_simulation(const Vector12d state, const Vector12d reference, const Vector6d wrench);

  /**
   * @brief Return solution
   */
  Eigen::Vector4d get_solution() { return theta_hat_; }

  uint_fast8_t get_fsm_state() { return static_cast<uint_fast8_t>(fsm_current_state_); }

  double get_state_sim() { return x_sim_(0); }

  double get_omega() { return est_omega_; }

  double get_factor() { return est_factor_; }

  double get_error() { return est_error_; }

private:
  bool debug_{true};

  uint window_;
  uint axis_;
  double delta_t_;

  State fsm_current_state_;  // Finite State Machine current state

  void fill_nullspace_point();

  void fill_free_motion_point();

  void fill_dynamic_point();

  void fill_static_point();

  void fill_equilibrium_point();

  // Class method pointer
  using Functor = void (ImpedanceEstimator::*)();

  // Dispatch Table
  static constexpr Functor threshold_table_[] = {
    &ImpedanceEstimator::fill_nullspace_point,    // 0: NULLSPACE
    &ImpedanceEstimator::fill_free_motion_point,  // 1: FREE_MOTION
    &ImpedanceEstimator::fill_dynamic_point,      // 2: DYNAMIC_INT
    &ImpedanceEstimator::fill_static_point,       // 3: STATIC_INT
    &ImpedanceEstimator::fill_equilibrium_point   // 4: EQUILIBRIUM
  };

  // State Variable Filter (2nd order low-pass)
  Eigen::Matrix2d A_svf_;  // SVF state space A
  Eigen::Vector2d B_svf_;  // SVF state space B

  Eigen::Vector2d e_state_;  // Using 'ddx' as the input
  Eigen::Vector2d fint_state_;

  Eigen::Vector2d de_state_;     // State derivative
  Eigen::Vector2d dfint_state_;  // State derivative

  // State space simulation
  // We simulate the ideal impedance, with the designed k, d, and 'm' guess
  Eigen::Matrix2d A_sim_;
  Eigen::Matrix2d B_sim_;
  Eigen::Vector2d x_sim_;
  Eigen::Vector2d u_sim_;

  uint integrator_counter_;

  /**
   * Concurrent Learning for Convergence in Adaptive Control
   * without Persistency of Excitation
   */
  uint_fast8_t num_stored_;
  int subst_idx_;  // Substitution index

  double est_error_;
  double min_lambda_;      // temporary min lambda
  double lowest_lambda_;   // `H` lowest eigen value
  double lambda_ffactor_;  // lowest eigen value with forgetting factor
  double twist_filt_;
  double dev_filt_;
  double fint_new_;  // f_{int} new sample (filtered)

  double est_omega_;   // estimated natural frequency
  double est_factor_;  // estimated damping factor

  Eigen::Vector4d zspace_new_point_;                         // zspace (e, de, dde) new point
  Eigen::Matrix4d zTz_new_;                                  // z.T * z (new)
  Eigen::Matrix4d H_;                                        // information matrix
  Eigen::Matrix4d H_temp_;                                   // Temporary information matrix
  Eigen::MatrixXd zspace_stack_;                             // zspace point time stack (Z)
  Eigen::VectorXd fint_stack_;                               // f_{int} time stack (F)
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix4d> solver_H_;  // H EigenSolver

  Eigen::Vector4d grad_;       // Gradient (descent) vector
  Eigen::Matrix4d Gamma_;      // Learning rate matrix
  Eigen::Vector4d theta_hat_;  // Estimated params [k, d, m, b]
  Eigen::Vector4d dt_theta_;   // Estimate derivative
  Eigen::Vector4d theta_ub_;   // Estimate upper bounds
  Eigen::Vector4d theta_lb_;   // Estimate lower bounds
};

}  // namespace ros2_impedance_controller

#endif  // ROS2_IMPEDANCE_CONTROLLER__IMPEDANCE_ESTIMATOR_HPP_
