#include "swerve_controller/swerve_kinematics.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <ranges>
#include <angles/angles.h>

namespace swerve_controller {
    SwerveKinematics::SwerveKinematics(
        const Eigen::Matrix<double, 4, 2>& module_positions,
        const double min_steering_angle,
        const double max_steering_angle
    )
        : module_positions(module_positions),
          min_steering_angle(min_steering_angle),
          max_steering_angle(max_steering_angle) {
        static const auto rotation_matrix = Eigen::Matrix2d({
            {0.0, 1.0},
            {-1.0, 0.0},
        });

        /*
        flips the first & second columns, multiplying the second one by -1, then transpose it.

        e.g. given a wheel base of 4 and a track width of 3, you would get
        [  2   1.5 ]             [ -1.5   2 ]
        [  2  -1.5 ]           = [  1.5   2 ]
        [ -2   1.5 ] [  0  1 ]   [ -1.5  -2 ]
        [ -2  -1.5 ] [ -1  0 ]   [  1.5  -2 ]

        [ -1.5   2 ]^T
        [  1.5   2 ]
        [ -1.5  -2 ]   = [ -1.5  1.5  -1.5  1.5 ]
        [  1.5  -2 ]     [  2    2    -2    -2  ]

        this is precomputed to improve the performance of the IK
        */

        const auto transformed = module_positions * rotation_matrix;
        module_tangents = transformed.transpose();
    }

    void SwerveKinematics::set_steering_limits(const double min_angle, const double max_angle) {
        min_steering_angle = min_angle;
        max_steering_angle = max_angle;
    }

    double SwerveKinematics::slew_rate_limit(
        const double current_angle,
        const double target_angle,
        const double max_velocity,
        const double dt
    ) {
        if (std::isnan(max_velocity) || max_velocity <= 0.0) {
            return target_angle;
        }

        const double max_step = max_velocity * std::max(0.0, dt);
        return current_angle + std::clamp(target_angle - current_angle, -max_step, max_step);
    }

    std::array<ModuleState, 4> SwerveKinematics::inverse(
        const Eigen::Vector2d& linear_velocity,
        const double angular_velocity,
        const Eigen::Vector4d& current_angles
    ) const {
        std::array<ModuleState, 4> states = {};

        const auto wheel_velocities = module_tangents * angular_velocity;
        const bool has_limits = !std::isnan(min_steering_angle) && !std::isnan(max_steering_angle);

        for (auto&& [i, state] : std::views::enumerate(states)) {
            const auto wheel_velocity = wheel_velocities.col(i) + linear_velocity;

            state.speed = wheel_velocity.norm();
            state.angle = std::atan2(wheel_velocity.y(), wheel_velocity.x());

            if (state.speed <= SPEED_DEADBAND) {
                state.speed = 0.0;
                state.angle = has_limits
                    ? std::clamp(current_angles[i], min_steering_angle, max_steering_angle)
                    : current_angles[i];
            } else {
                optimize(state, current_angles[i]);
            }
        }

        return states;
    }

    void SwerveKinematics::optimize(ModuleState& state, const double current_angle) const {
        if (std::isnan(min_steering_angle) || std::isnan(max_steering_angle)) {
            if (const double angle_diff = angles::shortest_angular_distance(current_angle, state.angle);
                std::abs(angle_diff) > std::numbers::pi / 2.0) {
                state.speed = -state.speed;
                state.angle = angles::normalize_angle(state.angle + std::numbers::pi);
            }
            return;
        }

        const double base_angle = angles::normalize_angle(state.angle);

        struct Candidate {
            double angle;
            double speed;
        };

        const std::array<Candidate, 3> candidates = {{
            {base_angle, state.speed},
            {base_angle - std::numbers::pi, -state.speed},
            {base_angle + std::numbers::pi, -state.speed},
        }};

        constexpr double ERR_EPS = 1e-6;

        double best_angle = std::clamp(candidates[0].angle, min_steering_angle, max_steering_angle);
        double best_speed = candidates[0].speed;
        double best_err = std::abs(candidates[0].angle - best_angle);
        double best_travel = std::abs(best_angle - current_angle);

        for (std::size_t idx = 1; idx < candidates.size(); ++idx) {
            const double clamped = std::clamp(candidates[idx].angle, min_steering_angle, max_steering_angle);
            const double err = std::abs(candidates[idx].angle - clamped);
            const double travel = std::abs(clamped - current_angle);

            if (err + ERR_EPS < best_err ||
                (std::abs(err - best_err) <= ERR_EPS && travel + ERR_EPS < best_travel)) {
                best_angle = clamped;
                best_speed = candidates[idx].speed;
                best_err = err;
                best_travel = travel;
            }
        }

        state.angle = best_angle;
        state.speed = best_speed;
    }
}
