#pragma once

#include <array>
#include <Eigen/Core>

namespace swerve_controller {
    struct ModulePosition {
        double x;
        double y;
    };

    struct ModuleState {
        double speed;
        double angle;
    };

    class SwerveKinematics {
    public:
        static constexpr double DEFAULT_MIN_STEERING_ANGLE = -1.57;
        static constexpr double DEFAULT_MAX_STEERING_ANGLE = 1.57;
        static constexpr double SPEED_DEADBAND = 1e-3;

        explicit SwerveKinematics(
            const Eigen::Matrix<double, 4, 2>& module_positions,
            double min_steering_angle = DEFAULT_MIN_STEERING_ANGLE,
            double max_steering_angle = DEFAULT_MAX_STEERING_ANGLE
        );

        void set_steering_limits(double min_angle, double max_angle);

        [[nodiscard]] static double slew_rate_limit(
            double current_angle,
            double target_angle,
            double max_velocity,
            double dt
        );

        [[nodiscard]] std::array<ModuleState, 4> inverse(
            const Eigen::Vector2d& linear_velocity,
            double angular_velocity,
            const Eigen::Vector4d& current_angles
        ) const;

    private:
        Eigen::Matrix<double, 4, 2> module_positions;
        Eigen::Matrix<double, 2, 4> module_tangents;
        double min_steering_angle;
        double max_steering_angle;

        void optimize(ModuleState& state, double current_angle) const;
    };
}
