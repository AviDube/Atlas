#pragma once
#include "math/Vector2D.hpp"
#include "math/Pose2D.hpp"

class SensorMount2D {
public:

    SensorMount2D() = default;

    explicit SensorMount2D(Pose2D mount_pose);

    [[nodiscard]] Pose2D get_world_pose(const Pose2D& robot_world_pose) const;

    [[nodiscard]] Vector2D measurement_to_world(const Pose2D& robot_world_pose, const Vector2D& sensor_measurement) const;

    [[nodiscard]] const Pose2D& get_mount_pose() const;

private:
    Pose2D mount_pose;
};