#pragma once
#include "Vector2D.hpp"
#include <iosfwd>

class Pose2D {
public:
    Pose2D() = default;

    Pose2D(Vector2D position, double heading);

    [[nodiscard]] Vector2D local_to_world(const Vector2D& local_point) const;
    [[nodiscard]] Pose2D local_to_world(const Pose2D& local_pose) const;

    [[nodiscard]] Vector2D world_to_local(const Vector2D& world_point) const;
    [[nodiscard]] Pose2D world_to_local(const Pose2D& world_pose) const;

    [[nodiscard]] const Vector2D& get_position() const;
    [[nodiscard]] double get_heading() const;

private:
    Vector2D position{};
    double heading = 0.0; //radians positive counterclockwise //normalized to [-pi and +pi)
};

std::ostream& operator<<(std::ostream& os, const Pose2D& pose);