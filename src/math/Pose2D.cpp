#include "math/Pose2D.hpp"
#include "math/Matrix2D.hpp"
#include <cmath>
#include <numbers>
#include <ostream>

namespace {
    constexpr double pi = std::numbers::pi;
}

Pose2D::Pose2D(Vector2D position, double heading)
    : position(position), heading(std::remainder(heading, 2 * pi)) {
    if (this->heading == pi) {
        this->heading = -pi;
    }
}

Vector2D Pose2D::local_to_world(const Vector2D& local_point) const {
    const Matrix2D R(heading);
    return position + (R * local_point);
}

Pose2D Pose2D::local_to_world(const Pose2D& local_pose) const {
    const Vector2D world_position = local_to_world(local_pose.get_position());
    return Pose2D(world_position, get_heading() + local_pose.get_heading());
}

Vector2D Pose2D::world_to_local(const Vector2D& world_point) const {
    const Matrix2D R(heading);
    return R.transpose() * (world_point - position);
}

Pose2D Pose2D::world_to_local(const Pose2D& world_pose) const {
    const Vector2D local_position = world_to_local(world_pose.get_position());
    return Pose2D(local_position, world_pose.get_heading() - get_heading());
}

const Vector2D& Pose2D::get_position() const {
    return position;
}

double Pose2D::get_heading() const {
    return heading;
}

std::ostream& operator<<(std::ostream& os, const Pose2D& pose){
    return os << "Position: " << pose.get_position() << " Heading : " << pose.get_heading();
}
