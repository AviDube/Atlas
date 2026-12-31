#include "sensors/SensorMount2D.hpp"

SensorMount2D::SensorMount2D(Pose2D mount_pose) : mount_pose(mount_pose) {}

Pose2D SensorMount2D::get_world_pose(const Pose2D& robot_world_pose) const {
    return robot_world_pose.local_to_world(mount_pose);
}

Vector2D SensorMount2D::measurement_to_world(const Pose2D& robot_world_pose, const Vector2D& sensor_measurement) const {
    Pose2D sensor_mount_world = get_world_pose(robot_world_pose);
    return sensor_mount_world.local_to_world(sensor_measurement);
}

const Pose2D& SensorMount2D::get_mount_pose() const {
    return mount_pose;
}