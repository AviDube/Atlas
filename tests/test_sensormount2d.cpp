#include "math/Pose2D.hpp"
#include "math/Vector2D.hpp"
#include "sensors/SensorMount2D.hpp"
#include "test_utils.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
#include <numbers>

void test_default_mounting_configuration() {
    const SensorMount2D default_mount;
    assert(approx_equal(default_mount.get_mount_pose().get_position(), Vector2D(0.0, 0.0)));
    assert(approx_equal(default_mount.get_mount_pose().get_heading(), 0.0));

    const Pose2D robot_pose(Vector2D(3.5, -2.0), std::numbers::pi / 3.0);
    const Pose2D sensor_world = default_mount.get_world_pose(robot_pose);
    assert(approx_equal(sensor_world.get_position(), robot_pose.get_position()));
    assert(approx_equal(sensor_world.get_heading(), robot_pose.get_heading()));
}

void test_custom_mounting_configuration() {
    constexpr double pi = std::numbers::pi;

    const Pose2D custom_pose(Vector2D(0.4, -0.15), pi / 6.0);
    const SensorMount2D mount_1(custom_pose);
    assert(approx_equal(mount_1.get_mount_pose().get_position(), Vector2D(0.4, -0.15)));
    assert(approx_equal(mount_1.get_mount_pose().get_heading(), pi / 6.0));

    const Pose2D unnormalized_pose(Vector2D(1.0, 2.0), 1.5 * pi);
    const SensorMount2D mount_2(unnormalized_pose);
    assert(approx_equal(mount_2.get_mount_pose().get_position(), Vector2D(1.0, 2.0)));
    assert(approx_equal(mount_2.get_mount_pose().get_heading(), -0.5 * pi));
}

void test_sensor_world_position() {
    constexpr double pi = std::numbers::pi;

    const SensorMount2D forward_mount(Pose2D(Vector2D(1.0, 0.0), 0.0));
    const Pose2D robot_origin_rot(Vector2D(0.0, 0.0), pi / 2.0);
    assert(approx_equal(forward_mount.get_world_pose(robot_origin_rot).get_position(), Vector2D(0.0, 1.0)));

    // Translated and rotated robot at (5.0, -3.0) facing +90 deg, mount at (2.0, 1.0)
    const SensorMount2D offset_mount(Pose2D(Vector2D(2.0, 1.0), -pi / 4.0));
    const Pose2D robot_translated(Vector2D(5.0, -3.0), pi / 2.0);
    assert(approx_equal(offset_mount.get_world_pose(robot_translated).get_position(), Vector2D(4.0, -1.0)));
}

void test_sensor_world_heading_and_wrapping() {
    constexpr double pi = std::numbers::pi;

    // Positive overflow wrap (3pi/4 + pi/2 = 5pi/4 -> -3pi/4)
    const SensorMount2D left_mount(Pose2D(Vector2D(0.0, 0.0), 0.5 * pi));
    const Pose2D robot_pos(Vector2D(1.0, 1.0), 0.75 * pi);
    assert(approx_equal(left_mount.get_world_pose(robot_pos).get_heading(), -0.75 * pi));

    // Negative underflow wrap (-3pi/4 + (-pi/2) = -5pi/4 -> +3pi/4)
    const SensorMount2D right_mount(Pose2D(Vector2D(0.0, 0.0), -0.5 * pi));
    const Pose2D robot_neg(Vector2D(1.0, 1.0), -0.75 * pi);
    assert(approx_equal(right_mount.get_world_pose(robot_neg).get_heading(), 0.75 * pi));
}

void test_measurement_transformation() {
    constexpr double pi = std::numbers::pi;

    // Identity robot and identity mount -> measurement unchanged
    const SensorMount2D id_mount;
    const Pose2D id_robot(Vector2D(0.0, 0.0), 0.0);
    assert(approx_equal(id_mount.measurement_to_world(id_robot, Vector2D(4.0, -1.5)), Vector2D(4.0, -1.5)));

    // Pure translation (robot at (2, 3), mount at (1, -1), measurement (3, 2))
    const SensorMount2D trans_mount(Pose2D(Vector2D(1.0, -1.0), 0.0));
    const Pose2D trans_robot(Vector2D(2.0, 3.0), 0.0);
    assert(approx_equal(trans_mount.measurement_to_world(trans_robot, Vector2D(3.0, 2.0)), Vector2D(6.0, 4.0)));

    // Robot rotation only (robot at (1, 2) facing +pi/2, mount at (1, 0) facing 0, measurement (2, 0))
    const SensorMount2D fwd_mount(Pose2D(Vector2D(1.0, 0.0), 0.0));
    const Pose2D rot_robot(Vector2D(1.0, 2.0), pi / 2.0);
    assert(approx_equal(fwd_mount.measurement_to_world(rot_robot, Vector2D(2.0, 0.0)), Vector2D(1.0, 5.0)));

    // Combined robot rotation + angled sensor mount
    // Robot at (10, 5) facing +pi/2; sensor mounted at local (2, 0) facing -pi/2
    // Sensor world pose = (10, 7) facing 0.0; measurement (3, -1) -> world (13, 6)
    const SensorMount2D angled_mount(Pose2D(Vector2D(2.0, 0.0), -pi / 2.0));
    assert(approx_equal(
        angled_mount.measurement_to_world(Pose2D(Vector2D(10.0, 5.0), pi / 2.0), Vector2D(3.0, -1.0)),
        Vector2D(13.0, 6.0)
    ));
}

void test_negative_mounting_offsets() {
    constexpr double pi = std::numbers::pi;

    // Rear-right sensor at (-0.5, -0.25) facing backwards (-pi)
    // Robot at (2.0, 4.0) facing +pi/2:
    // Local (-0.5, -0.25) rotated +pi/2 -> (0.25, -0.5) -> sensor world pos (2.25, 3.5), heading -pi/2
    // Measurement (1.0, 0.0) along sensor -pi/2 -> world (2.25, 2.5)
    const SensorMount2D rear_mount(Pose2D(Vector2D(-0.5, -0.25), -pi));
    const Pose2D robot_pose(Vector2D(2.0, 4.0), pi / 2.0);

    const Pose2D sensor_world = rear_mount.get_world_pose(robot_pose);
    assert(approx_equal(sensor_world.get_position(), Vector2D(2.25, 3.5)));
    assert(approx_equal(sensor_world.get_heading(), -pi / 2.0));

    const Vector2D hit_world = rear_mount.measurement_to_world(robot_pose, Vector2D(1.0, 0.0));
    assert(approx_equal(hit_world, Vector2D(2.25, 2.5)));
}

void test_zero_measurement() {
    constexpr double pi = std::numbers::pi;

    const SensorMount2D mount(Pose2D(Vector2D(0.75, -0.4), pi / 3.0));
    const Pose2D robot_pose(Vector2D(-4.2, 8.6), -1.1);

    const Vector2D hit_world = mount.measurement_to_world(robot_pose, Vector2D(0.0, 0.0));
    const Vector2D expected_sensor_pos = mount.get_world_pose(robot_pose).get_position();
    assert(approx_equal(hit_world, expected_sensor_pos));
}

int main() {
    test_default_mounting_configuration();
    test_custom_mounting_configuration();
    test_sensor_world_position();
    test_sensor_world_heading_and_wrapping();
    test_measurement_transformation();
    test_negative_mounting_offsets();
    test_zero_measurement();

    std::cout << "All SensorMount2D tests passed!\n";
    return 0;
}
