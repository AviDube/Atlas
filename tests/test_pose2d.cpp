#include "math/Pose2D.hpp"
#include "math/Vector2D.hpp"
#include "test_utils.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
#include <numbers>
#include <sstream>

void test_pose2d_construction_and_wrapping() {
    constexpr double pi = std::numbers::pi;

    const Pose2D identity(Vector2D(0.0, 0.0), 0.0);
    const Pose2D default_pose;
    assert(approx_equal(identity.get_position(), default_pose.get_position()));
    assert(approx_equal(identity.get_heading(), default_pose.get_heading()));

    Pose2D p1(Vector2D(3.0, -4.0), pi / 4.0);
    assert(approx_equal(p1.get_position(), Vector2D(3.0, -4.0)));
    assert(approx_equal(p1.get_heading(), pi / 4.0));

    Pose2D p_over(Vector2D(0.0, 0.0), 1.5 * pi);
    assert(approx_equal(p_over.get_heading(), -0.5 * pi));

    Pose2D p_under(Vector2D(0.0, 0.0), -1.5 * pi);
    assert(approx_equal(p_under.get_heading(), 0.5 * pi));

    Pose2D p_multi(Vector2D(1.0, 2.0), 4.0 * pi + 0.25);
    assert(approx_equal(p_multi.get_heading(), 0.25));

    Pose2D p_pi(Vector2D(0.0, 0.0), pi);
    assert(approx_equal(p_pi.get_heading(), -pi));

    Pose2D p_neg_pi(Vector2D(0.0, 0.0), -pi);
    assert(approx_equal(p_neg_pi.get_heading(), -pi));
}

void test_pose2d_transformations() {
    constexpr double pi = std::numbers::pi;

    Pose2D identity(Vector2D(0.0, 0.0), 0.0);
    Vector2D pt(2.0, 3.0);
    assert(approx_equal(identity.local_to_world(pt), pt));
    assert(approx_equal(identity.world_to_local(pt), pt));

    Pose2D trans_only(Vector2D(10.0, -5.0), 0.0);
    assert(approx_equal(trans_only.local_to_world(Vector2D(2.0, 3.0)), Vector2D(12.0, -2.0)));
    assert(approx_equal(trans_only.world_to_local(Vector2D(12.0, -2.0)), Vector2D(2.0, 3.0)));

    // Rotation (+90 degrees / pi/2)
    Pose2D rot_only(Vector2D(0.0, 0.0), pi / 2.0);
    assert(approx_equal(rot_only.local_to_world(Vector2D(1.0, 0.0)), Vector2D(0.0, 1.0)));
    assert(approx_equal(rot_only.world_to_local(Vector2D(0.0, 1.0)), Vector2D(1.0, 0.0)));

    // Combined translation and rotation (+90 degrees at (2, 3))
    Pose2D pose(Vector2D(2.0, 3.0), pi / 2.0);
    Vector2D local_pt(1.0, 0.0);
    Vector2D expected_world(2.0, 4.0);
    assert(approx_equal(pose.local_to_world(local_pt), expected_world));
    assert(approx_equal(pose.world_to_local(expected_world), local_pt));

    // Origin invariance: local (0, 0) is always pose.position in world;
    assert(approx_equal(pose.local_to_world(Vector2D(0.0, 0.0)), Vector2D(2.0, 3.0)));
    assert(approx_equal(pose.world_to_local(Vector2D(2.0, 3.0)), Vector2D(0.0, 0.0)));

    // Round-trip invertibility
    Pose2D arbitrary_pose(Vector2D(-7.25, 14.8), -1.123456);
    Vector2D arbitrary_pt(5.5, -9.1);
    Vector2D to_world = arbitrary_pose.local_to_world(arbitrary_pt);
    Vector2D back_to_local = arbitrary_pose.world_to_local(to_world);
    assert(approx_equal(back_to_local, arbitrary_pt));
}

void test_pose2d_pose_transformations() {
    constexpr double pi = std::numbers::pi;

    const Pose2D identity(Vector2D(0.0, 0.0), 0.0);
    const Pose2D target(Vector2D(4.0, -2.0), pi / 3.0);

    Pose2D id_to_world = identity.local_to_world(target);
    assert(approx_equal(id_to_world.get_position(), target.get_position()));
    assert(approx_equal(id_to_world.get_heading(), target.get_heading()));

    Pose2D self_id_to_world = target.local_to_world(identity);
    assert(approx_equal(self_id_to_world.get_position(), target.get_position()));
    assert(approx_equal(self_id_to_world.get_heading(), target.get_heading()));

    // Self-transform via world_to_local yields identity
    Pose2D self_local = target.world_to_local(target);
    assert(approx_equal(self_local.get_position(), Vector2D(0.0, 0.0)));
    assert(approx_equal(self_local.get_heading(), 0.0));

    // Known geometric composition (translation + rotation)
    Pose2D robot(Vector2D(1.0, 2.0), pi / 2.0);
    Pose2D sensor_local(Vector2D(0.5, 0.0), -pi / 2.0);
    Pose2D sensor_world = robot.local_to_world(sensor_local);
    assert(approx_equal(sensor_world.get_position(), Vector2D(1.0, 2.5)));
    assert(approx_equal(sensor_world.get_heading(), 0.0));

    Pose2D recovered_sensor = robot.world_to_local(sensor_world);
    assert(approx_equal(recovered_sensor.get_position(), sensor_local.get_position()));
    assert(approx_equal(recovered_sensor.get_heading(), sensor_local.get_heading()));

    // Heading wrap-around across +/- pi
    Pose2D base_pos_wrap(Vector2D(0.0, 0.0), 0.75 * pi);
    Pose2D local_pos_wrap(Vector2D(1.0, 0.0), 0.5 * pi);
    Pose2D res_pos_wrap = base_pos_wrap.local_to_world(local_pos_wrap);
    assert(approx_equal(res_pos_wrap.get_heading(), -0.75 * pi));

    // Negative underflow: -3pi/4 + (-pi/2) = -5pi/4 -> wraps to +3pi/4
    Pose2D base_neg_wrap(Vector2D(0.0, 0.0), -0.75 * pi);
    Pose2D local_neg_wrap(Vector2D(1.0, 0.0), -0.5 * pi);
    Pose2D res_neg_wrap = base_neg_wrap.local_to_world(local_neg_wrap);
    assert(approx_equal(res_neg_wrap.get_heading(), 0.75 * pi));

    // Subtraction wrap-around in world_to_local:
    Pose2D rel_wrap = base_pos_wrap.world_to_local(res_pos_wrap);
    assert(approx_equal(rel_wrap.get_position(), Vector2D(1.0, 0.0)));
    assert(approx_equal(rel_wrap.get_heading(), 0.5 * pi));

    // Exact pi boundary: pi/2 + pi/2 -> magnitude is pi (normalizes to -pi)
    Pose2D half_pi(Vector2D(0.0, 0.0), 0.5 * pi);
    Pose2D pi_sum = half_pi.local_to_world(half_pi);
    assert(approx_equal(std::abs(pi_sum.get_heading()), pi));

    // Round-trip invertibility with arbitrary poses
    Pose2D pose_a(Vector2D(-6.4, 11.2), 2.35);
    Pose2D pose_b(Vector2D(3.1, -8.7), -2.85);

    Pose2D b_in_world = pose_a.local_to_world(pose_b);
    Pose2D b_back_in_a = pose_a.world_to_local(b_in_world);
    assert(approx_equal(b_back_in_a.get_position(), pose_b.get_position()));
    assert(approx_equal(b_back_in_a.get_heading(), pose_b.get_heading()));

    Pose2D b_in_a = pose_a.world_to_local(pose_b);
    Pose2D b_back_in_world = pose_a.local_to_world(b_in_a);
    assert(approx_equal(b_back_in_world.get_position(), pose_b.get_position()));
    assert(approx_equal(b_back_in_world.get_heading(), pose_b.get_heading()));

    // Associativity of chaining: (A * B) * C == A * (B * C)
    Pose2D pose_c(Vector2D(1.5, 2.5), 1.9);
    Pose2D left_assoc = (pose_a.local_to_world(pose_b)).local_to_world(pose_c);
    Pose2D right_assoc = pose_a.local_to_world(pose_b.local_to_world(pose_c));
    assert(approx_equal(left_assoc.get_position(), right_assoc.get_position()));
    assert(approx_equal(left_assoc.get_heading(), right_assoc.get_heading()));
}

void test_pose2d_ostream() {
    Pose2D pose(Vector2D(1.5, -2.5), 0.5);
    std::ostringstream oss;
    oss << pose;

    std::ostringstream expected_vec;
    expected_vec << pose.get_position();
    std::string expected = "Position: " + expected_vec.str() + " Heading : 0.5";

    assert(oss.str() == expected);
}

int main() {
    test_pose2d_construction_and_wrapping();
    test_pose2d_transformations();
    test_pose2d_pose_transformations();
    test_pose2d_ostream();

    std::cout << "All Pose2D tests passed!\n";
    return 0;
}