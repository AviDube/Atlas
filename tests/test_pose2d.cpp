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
    test_pose2d_ostream();

    std::cout << "All Pose2D tests passed!\n";
    return 0;
}