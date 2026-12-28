#include "math/Vector2D.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
#include <sstream>
#include <stdexcept>

bool approx_equal(double a, double b, double eps = 1e-9) {
    return std::fabs(a - b) < eps;
}

void test_constructors_and_comparison() {
    Vector2D v_default;
    assert(v_default.get_x() == 0.0 && v_default.get_y() == 0.0);

    Vector2D a(1.0, 2.0);
    Vector2D b(1.0, 5.0);
    Vector2D c(2.0, 0.0);

    assert(a == Vector2D(1.0, 2.0));
    assert(a != b);
    assert(a < b);
    assert(b < c);
    assert(c > a);
}

void test_arithmetic() {
    Vector2D v1(3.0, 4.0);
    Vector2D v2(1.0, 2.0);

    assert((v1 + v2) == Vector2D(4.0, 6.0));
    assert((v1 - v2) == Vector2D(2.0, 2.0));
    assert((v1 * 2.0) == Vector2D(6.0, 8.0));
    assert((2.0 * v1) == Vector2D(6.0, 8.0)); 
    assert((v1 / 2.0) == Vector2D(1.5, 2.0));

    Vector2D v3(1.0, 1.0);
    v3 += v2;
    assert(v3 == Vector2D(2.0, 3.0));
}

void test_vector_math_and_exceptions() {
    Vector2D v(3.0, 4.0);
    assert(approx_equal(v.squared_magnitude(), 25.0));
    assert(approx_equal(v.magnitude(), 5.0));

    bool threw = false;
    try {
        v /= 0.0;
    } catch (const std::invalid_argument&) {
        threw = true;
    }
    assert(threw);
}

void test_ostream() {
    std::ostringstream oss;
    oss << Vector2D(3.5, -2.0);
    assert(oss.str() == "(3.5, -2)");
}

void test_dotproduct() {
    Vector2D v1(3.0, 4.0);
    Vector2D v2(2.0, 1.0);
    Vector2D v3(1.0, 0.0);
    Vector2D v4(0.0, 1.0);

    assert(approx_equal(v1.dot_product(v2), 10));
    assert(approx_equal(v3.dot_product(v4), 0));
    assert(v1.perpendicular(v2) == false);
    assert(v3.perpendicular(v4) == true);
}

void test_normalize() {
    Vector2D v1(3.0, 4.0);
    Vector2D v2(-5.0, 0.0);
    Vector2D v3(0.0, 0.0);

    assert(v1.normalize() == Vector2D(0.6, 0.8));
    assert(v2.normalized() == Vector2D(-1.0, 0.0));
    assert(v3.normalize() == Vector2D(0.0, 0.0));
}

int main() {
    test_constructors_and_comparison();
    test_arithmetic();
    test_vector_math_and_exceptions();
    test_dotproduct();
    test_normalize();
    test_ostream();

    std::cout << "All Vector2D tests passed!\n";
    return 0;
}
