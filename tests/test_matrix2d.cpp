#include "test_utils.hpp"
#include <cassert>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <numbers>

void test_constructors() {
    Matrix2D m_default;
    assert(approx_equal(m_default(0, 0), 1.0));
    assert(approx_equal(m_default(0, 1), 0.0));
    assert(approx_equal(m_default(1, 0), 0.0));
    assert(approx_equal(m_default(1, 1), 1.0));

    Matrix2D m(1.0, 2.0, 3.0, 4.0);
    assert(approx_equal(m(0, 0), 1.0));
    assert(approx_equal(m(0, 1), 2.0));
    assert(approx_equal(m(1, 0), 3.0));
    assert(approx_equal(m(1, 1), 4.0));

    const double half_pi = std::numbers::pi / 2.0;
    Matrix2D rot90(half_pi);
    Matrix2D expected_rot90(0.0, -1.0, 1.0, 0.0);
    assert(approx_equal(rot90, expected_rot90));

    Matrix2D rot0(0.0);
    assert(approx_equal(rot0, m_default));
}

void test_element_access_and_exceptions() {
    Matrix2D m(1.0, 2.0, 3.0, 4.0);
    m(0, 1) = 9.5;
    m(1, 0) = -4.2;
    assert(approx_equal(m(0, 1), 9.5));
    assert(approx_equal(m(1, 0), -4.2));

    const Matrix2D cm = m;
    assert(approx_equal(cm(0, 0), 1.0));
    assert(approx_equal(cm(1, 1), 4.0));

    bool threw = false;
    try { (void)m(2, 0); } catch (const std::out_of_range&) { threw = true; }
    assert(threw);

    threw = false;
    try { (void)m(0, 2); } catch (const std::out_of_range&) { threw = true; }
    assert(threw);

    threw = false;
    try { (void)cm(2, 1); } catch (const std::out_of_range&) { threw = true; }
    assert(threw);

    threw = false;
    try { (void)cm(1, 2); } catch (const std::out_of_range&) { threw = true; }
    assert(threw);
}

void test_transpose_and_determinant() {
    Matrix2D m(1.0, 2.0, 3.0, 4.0);

    Matrix2D mt = m.transpose();
    Matrix2D expected_mt(1.0, 3.0, 2.0, 4.0);
    assert(approx_equal(mt, expected_mt));
    assert(approx_equal(mt.transpose(), m));

    assert(approx_equal(m.determinant(), -2.0));

    Matrix2D singular(2.0, 4.0, 1.0, 2.0);
    assert(approx_equal(singular.determinant(), 0.0));
    
    Matrix2D rot(0.75);
    assert(approx_equal(rot.determinant(), 1.0));
}

void test_matrix_vector_multiplication() {
    Matrix2D m(1.0, 2.0, 3.0, 4.0);
    Vector2D v(5.0, 6.0);

    // [1*5 + 2*6, 3*5 + 4*6] = [17, 39]
    Vector2D res = m * v;
    assert(approx_equal(res, Vector2D(17.0, 39.0)));

    // Identity transformation leaves vector unchanged
    Matrix2D id;
    assert(approx_equal(id * v, v));

    // Zero vector stays zero
    Vector2D zero(0.0, 0.0);
    assert(approx_equal(m * zero, zero));

    // 90-degree rotation of (1, 0) -> (0, 1)
    Matrix2D rot90(std::numbers::pi / 2.0);
    assert(approx_equal(rot90 * Vector2D(1.0, 0.0), Vector2D(0.0, 1.0)));

    //-90-degree rotation of (1, 0) -> (0, -1)
    Matrix2D rot_neg90(-std::numbers::pi / 2.0);
    assert(approx_equal(rot_neg90 * Vector2D(1.0, 0.0),
                        Vector2D(0.0, -1.0)));

    Matrix2D R(std::numbers::pi / 3);
    Vector2D rotated = R * v;
    assert(approx_equal(rotated.magnitude(), v.magnitude()));

    Vector2D expected(-2.6961524227066, 7.330127018);
    assert(approx_equal(R * v, expected));
}

void test_matrix_matrix_multiplication() {
    Matrix2D a(1.0, 2.0, 3.0, 4.0);
    Matrix2D b(5.0, 6.0, 7.0, 8.0);
    Matrix2D id;

    // A * B = [19, 22; 43, 50]
    Matrix2D ab = a * b;
    assert(approx_equal(ab, Matrix2D(19.0, 22.0, 43.0, 50.0)));

    // Non-commutativity: B * A = [23, 34; 31, 46]
    Matrix2D ba = b * a;
    assert(approx_equal(ba, Matrix2D(23.0, 34.0, 31.0, 46.0)));
    assert(!approx_equal(ab, ba));

    // Identity property: A * I == A and I * A == A
    assert(approx_equal(a * id, a));
    assert(approx_equal(id * a, a));

    // Compound assignment *=
    Matrix2D a_copy = a;
    Matrix2D& ref = (a_copy *= b);
    assert(approx_equal(a_copy, ab));
    assert(&ref == &a_copy);
    Matrix2D A(1, 2, 3, 4);
    Matrix2D expected(7, 10, 15, 22);
    A *= A;
    assert(approx_equal(A, expected));

    // Rotation composition: R(theta) * R(-theta) == I
    Matrix2D r1(0.6);
    Matrix2D r2(-0.6);
    assert(approx_equal(r1 * r2, id));
}

void test_ostream_operator() {
    Matrix2D m(1.5, -2.0, 3.25, 4.0);
    std::ostringstream oss;
    oss << m;

    assert(oss.str() == "[1.5,-2]\n[3.25,4]");
}

int main() {
    test_constructors();
    test_element_access_and_exceptions();
    test_transpose_and_determinant();
    test_matrix_vector_multiplication();
    test_matrix_matrix_multiplication();
    test_ostream_operator();
    return 0;
}