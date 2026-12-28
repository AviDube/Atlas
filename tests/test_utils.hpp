#pragma once
#include "math/Matrix2D.hpp"
#include "math/Vector2D.hpp"
#include <cmath>
#include <cstddef>

inline bool approx_equal(double a, double b, double eps = 1e-9) {
    return std::fabs(a - b) < eps;
}

inline bool approx_equal(const Vector2D& v1, const Vector2D& v2, double eps = 1e-9) {
    return (approx_equal(v1.get_x(), v2.get_x(), eps) && approx_equal(v1.get_y(), v2.get_y(), eps));
}

inline bool approx_equal(const Matrix2D& m1, const Matrix2D& m2, double eps = 1e-9) {
    for(std::size_t i = 0; i < 2; ++i){
        for(std::size_t j = 0; j < 2; ++j){
            if(!approx_equal(m1(i,j), m2(i, j), eps)) return false;
        }
    }
    return true;
}