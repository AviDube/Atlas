#pragma once
#include "Vector2D.hpp"
#include <array>
#include <cstddef>
#include <iosfwd>

class Matrix2D {
public:
    Matrix2D() = default;

    Matrix2D(double a, double b, double c, double d);
    /*
    [A, B]
    [C, D]
    */

    explicit Matrix2D(double rad);

    Matrix2D& operator*=(const Matrix2D& other);

    double operator()(std::size_t row, std::size_t col) const;

    double& operator()(std::size_t row, std::size_t col);

    [[nodiscard]] Matrix2D transpose() const;

    [[nodiscard]] double determinant() const;

private:    
    std::array<double, 4> data = {1.0, 0.0, 0.0, 1.0};

};

Vector2D operator*(const Matrix2D& matrix, const Vector2D& vec);
Matrix2D operator*(const Matrix2D& matrix_1, const Matrix2D& matrix_2);

std::ostream& operator<<(std::ostream& os, const Matrix2D& matrix);