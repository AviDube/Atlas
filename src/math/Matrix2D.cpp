#include "math/Matrix2D.hpp"
#include <cmath>
#include <stdexcept>
#include <ostream>

Matrix2D::Matrix2D(double a, double b, double c, double d) : 
    data{a, b, c, d} {}

Matrix2D::Matrix2D(double rad) {
    const double c = std::cos(rad);
    const double s = std::sin(rad);

    data = {c, -s, s, c};
}

Matrix2D& Matrix2D::operator*=(const Matrix2D& other){
    return *this = (*this) * other;
}

double Matrix2D::operator()(std::size_t row, std::size_t col) const {
    if (row >= 2 || col >= 2) {
        throw std::out_of_range("Matrix2D index out of bounds");
    }
    return data[row * 2 + col];
}

double& Matrix2D::operator()(std::size_t row, std::size_t col) {
    if (row >= 2 || col >= 2) {
        throw std::out_of_range("Matrix2D index out of bounds");
    }
    return data[row * 2 + col];
}

Matrix2D Matrix2D::transpose() const {
    Matrix2D result;
    result.data = {data[0], data[2], data[1], data[3]};
    return result;
}

double Matrix2D::determinant() const {
    return data[0] * data[3] - data[1] * data[2];
}

Vector2D operator*(const Matrix2D& matrix, const Vector2D& vec) {
    return Vector2D(
        matrix(0, 0) * vec.get_x() + matrix(0, 1) * vec.get_y(),
        matrix(1, 0) * vec.get_x() + matrix(1, 1) * vec.get_y()
    );
}

Matrix2D operator*(const Matrix2D& matrix_1, const Matrix2D& matrix_2) {
    Matrix2D result;
    result(0, 0) = matrix_1(0, 0) * matrix_2(0, 0) + matrix_1(0, 1) * matrix_2(1, 0);
    result(0, 1) = matrix_1(0, 0) * matrix_2(0, 1) + matrix_1(0, 1) * matrix_2(1, 1);
    result(1, 0) = matrix_1(1, 0) * matrix_2(0, 0) + matrix_1(1, 1) * matrix_2(1, 0);
    result(1, 1) = matrix_1(1, 0) * matrix_2(0, 1) + matrix_1(1, 1) * matrix_2(1, 1);
    return result;
}

std::ostream& operator<<(std::ostream& os, const Matrix2D& matrix){
    return os << "[" << matrix(0,0) << "," << matrix(0,1) << "]" << '\n' << "[" << matrix(1,0) << "," << matrix(1,1) << "]";
}