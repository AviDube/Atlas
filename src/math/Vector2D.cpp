#include "math/Vector2D.hpp"
#include <cmath>
#include <stdexcept>
#include <ostream>

Vector2D::Vector2D(double x, double y) : x(x), y(y){}

Vector2D& Vector2D::operator+=(const Vector2D& vec_2) {
    x += vec_2.x;
    y += vec_2.y;
    return *this;
}

Vector2D& Vector2D::operator-=(const Vector2D& vec_2) {
    x -= vec_2.x;
    y -= vec_2.y;
    return *this;
}

Vector2D& Vector2D::operator*=(double scalar) {
    x *= scalar;
    y *= scalar;
    return *this;
}

Vector2D& Vector2D::operator/=(double scalar) {
    if (scalar == 0.0) {
        throw std::invalid_argument("Division by zero in Vector2D::operator/=");
    }
    x /= scalar;
    y /= scalar;
    return *this;
}

double Vector2D::squared_magnitude() const {
    return (x * x) + (y * y);
}

double Vector2D::magnitude() const {
    return std::sqrt(squared_magnitude());
}

double Vector2D::dot_product(const Vector2D& other) const {
    return x * other.x + y * other.y;
}

Vector2D Vector2D::normalized() const{
    double mag = magnitude();
    return (mag > 0.0) ? Vector2D{x / mag, y / mag} : Vector2D{0.0, 0.0};
}

Vector2D& Vector2D::normalize() {
    double mag = magnitude();
    if (mag > 0.0) {
        x /= mag;
        y /= mag;
    }
    return *this;
}

bool Vector2D::perpendicular(const Vector2D& other, double tolerance) const {
    if(tolerance < 0.0) throw std::invalid_argument("Cannot use negative tolerance");

    double mag_sq_prod = squared_magnitude() * other.squared_magnitude();
    if (mag_sq_prod == 0.0) {
        return false;
    }
    const double d = dot_product(other);
    return (d * d) <= (tolerance * tolerance * mag_sq_prod);
}

Vector2D operator+(Vector2D vec_1, const Vector2D& vec_2) {
    vec_1 += vec_2;
    return vec_1;
}

Vector2D operator-(Vector2D vec_1, const Vector2D& vec_2) {
    vec_1 -= vec_2;
    return vec_1;
}

Vector2D operator*(Vector2D vec, double scalar) {
    vec *= scalar;
    return vec;
}

Vector2D operator*(double scalar, Vector2D vec) {
    vec *= scalar;
    return vec;
}

Vector2D operator/(Vector2D vec, double scalar) {
    vec /= scalar;
    return vec;
}

std::ostream& operator<<(std::ostream& os, const Vector2D& vec) {
    return os << "(" << vec.get_x() << ", " << vec.get_y() << ")";
}