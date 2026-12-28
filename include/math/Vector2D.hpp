#pragma once
#include <compare>
#include <iosfwd>

class Vector2D {
public:
    Vector2D() = default;

    Vector2D(double x, double y);

    Vector2D& operator+=(const Vector2D& vec_2);

    Vector2D& operator-=(const Vector2D& vec_2);

    Vector2D& operator*=(double scalar);

    Vector2D& operator/=(double scalar);

    auto operator<=>(const Vector2D&) const = default;
    bool operator==(const Vector2D&) const = default;

    double magnitude() const;

    double squared_magnitude() const;

    double dot_product(const Vector2D&) const;

    Vector2D& normalize();

    Vector2D normalized() const;

    bool perpendicular(const Vector2D&, double tolerance = 1e-9) const;

    double get_x() const { return x; }
    double get_y() const { return y; }

private:
    double x = 0;
    double y = 0;
};

Vector2D operator+(Vector2D vec_1, const Vector2D& vec_2);
Vector2D operator-(Vector2D vec_1, const Vector2D& vec_2);
Vector2D operator*(Vector2D vec, double scalar);
Vector2D operator*(double scalar, Vector2D vec);
Vector2D operator/(Vector2D vec, double scalar);

std::ostream& operator<<(std::ostream& os, const Vector2D& vec);