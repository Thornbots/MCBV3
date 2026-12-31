#pragma once
#include <util/Orientation2d.hpp>
#include <util/Vector2d.hpp>

class Pose2d : public Vector2d, public Orientation2d {
public:
    Pose2d(float x, float y, float r) : Vector2d(x, y), Orientation2d(r) {}

    ~Pose2d() {}

    Pose2d() {}

    Pose2d(float vec[3]) : Vector2d(vec), Orientation2d(vec[2]) {}

    Pose2d(const Vector2d& vec) : Vector2d(vec), Orientation2d(0.0f) {}

    Pose2d(const Pose2d& other) : Vector2d(other.x, other.y), Orientation2d(other.rotation) {}

    Vector2d& vec() { return *this; }

    Orientation2d& orientation() { return *this; }

    Pose2d rotate(float amt) { return Pose2d(magnitude() * std::cos(amt + angle()), magnitude() * std::sin(amt + angle()), rotation); }

    Pose2d clamp(Pose2d min, Pose2d max) { return Pose2d(valClamp(x, min.x, max.x), valClamp(y, min.y, max.y), valClamp(rotation, min.rotation, max.rotation)); }

    float* toArray(float array[3]) {
        array[0] = x;
        array[1] = y;
        array[2] = rotation;
        return array;
    }

    Pose2d operator+(const Vector2d& other) const { return Pose2d(x + other.getX(), y + other.getY(), rotation); }

    Pose2d operator-(const Vector2d& other) const { return Pose2d(x - other.getX(), y - other.getY(), rotation); }

    Pose2d operator*(float scalar) const { return Pose2d(x * scalar, y * scalar, rotation * scalar); }

    // Componentwise, not a dot product.
    Pose2d operator*(const Pose2d& other) const { return Pose2d(x * other.x, y * other.y, rotation * other.rotation); }

    Pose2d& operator+=(const Vector2d& other) {
        x += other.getX();
        y += other.getY();
        return *this;
    }

    Pose2d& operator-=(const Vector2d& other) {
        x -= other.getX();
        y -= other.getY();
        return *this;
    }

    Pose2d& operator*=(float scalar) {
        x *= scalar;
        y *= scalar;
        rotation *= scalar;
        return *this;
    }

    bool operator==(const Pose2d& other) const {
        constexpr float EPSILON = 1e-4;
        return (std::fabs(x - other.x) < EPSILON) && (std::fabs(y - other.y) < EPSILON) && (std::fabs(rotation - other.rotation) < EPSILON);
    }

    Pose2d& operator=(const Pose2d& other) {
        if (this != &other) {
            x = other.x;
            y = other.y;
            rotation = other.rotation;
        }
        return *this;
    }

    Pose2d& operator=(const Vector2d& other) {
        if (this != &other) {
            x = other.getX();
            y = other.getY();
        }
        return *this;
    }
};