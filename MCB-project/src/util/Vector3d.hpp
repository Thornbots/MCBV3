#pragma once

#include <cmath>
#include "util/Vector2d.hpp"

class Vector3d {
protected:
    float x, y, z;
    float valClamp(float num, float min, float max) { return std::min(std::max(num, min), max); }

public:
    Vector3d(float x, float y, float z) : x(x), y(y), z(z) {}
    ~Vector3d() {}
    Vector3d() : x(0.0f), y(0.0f), z(0.0f) {}
    Vector3d(float vec[3]) : x(vec[0]), y(vec[1]), z(vec[2]) {}
    Vector3d(const Vector3d& other) : x(other.x), y(other.y), z(other.z) {}

    float getX() const { return x; }
    float getY() const { return y; }
    float getZ() const { return z; }

    // About z, from +x towards +y.
    float angleYaw() const {
        if (x == 0 && y == 0) return 0;
        return std::atan2(y, x);
    }

    Vector3d rotateYaw(float amt) const {
        float mag = std::hypot(x, y);
        return Vector3d(mag * std::cos(amt + angleYaw()), mag * std::sin(amt + angleYaw()), z);
    }

    // About x, from +y towards +z.
    float anglePitch() const {
        if (y == 0 && z == 0) return 0;
        return std::atan2(z, y);
    }

    Vector3d rotatePitch(float amt) const {
        float mag = std::hypot(y, z);
        return Vector3d(x, mag * std::cos(amt + anglePitch()), mag * std::sin(amt + anglePitch()));
    }

    float magnitude() const { return std::hypot(std::hypot(x, y), z); }

    Vector3d clamp(Vector3d min, Vector3d max) { return Vector3d(valClamp(x, min.x, max.x), valClamp(y, min.y, max.y), valClamp(z, min.z, max.z)); }

    float* toArray(float array[3]) {
        array[0] = x;
        array[1] = y;
        array[2] = z;
        return array;
    }

    Vector3d operator+(const Vector3d& other) const { return Vector3d(x + other.x, y + other.y, z + other.z); }

    Vector3d operator-(const Vector3d& other) const { return Vector3d(x - other.x, y - other.y, z - other.z); }

    Vector3d operator*(float scalar) const { return Vector3d(x * scalar, y * scalar, z * scalar); }

    Vector3d& operator+=(const Vector3d& other) {
        x += other.x;
        y += other.y;
        z += other.z;
        return *this;
    }

    Vector3d& operator-=(const Vector3d& other) {
        x -= other.x;
        y -= other.y;
        z -= other.z;
        return *this;
    }

    Vector3d& operator*=(float scalar) {
        x *= scalar;
        y *= scalar;
        z *= scalar;
        return *this;
    }

    bool operator==(const Vector3d& other) const {
        constexpr float EPSILON = 1e-4;
        return (std::fabs(x - other.x) < EPSILON) && (std::fabs(y - other.y) < EPSILON) && (std::fabs(z - other.z) < EPSILON);
    }

    Vector3d& operator=(const Vector3d& other) {
        if (this != &other) {
            x = other.x;
            y = other.y;
            z = other.z;
        }
        return *this;
    }
};