#include <cmath>

class Orientation2d {
protected:
    float rotation;

public:
    Orientation2d(float r) : rotation(r) {}
    ~Orientation2d() {}
    Orientation2d() : rotation(0.0f) {}

    float getRotation() const { return rotation; }

    Orientation2d operator+(const Orientation2d& other) const { return Orientation2d(rotation + other.rotation); }

    Orientation2d operator-(const Orientation2d& other) const { return Orientation2d(rotation - other.rotation); }

    Orientation2d operator*(float scalar) const { return Orientation2d(rotation * scalar); }

    Orientation2d& operator+=(const Orientation2d& other) {
        rotation += other.rotation;
        return *this;
    }

    Orientation2d& operator-=(const Orientation2d& other) {
        rotation -= other.rotation;
        return *this;
    }

    Orientation2d& operator*=(float scalar) {
        rotation *= scalar;
        return *this;
    }

    bool operator==(const Orientation2d& other) const {
        constexpr float EPSILON = 1e-4;
        return std::fabs(rotation - other.rotation) < EPSILON;
    }

    Orientation2d& operator=(const Orientation2d& other) {
        if (this != &other) {
            rotation = other.rotation;
        }
        return *this;
    }
};