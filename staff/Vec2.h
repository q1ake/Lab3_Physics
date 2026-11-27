#pragma once
#include <cmath>

using real = double;

struct Vec2 {
  real x = 0.0, y = 0.0;

  Vec2() = default;
  Vec2(real x_, real y_) : x(x_), y(y_) {}

  Vec2 operator+(const Vec2& o) const { return {x + o.x, y + o.y}; }
  Vec2 operator-(const Vec2& o) const { return {x - o.x, y - o.y}; }
  Vec2 operator*(real s) const { return {x * s, y * s}; }
  Vec2 operator/(real s) const { return {x / s, y / s}; }
  Vec2 operator-() const { return {-x, -y}; }
  Vec2& operator+=(const Vec2& o) {
    x += o.x;
    y += o.y;
    return *this;
  }
  Vec2& operator-=(const Vec2& o) {
    x -= o.x;
    y -= o.y;
    return *this;
  }

  real lengthSq() const { return x * x + y * y; }
  real length() const { return std::sqrt(lengthSq()); }
};

inline Vec2 operator*(real s, const Vec2& v) { return v * s; }
inline real dot(const Vec2& a, const Vec2& b) { return a.x * b.x + a.y * b.y; }
