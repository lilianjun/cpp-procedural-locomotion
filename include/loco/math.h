// C++ port of three-procedural-locomotion (MIT, Copyright (c) Pablo Mesquida).
// Math layer: Vec3 / Quat / Mat4 with THREE.js semantics, so the translation of
// the TypeScript sources is mechanical (same method names, same behaviour).
//
// QUATERNION CONVENTION (pinned here, tested in tests/test_math.cpp):
//   q = a.multiply(b)  ==  a * b  applies b FIRST, then a  (Hamilton product,
//   exactly as THREE.Quaternion).  v.applyQuaternion(q) rotates v by q.
//   UE's FQuat::operator* documents the same "right operand first" order, but
//   UE uses a left-handed, Z-up world while three.js is right-handed, Y-up:
//   when this code is moved into a UE project, re-check the multiplication
//   order against FQuat with a unit test before swapping the types.
#pragma once

#include <algorithm>
#include <cmath>

namespace loco {

inline constexpr double kPi = 3.14159265358979323846;

inline double clamp(double v, double lo, double hi) { return std::min(std::max(v, lo), hi); }
inline double clamp01(double v) { return clamp(v, 0.0, 1.0); }
inline double lerp(double a, double b, double t) { return a + (b - a) * t; }
inline double smoothstep(double x) {
  const double t = clamp01(x);
  return t * t * (3.0 - 2.0 * t);
}
inline double fract(double x) { return x - std::floor(x); }
inline double degToRad(double d) { return d * kPi / 180.0; }
inline double radToDeg(double r) { return r * 180.0 / kPi; }

class Quat;
class Mat4;

// ---------------------------------------------------------------- Vec3 ---
class Vec3 {
 public:
  double x = 0, y = 0, z = 0;

  Vec3() = default;
  Vec3(double x_, double y_, double z_) : x(x_), y(y_), z(z_) {}

  Vec3& set(double x_, double y_, double z_) {
    x = x_;
    y = y_;
    z = z_;
    return *this;
  }
  Vec3& setX(double v) {
    x = v;
    return *this;
  }
  Vec3& setY(double v) {
    y = v;
    return *this;
  }
  Vec3& setZ(double v) {
    z = v;
    return *this;
  }
  Vec3& copy(const Vec3& v) {
    x = v.x;
    y = v.y;
    z = v.z;
    return *this;
  }
  Vec3 clone() const { return *this; }

  Vec3& add(const Vec3& v) {
    x += v.x;
    y += v.y;
    z += v.z;
    return *this;
  }
  Vec3& addVectors(const Vec3& a, const Vec3& b) {
    x = a.x + b.x;
    y = a.y + b.y;
    z = a.z + b.z;
    return *this;
  }
  Vec3& sub(const Vec3& v) {
    x -= v.x;
    y -= v.y;
    z -= v.z;
    return *this;
  }
  Vec3& subVectors(const Vec3& a, const Vec3& b) {
    x = a.x - b.x;
    y = a.y - b.y;
    z = a.z - b.z;
    return *this;
  }
  Vec3& multiply(const Vec3& v) {
    x *= v.x;
    y *= v.y;
    z *= v.z;
    return *this;
  }
  Vec3& multiplyScalar(double s) {
    x *= s;
    y *= s;
    z *= s;
    return *this;
  }
  Vec3& divideScalar(double s) { return multiplyScalar(1.0 / s); }

  Vec3& cross(const Vec3& v) { return crossVectors(*this, v); }
  Vec3& crossVectors(const Vec3& a, const Vec3& b) {
    const double ax = a.x, ay = a.y, az = a.z;
    const double bx = b.x, by = b.y, bz = b.z;
    x = ay * bz - az * by;
    y = az * bx - ax * bz;
    z = ax * by - ay * bx;
    return *this;
  }
  double dot(const Vec3& v) const { return x * v.x + y * v.y + z * v.z; }
  double lengthSq() const { return x * x + y * y + z * z; }
  double length() const { return std::sqrt(lengthSq()); }
  Vec3& normalize() {
    const double l = length();
    return divideScalar(l == 0 ? 1.0 : l);
  }
  Vec3& negate() {
    x = -x;
    y = -y;
    z = -z;
    return *this;
  }
  double distanceTo(const Vec3& v) const {
    const double dx = x - v.x, dy = y - v.y, dz = z - v.z;
    return std::sqrt(dx * dx + dy * dy + dz * dz);
  }
  double distanceToSquared(const Vec3& v) const {
    const double dx = x - v.x, dy = y - v.y, dz = z - v.z;
    return dx * dx + dy * dy + dz * dz;
  }
  Vec3& lerp(const Vec3& v, double alpha) {
    x += (v.x - x) * alpha;
    y += (v.y - y) * alpha;
    z += (v.z - z) * alpha;
    return *this;
  }
  Vec3& lerpVectors(const Vec3& a, const Vec3& b, double alpha) {
    x = a.x + (b.x - a.x) * alpha;
    y = a.y + (b.y - a.y) * alpha;
    z = a.z + (b.z - a.z) * alpha;
    return *this;
  }
  Vec3& addScaledVector(const Vec3& v, double s) {
    x += v.x * s;
    y += v.y * s;
    z += v.z * s;
    return *this;
  }
  Vec3& setFromMatrixPosition(const Mat4& m);
  Vec3& setFromMatrixScale(const Mat4& m);
  double angleTo(const Vec3& v) const {
    const double denominator = std::sqrt(lengthSq() * v.lengthSq());
    if (denominator == 0) return kPi / 2.0;
    const double theta = dot(v) / denominator;
    return std::acos(clamp(theta, -1.0, 1.0));
  }
  Vec3& applyQuaternion(const Quat& q);
  Vec3& applyAxisAngle(const Vec3& axis, double angle);
  Vec3& applyMatrix4(const Mat4& m);
  Vec3& setLength(double len) { return normalize().multiplyScalar(len); }
  Vec3& min(const Vec3& v) {
    x = std::min(x, v.x);
    y = std::min(y, v.y);
    z = std::min(z, v.z);
    return *this;
  }
  Vec3& max(const Vec3& v) {
    x = std::max(x, v.x);
    y = std::max(y, v.y);
    z = std::max(z, v.z);
    return *this;
  }
  Vec3& floor() {
    x = std::floor(x);
    y = std::floor(y);
    z = std::floor(z);
    return *this;
  }
  Vec3& ceil() {
    x = std::ceil(x);
    y = std::ceil(y);
    z = std::ceil(z);
    return *this;
  }
  bool equals(const Vec3& v) const { return x == v.x && y == v.y && z == v.z; }
  double* toArray(double* out) const {
    out[0] = x;
    out[1] = y;
    out[2] = z;
    return out;
  }
  Vec3& fromArray(const double* in) {
    x = in[0];
    y = in[1];
    z = in[2];
    return *this;
  }

  Vec3 operator+(const Vec3& v) const { return Vec3(x + v.x, y + v.y, z + v.z); }
  Vec3 operator-(const Vec3& v) const { return Vec3(x - v.x, y - v.y, z - v.z); }
  Vec3 operator*(double s) const { return Vec3(x * s, y * s, z * s); }
  bool operator==(const Vec3& v) const { return equals(v); }
  bool operator!=(const Vec3& v) const { return !equals(v); }
};

// ---------------------------------------------------------------- Quat ---
class Quat {
 public:
  double x = 0, y = 0, z = 0, w = 1;

  Quat() = default;
  Quat(double x_, double y_, double z_, double w_) : x(x_), y(y_), z(z_), w(w_) {}

  Quat& set(double x_, double y_, double z_, double w_) {
    x = x_;
    y = y_;
    z = z_;
    w = w_;
    return *this;
  }
  Quat& copy(const Quat& q) {
    x = q.x;
    y = q.y;
    z = q.z;
    w = q.w;
    return *this;
  }
  Quat clone() const { return *this; }
  Quat& identity() { return set(0, 0, 0, 1); }

  double dot(const Quat& q) const { return x * q.x + y * q.y + z * q.z + w * q.w; }
  double lengthSq() const { return x * x + y * y + z * z + w * w; }
  double length() const { return std::sqrt(lengthSq()); }
  Quat& normalize() {
    double l = length();
    if (l == 0) {
      x = 0;
      y = 0;
      z = 0;
      w = 1;
    } else {
      l = 1.0 / l;
      x *= l;
      y *= l;
      z *= l;
      w *= l;
    }
    return *this;
  }
  Quat& conjugate() {
    x = -x;
    y = -y;
    z = -z;
    return *this;
  }
  Quat& invert() { return conjugate().normalize(); }

  // this = this * q  (applies q first, then this) — THREE.Quaternion.multiply.
  Quat& multiply(const Quat& q) { return multiplyQuaternions(*this, q); }
  // this = q * this (applies this first, then q).
  Quat& premultiply(const Quat& q) { return multiplyQuaternions(q, *this); }
  Quat& multiplyQuaternions(const Quat& a, const Quat& b) {
    const double qax = a.x, qay = a.y, qaz = a.z, qaw = a.w;
    const double qbx = b.x, qby = b.y, qbz = b.z, qbw = b.w;
    x = qax * qbw + qaw * qbx + qay * qbz - qaz * qby;
    y = qay * qbw + qaw * qby + qaz * qbx - qax * qbz;
    z = qaz * qbw + qaw * qbz + qax * qby - qay * qbx;
    w = qaw * qbw - qax * qbx - qay * qby - qaz * qbz;
    return *this;
  }
  Quat& setFromAxisAngle(const Vec3& axis, double angle) {
    const double halfAngle = angle / 2.0;
    const double s = std::sin(halfAngle);
    x = axis.x * s;
    y = axis.y * s;
    z = axis.z * s;
    w = std::cos(halfAngle);
    return *this;
  }
  Quat& setFromUnitVectors(const Vec3& vFrom, const Vec3& vTo) {
    // THREE.Quaternion.setFromUnitVectors (assumes direction vectors).
    double r = vFrom.dot(vTo) + 1.0;
    if (r < 1e-8) {
      r = 0;
      if (std::abs(vFrom.x) > std::abs(vFrom.z)) {
        x = -vFrom.y;
        y = vFrom.x;
        z = 0;
        w = r;
      } else {
        x = 0;
        y = -vFrom.z;
        z = vFrom.y;
        w = r;
      }
    } else {
      Vec3 c;
      c.crossVectors(vFrom, vTo);
      x = c.x;
      y = c.y;
      z = c.z;
      w = r;
    }
    return normalize();
  }
  Quat& setFromRotationMatrix(const Mat4& m);
  double angleTo(const Quat& q) const {
    return 2.0 * std::acos(std::abs(clamp(dot(q), -1.0, 1.0)));
  }
  Quat& slerp(const Quat& qb, double t) { return slerpQuaternions(*this, qb, t); }
  Quat& slerpQuaternions(const Quat& qa, const Quat& qb, double t) {
    if (t == 0) return copy(qa);
    if (t == 1) return copy(qb);
    const double d = qa.dot(qb);
    const double sign = d < 0 ? -1.0 : 1.0;
    const double absD = std::abs(d);
    const double sqr = 1.0 - absD * absD;
    double s0, s1;
    if (sqr > 0.0000001) {
      const double sinHalfTheta = std::sqrt(sqr);
      const double halfTheta = std::atan2(sinHalfTheta, absD);
      const double sinT = std::sin(t * halfTheta);
      const double cosT = std::cos(t * halfTheta);
      s0 = cosT - absD * sinT / sinHalfTheta;
      s1 = sinT / sinHalfTheta;
    } else {
      // Quaternions almost equal: linear interpolation.
      s0 = 1.0 - t;
      s1 = t;
    }
    s1 *= sign;
    x = s0 * qa.x + s1 * qb.x;
    y = s0 * qa.y + s1 * qb.y;
    z = s0 * qa.z + s1 * qb.z;
    w = s0 * qa.w + s1 * qb.w;
    return normalize();
  }
  bool equals(const Quat& q) const { return x == q.x && y == q.y && z == q.z && w == q.w; }
  double* toArray(double* out) const {
    out[0] = x;
    out[1] = y;
    out[2] = z;
    out[3] = w;
    return out;
  }
  Quat& fromArray(const double* in) {
    x = in[0];
    y = in[1];
    z = in[2];
    w = in[3];
    return *this;
  }
  bool operator==(const Quat& q) const { return equals(q); }
  bool operator!=(const Quat& q) const { return !equals(q); }
};

// ---------------------------------------------------------------- Mat4 ---
// Column-major 4x4, exactly like THREE.Matrix4 (elements[0..3] = first column).
class Mat4 {
 public:
  double e[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};

  Mat4() = default;

  Mat4& set(double n11, double n12, double n13, double n14, double n21, double n22, double n23, double n24,
            double n31, double n32, double n33, double n34, double n41, double n42, double n43, double n44) {
    e[0] = n11;
    e[4] = n12;
    e[8] = n13;
    e[12] = n14;
    e[1] = n21;
    e[5] = n22;
    e[9] = n23;
    e[13] = n24;
    e[2] = n31;
    e[6] = n32;
    e[10] = n33;
    e[14] = n34;
    e[3] = n41;
    e[7] = n42;
    e[11] = n43;
    e[15] = n44;
    return *this;
  }
  Mat4& identity() {
    return set(1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1);
  }
  Mat4& copy(const Mat4& m) {
    for (int i = 0; i < 16; i++) e[i] = m.e[i];
    return *this;
  }
  Mat4 clone() const { return *this; }
  Mat4& fromArray(const double* in) {
    for (int i = 0; i < 16; i++) e[i] = in[i];
    return *this;
  }
  double* toArray(double* out) const {
    for (int i = 0; i < 16; i++) out[i] = e[i];
    return out;
  }
  Mat4& makeTranslation(double x, double y, double z) {
    return set(1, 0, 0, x, 0, 1, 0, y, 0, 0, 1, z, 0, 0, 0, 1);
  }
  Mat4& makeBasis(const Vec3& xAxis, const Vec3& yAxis, const Vec3& zAxis) {
    return set(xAxis.x, yAxis.x, zAxis.x, 0, xAxis.y, yAxis.y, zAxis.y, 0, xAxis.z, yAxis.z, zAxis.z, 0, 0, 0, 0, 1);
  }
  Mat4& makeRotationFromQuaternion(const Quat& q) {
    const double x = q.x, y = q.y, z = q.z, w = q.w;
    const double x2 = x + x, y2 = y + y, z2 = z + z;
    const double xx = x * x2, xy = x * y2, xz = x * z2;
    const double yy = y * y2, yz = y * z2, zz = z * z2;
    const double wx = w * x2, wy = w * y2, wz = w * z2;
    return set(1 - (yy + zz), xy - wz, xz + wy, 0, xy + wz, 1 - (xx + zz), yz - wx, 0, xz - wy, yz + wx, 1 - (xx + yy), 0, 0, 0, 0, 1);
  }
  Mat4& compose(const Vec3& position, const Quat& quaternion, const Vec3& scale) {
    makeRotationFromQuaternion(quaternion);
    e[0] *= scale.x;
    e[1] *= scale.x;
    e[2] *= scale.x;
    e[4] *= scale.y;
    e[5] *= scale.y;
    e[6] *= scale.y;
    e[8] *= scale.z;
    e[9] *= scale.z;
    e[10] *= scale.z;
    e[12] = position.x;
    e[13] = position.y;
    e[14] = position.z;
    return *this;
  }
  Mat4& decompose(Vec3& position, Quat& quaternion, Vec3& scale) const {
    position.set(e[12], e[13], e[14]);
    double sx = Vec3(e[0], e[1], e[2]).length();
    double sy = Vec3(e[4], e[5], e[6]).length();
    double sz = Vec3(e[8], e[9], e[10]).length();
    const double det = determinant();
    if (det < 0) sx = -sx;
    scale.set(sx, sy, sz);
    Mat4 m(*this);
    const double invSX = 1.0 / sx, invSY = 1.0 / sy, invSZ = 1.0 / sz;
    m.e[0] *= invSX;
    m.e[1] *= invSX;
    m.e[2] *= invSX;
    m.e[4] *= invSY;
    m.e[5] *= invSY;
    m.e[6] *= invSY;
    m.e[8] *= invSZ;
    m.e[9] *= invSZ;
    m.e[10] *= invSZ;
    quaternion.setFromRotationMatrix(m);
    return const_cast<Mat4&>(*this);
  }
  double determinant() const {
    const double n11 = e[0], n12 = e[4], n13 = e[8], n14 = e[12];
    const double n21 = e[1], n22 = e[5], n23 = e[9], n24 = e[13];
    const double n31 = e[2], n32 = e[6], n33 = e[10], n34 = e[14];
    const double n41 = e[3], n42 = e[7], n43 = e[11], n44 = e[15];
    return n41 * (+n14 * n23 * n32 - n13 * n24 * n32 - n14 * n22 * n33 + n12 * n24 * n33 + n13 * n22 * n34 - n12 * n23 * n34) +
           n42 * (+n11 * n23 * n34 - n11 * n24 * n33 + n14 * n21 * n33 - n13 * n21 * n34 + n13 * n24 * n31 - n14 * n23 * n31) +
           n43 * (+n11 * n24 * n32 - n11 * n22 * n34 - n14 * n21 * n32 + n12 * n21 * n34 + n14 * n22 * n31 - n12 * n24 * n31) +
           n44 * (-n13 * n22 * n31 - n11 * n23 * n32 + n11 * n22 * n33 + n13 * n21 * n32 - n12 * n21 * n33 + n12 * n23 * n31);
  }
  Mat4& transpose() {
    double tmp;
    tmp = e[1];
    e[1] = e[4];
    e[4] = tmp;
    tmp = e[2];
    e[2] = e[8];
    e[8] = tmp;
    tmp = e[6];
    e[6] = e[9];
    e[9] = tmp;
    tmp = e[3];
    e[3] = e[12];
    e[12] = tmp;
    tmp = e[7];
    e[7] = e[13];
    e[13] = tmp;
    tmp = e[11];
    e[11] = e[14];
    e[14] = tmp;
    return *this;
  }
  Mat4& multiply(const Mat4& m) { return multiplyMatrices(*this, m); }
  Mat4& premultiply(const Mat4& m) { return multiplyMatrices(m, *this); }
  // Inverts this matrix (adjugate / determinant; a singular matrix becomes
  // all zeros, as in THREE.Matrix4.invert).
  Mat4& invert();
  Mat4& multiplyMatrices(const Mat4& a, const Mat4& b) {
    const double* ae = a.e;
    const double* be = b.e;
    double te[16];
    const double a11 = ae[0], a12 = ae[4], a13 = ae[8], a14 = ae[12];
    const double a21 = ae[1], a22 = ae[5], a23 = ae[9], a24 = ae[13];
    const double a31 = ae[2], a32 = ae[6], a33 = ae[10], a34 = ae[14];
    const double a41 = ae[3], a42 = ae[7], a43 = ae[11], a44 = ae[15];
    const double b11 = be[0], b12 = be[4], b13 = be[8], b14 = be[12];
    const double b21 = be[1], b22 = be[5], b23 = be[9], b24 = be[13];
    const double b31 = be[2], b32 = be[6], b33 = be[10], b34 = be[14];
    const double b41 = be[3], b42 = be[7], b43 = be[11], b44 = be[15];
    te[0] = a11 * b11 + a12 * b21 + a13 * b31 + a14 * b41;
    te[4] = a11 * b12 + a12 * b22 + a13 * b32 + a14 * b42;
    te[8] = a11 * b13 + a12 * b23 + a13 * b33 + a14 * b43;
    te[12] = a11 * b14 + a12 * b24 + a13 * b34 + a14 * b44;
    te[1] = a21 * b11 + a22 * b21 + a23 * b31 + a24 * b41;
    te[5] = a21 * b12 + a22 * b22 + a23 * b32 + a24 * b42;
    te[9] = a21 * b13 + a22 * b23 + a23 * b33 + a24 * b43;
    te[13] = a21 * b14 + a22 * b24 + a23 * b34 + a24 * b44;
    te[2] = a31 * b11 + a32 * b21 + a33 * b31 + a34 * b41;
    te[6] = a31 * b12 + a32 * b22 + a33 * b32 + a34 * b42;
    te[10] = a31 * b13 + a32 * b23 + a33 * b33 + a34 * b43;
    te[14] = a31 * b14 + a32 * b24 + a33 * b34 + a34 * b44;
    te[3] = a41 * b11 + a42 * b21 + a43 * b31 + a44 * b41;
    te[7] = a41 * b12 + a42 * b22 + a43 * b32 + a44 * b42;
    te[11] = a41 * b13 + a42 * b23 + a43 * b33 + a44 * b43;
    te[15] = a41 * b14 + a42 * b24 + a43 * b34 + a44 * b44;
    for (int i = 0; i < 16; i++) e[i] = te[i];
    return *this;
  }
  Vec3 getPosition(Vec3& out) const {
    out.set(e[12], e[13], e[14]);
    return out;
  }
  bool equals(const Mat4& m) const {
    for (int i = 0; i < 16; i++) {
      if (e[i] != m.e[i]) return false;
    }
    return true;
  }
};

inline Vec3& Vec3::setFromMatrixPosition(const Mat4& m) {
  x = m.e[12];
  y = m.e[13];
  z = m.e[14];
  return *this;
}

inline Vec3& Vec3::setFromMatrixScale(const Mat4& m) {
  return set(std::sqrt(m.e[0] * m.e[0] + m.e[1] * m.e[1] + m.e[2] * m.e[2]),
             std::sqrt(m.e[4] * m.e[4] + m.e[5] * m.e[5] + m.e[6] * m.e[6]),
             std::sqrt(m.e[8] * m.e[8] + m.e[9] * m.e[9] + m.e[10] * m.e[10]));
}

inline Mat4& Mat4::invert() {
  // Cofactor-based adjugate (same result as THREE.Matrix4.invert).
  const auto det3 = [](double a, double b, double c, double d, double e, double f, double g, double h, double i) {
    return a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g);
  };
  // Rows of the matrix (m is column-major: e[col*4+row]).
  const double m11 = e[0], m12 = e[4], m13 = e[8], m14 = e[12];
  const double m21 = e[1], m22 = e[5], m23 = e[9], m24 = e[13];
  const double m31 = e[2], m32 = e[6], m33 = e[10], m34 = e[14];
  const double m41 = e[3], m42 = e[7], m43 = e[11], m44 = e[15];
  const double c11 = det3(m22, m23, m24, m32, m33, m34, m42, m43, m44);
  const double c12 = -det3(m21, m23, m24, m31, m33, m34, m41, m43, m44);
  const double c13 = det3(m21, m22, m24, m31, m32, m34, m41, m42, m44);
  const double c14 = -det3(m21, m22, m23, m31, m32, m33, m41, m42, m43);
  const double det = m11 * c11 + m12 * c12 + m13 * c13 + m14 * c14;
  if (det == 0) return set(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0);
  const double inv = 1.0 / det;
  const double c21 = -det3(m12, m13, m14, m32, m33, m34, m42, m43, m44);
  const double c22 = det3(m11, m13, m14, m31, m33, m34, m41, m43, m44);
  const double c23 = -det3(m11, m12, m14, m31, m32, m34, m41, m42, m44);
  const double c24 = det3(m11, m12, m13, m31, m32, m33, m41, m42, m43);
  const double c31 = det3(m12, m13, m14, m22, m23, m24, m42, m43, m44);
  const double c32 = -det3(m11, m13, m14, m21, m23, m24, m41, m43, m44);
  const double c33 = det3(m11, m12, m14, m21, m22, m24, m41, m42, m44);
  const double c34 = -det3(m11, m12, m13, m21, m22, m23, m41, m42, m43);
  const double c41 = -det3(m12, m13, m14, m22, m23, m24, m32, m33, m34);
  const double c42 = det3(m11, m13, m14, m21, m23, m24, m31, m33, m34);
  const double c43 = -det3(m11, m12, m14, m21, m22, m24, m31, m32, m34);
  const double c44 = det3(m11, m12, m13, m21, m22, m23, m31, m32, m33);
  // Inverse = transpose of the cofactor matrix, divided by det.
  return set(c11 * inv, c21 * inv, c31 * inv, c41 * inv, c12 * inv, c22 * inv, c32 * inv, c42 * inv, c13 * inv,
             c23 * inv, c33 * inv, c43 * inv, c14 * inv, c24 * inv, c34 * inv, c44 * inv);
}

inline Vec3& Vec3::applyQuaternion(const Quat& q) {
  const double x = this->x, y = this->y, z = this->z;
  const double qx = q.x, qy = q.y, qz = q.z, qw = q.w;
  // q * v
  const double ix = qw * x + qy * z - qz * y;
  const double iy = qw * y + qz * x - qx * z;
  const double iz = qw * z + qx * y - qy * x;
  const double iw = -qx * x - qy * y - qz * z;
  // (q * v) * q^-1
  this->x = ix * qw + iw * -qx + iy * -qz - iz * -qy;
  this->y = iy * qw + iw * -qy + iz * -qx - ix * -qz;
  this->z = iz * qw + iw * -qz + ix * -qy - iy * -qx;
  return *this;
}

inline Vec3& Vec3::applyAxisAngle(const Vec3& axis, double angle) {
  Quat q;
  q.setFromAxisAngle(axis, angle);
  return applyQuaternion(q);
}

inline Vec3& Vec3::applyMatrix4(const Mat4& m) {
  const double x = this->x, y = this->y, z = this->z;
  const double* e = m.e;
  const double w = 1.0 / (e[3] * x + e[7] * y + e[11] * z + e[15]);
  this->x = (e[0] * x + e[4] * y + e[8] * z + e[12]) * w;
  this->y = (e[1] * x + e[5] * y + e[9] * z + e[13]) * w;
  this->z = (e[2] * x + e[6] * y + e[10] * z + e[14]) * w;
  return *this;
}

inline Quat& Quat::setFromRotationMatrix(const Mat4& m) {
  const double* te = m.e;
  const double m11 = te[0], m12 = te[4], m13 = te[8];
  const double m21 = te[1], m22 = te[5], m23 = te[9];
  const double m31 = te[2], m32 = te[6], m33 = te[10];
  const double trace = m11 + m22 + m33;
  if (trace > 0) {
    const double s = 0.5 / std::sqrt(trace + 1.0);
    w = 0.25 / s;
    x = (m32 - m23) * s;
    y = (m13 - m31) * s;
    z = (m21 - m12) * s;
  } else if (m11 > m22 && m11 > m33) {
    const double s = 2.0 * std::sqrt(1.0 + m11 - m22 - m33);
    w = (m32 - m23) / s;
    x = 0.25 * s;
    y = (m12 + m21) / s;
    z = (m13 + m31) / s;
  } else if (m22 > m33) {
    const double s = 2.0 * std::sqrt(1.0 + m22 - m11 - m33);
    w = (m13 - m31) / s;
    x = (m12 + m21) / s;
    y = 0.25 * s;
    z = (m23 + m32) / s;
  } else {
    const double s = 2.0 * std::sqrt(1.0 + m33 - m11 - m22);
    w = (m21 - m12) / s;
    x = (m13 + m31) / s;
    y = (m23 + m32) / s;
    z = 0.25 * s;
  }
  return *this;
}

}  // namespace loco
