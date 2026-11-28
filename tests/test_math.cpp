// Foundation pins for the math layer (THREE.js semantics).
#include "loco/math.h"
#include "test_harness.h"

using namespace loco;

LOCO_TEST(math_vec3_basics) {
  Vec3 a(1, 2, 3), b(4, 5, 6);
  Vec3 c;
  c.addVectors(a, b);
  LOCO_CHECK(c == Vec3(5, 7, 9));
  c.subVectors(b, a);
  LOCO_CHECK(c == Vec3(3, 3, 3));
  c.crossVectors(a, b);
  LOCO_CHECK(c == Vec3(-3, 6, -3));
  LOCO_CHECK_NEAR(a.dot(b), 32.0, 1e-12);
  LOCO_CHECK_NEAR(a.length(), std::sqrt(14.0), 1e-12);
  // Normalizing the zero vector leaves it zero (THREE: divide by 1).
  Vec3 zero;
  zero.normalize();
  LOCO_CHECK(zero == Vec3(0, 0, 0));
  Vec3 d(3, 0, 0);
  d.normalize();
  LOCO_CHECK(d == Vec3(1, 0, 0));
  LOCO_CHECK_NEAR(a.distanceTo(b), std::sqrt(27.0), 1e-12);
  LOCO_CHECK_NEAR(a.angleTo(b), std::acos(32.0 / (std::sqrt(14.0) * std::sqrt(77.0))), 1e-12);
}

LOCO_TEST(math_quat_multiply_order) {
  // PIN: q1.multiply(q2) == q1 * q2 applies q2 FIRST, then q1 (THREE.js).
  Quat qx, qz;
  qx.setFromAxisAngle(Vec3(1, 0, 0), kPi / 2);
  qz.setFromAxisAngle(Vec3(0, 0, 1), kPi / 2);
  Vec3 v(0, 1, 0);
  Vec3 r1 = v.clone().applyQuaternion(Quat(qx).multiply(qz));  // qz first, then qx
  LOCO_CHECK_NEAR(r1.x, -1, 1e-12);
  LOCO_CHECK_NEAR(r1.y, 0, 1e-12);
  LOCO_CHECK_NEAR(r1.z, 0, 1e-12);
  Vec3 r2 = v.clone().applyQuaternion(Quat(qz).multiply(qx));  // qx first, then qz
  LOCO_CHECK_NEAR(r2.x, 0, 1e-12);
  LOCO_CHECK_NEAR(r2.y, 0, 1e-12);
  LOCO_CHECK_NEAR(r2.z, 1, 1e-12);
  // premultiply is the mirror: qx.premultiply(qz) == qz * qx.
  Quat qp(qx);
  qp.premultiply(qz);
  Vec3 r3 = v.clone().applyQuaternion(qp);
  LOCO_CHECK_NEAR(r3.z, 1, 1e-12);
  // invert undoes the rotation.
  Vec3 w(1, 2, 3);
  Vec3 back = w.clone().applyQuaternion(qx).applyQuaternion(Quat(qx).invert());
  LOCO_CHECK_NEAR(back.x, 1, 1e-12);
  LOCO_CHECK_NEAR(back.y, 2, 1e-12);
  LOCO_CHECK_NEAR(back.z, 3, 1e-12);
}

LOCO_TEST(math_quat_set_from_unit_vectors) {
  Quat q;
  q.setFromUnitVectors(Vec3(1, 0, 0), Vec3(0, 1, 0));
  Vec3 r = Vec3(1, 0, 0).applyQuaternion(q);
  LOCO_CHECK_NEAR(r.x, 0, 1e-12);
  LOCO_CHECK_NEAR(r.y, 1, 1e-12);
  LOCO_CHECK_NEAR(r.z, 0, 1e-12);
  // Opposite vectors: 180-degree turn, still unit length.
  q.setFromUnitVectors(Vec3(1, 0, 0), Vec3(-1, 0, 0));
  LOCO_CHECK_NEAR(q.length(), 1, 1e-12);
  r = Vec3(1, 0, 0).applyQuaternion(q);
  LOCO_CHECK_NEAR(r.x, -1, 1e-9);
  LOCO_CHECK_NEAR(r.y, 0, 1e-9);
  LOCO_CHECK_NEAR(r.z, 0, 1e-9);
  // slerp endpoints and midpoint.
  Quat a, b;
  a.identity();
  b.setFromAxisAngle(Vec3(0, 1, 0), kPi / 2);
  Quat m;
  m.slerpQuaternions(a, b, 0.5);
  Vec3 s = Vec3(0, 0, 1).applyQuaternion(m);
  LOCO_CHECK_NEAR(s.x, std::sin(kPi / 4), 1e-12);
  LOCO_CHECK_NEAR(s.z, std::cos(kPi / 4), 1e-12);
}

LOCO_TEST(math_mat4_compose_decompose) {
  Vec3 p(1, 2, 3), s(2, 3, 4);
  Quat q;
  q.setFromAxisAngle(Vec3(0, 1, 0), 0.7);
  Mat4 m;
  m.compose(p, q, s);
  Vec3 p2, s2;
  Quat q2;
  m.decompose(p2, q2, s2);
  LOCO_CHECK_NEAR(p2.x, 1, 1e-12);
  LOCO_CHECK_NEAR(p2.y, 2, 1e-12);
  LOCO_CHECK_NEAR(p2.z, 3, 1e-12);
  LOCO_CHECK_NEAR(s2.x, 2, 1e-12);
  LOCO_CHECK_NEAR(s2.y, 3, 1e-12);
  LOCO_CHECK_NEAR(s2.z, 4, 1e-12);
  LOCO_CHECK_NEAR(q2.angleTo(q), 0, 1e-12);
  // applyMatrix4 agrees with compose for a point.
  Vec3 v(1, 0, 0);
  Vec3 via = v.clone().applyMatrix4(m);
  Vec3 manual = v.clone().multiply(s).applyQuaternion(q).add(p);
  LOCO_CHECK_NEAR(via.x, manual.x, 1e-12);
  LOCO_CHECK_NEAR(via.y, manual.y, 1e-12);
  LOCO_CHECK_NEAR(via.z, manual.z, 1e-12);
  // makeBasis columns are the axes.
  Mat4 basis;
  basis.makeBasis(Vec3(1, 0, 0), Vec3(0, 1, 0), Vec3(0, 0, 1));
  LOCO_CHECK(basis.equals(Mat4()));
}
