// Port of tests/helpers/bvh.ts: a BVH reader (SFU mocap database format).
//
// A .bvh carries the skeleton (offset of each joint from its parent, at
// rest) and, per frame, the channels of each joint: position (root only)
// and Euler rotations in the order declared (`Xrotation Yrotation
// Zrotation` -> Rx*Ry*Rz). Only forward kinematics is computed, to get the
// points gait analysis uses, in metres and Y up.
//
// The C++ version reads from a string (no file IO in the tests);
// loadBvhText is the analogue of TS loadBvh (which reads a file).
#pragma once

#include <map>
#include <string>
#include <vector>

#include "helpers/gait_analysis.h"
#include "loco/math.h"

namespace loco::test {

// SFU uses inches (hip -> ankle leg ~= 31 units for ~1.6 m subjects).
inline constexpr double kSfuScale = 0.0254;

struct BvhJoint {
  std::string name;
  int parent = -1;
  Vec3 offset;
  std::vector<std::string> channels;
  // Index of its first channel in each frame.
  int first = 0;
};

struct BvhMotion {
  std::vector<BvhJoint> joints;
  double dt = 0;
  // Channel values per frame (degrees and file units).
  std::vector<std::vector<double>> frames;
};

BvhMotion parseBvh(const std::string& text);

// Local rotation of each joint (the frame's; at rest it is the identity)
// and its world transform, in file units.
struct BvhPose {
  std::vector<Quat> local;
  std::vector<Mat4> world;
};
BvhPose bvhPose(const BvhMotion& motion, const std::vector<double>* frame = nullptr);

// Position of each joint (m, world) in a frame. Without `frame`: rest pose.
std::map<std::string, Vec3> bvhForwardKinematics(const BvhMotion& motion, double scale,
                                                 const std::vector<double>* frame = nullptr);

// Loads a take as a landmark series (from the .bvh text, not a path).
LandmarkSeries loadBvhText(const std::string& text, double scale = kSfuScale);

}  // namespace loco::test
