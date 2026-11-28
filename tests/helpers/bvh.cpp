// Port of tests/helpers/bvh.ts.
#include "helpers/bvh.h"

#include <algorithm>
#include <cmath>
#include <sstream>

namespace loco::test {

namespace {
std::vector<std::string> splitWords(const std::string& line) {
  std::vector<std::string> out;
  std::istringstream ss(line);
  std::string w;
  while (ss >> w) out.push_back(w);
  return out;
}

std::string trim(const std::string& s) {
  size_t a = s.find_first_not_of(" \t\r\n");
  if (a == std::string::npos) return "";
  size_t b = s.find_last_not_of(" \t\r\n");
  return s.substr(a, b - a + 1);
}
}  // namespace

BvhMotion parseBvh(const std::string& text) {
  std::vector<std::string> lines;
  std::istringstream ss(text);
  std::string line;
  while (std::getline(ss, line)) {
    std::string t = trim(line);
    if (!t.empty()) lines.push_back(t);
  }
  BvhMotion motion;
  // Stack of open joints; -1 for `End Site`s (no channels, not kept).
  std::vector<int> stack;
  int channelCount = 0;
  size_t i = 0;
  for (; i < lines.size() && lines[i] != "MOTION"; ++i) {
    std::vector<std::string> parts = splitWords(lines[i]);
    if (parts.empty()) continue;
    const std::string& key = parts[0];
    if (key == "ROOT" || key == "JOINT") {
      int parent = -1;
      for (auto it = stack.rbegin(); it != stack.rend(); ++it) {
        if (*it >= 0) {
          parent = *it;
          break;
        }
      }
      BvhJoint joint;
      joint.name = parts.size() > 1 ? parts[1] : "";
      joint.parent = parent;
      joint.first = channelCount;
      motion.joints.push_back(joint);
      stack.push_back(static_cast<int>(motion.joints.size()) - 1);
    } else if (key == "End") {
      stack.push_back(-1);
    } else if (key == "}") {
      stack.pop_back();
    } else if (key == "OFFSET" && !stack.empty() && stack.back() >= 0) {
      BvhJoint& joint = motion.joints[stack.back()];
      joint.offset.set(std::stod(parts[1]), std::stod(parts[2]), std::stod(parts[3]));
    } else if (key == "CHANNELS") {
      BvhJoint& joint = motion.joints[stack.back()];
      joint.first = channelCount;
      joint.channels.assign(parts.begin() + 2, parts.end());
      channelCount += static_cast<int>(joint.channels.size());
    }
  }
  auto afterColon = [](const std::string& l) {
    size_t p = l.find(':');
    return std::stod(l.substr(p + 1));
  };
  int count = static_cast<int>(afterColon(lines[i + 1]));
  motion.dt = afterColon(lines[i + 2]);
  for (int f = 0; f < count; ++f) {
    std::vector<double> frame;
    for (const auto& w : splitWords(lines[i + 3 + f])) frame.push_back(std::stod(w));
    motion.frames.push_back(frame);
  }
  return motion;
}

BvhPose bvhPose(const BvhMotion& motion, const std::vector<double>* frame) {
  BvhPose pose;
  pose.local.assign(motion.joints.size(), Quat());
  pose.world.assign(motion.joints.size(), Mat4());
  for (size_t index = 0; index < motion.joints.size(); ++index) {
    const BvhJoint& joint = motion.joints[index];
    Mat4 m;
    m.makeTranslation(joint.offset.x, joint.offset.y, joint.offset.z);
    Mat4 r;
    for (size_t c = 0; c < joint.channels.size(); ++c) {
      double value = frame ? (*frame)[joint.first + static_cast<int>(c)] : 0;
      const std::string& channel = joint.channels[c];
      Vec3 axis(0, 0, 0);
      if (channel[0] == 'X') axis.set(1, 0, 0);
      if (channel[0] == 'Y') axis.set(0, 1, 0);
      if (channel[0] == 'Z') axis.set(0, 0, 1);
      if (channel.size() >= 8 && channel.substr(channel.size() - 8) == "position") {
        Mat4 t;
        t.makeTranslation(axis.x * value, axis.y * value, axis.z * value);
        m.multiply(t);
      } else {
        Quat q;
        q.setFromAxisAngle(axis, value * M_PI / 180.0);
        Mat4 rot;
        rot.makeRotationFromQuaternion(q);
        r.multiply(rot);
      }
    }
    m.multiply(r);
    Quat localQ;
    localQ.setFromRotationMatrix(r);
    pose.local[index] = localQ;
    pose.world[index] = joint.parent >= 0 ? Mat4(pose.world[joint.parent]).multiply(m) : m;
  }
  return pose;
}

std::map<std::string, Vec3> bvhForwardKinematics(const BvhMotion& motion, double scale,
                                                 const std::vector<double>* frame) {
  BvhPose pose = bvhPose(motion, frame);
  std::map<std::string, Vec3> out;
  for (size_t i = 0; i < motion.joints.size(); ++i) {
    Vec3 p;
    p.setFromMatrixPosition(pose.world[i]);
    p.multiplyScalar(scale);
    out[motion.joints[i].name] = p;
  }
  return out;
}

namespace {
Landmarks bvhLandmarks(const std::map<std::string, Vec3>& p) {
  auto g = [&](const std::string& name) {
    auto it = p.find(name);
    return it != p.end() ? it->second : Vec3();
  };
  auto sides = [&](const std::string& left, const std::string& right) {
    return std::array<Vec3, 2>{g(left), g(right)};
  };
  Landmarks lm;
  lm.pelvis = g("Hips");
  lm.chest = g("Neck");
  lm.head = g("Head");
  lm.hip = sides("LeftUpLeg", "RightUpLeg");
  lm.knee = sides("LeftLeg", "RightLeg");
  lm.ankle = sides("LeftFoot", "RightFoot");
  lm.toe = sides("LeftToeBase", "RightToeBase");
  lm.shoulder = sides("LeftArm", "RightArm");
  lm.elbow = sides("LeftForeArm", "RightForeArm");
  lm.wrist = sides("LeftHand", "RightHand");
  lm.hand = sides("L_Wrist_End", "R_Wrist_End");
  return lm;
}
}  // namespace

LandmarkSeries loadBvhText(const std::string& text, double scale) {
  BvhMotion motion = parseBvh(text);
  LandmarkSeries series;
  series.dt = motion.dt;
  for (const auto& f : motion.frames) {
    series.frames.push_back(bvhLandmarks(bvhForwardKinematics(motion, scale, &f)));
  }
  series.rest = bvhLandmarks(bvhForwardKinematics(motion, scale));
  auto leg = [&](int side) {
    const Landmarks& r = series.rest;
    return r.hip[side].distanceTo(r.knee[side]) + r.knee[side].distanceTo(r.ankle[side]);
  };
  series.legLength = (leg(0) + leg(1)) / 2;
  return series;
}

}  // namespace loco::test
