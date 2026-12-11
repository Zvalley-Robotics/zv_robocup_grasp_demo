// Vendored subset of robot_common/ankle_transform.hpp (ZL vendor stack).
// Only the parallel->series (P2S) feedback path is kept: TF needs to turn the driver's motor-space
// ankle angles into the series space the URDF uses. The command path (S2P, gain equivalence, torque
// feedforward) is deliberately not copied -- this workspace never commands the robot.
// Constants, signatures and semantics are unchanged from the vendor header so the generated
// FK/Jacobian code in ankle_transform.cpp compiles verbatim.

#ifndef HAND_ANKLE_TRANSFORM__ANKLE_TRANSFORM_HPP_
#define HAND_ANKLE_TRANSFORM__ANKLE_TRANSFORM_HPP_

#include <Eigen/Dense>

#include <string>
#include <vector>

namespace robot_common
{
namespace ankle_transform
{

constexpr int kLegJointNum = 6;
constexpr int kAnklePitchIdx = 4;
constexpr int kAnkleRollIdx = 5;

constexpr double kAnklePitchMax = 0.51;
constexpr double kAnklePitchMin = -0.87;
constexpr double kAnkleRollMax = 0.26;
constexpr double kAnkleRollMin = -0.26;

constexpr double kIkSumMax = 0.36;
constexpr double kIkSumMin = -0.36;
constexpr double kIkDiffMax = 2.2;
constexpr double kIkDiffMin = -1.2;

// 每条腿 6 个关节，顺序：hip_pitch, hip_roll, hip_yaw, knee, ankle_pitch, ankle_roll。
constexpr const char * kLeftLegJointNames[kLegJointNum] = {
  "left_hip_pitch", "left_hip_roll", "left_hip_yaw",
  "left_knee", "left_ankle_pitch", "left_ankle_roll"};
constexpr const char * kRightLegJointNames[kLegJointNum] = {
  "right_hip_pitch", "right_hip_roll", "right_hip_yaw",
  "right_knee", "right_ankle_pitch", "right_ankle_roll"};

// 正运动学（MATLAB 生成，闭式解）：串联 (pitch, roll) -> 并联电机角
class FastAnkleFk
{
public:
  static void Calculate(const Eigen::Vector2d & f, Eigen::Vector2d & t);
  static void CheckInput(Eigen::Vector2d & f);
};

// 逆运动学（Newton 迭代）：并联电机角 -> 串联 (pitch, roll)
class FastAnkleIk
{
public:
  static void Calculate(
    const Eigen::Vector2d & t, Eigen::Vector2d & f,
    double tol = 1e-5, int max_iter = 20, double damp = 0.9);
  static void CheckInput(Eigen::Vector2d & t);
};

// 雅可比矩阵（MATLAB 生成，闭式解）：J = dFK/dqS
class FastAnkleJacob
{
public:
  static void Calculate(const Eigen::Vector2d & f, Eigen::Matrix2d & J);
};

// 单腿 6 关节向量转换。is_mirror: false = 左腿, true = 右腿。
void AnklePosL2H(
  Eigen::Vector<double, kLegJointNum> & hpos,
  const Eigen::Vector<double, kLegJointNum> & lpos,
  bool is_mirror);

void AnkleAllL2H(
  Eigen::Vector<double, kLegJointNum> & hpos,
  const Eigen::Vector<double, kLegJointNum> & lpos,
  Eigen::Vector<double, kLegJointNum> & hvel,
  const Eigen::Vector<double, kLegJointNum> & lvel,
  Eigen::Vector<double, kLegJointNum> & htor,
  const Eigen::Vector<double, kLegJointNum> & ltor,
  bool is_mirror);

Eigen::MatrixXd PseudoInverse(const Eigen::MatrixXd & mat);

void parallelToSeries(
  Eigen::Vector<double, kLegJointNum> & pos,
  Eigen::Vector<double, kLegJointNum> & vel,
  Eigen::Vector<double, kLegJointNum> & tor,
  bool is_mirror);

bool extractLegJoints(
  const char * const * leg_joint_names,
  const std::vector<float> & positions,
  const std::vector<std::string> & joint_names,
  Eigen::Vector<double, kLegJointNum> & out);

void insertLegJoints(
  const char * const * leg_joint_names,
  const Eigen::Vector<double, kLegJointNum> & values,
  std::vector<float> & positions,
  const std::vector<std::string> & joint_names);

// 在平面命名数组上原地对双腿执行 P2S。positions/velocities/efforts 被原地修改。
void parallelToSeriesBothLegs(
  std::vector<float> & positions,
  std::vector<float> & velocities,
  std::vector<float> & efforts,
  const std::vector<std::string> & names);

}  // namespace ankle_transform
}  // namespace robot_common

#endif  // HAND_ANKLE_TRANSFORM__ANKLE_TRANSFORM_HPP_
