#ifndef AUTO_AIM__TARGET_HPP
#define AUTO_AIM__TARGET_HPP

#include <Eigen/Dense>
#include <chrono>
#include <optional>
#include <queue>
#include <string>
#include <vector>

#include "armor.hpp"
#include "tools/extended_kalman_filter.hpp"

namespace auto_aim
{

class Target
{
public:
  ArmorName name;
  ArmorType armor_type;
  ArmorPriority priority;
  bool jumped;
  int last_id;  // debug only

  Target() = default;
  Target(
    const Armor & armor, std::chrono::steady_clock::time_point t, double radius, int armor_num,
    Eigen::VectorXd P0_dig);
  Target(double x, double vyaw, double radius, double h);

  void predict(std::chrono::steady_clock::time_point t);
  void predict(double dt);
  // 暂丢(temp_lost)期间仅对线速度快速衰减防飞车；默认保留自转角速度 w(tau_w_s=0) 避免盲区掉速与出盲区超调
  void damp_velocities(double dt, double tau_s = 0.10, double tau_w_s = 0.0);
  // Commit an observation only if the resulting estimate remains physically valid.
  bool update(const Armor & armor);

  Eigen::VectorXd ekf_x() const;
  const tools::ExtendedKalmanFilter & ekf() const;
  std::vector<Eigen::Vector4d> armor_xyza_list() const;

  bool diverged() const;

  bool convergened();
  // 旋转靶高置信收敛判定：至少完成 1 次切板且角度/转速协方差收敛，用于拦截重锁首发射偏与保护短盲区过门
  bool spin_ready(double max_p_a = 0.025, double max_p_w = 0.30) const;

  bool isinit = false;

  bool checkinit();

private:
  int armor_num_ = 0;
  int switch_count_;
  int update_count_;
  int bad_angle_streak_ = 0;

  bool is_switch_, is_converged_;

  tools::ExtendedKalmanFilter ekf_;
  std::chrono::steady_clock::time_point t_;

  void update_candidate(const Armor & armor);
  void update_ypda(const Armor & armor, int id);  // yaw pitch distance angle

  Eigen::Vector3d h_armor_xyz(const Eigen::VectorXd & x, int id) const;
  Eigen::MatrixXd h_jacobian(const Eigen::VectorXd & x, int id) const;
};

}  // namespace auto_aim

#endif  // AUTO_AIM__TARGET_HPP
