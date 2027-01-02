<<<<<<< HEAD
#include "planner.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include "tools/math_tools.hpp"
#include "tools/trajectory.hpp"
#include "tools/yaml.hpp"

using namespace std::chrono_literals;

namespace auto_aim
{
namespace
{
// 选板迟滞(m)：低速/静止时保持 3cm，消除 4 块板全亮时 45° 临界等距点前后帧反复切板横跳
constexpr double kArmorSwitchHysteresisM = 0.03;
// 反小陀螺离去角迟滞(rad, ~3°)：避免在 leaving_angle 边界因单帧 EKF 抖动来回跳板
constexpr double kLeavingAngleHysteresisRad = 3.0 / 57.2957795;
// 静止/纯平移目标最大允许开火迎角
constexpr double kStaticMaxFacingAngleRad = 55.0 / 57.2957795;
// 单步角度跳变门限(rad, ~4.6°)：过滤跨板/异常跳变引起的假差分速度尖峰
constexpr double kArmorSwitchJumpRad = 0.08;
// 喂给 TinyMPC 参考轨迹的角速度物理上限(rad/s)
constexpr double kMaxRefYawVelRadS = 3.5;
constexpr double kMaxRefPitchVelRadS = 2.0;
}  // namespace
Planner::Planner(const std::string & config_path)
{
  auto yaml = tools::load(config_path);
  yaw_offset_ = tools::read<double>(yaml, "yaw_offset") / 57.3;
  pitch_offset_ = tools::read<double>(yaml, "pitch_offset") / 57.3;
  fire_thresh_ = tools::read<double>(yaml, "fire_thresh");
  leaving_angle_ =
    (yaml["leaving_angle"] ? yaml["leaving_angle"].as<double>() : 22.0) / 57.2957795;
  max_fire_armor_angle_ =
    (yaml["max_fire_armor_angle"] ? yaml["max_fire_armor_angle"].as<double>() : 26.0) / 57.2957795;
  spin_select_speed_ =
    yaml["spin_select_speed"] ? yaml["spin_select_speed"].as<double>() : 0.8;
  center_aim_speed_ =
    yaml["center_aim_speed"] ? yaml["center_aim_speed"].as<double>() : 1.5;
  center_fire_angle_ =
    (yaml["center_fire_angle"] ? yaml["center_fire_angle"].as<double>() : 6.0) / 57.2957795;
  center_fire_time_offset_ =
    yaml["center_fire_time_offset"] ? yaml["center_fire_time_offset"].as<double>() : 0.0;
  center_fire_half_window_time_ =
    yaml["center_fire_half_window_time"] ? yaml["center_fire_half_window_time"].as<double>() : 0.0;
  const double min_angle_deg =
    yaml["center_fire_min_angle"] ? yaml["center_fire_min_angle"].as<double>() : 3.0;
  const double max_angle_deg =
    yaml["center_fire_max_angle"] ? yaml["center_fire_max_angle"].as<double>() : 10.0;
  center_fire_min_angle_ = std::min(min_angle_deg, max_angle_deg) / 57.2957795;
  center_fire_max_angle_ = std::max(min_angle_deg, max_angle_deg) / 57.2957795;
  center_fire_debounce_time_ = std::max(
    0.0, yaml["center_fire_debounce_time"] ? yaml["center_fire_debounce_time"].as<double>() : 0.012);
  center_fire_speed_gain_ =
    yaml["center_fire_speed_gain"] ? yaml["center_fire_speed_gain"].as<double>() : 0.0;
  decision_speed_ = tools::read<double>(yaml, "decision_speed");
  high_speed_delay_time_ = tools::read<double>(yaml, "high_speed_delay_time");
  low_speed_delay_time_ = tools::read<double>(yaml, "low_speed_delay_time");

  setup_yaw_solver(config_path);
  setup_pitch_solver(config_path);
}

Plan Planner::plan(Target target, double bullet_speed)
{
  // 0. Check bullet speed
  if (bullet_speed < 10 || bullet_speed > 25) {
    bullet_speed = 23;
  }

  // 1. Predict fly_time (center-hold for fast spinners; direction-aware / hysteresis selection otherwise)
  const auto initial_armors = target.armor_xyza_list();
  if (initial_armors.empty()) {
    selected_armor_id_ = -1;
    center_aim_active_ = false;
    return {false};
  }
  const bool use_center_aim = should_center_aim(target, initial_armors, center_aim_active_);
  center_aim_active_ = use_center_aim;
  // 在叠加 fly_time 预测前记录进入 Planner 时的 EKF 收敛度（此时仅含 ~80ms 链路+延迟外推，
  // 收敛稳态 P_a≈0.010~0.027、P_w≈0.35~0.42；刚重锁或长盲区扰动时 jumped=false 或 P_w>0.65）。
  const bool center_spin_converged = use_center_aim && target.spin_ready(0.045, 0.65);

  double fly_dist = 0.0;
  double fly_z = 0.0;
  if (use_center_aim) {
    const Eigen::VectorXd x0_ekf = target.ekf_x();
    const Eigen::Vector2d center_xy(x0_ekf[0], x0_ekf[2]);
    const double center_yaw = std::atan2(center_xy.y(), center_xy.x());
    int front_id = 0;
    double min_abs_delta = 1e10;
    for (int i = 0; i < static_cast<int>(initial_armors.size()); ++i) {
      const double abs_delta = std::abs(tools::limit_rad(initial_armors[i][3] - center_yaw));
      if (abs_delta < min_abs_delta) {
        min_abs_delta = abs_delta;
        front_id = i;
      }
    }
    const double r_front = (initial_armors[front_id].head<2>() - center_xy).norm();
    fly_dist = std::max(0.2, center_xy.norm() - r_front);
    fly_z = initial_armors[front_id][2];
  } else {
    const int fly_id = select_armor_index(target, initial_armors, selected_armor_id_);
    const Eigen::Vector3d xyz = initial_armors[fly_id].head<3>();
    fly_dist = xyz.head<2>().norm();
    fly_z = xyz.z();
  }
  auto bullet_traj = tools::Trajectory(bullet_speed, fly_dist, fly_z);
  if (bullet_traj.unsolvable) {
    tools::logger()->warn("Unsolvable target {:.2f}", bullet_speed);
    return {false};
  }
  target.predict(bullet_traj.fly_time);

  // 2. Get trajectory
  double yaw0;
  AimPoint center_aim{};
  double impact_spin_rate = 0.0;
  Target impact_target = target;
  Trajectory traj;
  try {
    center_aim = aim(target, bullet_speed, selected_armor_id_, use_center_aim);
    selected_armor_id_ = center_aim.armor_id;
    yaw0 = center_aim.yaw;
    const Eigen::VectorXd impact_x = target.ekf_x();
    impact_spin_rate =
      (impact_x.size() >= 8 && std::isfinite(impact_x[7])) ? std::abs(impact_x[7]) : 0.0;
    traj = get_trajectory(target, yaw0, bullet_speed, use_center_aim);
  } catch (const std::exception & e) {
    tools::logger()->warn("Unsolvable target {:.2f}", bullet_speed);
    selected_armor_id_ = -1;
    center_aim_active_ = false;
    return {false};
  }

  // 3. Solve yaw
  Eigen::VectorXd x0(2);
  x0 << traj(0, 0), traj(1, 0);
  tiny_set_x0(yaw_solver_, x0);

  yaw_solver_->work->Xref = traj.block(0, 0, 2, HORIZON);
  tiny_solve(yaw_solver_);

  // 4. Solve pitch
  x0 << traj(2, 0), traj(3, 0);
  tiny_set_x0(pitch_solver_, x0);

  pitch_solver_->work->Xref = traj.block(2, 0, 2, HORIZON);
  tiny_solve(pitch_solver_);

  Plan plan;
  plan.control = true;

  plan.target_yaw = tools::limit_rad(traj(0, HALF_HORIZON) + yaw0);
  plan.target_pitch = traj(2, HALF_HORIZON);

  plan.yaw = tools::limit_rad(yaw_solver_->work->x(0, HALF_HORIZON) + yaw0);
  plan.yaw_vel = yaw_solver_->work->x(1, HALF_HORIZON);
  plan.yaw_acc = yaw_solver_->work->u(0, HALF_HORIZON);

  plan.pitch = pitch_solver_->work->x(0, HALF_HORIZON);
  plan.pitch_vel = pitch_solver_->work->x(1, HALF_HORIZON);
  plan.pitch_acc = pitch_solver_->work->u(0, HALF_HORIZON);

  auto shoot_offset_ = 2;
  const bool mpc_ready =
    std::hypot(
      traj(0, HALF_HORIZON + shoot_offset_) - yaw_solver_->work->x(0, HALF_HORIZON + shoot_offset_),
      traj(2, HALF_HORIZON + shoot_offset_) -
        pitch_solver_->work->x(0, HALF_HORIZON + shoot_offset_)) < fire_thresh_;
  const bool is_spinning = (impact_spin_rate >= spin_select_speed_);
  bool facing_ok = false;
  if (use_center_aim) {
    // 中心候靶模式：枪口稳守圆心正前方（无切板跳变与动态滞后），仅在严格满足 EKF 收敛门控且
    // 经时间偏移校准后的预测命中时刻正脸过门窄窗内开火（负值推迟、正值提前）。
    // 启用 center_fire_half_window_time_ 时按恒定时间半窗自适应缩放角度，并自动扣除窗口前沿+消抖偏置。
    const double spin_abs = std::max(0.1, impact_spin_rate);
    double fire_half_angle = center_fire_angle_;
    double effective_time_offset = center_fire_time_offset_;
    if (center_fire_half_window_time_ > 1e-6) {
      fire_half_angle = std::clamp(
        spin_abs * center_fire_half_window_time_, center_fire_min_angle_, center_fire_max_angle_);
      const double leading_edge_bias =
        std::max(0.0, fire_half_angle / spin_abs - center_fire_debounce_time_);
      effective_time_offset =
        center_fire_time_offset_ - leading_edge_bias +
        center_fire_speed_gain_ * (impact_spin_rate - 2.8);
    }
    double min_abs_delta = std::abs(center_aim.delta_angle);
    if (center_spin_converged && std::abs(effective_time_offset) > 1e-6) {
      impact_target.predict(effective_time_offset);
      const auto fire_armors = impact_target.armor_xyza_list();
      const Eigen::VectorXd fire_x = impact_target.ekf_x();
      if (
        !fire_armors.empty() && fire_x.size() >= 3 && std::isfinite(fire_x[0]) &&
        std::isfinite(fire_x[2])) {
        const double fire_center_yaw = std::atan2(fire_x[2], fire_x[0]);
        min_abs_delta = 1e10;
        for (const auto & armor_xyza : fire_armors) {
          const double abs_delta = std::abs(tools::limit_rad(armor_xyza[3] - fire_center_yaw));
          if (abs_delta < min_abs_delta) {
            min_abs_delta = abs_delta;
          }
        }
      }
    }
    facing_ok = center_spin_converged && (min_abs_delta <= fire_half_angle);
  } else {
    const double max_facing_rad = is_spinning ? max_fire_armor_angle_ : kStaticMaxFacingAngleRad;
    facing_ok = std::abs(center_aim.delta_angle) <= max_facing_rad;
    if (facing_ok && is_spinning) {
      // 同步前瞻 +20ms，确保即将切板离开窗口前提前停火，杜绝离去边沿漏弹
      impact_target.predict(DT * shoot_offset_);
      try {
        const auto future_aim = aim(impact_target, bullet_speed, selected_armor_id_, false);
        facing_ok = (future_aim.armor_id == selected_armor_id_) &&
                    (std::abs(future_aim.delta_angle) <= max_facing_rad);
      } catch (const std::exception &) {
        facing_ok = false;
      }
    }
  }
  plan.fire = mpc_ready && facing_ok;
  return plan;
}

Plan Planner::plan(std::optional<Target> target, double bullet_speed)
{
  if (!target.has_value()) {
    selected_armor_id_ = -1;
    center_aim_active_ = false;
    return {false};
  }

  double delay_time =
    std::abs(target->ekf_x()[7]) > decision_speed_ ? high_speed_delay_time_ : low_speed_delay_time_;

  auto future = std::chrono::steady_clock::now() + std::chrono::microseconds(int(delay_time * 1e6));

  target->predict(future);

  return plan(*target, bullet_speed);
}

void Planner::setup_yaw_solver(const std::string & config_path)
{
  auto yaml = tools::load(config_path);
  auto max_yaw_acc = tools::read<double>(yaml, "max_yaw_acc");
  auto Q_yaw = tools::read<std::vector<double>>(yaml, "Q_yaw");
  auto R_yaw = tools::read<std::vector<double>>(yaml, "R_yaw");

  Eigen::MatrixXd A{{1, DT}, {0, 1}};
  Eigen::MatrixXd B{{0}, {DT}};
  Eigen::VectorXd f{{0, 0}};
  Eigen::Matrix<double, 2, 1> Q(Q_yaw.data());
  Eigen::Matrix<double, 1, 1> R(R_yaw.data());
  tiny_setup(&yaw_solver_, A, B, f, Q.asDiagonal(), R.asDiagonal(), 1.0, 2, 1, HORIZON, 0);

  Eigen::MatrixXd x_min = Eigen::MatrixXd::Constant(2, HORIZON, -1e17);
  Eigen::MatrixXd x_max = Eigen::MatrixXd::Constant(2, HORIZON, 1e17);
  Eigen::MatrixXd u_min = Eigen::MatrixXd::Constant(1, HORIZON - 1, -max_yaw_acc);
  Eigen::MatrixXd u_max = Eigen::MatrixXd::Constant(1, HORIZON - 1, max_yaw_acc);
  tiny_set_bound_constraints(yaw_solver_, x_min, x_max, u_min, u_max);

  yaw_solver_->settings->max_iter = 10;
}

void Planner::setup_pitch_solver(const std::string & config_path)
{
  auto yaml = tools::load(config_path);
  auto max_pitch_acc = tools::read<double>(yaml, "max_pitch_acc");
  auto Q_pitch = tools::read<std::vector<double>>(yaml, "Q_pitch");
  auto R_pitch = tools::read<std::vector<double>>(yaml, "R_pitch");

  Eigen::MatrixXd A{{1, DT}, {0, 1}};
  Eigen::MatrixXd B{{0}, {DT}};
  Eigen::VectorXd f{{0, 0}};
  Eigen::Matrix<double, 2, 1> Q(Q_pitch.data());
  Eigen::Matrix<double, 1, 1> R(R_pitch.data());
  tiny_setup(&pitch_solver_, A, B, f, Q.asDiagonal(), R.asDiagonal(), 1.0, 2, 1, HORIZON, 0);

  Eigen::MatrixXd x_min = Eigen::MatrixXd::Constant(2, HORIZON, -1e17);
  Eigen::MatrixXd x_max = Eigen::MatrixXd::Constant(2, HORIZON, 1e17);
  Eigen::MatrixXd u_min = Eigen::MatrixXd::Constant(1, HORIZON - 1, -max_pitch_acc);
  Eigen::MatrixXd u_max = Eigen::MatrixXd::Constant(1, HORIZON - 1, max_pitch_acc);
  tiny_set_bound_constraints(pitch_solver_, x_min, x_max, u_min, u_max);

  pitch_solver_->settings->max_iter = 10;
}

bool Planner::should_center_aim(
  const Target & target, const std::vector<Eigen::Vector4d> & armor_list, bool active) const
{
  if (armor_list.size() < 3) return false;
  const Eigen::VectorXd ekf_x = target.ekf_x();
  if (ekf_x.size() < 11 || !std::isfinite(ekf_x[0]) || !std::isfinite(ekf_x[2]) ||
      !std::isfinite(ekf_x[7]) || !std::isfinite(ekf_x[8]) || !std::isfinite(ekf_x[9]))
    return false;
  const double max_r = std::max(ekf_x[8], ekf_x[8] + ekf_x[9]);
  if (std::hypot(ekf_x[0], ekf_x[2]) <= std::max(0.2, max_r + 0.15)) return false;
  // 迟滞防抖：进入阈值 center_aim_speed_，退出阈值 0.5 * center_aim_speed_（防短暂盲区 w 波动误退）
  const double threshold = active ? (0.5 * center_aim_speed_) : center_aim_speed_;
  return std::abs(ekf_x[7]) >= threshold;
}

int Planner::select_armor_index(
  const Target & target, const std::vector<Eigen::Vector4d> & armor_list, int preferred_id) const
{
  const Eigen::VectorXd ekf_x = target.ekf_x();
  const double w = (ekf_x.size() >= 8 && std::isfinite(ekf_x[7])) ? ekf_x[7] : 0.0;

  // 反小陀螺定向选板：沿旋转方向超过 leaving_angle 即放弃消失侧装甲板，提前切换至新转入侧
  if (std::abs(w) >= spin_select_speed_ && armor_list.size() >= 3 && ekf_x.size() >= 3) {
    const double center_yaw = std::atan2(ekf_x[2], ekf_x[0]);
    const double spin_sign = (w > 0.0) ? 1.0 : -1.0;

    int best_id = -1;
    double best_progress = -1e10;
    int fallback_id = 0;
    double min_abs_delta = 1e10;

    for (int i = 0; i < static_cast<int>(armor_list.size()); ++i) {
      const double delta = tools::limit_rad(armor_list[i][3] - center_yaw);
      const double abs_delta = std::abs(delta);
      if (abs_delta < min_abs_delta) {
        min_abs_delta = abs_delta;
        fallback_id = i;
      }

      const double progress = spin_sign * delta;  // <0 新转入, 0 正对, >0 正在离去
      const double leave_lim =
        (i == preferred_id) ? (leaving_angle_ + kLeavingAngleHysteresisRad) : leaving_angle_;
      if (progress <= leave_lim && progress > best_progress) {
        best_progress = progress;
        best_id = i;
      }
    }
    return (best_id >= 0) ? best_id : fallback_id;
  }

  // 静止/低速/双板目标：保留最近距离 + 3cm 迟滞防抖选板
  int best_id = 0;
  double min_dist = 1e10;
  for (int i = 0; i < static_cast<int>(armor_list.size()); ++i) {
    const double dist = armor_list[i].head<2>().norm();
    if (dist < min_dist) {
      min_dist = dist;
      best_id = i;
    }
  }

  if (preferred_id >= 0 && preferred_id < static_cast<int>(armor_list.size())) {
    const double pref_dist = armor_list[preferred_id].head<2>().norm();
    if (pref_dist <= min_dist + kArmorSwitchHysteresisM) {
      return preferred_id;
    }
  }
  return best_id;
}

Planner::AimPoint Planner::aim(
  const Target & target, double bullet_speed, int preferred_id, bool use_center_aim)
{
  const auto armor_list = target.armor_xyza_list();
  if (armor_list.empty()) throw std::runtime_error("Empty armor list!");

  if (use_center_aim) {
    const Eigen::VectorXd ekf_x = target.ekf_x();
    const Eigen::Vector2d center_xy(ekf_x[0], ekf_x[2]);
    const double center_yaw = std::atan2(center_xy.y(), center_xy.x());

    // 找出最靠近正面的装甲板，取其迎角 delta_angle（用于正脸过门开火门控）及高度/半径
    int front_id = 0;
    double front_delta = 0.0;
    double min_abs_delta = 1e10;
    for (int i = 0; i < static_cast<int>(armor_list.size()); ++i) {
      const double delta = tools::limit_rad(armor_list[i][3] - center_yaw);
      const double abs_delta = std::abs(delta);
      if (abs_delta < min_abs_delta) {
        min_abs_delta = abs_delta;
        front_id = i;
        front_delta = delta;
      }
    }

    const double r_front = (armor_list[front_id].head<2>() - center_xy).norm();
    const double center_dist = center_xy.norm();
    if (center_dist <= r_front + 0.1) throw std::runtime_error("Center target too close!");
    const double front_x = center_xy.x() - r_front * std::cos(center_yaw);
    const double front_y = center_xy.y() - r_front * std::sin(center_yaw);
    const double front_z = armor_list[front_id][2];
    const double front_dist = std::hypot(front_x, front_y);
    debug_xyza = Eigen::Vector4d(front_x, front_y, front_z, center_yaw);

    const auto azim = std::atan2(front_y, front_x);
    const auto bullet_traj = tools::Trajectory(bullet_speed, front_dist, front_z);
    if (bullet_traj.unsolvable) throw std::runtime_error("Unsolvable bullet trajectory!");

    return {
      tools::limit_rad(azim + yaw_offset_), -bullet_traj.pitch - pitch_offset_, front_id,
      front_delta};
  }

  const int chosen_id = select_armor_index(target, armor_list, preferred_id);
  const Eigen::Vector4d & chosen = armor_list[chosen_id];
  const Eigen::Vector3d xyz = chosen.head<3>();
  const double dist = xyz.head<2>().norm();
  debug_xyza = chosen;

  const auto azim = std::atan2(xyz.y(), xyz.x());
  const auto bullet_traj = tools::Trajectory(bullet_speed, dist, xyz.z());
  if (bullet_traj.unsolvable) throw std::runtime_error("Unsolvable bullet trajectory!");

  const Eigen::VectorXd ekf_x = target.ekf_x();
  const double center_yaw =
    (ekf_x.size() >= 3) ? std::atan2(ekf_x[2], ekf_x[0]) : azim;
  const double delta_angle = tools::limit_rad(chosen[3] - center_yaw);

  return {
    tools::limit_rad(azim + yaw_offset_), -bullet_traj.pitch - pitch_offset_, chosen_id,
    delta_angle};
}

Trajectory Planner::get_trajectory(
  Target & target, double yaw0, double bullet_speed, bool use_center_aim)
{
  Trajectory traj;
  int traj_armor_id = -1;

  target.predict(-DT * (HALF_HORIZON + 1));
  auto last = aim(target, bullet_speed, traj_armor_id, use_center_aim);
  traj_armor_id = last.armor_id;

  target.predict(DT);  // [0] = -HALF_HORIZON * DT -> [HALF_HORIZON] = 0
  auto curr = aim(target, bullet_speed, traj_armor_id, use_center_aim);
  traj_armor_id = curr.armor_id;

  double prev_yaw_vel = 0.0;
  double prev_pitch_vel = 0.0;

  for (int i = 0; i < HORIZON; i++) {
    target.predict(DT);
    auto next = aim(target, bullet_speed, traj_armor_id, use_center_aim);
    traj_armor_id = next.armor_id;

    // 仅在同一块装甲板上做数值差分，跨板切换时退回同板单侧差分或沿用前值，
    // 彻底杜绝切板角度阶跃被 2*DT 放大成 ±500°/s 的假参考速度。
    double yaw_vel = prev_yaw_vel;
    double pitch_vel = prev_pitch_vel;
    if (next.armor_id == curr.armor_id && curr.armor_id == last.armor_id) {
      const double dy = tools::limit_rad(next.yaw - last.yaw);
      const double dp = next.pitch - last.pitch;
      if (std::abs(dy) <= kArmorSwitchJumpRad && std::abs(dp) <= kArmorSwitchJumpRad) {
        yaw_vel = dy / (2.0 * DT);
        pitch_vel = dp / (2.0 * DT);
      }
    } else if (next.armor_id == curr.armor_id) {
      const double dy = tools::limit_rad(next.yaw - curr.yaw);
      const double dp = next.pitch - curr.pitch;
      if (std::abs(dy) <= kArmorSwitchJumpRad && std::abs(dp) <= kArmorSwitchJumpRad) {
        yaw_vel = dy / DT;
        pitch_vel = dp / DT;
      }
    } else if (curr.armor_id == last.armor_id) {
      const double dy = tools::limit_rad(curr.yaw - last.yaw);
      const double dp = curr.pitch - last.pitch;
      if (std::abs(dy) <= kArmorSwitchJumpRad && std::abs(dp) <= kArmorSwitchJumpRad) {
        yaw_vel = dy / DT;
        pitch_vel = dp / DT;
      }
    }

    yaw_vel = std::clamp(yaw_vel, -kMaxRefYawVelRadS, kMaxRefYawVelRadS);
    pitch_vel = std::clamp(pitch_vel, -kMaxRefPitchVelRadS, kMaxRefPitchVelRadS);
    prev_yaw_vel = yaw_vel;
    prev_pitch_vel = pitch_vel;

    traj.col(i) << tools::limit_rad(curr.yaw - yaw0), yaw_vel, curr.pitch, pitch_vel;

    last = curr;
    curr = next;
  }

  return traj;
}

=======
#include "planner.hpp"

#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

#include "tools/math_tools.hpp"
#include "tools/trajectory.hpp"
#include "tools/yaml.hpp"

using namespace std::chrono_literals;

namespace auto_aim
{
namespace
{
// 选板迟滞(m)：低速/静止时保持 3cm，消除 4 块板全亮时 45° 临界等距点前后帧反复切板横跳
constexpr double kArmorSwitchHysteresisM = 0.03;
// 反小陀螺离去角迟滞(rad, ~3°)：避免在 leaving_angle 边界因单帧 EKF 抖动来回跳板
constexpr double kLeavingAngleHysteresisRad = 3.0 / 57.2957795;
// 静止/纯平移目标最大允许开火迎角
constexpr double kStaticMaxFacingAngleRad = 55.0 / 57.2957795;
// 单步角度跳变门限(rad, ~4.6°)：过滤跨板/异常跳变引起的假差分速度尖峰
constexpr double kArmorSwitchJumpRad = 0.08;
// 喂给 TinyMPC 参考轨迹的角速度物理上限(rad/s)
constexpr double kMaxRefYawVelRadS = 3.5;
constexpr double kMaxRefPitchVelRadS = 2.0;
}  // namespace
Planner::Planner(const std::string & config_path)
{
  auto yaml = tools::load(config_path);
  yaw_offset_ = tools::read<double>(yaml, "yaw_offset") / 57.3;
  pitch_offset_ = tools::read<double>(yaml, "pitch_offset") / 57.3;
  fire_thresh_ = tools::read<double>(yaml, "fire_thresh");
  leaving_angle_ =
    (yaml["leaving_angle"] ? yaml["leaving_angle"].as<double>() : 22.0) / 57.2957795;
  max_fire_armor_angle_ =
    (yaml["max_fire_armor_angle"] ? yaml["max_fire_armor_angle"].as<double>() : 26.0) / 57.2957795;
  spin_select_speed_ =
    yaml["spin_select_speed"] ? yaml["spin_select_speed"].as<double>() : 0.8;
  center_aim_speed_ =
    yaml["center_aim_speed"] ? yaml["center_aim_speed"].as<double>() : 1.5;
  center_fire_angle_ =
    (yaml["center_fire_angle"] ? yaml["center_fire_angle"].as<double>() : 6.0) / 57.2957795;
  center_fire_time_offset_ =
    yaml["center_fire_time_offset"] ? yaml["center_fire_time_offset"].as<double>() : 0.0;
  center_fire_adaptive_window_ =
    yaml["center_fire_adaptive_window"] ? yaml["center_fire_adaptive_window"].as<bool>() : false;
  center_fire_ref_speed_ = std::max(
    0.5, yaml["center_fire_ref_speed"] ? yaml["center_fire_ref_speed"].as<double>() : 2.8);
  center_fire_min_angle_ =
    (yaml["center_fire_min_angle"] ? yaml["center_fire_min_angle"].as<double>() : 3.0) /
    57.2957795;
  center_fire_max_angle_ =
    (yaml["center_fire_max_angle"] ? yaml["center_fire_max_angle"].as<double>() : 9.0) /
    57.2957795;
  if (center_fire_min_angle_ > center_fire_max_angle_) {
    std::swap(center_fire_min_angle_, center_fire_max_angle_);
  }
  center_fire_speed_gain_ =
    yaml["center_fire_speed_gain"] ? yaml["center_fire_speed_gain"].as<double>() : 0.0;
  decision_speed_ = tools::read<double>(yaml, "decision_speed");
  high_speed_delay_time_ = tools::read<double>(yaml, "high_speed_delay_time");
  low_speed_delay_time_ = tools::read<double>(yaml, "low_speed_delay_time");

  setup_yaw_solver(config_path);
  setup_pitch_solver(config_path);
}

Plan Planner::plan(Target target, double bullet_speed)
{
  // 0. Check bullet speed
  if (bullet_speed < 10 || bullet_speed > 25) {
    bullet_speed = 23;
  }

  // 1. Predict fly_time (center-hold for fast spinners; direction-aware / hysteresis selection otherwise)
  const auto initial_armors = target.armor_xyza_list();
  if (initial_armors.empty()) {
    selected_armor_id_ = -1;
    center_aim_active_ = false;
    return {false};
  }
  const bool use_center_aim = should_center_aim(target, initial_armors, center_aim_active_);
  center_aim_active_ = use_center_aim;
  // 在叠加 fly_time 预测前记录进入 Planner 时的 EKF 收敛度（此时仅含 ~80ms 链路+延迟外推，
  // 收敛稳态 P_a≈0.010~0.027、P_w≈0.35~0.42；刚重锁或长盲区扰动时 jumped=false 或 P_w>0.65）。
  const bool center_spin_converged = use_center_aim && target.spin_ready(0.045, 0.65);

  double fly_dist = 0.0;
  double fly_z = 0.0;
  if (use_center_aim) {
    const Eigen::VectorXd x0_ekf = target.ekf_x();
    const Eigen::Vector2d center_xy(x0_ekf[0], x0_ekf[2]);
    const double center_yaw = std::atan2(center_xy.y(), center_xy.x());
    int front_id = 0;
    double min_abs_delta = 1e10;
    for (int i = 0; i < static_cast<int>(initial_armors.size()); ++i) {
      const double abs_delta = std::abs(tools::limit_rad(initial_armors[i][3] - center_yaw));
      if (abs_delta < min_abs_delta) {
        min_abs_delta = abs_delta;
        front_id = i;
      }
    }
    const double r_front = (initial_armors[front_id].head<2>() - center_xy).norm();
    fly_dist = std::max(0.2, center_xy.norm() - r_front);
    fly_z = initial_armors[front_id][2];
  } else {
    const int fly_id = select_armor_index(target, initial_armors, selected_armor_id_);
    const Eigen::Vector3d xyz = initial_armors[fly_id].head<3>();
    fly_dist = xyz.head<2>().norm();
    fly_z = xyz.z();
  }
  auto bullet_traj = tools::Trajectory(bullet_speed, fly_dist, fly_z);
  if (bullet_traj.unsolvable) {
    tools::logger()->warn("Unsolvable target {:.2f}", bullet_speed);
    return {false};
  }
  target.predict(bullet_traj.fly_time);

  // 2. Get trajectory
  double yaw0;
  AimPoint center_aim{};
  double impact_spin_rate = 0.0;
  Target impact_target = target;
  Trajectory traj;
  try {
    center_aim = aim(target, bullet_speed, selected_armor_id_, use_center_aim);
    selected_armor_id_ = center_aim.armor_id;
    yaw0 = center_aim.yaw;
    const Eigen::VectorXd impact_x = target.ekf_x();
    impact_spin_rate =
      (impact_x.size() >= 8 && std::isfinite(impact_x[7])) ? std::abs(impact_x[7]) : 0.0;
    traj = get_trajectory(target, yaw0, bullet_speed, use_center_aim);
  } catch (const std::exception & e) {
    tools::logger()->warn("Unsolvable target {:.2f}", bullet_speed);
    selected_armor_id_ = -1;
    center_aim_active_ = false;
    return {false};
  }

  // 3. Solve yaw
  Eigen::VectorXd x0(2);
  x0 << traj(0, 0), traj(1, 0);
  tiny_set_x0(yaw_solver_, x0);

  yaw_solver_->work->Xref = traj.block(0, 0, 2, HORIZON);
  tiny_solve(yaw_solver_);

  // 4. Solve pitch
  x0 << traj(2, 0), traj(3, 0);
  tiny_set_x0(pitch_solver_, x0);

  pitch_solver_->work->Xref = traj.block(2, 0, 2, HORIZON);
  tiny_solve(pitch_solver_);

  Plan plan;
  plan.control = true;

  plan.target_yaw = tools::limit_rad(traj(0, HALF_HORIZON) + yaw0);
  plan.target_pitch = traj(2, HALF_HORIZON);

  plan.yaw = tools::limit_rad(yaw_solver_->work->x(0, HALF_HORIZON) + yaw0);
  plan.yaw_vel = yaw_solver_->work->x(1, HALF_HORIZON);
  plan.yaw_acc = yaw_solver_->work->u(0, HALF_HORIZON);

  plan.pitch = pitch_solver_->work->x(0, HALF_HORIZON);
  plan.pitch_vel = pitch_solver_->work->x(1, HALF_HORIZON);
  plan.pitch_acc = pitch_solver_->work->u(0, HALF_HORIZON);

  auto shoot_offset_ = 2;
  const bool mpc_ready =
    std::hypot(
      traj(0, HALF_HORIZON + shoot_offset_) - yaw_solver_->work->x(0, HALF_HORIZON + shoot_offset_),
      traj(2, HALF_HORIZON + shoot_offset_) -
        pitch_solver_->work->x(0, HALF_HORIZON + shoot_offset_)) < fire_thresh_;
  const bool is_spinning = (impact_spin_rate >= spin_select_speed_);
  bool facing_ok = false;
  if (use_center_aim) {
    // 中心候靶模式：枪口稳守圆心正前方（无切板跳变与动态滞后），仅在严格满足 EKF 收敛门控且
    // 经时间偏移校准后的预测命中时刻正脸过门窄窗内开火（负值推迟、正值提前）。
    // 启用 center_fire_adaptive_window_ 时，以 center_fire_ref_speed_ 下的 center_fire_angle_
    // 为基准恒定时间半窗随 |w| 自适应缩放角度（[min_angle, max_angle]），在基准转速处与原参数
    // 100% 零偏差兼容，同时消除全速段 1/|w| 前沿触发漂移与高速窄窗漏发。
    const double spin_abs = std::max(0.5, impact_spin_rate);
    double fire_half_angle = center_fire_angle_;
    double effective_time_offset = center_fire_time_offset_;
    if (center_fire_adaptive_window_) {
      const double ref_half_window_time = center_fire_angle_ / center_fire_ref_speed_;
      fire_half_angle = std::clamp(
        spin_abs * ref_half_window_time, center_fire_min_angle_, center_fire_max_angle_);
      const double clamp_edge_drift = (fire_half_angle / spin_abs) - ref_half_window_time;
      effective_time_offset =
        center_fire_time_offset_ - clamp_edge_drift +
        center_fire_speed_gain_ * (impact_spin_rate - center_fire_ref_speed_);
    }
    double min_abs_delta = std::abs(center_aim.delta_angle);
    if (center_spin_converged && std::abs(effective_time_offset) > 1e-6) {
      impact_target.predict(effective_time_offset);
      const auto fire_armors = impact_target.armor_xyza_list();
      const Eigen::VectorXd fire_x = impact_target.ekf_x();
      if (
        !fire_armors.empty() && fire_x.size() >= 3 && std::isfinite(fire_x[0]) &&
        std::isfinite(fire_x[2])) {
        const double fire_center_yaw = std::atan2(fire_x[2], fire_x[0]);
        min_abs_delta = 1e10;
        for (const auto & armor_xyza : fire_armors) {
          const double abs_delta = std::abs(tools::limit_rad(armor_xyza[3] - fire_center_yaw));
          if (abs_delta < min_abs_delta) {
            min_abs_delta = abs_delta;
          }
        }
      }
    }
    facing_ok = center_spin_converged && (min_abs_delta <= fire_half_angle);
  } else {
    const double max_facing_rad = is_spinning ? max_fire_armor_angle_ : kStaticMaxFacingAngleRad;
    facing_ok = std::abs(center_aim.delta_angle) <= max_facing_rad;
    if (facing_ok && is_spinning) {
      // 同步前瞻 +20ms，确保即将切板离开窗口前提前停火，杜绝离去边沿漏弹
      impact_target.predict(DT * shoot_offset_);
      try {
        const auto future_aim = aim(impact_target, bullet_speed, selected_armor_id_, false);
        facing_ok = (future_aim.armor_id == selected_armor_id_) &&
                    (std::abs(future_aim.delta_angle) <= max_facing_rad);
      } catch (const std::exception &) {
        facing_ok = false;
      }
    }
  }
  plan.fire = mpc_ready && facing_ok;
  return plan;
}

Plan Planner::plan(std::optional<Target> target, double bullet_speed)
{
  if (!target.has_value()) {
    selected_armor_id_ = -1;
    center_aim_active_ = false;
    return {false};
  }

  double delay_time =
    std::abs(target->ekf_x()[7]) > decision_speed_ ? high_speed_delay_time_ : low_speed_delay_time_;

  auto future = std::chrono::steady_clock::now() + std::chrono::microseconds(int(delay_time * 1e6));

  target->predict(future);

  return plan(*target, bullet_speed);
}

void Planner::setup_yaw_solver(const std::string & config_path)
{
  auto yaml = tools::load(config_path);
  auto max_yaw_acc = tools::read<double>(yaml, "max_yaw_acc");
  auto Q_yaw = tools::read<std::vector<double>>(yaml, "Q_yaw");
  auto R_yaw = tools::read<std::vector<double>>(yaml, "R_yaw");

  Eigen::MatrixXd A{{1, DT}, {0, 1}};
  Eigen::MatrixXd B{{0}, {DT}};
  Eigen::VectorXd f{{0, 0}};
  Eigen::Matrix<double, 2, 1> Q(Q_yaw.data());
  Eigen::Matrix<double, 1, 1> R(R_yaw.data());
  tiny_setup(&yaw_solver_, A, B, f, Q.asDiagonal(), R.asDiagonal(), 1.0, 2, 1, HORIZON, 0);

  Eigen::MatrixXd x_min = Eigen::MatrixXd::Constant(2, HORIZON, -1e17);
  Eigen::MatrixXd x_max = Eigen::MatrixXd::Constant(2, HORIZON, 1e17);
  Eigen::MatrixXd u_min = Eigen::MatrixXd::Constant(1, HORIZON - 1, -max_yaw_acc);
  Eigen::MatrixXd u_max = Eigen::MatrixXd::Constant(1, HORIZON - 1, max_yaw_acc);
  tiny_set_bound_constraints(yaw_solver_, x_min, x_max, u_min, u_max);

  yaw_solver_->settings->max_iter = 10;
}

void Planner::setup_pitch_solver(const std::string & config_path)
{
  auto yaml = tools::load(config_path);
  auto max_pitch_acc = tools::read<double>(yaml, "max_pitch_acc");
  auto Q_pitch = tools::read<std::vector<double>>(yaml, "Q_pitch");
  auto R_pitch = tools::read<std::vector<double>>(yaml, "R_pitch");

  Eigen::MatrixXd A{{1, DT}, {0, 1}};
  Eigen::MatrixXd B{{0}, {DT}};
  Eigen::VectorXd f{{0, 0}};
  Eigen::Matrix<double, 2, 1> Q(Q_pitch.data());
  Eigen::Matrix<double, 1, 1> R(R_pitch.data());
  tiny_setup(&pitch_solver_, A, B, f, Q.asDiagonal(), R.asDiagonal(), 1.0, 2, 1, HORIZON, 0);

  Eigen::MatrixXd x_min = Eigen::MatrixXd::Constant(2, HORIZON, -1e17);
  Eigen::MatrixXd x_max = Eigen::MatrixXd::Constant(2, HORIZON, 1e17);
  Eigen::MatrixXd u_min = Eigen::MatrixXd::Constant(1, HORIZON - 1, -max_pitch_acc);
  Eigen::MatrixXd u_max = Eigen::MatrixXd::Constant(1, HORIZON - 1, max_pitch_acc);
  tiny_set_bound_constraints(pitch_solver_, x_min, x_max, u_min, u_max);

  pitch_solver_->settings->max_iter = 10;
}

bool Planner::should_center_aim(
  const Target & target, const std::vector<Eigen::Vector4d> & armor_list, bool active) const
{
  if (armor_list.size() < 3) return false;
  const Eigen::VectorXd ekf_x = target.ekf_x();
  if (ekf_x.size() < 11 || !std::isfinite(ekf_x[0]) || !std::isfinite(ekf_x[2]) ||
      !std::isfinite(ekf_x[7]) || !std::isfinite(ekf_x[8]) || !std::isfinite(ekf_x[9]))
    return false;
  const double max_r = std::max(ekf_x[8], ekf_x[8] + ekf_x[9]);
  if (std::hypot(ekf_x[0], ekf_x[2]) <= std::max(0.2, max_r + 0.15)) return false;
  // 迟滞防抖：进入阈值 center_aim_speed_，退出阈值 0.5 * center_aim_speed_（防短暂盲区 w 波动误退）
  const double threshold = active ? (0.5 * center_aim_speed_) : center_aim_speed_;
  return std::abs(ekf_x[7]) >= threshold;
}

int Planner::select_armor_index(
  const Target & target, const std::vector<Eigen::Vector4d> & armor_list, int preferred_id) const
{
  const Eigen::VectorXd ekf_x = target.ekf_x();
  const double w = (ekf_x.size() >= 8 && std::isfinite(ekf_x[7])) ? ekf_x[7] : 0.0;

  // 反小陀螺定向选板：沿旋转方向超过 leaving_angle 即放弃消失侧装甲板，提前切换至新转入侧
  if (std::abs(w) >= spin_select_speed_ && armor_list.size() >= 3 && ekf_x.size() >= 3) {
    const double center_yaw = std::atan2(ekf_x[2], ekf_x[0]);
    const double spin_sign = (w > 0.0) ? 1.0 : -1.0;

    int best_id = -1;
    double best_progress = -1e10;
    int fallback_id = 0;
    double min_abs_delta = 1e10;

    for (int i = 0; i < static_cast<int>(armor_list.size()); ++i) {
      const double delta = tools::limit_rad(armor_list[i][3] - center_yaw);
      const double abs_delta = std::abs(delta);
      if (abs_delta < min_abs_delta) {
        min_abs_delta = abs_delta;
        fallback_id = i;
      }

      const double progress = spin_sign * delta;  // <0 新转入, 0 正对, >0 正在离去
      const double leave_lim =
        (i == preferred_id) ? (leaving_angle_ + kLeavingAngleHysteresisRad) : leaving_angle_;
      if (progress <= leave_lim && progress > best_progress) {
        best_progress = progress;
        best_id = i;
      }
    }
    return (best_id >= 0) ? best_id : fallback_id;
  }

  // 静止/低速/双板目标：保留最近距离 + 3cm 迟滞防抖选板
  int best_id = 0;
  double min_dist = 1e10;
  for (int i = 0; i < static_cast<int>(armor_list.size()); ++i) {
    const double dist = armor_list[i].head<2>().norm();
    if (dist < min_dist) {
      min_dist = dist;
      best_id = i;
    }
  }

  if (preferred_id >= 0 && preferred_id < static_cast<int>(armor_list.size())) {
    const double pref_dist = armor_list[preferred_id].head<2>().norm();
    if (pref_dist <= min_dist + kArmorSwitchHysteresisM) {
      return preferred_id;
    }
  }
  return best_id;
}

Planner::AimPoint Planner::aim(
  const Target & target, double bullet_speed, int preferred_id, bool use_center_aim)
{
  const auto armor_list = target.armor_xyza_list();
  if (armor_list.empty()) throw std::runtime_error("Empty armor list!");

  if (use_center_aim) {
    const Eigen::VectorXd ekf_x = target.ekf_x();
    const Eigen::Vector2d center_xy(ekf_x[0], ekf_x[2]);
    const double center_yaw = std::atan2(center_xy.y(), center_xy.x());

    // 找出最靠近正面的装甲板，取其迎角 delta_angle（用于正脸过门开火门控）及高度/半径
    int front_id = 0;
    double front_delta = 0.0;
    double min_abs_delta = 1e10;
    for (int i = 0; i < static_cast<int>(armor_list.size()); ++i) {
      const double delta = tools::limit_rad(armor_list[i][3] - center_yaw);
      const double abs_delta = std::abs(delta);
      if (abs_delta < min_abs_delta) {
        min_abs_delta = abs_delta;
        front_id = i;
        front_delta = delta;
      }
    }

    const double r_front = (armor_list[front_id].head<2>() - center_xy).norm();
    const double center_dist = center_xy.norm();
    if (center_dist <= r_front + 0.1) throw std::runtime_error("Center target too close!");
    const double front_x = center_xy.x() - r_front * std::cos(center_yaw);
    const double front_y = center_xy.y() - r_front * std::sin(center_yaw);
    const double front_z = armor_list[front_id][2];
    const double front_dist = std::hypot(front_x, front_y);
    debug_xyza = Eigen::Vector4d(front_x, front_y, front_z, center_yaw);

    const auto azim = std::atan2(front_y, front_x);
    const auto bullet_traj = tools::Trajectory(bullet_speed, front_dist, front_z);
    if (bullet_traj.unsolvable) throw std::runtime_error("Unsolvable bullet trajectory!");

    return {
      tools::limit_rad(azim + yaw_offset_), -bullet_traj.pitch - pitch_offset_, front_id,
      front_delta};
  }

  const int chosen_id = select_armor_index(target, armor_list, preferred_id);
  const Eigen::Vector4d & chosen = armor_list[chosen_id];
  const Eigen::Vector3d xyz = chosen.head<3>();
  const double dist = xyz.head<2>().norm();
  debug_xyza = chosen;

  const auto azim = std::atan2(xyz.y(), xyz.x());
  const auto bullet_traj = tools::Trajectory(bullet_speed, dist, xyz.z());
  if (bullet_traj.unsolvable) throw std::runtime_error("Unsolvable bullet trajectory!");

  const Eigen::VectorXd ekf_x = target.ekf_x();
  const double center_yaw =
    (ekf_x.size() >= 3) ? std::atan2(ekf_x[2], ekf_x[0]) : azim;
  const double delta_angle = tools::limit_rad(chosen[3] - center_yaw);

  return {
    tools::limit_rad(azim + yaw_offset_), -bullet_traj.pitch - pitch_offset_, chosen_id,
    delta_angle};
}

Trajectory Planner::get_trajectory(
  Target & target, double yaw0, double bullet_speed, bool use_center_aim)
{
  Trajectory traj;
  int traj_armor_id = -1;

  target.predict(-DT * (HALF_HORIZON + 1));
  auto last = aim(target, bullet_speed, traj_armor_id, use_center_aim);
  traj_armor_id = last.armor_id;

  target.predict(DT);  // [0] = -HALF_HORIZON * DT -> [HALF_HORIZON] = 0
  auto curr = aim(target, bullet_speed, traj_armor_id, use_center_aim);
  traj_armor_id = curr.armor_id;

  double prev_yaw_vel = 0.0;
  double prev_pitch_vel = 0.0;

  for (int i = 0; i < HORIZON; i++) {
    target.predict(DT);
    auto next = aim(target, bullet_speed, traj_armor_id, use_center_aim);
    traj_armor_id = next.armor_id;

    // 仅在同一块装甲板上做数值差分，跨板切换时退回同板单侧差分或沿用前值，
    // 彻底杜绝切板角度阶跃被 2*DT 放大成 ±500°/s 的假参考速度。
    double yaw_vel = prev_yaw_vel;
    double pitch_vel = prev_pitch_vel;
    if (next.armor_id == curr.armor_id && curr.armor_id == last.armor_id) {
      const double dy = tools::limit_rad(next.yaw - last.yaw);
      const double dp = next.pitch - last.pitch;
      if (std::abs(dy) <= kArmorSwitchJumpRad && std::abs(dp) <= kArmorSwitchJumpRad) {
        yaw_vel = dy / (2.0 * DT);
        pitch_vel = dp / (2.0 * DT);
      }
    } else if (next.armor_id == curr.armor_id) {
      const double dy = tools::limit_rad(next.yaw - curr.yaw);
      const double dp = next.pitch - curr.pitch;
      if (std::abs(dy) <= kArmorSwitchJumpRad && std::abs(dp) <= kArmorSwitchJumpRad) {
        yaw_vel = dy / DT;
        pitch_vel = dp / DT;
      }
    } else if (curr.armor_id == last.armor_id) {
      const double dy = tools::limit_rad(curr.yaw - last.yaw);
      const double dp = curr.pitch - last.pitch;
      if (std::abs(dy) <= kArmorSwitchJumpRad && std::abs(dp) <= kArmorSwitchJumpRad) {
        yaw_vel = dy / DT;
        pitch_vel = dp / DT;
      }
    }

    yaw_vel = std::clamp(yaw_vel, -kMaxRefYawVelRadS, kMaxRefYawVelRadS);
    pitch_vel = std::clamp(pitch_vel, -kMaxRefPitchVelRadS, kMaxRefPitchVelRadS);
    prev_yaw_vel = yaw_vel;
    prev_pitch_vel = pitch_vel;

    traj.col(i) << tools::limit_rad(curr.yaw - yaw0), yaw_vel, curr.pitch, pitch_vel;

    last = curr;
    curr = next;
  }

  return traj;
}

>>>>>>> a1e570e4e5c7078eabcb4100fe30ce7f786e60b9
}  // namespace auto_aim