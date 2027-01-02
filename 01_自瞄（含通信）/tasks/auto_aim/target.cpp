#include "target.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <utility>

#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

namespace auto_aim
{
Target::Target(
  const Armor & armor, std::chrono::steady_clock::time_point t, double radius, int armor_num,
  Eigen::VectorXd P0_dig)
: name(armor.name),
  armor_type(armor.type),
  jumped(false),
  last_id(0),
  update_count_(0),
  armor_num_(armor_num),
  t_(t),
  is_switch_(false),
  is_converged_(false),
  switch_count_(0)
{
  auto r = radius;
  priority = armor.priority;
  const Eigen::VectorXd & xyz = armor.xyz_in_world;
  const Eigen::VectorXd & ypr = armor.ypr_in_world;

  // 旋转中心的坐标
  auto center_x = xyz[0] + r * std::cos(ypr[0]);
  auto center_y = xyz[1] + r * std::sin(ypr[0]);
  auto center_z = xyz[2];

  // x vx y vy z vz a w r l h
  // a: angle
  // w: angular velocity
  // l: r2 - r1
  // h: z2 - z1
  Eigen::VectorXd x0{{center_x, 0, center_y, 0, center_z, 0, ypr[0], 0, r, 0, 0}};  //初始化预测量
  Eigen::MatrixXd P0 = P0_dig.asDiagonal();

  // 防止夹角求和出现异常值
  auto x_add = [](const Eigen::VectorXd & a, const Eigen::VectorXd & b) -> Eigen::VectorXd {
    Eigen::VectorXd c = a + b;
    c[6] = tools::limit_rad(c[6]);
    return c;
  };

  ekf_ = tools::ExtendedKalmanFilter(x0, P0, x_add);  //初始化滤波器（预测量、预测量协方差）
}

Target::Target(double x, double vyaw, double radius, double h) : armor_num_(4)
{
  Eigen::VectorXd x0{{x, 0, 0, 0, 0, 0, 0, vyaw, radius, 0, h}};
  Eigen::VectorXd P0_dig{{0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0}};
  Eigen::MatrixXd P0 = P0_dig.asDiagonal();

  // 防止夹角求和出现异常值
  auto x_add = [](const Eigen::VectorXd & a, const Eigen::VectorXd & b) -> Eigen::VectorXd {
    Eigen::VectorXd c = a + b;
    c[6] = tools::limit_rad(c[6]);
    return c;
  };

  ekf_ = tools::ExtendedKalmanFilter(x0, P0, x_add);  //初始化滤波器（预测量、预测量协方差）
}

void Target::predict(std::chrono::steady_clock::time_point t)
{
  auto dt = tools::delta_time(t, t_);
  predict(dt);
  t_ = t;
}

void Target::predict(double dt)
{
  // 状态转移矩阵
  // clang-format off
  Eigen::MatrixXd F{
    {1, dt,  0,  0,  0,  0,  0,  0,  0,  0,  0},
    {0,  1,  0,  0,  0,  0,  0,  0,  0,  0,  0},
    {0,  0,  1, dt,  0,  0,  0,  0,  0,  0,  0},
    {0,  0,  0,  1,  0,  0,  0,  0,  0,  0,  0},
    {0,  0,  0,  0,  1, dt,  0,  0,  0,  0,  0},
    {0,  0,  0,  0,  0,  1,  0,  0,  0,  0,  0},
    {0,  0,  0,  0,  0,  0,  1, dt,  0,  0,  0},
    {0,  0,  0,  0,  0,  0,  0,  1,  0,  0,  0},
    {0,  0,  0,  0,  0,  0,  0,  0,  1,  0,  0},
    {0,  0,  0,  0,  0,  0,  0,  0,  0,  1,  0},
    {0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  1}
  };
  // clang-format on

  // Piecewise White Noise Model
  // https://github.com/rlabbe/Kalman-and-Bayesian-Filters-in-Python/blob/master/07-Kalman-Filter-Math.ipynb
  double v1, v_z, v2;
  if (name == ArmorName::outpost) {
    v1 = 10;    // 前哨站水平加速度方差
    v_z = 0.05; // 前哨站垂直固定，严控垂向漂移
    v2 = 0.1;   // 前哨站角加速度方差
  } else {
    const bool spin_locked =
      (name != ArmorName::base) && jumped && update_count_ >= 12 &&
      ekf_.x.size() >= 8 && std::isfinite(ekf_.x[7]) && std::abs(ekf_.x[7]) >= 1.2;
    v1 = 16;    // 保持水平加速度过程噪声 16(σ=4m/s²)，兼顾运动步兵机动并压制假 vx/vy 漂移
    v_z = 0.05; // 垂向(z/vz)与水平解耦：地面车无 6m/s² 垂直猛跳，强平滑板高差/转轴微倾且 0.85s 内仍可跟上 20cm 台阶/斜坡
    // 静止/起转阶段(未 spin_locked)给高角加速度噪声 80，让 w 第一时间吸收起转角加速度而不转嫁成假 vy 飞框；
    // 一旦进入稳态旋转(spin_locked)切回 10，保持稳态 w 丝滑无锯齿。
    v2 = spin_locked ? 10.0 : 80.0;
  }
  auto a = dt * dt * dt * dt / 4;
  auto b = dt * dt * dt / 2;
  auto c = dt * dt;
  // 给普通目标几何参数 (r, l, h) 注入适度持续过程噪声，防止初锁估歪后协方差归零长期卡死；
  // 前哨站/基地几何固定仍保持 0。垂向高低差 h 进一步收紧至 2e-6，抑制切板周期性上下晃动。
  const bool fixed_geometry = (name == ArmorName::outpost || name == ArmorName::base);
  const double abs_dt = std::max(0.0, dt);
  const double q_r = fixed_geometry ? 0.0 : (5e-5 * abs_dt);
  const double q_l = fixed_geometry ? 0.0 : (2e-5 * abs_dt);
  const double q_h = fixed_geometry ? 0.0 : (2e-6 * abs_dt);
  // 预测过程噪声偏差的方差
  // clang-format off
  Eigen::MatrixXd Q{
    {a * v1, b * v1,      0,      0,       0,       0,      0,      0,   0,   0,   0},
    {b * v1, c * v1,      0,      0,       0,       0,      0,      0,   0,   0,   0},
    {     0,      0, a * v1, b * v1,       0,       0,      0,      0,   0,   0,   0},
    {     0,      0, b * v1, c * v1,       0,       0,      0,      0,   0,   0,   0},
    {     0,      0,      0,      0, a * v_z, b * v_z,      0,      0,   0,   0,   0},
    {     0,      0,      0,      0, b * v_z, c * v_z,      0,      0,   0,   0,   0},
    {     0,      0,      0,      0,       0,       0, a * v2, b * v2,   0,   0,   0},
    {     0,      0,      0,      0,       0,       0, b * v2, c * v2,   0,   0,   0},
    {     0,      0,      0,      0,       0,       0,      0,      0, q_r,   0,   0},
    {     0,      0,      0,      0,       0,       0,      0,      0,   0, q_l,   0},
    {     0,      0,      0,      0,       0,       0,      0,      0,   0,   0, q_h}
  };
  // clang-format on

  // 防止夹角求和出现异常值
  auto f = [&](const Eigen::VectorXd & x) -> Eigen::VectorXd {
    Eigen::VectorXd x_prior = F * x;
    x_prior[6] = tools::limit_rad(x_prior[6]);
    return x_prior;
  };

  // 前哨站转速特判
  if (this->convergened() && this->name == ArmorName::outpost && std::abs(this->ekf_.x[7]) > 2)
    this->ekf_.x[7] = this->ekf_.x[7] > 0 ? 2.51 : -2.51;

  ekf_.predict(F, Q, f);
}

void Target::damp_velocities(double dt, double tau_s, double tau_w_s)
{
  if (dt <= 0.0 || ekf_.x.size() < 8 || !ekf_.x.allFinite()) return;
  if (tau_s > 0.0) {
    const double decay_v = std::exp(-dt / tau_s);
    ekf_.x[1] *= decay_v;  // vx
    ekf_.x[3] *= decay_v;  // vy
    ekf_.x[5] *= decay_v;  // vz
  }
  if (tau_w_s > 0.0) {
    // 旋转靶在短暂检测盲区内不会骤停，保留角速度惯性避免跨板错配引发反向 vy 尖峰
    const double decay_w = std::exp(-dt / tau_w_s);
    ekf_.x[7] *= decay_w;  // w
  }
}

bool Target::update(const Armor & armor)
{
  if (armor_num_ < 1 || ekf_.x.size() != 11 || ekf_.P.rows() != 11 || ekf_.P.cols() != 11 ||
      !ekf_.x.allFinite() || !ekf_.P.allFinite() || !armor.xyz_in_world.allFinite() ||
      !armor.ypd_in_world.allFinite() || !armor.ypr_in_world.allFinite())
    return false;

  // A bad association/PnP sample must not poison the predicted state and force
  // a full target reinitialization. Roll back covariance, filter diagnostics,
  // and association metadata together; the tracker treats rejection as a miss.
  Target candidate = *this;
  candidate.update_candidate(armor);
  if (!candidate.ekf_.x.allFinite() || !candidate.ekf_.P.allFinite() || candidate.diverged()) {
    if (candidate.bad_angle_streak_ >= 25) {
      bad_angle_streak_ = candidate.bad_angle_streak_;
    }
    tools::logger()->debug(
      "[Target] Rejected observation: id={}, r1={:.3f}, r2={:.3f}, bad_streak={}; keeping prediction",
      candidate.last_id, candidate.ekf_.x[8], candidate.ekf_.x[8] + candidate.ekf_.x[9],
      candidate.bad_angle_streak_);
    return false;
  }

  *this = std::move(candidate);
  return true;
}

void Target::update_candidate(const Armor & armor)
{
  // 装甲板匹配
  int id;
  auto min_angle_error = 1e10;
  const std::vector<Eigen::Vector4d> & xyza_list = armor_xyza_list();

  std::vector<std::pair<Eigen::Vector4d, int>> xyza_i_list;
  for (int i = 0; i < armor_num_; i++) {
    xyza_i_list.push_back({xyza_list[i], i});
  }

  std::sort(
    xyza_i_list.begin(), xyza_i_list.end(),
    [](const std::pair<Eigen::Vector4d, int> & a, const std::pair<Eigen::Vector4d, int> & b) {
      Eigen::Vector3d ypd1 = tools::xyz2ypd(a.first.head(3));
      Eigen::Vector3d ypd2 = tools::xyz2ypd(b.first.head(3));
      return ypd1[2] < ypd2[2];
    });

  // Balance robots have only two armors; never index a third candidate.
  // 用无翻号歧义的像素横向位置误差(归一化到半径 r)作为主导匹配项，姿态角仅作辅助权重，
  // 彻底防止竖直板/单灯条单帧 optimize_yaw 翻号把新转入的左侧板错配给右侧旧板。
  const double r_scale = std::clamp(ekf_.x[8], 0.15, 0.45);
  const auto candidate_count = std::min<std::size_t>(3, xyza_i_list.size());
  for (std::size_t i = 0; i < candidate_count; i++) {
    const auto & xyza = xyza_i_list[i].first;
    Eigen::Vector3d ypd = tools::xyz2ypd(xyza.head(3));
    const double lat_err_norm =
      std::abs(tools::limit_rad(armor.ypd_in_world[0] - ypd[0])) * std::max(0.5, ypd[2]) / r_scale;
    const double yaw_err = std::abs(tools::limit_rad(armor.ypr_in_world[0] - xyza[3]));
    const double match_cost = 3.0 * lat_err_norm + 0.5 * yaw_err;

    if (match_cost < min_angle_error) {
      id = xyza_i_list[i].second;
      min_angle_error = match_cost;
    }
  }

  const bool was_spin_locked =
    (name != ArmorName::outpost && name != ArmorName::base) && jumped && update_count_ >= 12 &&
    ekf_.x.size() >= 8 && std::isfinite(ekf_.x[7]) && std::abs(ekf_.x[7]) >= 1.2;

  if (id != 0) jumped = true;

  if (id != last_id) {
    is_switch_ = true;
  } else {
    is_switch_ = false;
  }

  if (is_switch_) {
    switch_count_++;
    // 未锁自转阶段首次发生切板（纯平移目标绝不触发）：立刻唤醒 P(w)/P(r) 并衰减起转初期残留的假横移速度 vx/vy，
    // 将“从静止突然起转”时的绿框飞出幅度从 ~32cm 压到 <5cm，0.46s 内一步锁稳。
    if (!was_spin_locked && name != ArmorName::outpost && name != ArmorName::base &&
        ekf_.x.size() >= 9 && ekf_.P.rows() >= 9 && ekf_.P.cols() >= 9) {
      ekf_.P(7, 7) = std::max(ekf_.P(7, 7), 16.0);
      ekf_.P(8, 8) = std::max(ekf_.P(8, 8), 0.01);
      ekf_.x[1] *= 0.25;
      ekf_.x[3] *= 0.25;
    }
  }

  last_id = id;
  update_count_++;

  update_ypda(armor, id);
}

void Target::update_ypda(const Armor & armor, int id)
{
  //观测jacobi
  Eigen::MatrixXd H = h_jacobian(ekf_.x, id);
  // Eigen::VectorXd R_dig{{4e-3, 4e-3, 1, 9e-2}};
  auto center_yaw = std::atan2(armor.xyz_in_world[1], armor.xyz_in_world[0]);
  const double pred_angle = tools::limit_rad(ekf_.x[6] + id * 2 * CV_PI / armor_num_);
  const bool spin_locked =
    (name != ArmorName::outpost && name != ArmorName::base) && jumped && update_count_ >= 12 &&
    ekf_.x.size() >= 8 && std::isfinite(ekf_.x[7]) && std::abs(ekf_.x[7]) >= 1.2;

  // 近竖直小装甲板在 3~4m 处存在平面透视镜像(Necker)双解歧义：
  // 1) 已建立多板自转跟踪(spin_locked)时，从 optimize_yaw / IPPE主解 / IPPE镜像解 中选与先验最连贯的分支；
  // 2) 初锁阶段(update_count_ >= 3)若 optimize_yaw 突跳 >20° 而 IPPE 主解在 15° 内，则回退 IPPE 主解防带偏初值。
  double chosen_yaw = armor.ypr_in_world[0];
  double angle_innov = std::abs(tools::limit_rad(chosen_yaw - pred_angle));
  if (spin_locked) {
    auto try_candidate = [&](double cand) {
      if (!std::isfinite(cand)) return;
      const double innov = std::abs(tools::limit_rad(cand - pred_angle));
      if (innov + (2.0 / 57.2957795) < angle_innov) {
        chosen_yaw = cand;
        angle_innov = innov;
      }
    };
    try_candidate(armor.yaw_raw);
    if (armor.has_yaw_alt) {
      try_candidate(armor.yaw_alt);
    }
  } else if (update_count_ >= 3 && std::isfinite(armor.yaw_raw)) {
    const double raw_innov = std::abs(tools::limit_rad(armor.yaw_raw - pred_angle));
    if (angle_innov > (20.0 / 57.2957795) && raw_innov < (15.0 / 57.2957795)) {
      chosen_yaw = armor.yaw_raw;
      angle_innov = raw_innov;
    }
  }

  // 若已锁旋转且全部候选角连续 20 帧仍偏离预测 >28°，说明 EKF 自身锁进错方向/错半径盆地，触发发散自动重锁。
  if (spin_locked && angle_innov > (28.0 / 57.2957795)) {
    bad_angle_streak_++;
  } else {
    bad_angle_streak_ = 0;
  }

  auto delta_angle = tools::limit_rad(chosen_yaw - center_yaw);
  // 恢复 yaw/pitch 观测方差原值 4e-3，大倾角(>28.6°)仅适度放大距离方差防拽歪圆心；
  // 正常帧保持 angle_r 原始值以收敛自转角速度 w 与低协方差 P_a；
  // 已锁定多板旋转目标(jumped && update_count_>=12 && |w|>=1.2)时，对相对预测偏离 8°~16° 的
  // 残留偏置做平滑二次膨胀，超过 16° 拉至 10.0 拒收坏朝向，彻底杜绝把 w 刹停并转嫁成假横移线速度 vy。
  const double oblique = std::max(0.0, std::abs(delta_angle) - 0.50);
  const double dist_r = log(std::abs(delta_angle) + 1) + 1 + 2.0 * oblique * oblique;
  double angle_r = log(std::abs(armor.ypd_in_world[2]) + 1) / 200 + 9e-2;
  if (spin_locked) {
    constexpr double kSpinHuberRad = 8.0 / 57.2957795;
    constexpr double kSpinGateRad = 16.0 / 57.2957795;
    if (angle_innov > kSpinGateRad) {
      angle_r = 10.0;
    } else if (angle_innov > kSpinHuberRad) {
      const double excess = angle_innov - kSpinHuberRad;
      angle_r += 25.0 * excess * excess;
    }
  } else if (update_count_ > 5 && angle_innov > 30.0 / 57.2957795) {
    angle_r = 10.0;
  }
  Eigen::VectorXd R_dig{{4e-3, 4e-3, dist_r, angle_r}};

  //测量过程噪声偏差的方差
  Eigen::MatrixXd R = R_dig.asDiagonal();

  // 定义非线性转换函数h: x -> z
  auto h = [&](const Eigen::VectorXd & x) -> Eigen::Vector4d {
    Eigen::VectorXd xyz = h_armor_xyz(x, id);
    Eigen::VectorXd ypd = tools::xyz2ypd(xyz);
    auto angle = tools::limit_rad(x[6] + id * 2 * CV_PI / armor_num_);
    return {ypd[0], ypd[1], ypd[2], angle};
  };

  // 防止夹角求差出现异常值
  auto z_subtract = [](const Eigen::VectorXd & a, const Eigen::VectorXd & b) -> Eigen::VectorXd {
    Eigen::VectorXd c = a - b;
    c[0] = tools::limit_rad(c[0]);
    c[1] = tools::limit_rad(c[1]);
    c[3] = tools::limit_rad(c[3]);
    return c;
  };

  const Eigen::VectorXd & ypd = armor.ypd_in_world;
  Eigen::VectorXd z{{ypd[0], ypd[1], ypd[2], chosen_yaw}};  //获得观测量

  ekf_.update(z, H, R, h, z_subtract);
}

Eigen::VectorXd Target::ekf_x() const { return ekf_.x; }

const tools::ExtendedKalmanFilter & Target::ekf() const { return ekf_; }

std::vector<Eigen::Vector4d> Target::armor_xyza_list() const
{
  std::vector<Eigen::Vector4d> _armor_xyza_list;

  for (int i = 0; i < armor_num_; i++) {
    auto angle = tools::limit_rad(ekf_.x[6] + i * 2 * CV_PI / armor_num_);
    Eigen::Vector3d xyz = h_armor_xyz(ekf_.x, i);
    _armor_xyza_list.push_back({xyz[0], xyz[1], xyz[2], angle});
  }
  return _armor_xyza_list;
}

bool Target::diverged() const
{
  if (ekf_.x.size() != 11 || ekf_.P.rows() != 11 || ekf_.P.cols() != 11 ||
      !ekf_.x.allFinite() || !ekf_.P.allFinite())
    return true;
  const double min_r = (armor_num_ == 4) ? 0.15 : 0.10;
  auto r_ok = ekf_.x[8] > min_r && ekf_.x[8] < 0.45;
  auto l_ok = ekf_.x[8] + ekf_.x[9] > min_r && ekf_.x[8] + ekf_.x[9] < 0.45;
  auto h_ok = std::abs(ekf_.x[10]) < 0.25;
  auto angle_ok = bad_angle_streak_ < 25;

  if (r_ok && l_ok && h_ok && angle_ok) return false;

  tools::logger()->debug(
    "[Target] r={:.3f}, l={:.3f}, h={:.3f}, bad_streak={}", ekf_.x[8], ekf_.x[9], ekf_.x[10],
    bad_angle_streak_);
  return true;
}

bool Target::convergened()
{
  if (this->name != ArmorName::outpost && update_count_ > 3 && !this->diverged()) {
    is_converged_ = true;
  }

  //前哨站特殊判断
  if (this->name == ArmorName::outpost && update_count_ > 10 && !this->diverged()) {
    is_converged_ = true;
  }

  return is_converged_;
}

bool Target::spin_ready(double max_p_a, double max_p_w) const
{
  if (!jumped || update_count_ < 12 || diverged()) return false;
  if (ekf_.P.rows() < 8 || ekf_.P.cols() < 8) return false;
  const double p_a = ekf_.P(6, 6);
  const double p_w = ekf_.P(7, 7);
  return std::isfinite(p_a) && std::isfinite(p_w) && p_a <= max_p_a && p_w <= max_p_w;
}

// 计算出装甲板中心的坐标（考虑长短轴）
Eigen::Vector3d Target::h_armor_xyz(const Eigen::VectorXd & x, int id) const
{
  auto angle = tools::limit_rad(x[6] + id * 2 * CV_PI / armor_num_);
  auto use_l_h = (armor_num_ == 4) && (id == 1 || id == 3);

  auto r = (use_l_h) ? x[8] + x[9] : x[8];
  auto armor_x = x[0] - r * std::cos(angle);
  auto armor_y = x[2] - r * std::sin(angle);
  auto armor_z = (use_l_h) ? x[4] + x[10] : x[4];

  return {armor_x, armor_y, armor_z};
}

Eigen::MatrixXd Target::h_jacobian(const Eigen::VectorXd & x, int id) const
{
  auto angle = tools::limit_rad(x[6] + id * 2 * CV_PI / armor_num_);
  auto use_l_h = (armor_num_ == 4) && (id == 1 || id == 3);

  auto r = (use_l_h) ? x[8] + x[9] : x[8];
  auto dx_da = r * std::sin(angle);
  auto dy_da = -r * std::cos(angle);

  auto dx_dr = -std::cos(angle);
  auto dy_dr = -std::sin(angle);
  auto dx_dl = (use_l_h) ? -std::cos(angle) : 0.0;
  auto dy_dl = (use_l_h) ? -std::sin(angle) : 0.0;

  auto dz_dh = (use_l_h) ? 1.0 : 0.0;

  // clang-format off
  Eigen::MatrixXd H_armor_xyza{
    {1, 0, 0, 0, 0, 0, dx_da, 0, dx_dr, dx_dl,     0},
    {0, 0, 1, 0, 0, 0, dy_da, 0, dy_dr, dy_dl,     0},
    {0, 0, 0, 0, 1, 0,     0, 0,     0,     0, dz_dh},
    {0, 0, 0, 0, 0, 0,     1, 0,     0,     0,     0}
  };
  // clang-format on

  Eigen::VectorXd armor_xyz = h_armor_xyz(x, id);
  Eigen::MatrixXd H_armor_ypd = tools::xyz2ypd_jacobian(armor_xyz);
  // clang-format off
  Eigen::MatrixXd H_armor_ypda{
    {H_armor_ypd(0, 0), H_armor_ypd(0, 1), H_armor_ypd(0, 2), 0},
    {H_armor_ypd(1, 0), H_armor_ypd(1, 1), H_armor_ypd(1, 2), 0},
    {H_armor_ypd(2, 0), H_armor_ypd(2, 1), H_armor_ypd(2, 2), 0},
    {                0,                 0,                 0, 1}
  };
  // clang-format on

  return H_armor_ypda * H_armor_xyza;
}

bool Target::checkinit() { return isinit; }

}  // namespace auto_aim
