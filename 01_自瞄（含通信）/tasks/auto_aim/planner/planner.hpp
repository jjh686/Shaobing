<<<<<<< HEAD
#ifndef AUTO_AIM__PLANNER_HPP
#define AUTO_AIM__PLANNER_HPP

#include <Eigen/Dense>
#include <list>
#include <optional>
#include <vector>

#include "tasks/auto_aim/target.hpp"
#include "tinympc/tiny_api.hpp"

namespace auto_aim
{
constexpr double DT = 0.01;
constexpr int HALF_HORIZON = 50;
constexpr int HORIZON = HALF_HORIZON * 2;

using Trajectory = Eigen::Matrix<double, 4, HORIZON>;  // yaw, yaw_vel, pitch, pitch_vel

struct Plan
{
  bool control;
  bool fire;
  float target_yaw;
  float target_pitch;
  float yaw;
  float yaw_vel;
  float yaw_acc;
  float pitch;
  float pitch_vel;
  float pitch_acc;
};

class Planner
{
public:
  Eigen::Vector4d debug_xyza;
  Planner(const std::string & config_path);

  Plan plan(Target target, double bullet_speed);
  Plan plan(std::optional<Target> target, double bullet_speed);

private:
  double yaw_offset_;
  double pitch_offset_;
  double fire_thresh_;
  double leaving_angle_;
  double max_fire_armor_angle_;
  double spin_select_speed_;
  double center_aim_speed_;
  double center_fire_angle_;
  double center_fire_time_offset_;
  double center_fire_half_window_time_;
  double center_fire_min_angle_;
  double center_fire_max_angle_;
  double center_fire_debounce_time_;
  double center_fire_speed_gain_;
  double low_speed_delay_time_, high_speed_delay_time_, decision_speed_;

  TinySolver * yaw_solver_;
  TinySolver * pitch_solver_;

  void setup_yaw_solver(const std::string & config_path);
  void setup_pitch_solver(const std::string & config_path);

  struct AimPoint
  {
    double yaw;
    double pitch;
    int armor_id;
    double delta_angle;
  };

  int selected_armor_id_{-1};
  bool center_aim_active_{false};

  bool should_center_aim(
    const Target & target, const std::vector<Eigen::Vector4d> & armor_list, bool active) const;
  int select_armor_index(
    const Target & target, const std::vector<Eigen::Vector4d> & armor_list, int preferred_id) const;
  AimPoint aim(const Target & target, double bullet_speed, int preferred_id, bool use_center_aim);
  Trajectory get_trajectory(
    Target & target, double yaw0, double bullet_speed, bool use_center_aim);
};

}  // namespace auto_aim

=======
#ifndef AUTO_AIM__PLANNER_HPP
#define AUTO_AIM__PLANNER_HPP

#include <Eigen/Dense>
#include <list>
#include <optional>
#include <vector>

#include "tasks/auto_aim/target.hpp"
#include "tinympc/tiny_api.hpp"

namespace auto_aim
{
constexpr double DT = 0.01;
constexpr int HALF_HORIZON = 50;
constexpr int HORIZON = HALF_HORIZON * 2;

using Trajectory = Eigen::Matrix<double, 4, HORIZON>;  // yaw, yaw_vel, pitch, pitch_vel

struct Plan
{
  bool control;
  bool fire;
  float target_yaw;
  float target_pitch;
  float yaw;
  float yaw_vel;
  float yaw_acc;
  float pitch;
  float pitch_vel;
  float pitch_acc;
};

class Planner
{
public:
  Eigen::Vector4d debug_xyza;
  Planner(const std::string & config_path);

  Plan plan(Target target, double bullet_speed);
  Plan plan(std::optional<Target> target, double bullet_speed);

private:
  double yaw_offset_;
  double pitch_offset_;
  double fire_thresh_;
  double leaving_angle_;
  double max_fire_armor_angle_;
  double spin_select_speed_;
  double center_aim_speed_;
  double center_fire_angle_;
  double center_fire_time_offset_;
  bool center_fire_adaptive_window_;
  double center_fire_ref_speed_;
  double center_fire_min_angle_;
  double center_fire_max_angle_;
  double center_fire_speed_gain_;
  double low_speed_delay_time_, high_speed_delay_time_, decision_speed_;

  TinySolver * yaw_solver_;
  TinySolver * pitch_solver_;

  void setup_yaw_solver(const std::string & config_path);
  void setup_pitch_solver(const std::string & config_path);

  struct AimPoint
  {
    double yaw;
    double pitch;
    int armor_id;
    double delta_angle;
  };

  int selected_armor_id_{-1};
  bool center_aim_active_{false};

  bool should_center_aim(
    const Target & target, const std::vector<Eigen::Vector4d> & armor_list, bool active) const;
  int select_armor_index(
    const Target & target, const std::vector<Eigen::Vector4d> & armor_list, int preferred_id) const;
  AimPoint aim(const Target & target, double bullet_speed, int preferred_id, bool use_center_aim);
  Trajectory get_trajectory(
    Target & target, double yaw0, double bullet_speed, bool use_center_aim);
};

}  // namespace auto_aim

>>>>>>> a1e570e4e5c7078eabcb4100fe30ce7f786e60b9
#endif  // AUTO_AIM__PLANNER_HPP