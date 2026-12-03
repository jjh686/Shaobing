// The solver is replaced only at the solved-observation boundary. Target,
// association, EKF, and both recovery/timeout paths use production code.
#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <spdlog/sinks/null_sink.h>

#include "tasks/auto_aim/tracker.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

namespace tools {
std::shared_ptr<spdlog::logger> logger()
{
  static auto sink = std::make_shared<spdlog::sinks::null_sink_mt>();
  static auto instance = std::make_shared<spdlog::logger>("target-test", sink);
  return instance;
}
}
namespace auto_aim {
Solver::Solver(const std::string &) {}
void Solver::solve(Armor &) const {}
}

static void require(bool condition, const char *message)
{
  if (!condition) throw std::runtime_error(message);
}

static auto_aim::Armor observation(double distance = 5.0)
{
  auto_aim::Armor armor(4, 0.95f, cv::Rect(100,100,140,60),
    {{100,100},{240,100},{240,160},{100,160}});
  auto_aim::Lightbar left(cv::RotatedRect({100,130},{6,60},0),0);
  auto_aim::Lightbar right(cv::RotatedRect({240,130},{6,60},0),1);
  left.color=right.color=auto_aim::Color::red;
  armor.left=left;
  armor.right=right;
  armor.color = auto_aim::Color::red;
  armor.name = auto_aim::ArmorName::three;
  armor.type = auto_aim::ArmorType::small;
  armor.priority = auto_aim::ArmorPriority::first;
  armor.xyz_in_world = {distance, 0, 0.1};
  armor.xyz_in_gimbal = armor.xyz_in_world;
  armor.ypd_in_world = tools::xyz2ypd(armor.xyz_in_world);
  armor.ypr_in_world = {0, 0, 0};
  armor.ypr_in_gimbal = armor.ypr_in_world;
  armor.side_ratio=1;
  armor.yaw_raw=0;
  armor.duplicated=false;
  return armor;
}

static auto_aim::Target target(const auto_aim::Armor &armor, int count = 4)
{
  Eigen::VectorXd variance(11);
  variance << 1,64,1,64,1,64,0.4,100,1,1,1;
  return {armor, std::chrono::steady_clock::now(), 0.2, count, variance};
}

static void accepted_and_rejected_updates()
{
  const auto good = observation();
  auto estimate = target(good);
  require(estimate.update(good), "valid observation was delayed or rejected");
  const auto before_x = estimate.ekf_x();
  const auto before_p = estimate.ekf().P;
  const auto before_data = estimate.ekf().data;
  const auto before_failures = estimate.ekf().recent_nis_failures;
  const auto before_nis = estimate.ekf().last_nis;
  const auto before_id = estimate.last_id;
  const auto before_jumped = estimate.jumped;
  const auto impossible = observation(30.0);
  for (int i=0; i<5; ++i) {
    require(!estimate.update(impossible), "impossible radius update was accepted");
    require(estimate.ekf_x().isApprox(before_x,0), "rejection changed state");
    require(estimate.ekf().P.isApprox(before_p,0), "rejection changed covariance");
    require(estimate.ekf().data == before_data, "rejection changed filter diagnostics");
    require(estimate.ekf().recent_nis_failures == before_failures, "rejection changed NIS history");
    require(estimate.ekf().last_nis == before_nis, "rejection changed last NIS");
    require(estimate.last_id == before_id && estimate.jumped == before_jumped,
            "rejection changed association metadata");
  }
  require(!estimate.convergened(), "rejections counted toward convergence");
  require(!estimate.diverged(), "rejection poisoned the prediction");
  require(estimate.update(good), "one rejection prevented immediate valid recovery");
  auto invalid = good;
  invalid.xyz_in_world[0] = std::numeric_limits<double>::quiet_NaN();
  require(!estimate.update(invalid), "nonfinite observation was accepted");
  auto_aim::Target empty;
  require(empty.diverged() && !empty.update(good), "uninitialized target accepted an update");
}

static void normal_motion_and_two_armors()
{
  for (int count : {2,3,4}) {
    const auto good = observation();
    auto estimate = target(good,count);
    for (int i=0;i<30;++i) {
      estimate.predict(0.02);
      require(estimate.update(good), "ordinary observation was rejected");
      require(!estimate.diverged(), "ordinary target diverged");
      require(std::abs(estimate.ekf_x()[8]-0.2)<1e-9, "ordinary radius changed");
    }
    // A valid translating target is accepted on each frame; the guard must
    // not introduce a confirmation window into ordinary moving observations.
    auto moving=target(good,count);
    for (int i=1;i<=50;++i) {
      moving.predict(0.02);
      require(moving.update(observation(5.0+0.02*i)), "valid moving target was delayed or rejected");
      require(!moving.diverged(), "valid translating target diverged");
    }
  }
}

static void rejected_observations_recover_or_expire(const char *config)
{
  auto_aim::Solver solver(config);
  auto_aim::Tracker tracker(config,solver);
  auto t=std::chrono::steady_clock::now();
  const auto frame = [&](const auto_aim::Armor &armor) {
    t+=std::chrono::milliseconds(20);
    std::list<auto_aim::Armor> observations{armor};
    return tracker.track(observations,t);
  };
  const auto good=observation();
  for (int i=0;i<8;++i) frame(good);
  require(tracker.state()=="tracking", "valid track did not initialize");
  auto result=frame(observation(30.0));
  require(tracker.state()=="temp_lost", "rejected observation pretended to track");
  require(!result.empty() && !result.front().diverged(), "single outlier discarded valid prediction");
  frame(good);
  require(tracker.state()=="tracking", "valid recovery required target reconstruction");
  for (int i=0;i<100 && tracker.state()!="lost";++i) result=frame(observation(30.0));
  require(tracker.state()=="lost" && result.empty(), "continuous invalid observations never timed out");
}

int main(int argc,char **argv)
{
  try {
    require(argc==2,"pass the live USB config path");
    accepted_and_rejected_updates();
    normal_motion_and_two_armors();
    rejected_observations_recover_or_expire(argv[1]);
    std::cout << "target update: valid observations, transaction rollback, 2/3/4 armors, recovery and timeout passed\n";
    return 0;
  } catch (const std::exception &error) {
    std::cerr << "target update: " << error.what() << '\n';
    return 1;
  }
}
