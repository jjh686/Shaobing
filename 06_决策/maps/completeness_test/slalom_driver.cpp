// Native 50 Hz Ignition Transport S-slalom controller for Gazebo Fortress.
// Aligned with official RMUL 2027 6m x 1m staggered course (30cm x 30cm blocks).
// Usage: slalom_driver <waypoints.csv> <start_delay_sec> <timeout_sec>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <limits>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <ignition/msgs/pose_v.pb.h>
#include <ignition/msgs/twist.pb.h>
#include <ignition/transport/Node.hh>

namespace {

constexpr const char *kPoseTopic = "/world/rmul2027_completeness_test/pose/info";
constexpr const char *kCmdTopic = "/model/offline_base/cmd_vel";
constexpr const char *kModelName = "offline_base";

struct Marker {
  const char *name;
  double x;
  double y;
};

// Official RMUL 2027 staggered 6m x 1m marker coordinates (30cm x 30cm diamond blocks)
constexpr std::array<Marker, 4> kMarkers = {{
    {"marker_1", 6.0, 1.0},
    {"marker_2", 0.0, 2.0},
    {"marker_3", 6.0, 3.0},
    {"marker_4", 0.0, 4.0},
}};

struct Point {
  double x;
  double y;
};

double WrapAngle(double a) {
  return std::atan2(std::sin(a), std::cos(a));
}

double YawFromQuat(double x, double y, double z, double w) {
  const double siny_cosp = 2.0 * (w * z + x * y);
  const double cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
  return std::atan2(siny_cosp, cosy_cosp);
}

std::vector<Point> LoadWaypoints(const std::string &path) {
  std::vector<Point> pts;
  std::ifstream in(path);
  if (!in.is_open()) {
    std::cerr << "ERROR: cannot open waypoints file: " << path << std::endl;
    return pts;
  }
  std::string line;
  if (!std::getline(in, line)) return pts;
  while (std::getline(in, line)) {
    if (line.empty()) continue;
    std::stringstream ss(line);
    std::string cell;
    std::vector<std::string> cols;
    while (std::getline(ss, cell, ',')) cols.push_back(cell);
    if (cols.size() >= 3) {
      pts.push_back({std::stod(cols[1]), std::stod(cols[2])});
    }
  }
  return pts;
}

class DriverState {
 public:
  DriverState() {
    min_dist.fill(std::numeric_limits<double>::infinity());
  }

  void OnPoseV(const ignition::msgs::Pose_V &msg) {
    for (int i = 0; i < msg.pose_size(); ++i) {
      const auto &p = msg.pose(i);
      if (p.name() == kModelName) {
        const double px = p.position().x();
        const double py = p.position().y();
        const auto &q = p.orientation();
        const double pyaw = YawFromQuat(q.x(), q.y(), q.z(), q.w());
        std::lock_guard<std::mutex> lock(mu);
        has_pose = true;
        x = px;
        y = py;
        yaw = pyaw;
        if (!first_set) {
          first_set = true;
          first_pose_time = std::chrono::steady_clock::now();
        }
        for (size_t k = 0; k < kMarkers.size(); ++k) {
          const double d = std::hypot(px - kMarkers[k].x, py - kMarkers[k].y);
          if (d < min_dist[k]) min_dist[k] = d;
        }
        return;
      }
    }
  }

  std::mutex mu;
  bool has_pose{false};
  bool first_set{false};
  std::chrono::steady_clock::time_point first_pose_time{};
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
  std::array<double, 4> min_dist{};
};

void PublishStop(ignition::transport::Node::Publisher &pub, int count = 5) {
  ignition::msgs::Twist msg;
  msg.mutable_linear()->set_x(0.0);
  msg.mutable_angular()->set_z(0.0);
  for (int i = 0; i < count; ++i) {
    pub.Publish(msg);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
}

}  // namespace

int main(int argc, char **argv) {
  if (argc < 4) {
    std::cerr << "Usage: slalom_driver <waypoints.csv> <start_delay_sec> <timeout_sec>" << std::endl;
    return 1;
  }
  const std::string csv_path = argv[1];
  const double start_delay = std::stod(argv[2]);
  const double timeout_sec = std::stod(argv[3]);

  const auto waypoints = LoadWaypoints(csv_path);
  if (waypoints.size() < 2) {
    std::cerr << "ERROR: need at least 2 waypoints in " << csv_path << std::endl;
    return 1;
  }

  ignition::transport::Node node;
  DriverState state;
  if (!node.Subscribe(kPoseTopic, &DriverState::OnPoseV, &state)) {
    std::cerr << "ERROR: failed to subscribe to " << kPoseTopic << std::endl;
    return 1;
  }
  auto pub = node.Advertise<ignition::msgs::Twist>(kCmdTopic);
  if (!pub) {
    std::cerr << "ERROR: failed to advertise " << kCmdTopic << std::endl;
    return 1;
  }

  const auto t0 = std::chrono::steady_clock::now();
  bool announced = false;
  bool started = false;
  std::chrono::steady_clock::time_point run_start{};
  std::chrono::steady_clock::time_point last_log = t0;
  size_t wp_idx = 1;

  while (true) {
    const auto now = std::chrono::steady_clock::now();
    bool has_pose = false;
    double x = 0.0, y = 0.0, yaw = 0.0;
    std::chrono::steady_clock::time_point first_pose_time{};
    std::array<double, 4> min_dist{};
    {
      std::lock_guard<std::mutex> lock(state.mu);
      has_pose = state.has_pose;
      x = state.x;
      y = state.y;
      yaw = state.yaw;
      first_pose_time = state.first_pose_time;
      min_dist = state.min_dist;
    }

    if (!has_pose) {
      if (std::chrono::duration<double>(now - t0).count() > 15.0) {
        std::cerr << "ERROR: timed out waiting for first pose from Gazebo." << std::endl;
        return 1;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
      continue;
    }

    if (!announced) {
      announced = true;
      std::cout.setf(std::ios::fixed);
      std::cout.precision(2);
      std::cout << "Robot pose received at (" << x << ", " << y << "); starting in "
                << start_delay << "s..." << std::endl;
    }

    if (std::chrono::duration<double>(now - first_pose_time).count() < start_delay) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
      continue;
    }

    if (!started) {
      started = true;
      run_start = now;
      last_log = now;
      std::cout << "GO! Following " << waypoints.size() << " waypoints at 50 Hz..." << std::endl;
    }

    const double elapsed = std::chrono::duration<double>(now - run_start).count();
    if (elapsed > timeout_sec) {
      PublishStop(pub, 3);
      std::cout << "ERROR: Slalom timed out after " << timeout_sec << "s at wp=" << wp_idx
                << "/" << (waypoints.size() - 1) << " pos=(" << x << ", " << y << ")" << std::endl;
      return 1;
    }

    double tx = waypoints[wp_idx].x;
    double ty = waypoints[wp_idx].y;
    double dist = std::hypot(tx - x, ty - y);
    bool is_final = (wp_idx == waypoints.size() - 1);
    double reach_tol = is_final ? 0.20 : 0.42;

    if (dist <= reach_tol) {
      if (is_final) {
        PublishStop(pub, 5);
        double overall_min = std::numeric_limits<double>::infinity();
        for (double d : min_dist) overall_min = std::min(overall_min, d);
        std::cout.precision(3);
        std::cout << "SLALOM_DONE elapsed=" << elapsed << "s final_pos=(" << x << ", " << y
                  << ") final_err=" << dist << "m min_marker_dist=" << overall_min << "m [";
        for (size_t k = 0; k < kMarkers.size(); ++k) {
          if (k > 0) std::cout << ", ";
          std::cout << kMarkers[k].name << "=" << min_dist[k] << "m";
        }
        std::cout << "]" << std::endl;
        return overall_min > 0.45 ? 0 : 2;
      }
      ++wp_idx;
      tx = waypoints[wp_idx].x;
      ty = waypoints[wp_idx].y;
      dist = std::hypot(tx - x, ty - y);
      is_final = (wp_idx == waypoints.size() - 1);
    }

    double ux = (tx - x) / std::max(dist, 1e-6);
    double uy = (ty - y) / std::max(dist, 1e-6);
    // Repulsion adapted to 30cm x 30cm diamond blocks (half-diagonal = 0.212 m)
    for (const auto &m : kMarkers) {
      const double dx = x - m.x;
      const double dy = y - m.y;
      const double d = std::hypot(dx, dy);
      if (d > 1e-6 && d < 0.85) {
        const double rep = (0.85 - d) * 2.2;
        ux += (dx / d) * rep;
        uy += (dy / d) * rep;
      }
    }

    const double target_yaw = std::atan2(uy, ux);
    const double err_yaw = WrapAngle(target_yaw - yaw);
    constexpr double kMaxV = 1.40;
    constexpr double kMaxW = 2.60;
    const double w = std::clamp(2.6 * err_yaw, -kMaxW, kMaxW);

    double v = 0.0;
    if (std::fabs(err_yaw) > 0.75) {
      v = 0.05;
    } else {
      const double c = std::cos(err_yaw);
      const double turn_scale = std::max(0.25, c * c);
      const double dist_scale = is_final ? std::min(1.0, dist / 0.75) : 1.0;
      v = kMaxV * turn_scale * dist_scale;
      if (is_final) v = std::max(0.15, v);
    }

    ignition::msgs::Twist cmd;
    cmd.mutable_linear()->set_x(v);
    cmd.mutable_angular()->set_z(w);
    pub.Publish(cmd);

    if (std::chrono::duration<double>(now - last_log).count() >= 1.5) {
      last_log = now;
      std::cout.precision(2);
      std::cout << "wp=" << wp_idx << "/" << (waypoints.size() - 1)
                << " pos=(" << x << ", " << y << ")"
                << " target=(" << tx << ", " << ty << ")"
                << " dist=" << dist << "m v=" << v << " w=" << w << std::endl;
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
}
