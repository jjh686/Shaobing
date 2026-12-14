#include <mujoco/mujoco.h>
#include "rm2027_decision/policy.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <queue>
#include <string>
#include <utility>
#include <vector>

namespace {

using namespace rm2027_decision;

Intent eval_6_branches(Policy & policy, const State & st)
{
  policy.begin_tick(st);
  if (auto r = policy.check_gates(st)) return *r;
  if (auto r = policy.evaluate_recovery(st)) return *r;
  if (auto r = policy.evaluate_hold(st)) return *r;
  if (auto r = policy.evaluate_cover(st)) return *r;
  if (auto r = policy.evaluate_capture(st)) return *r;
  return policy.evaluate_patrol_or_wait(st);
}

struct GridPlanner {
  double res = 0.10;
  double xmin = -6.3, ymin = -4.3;
  int nx = 126, ny = 86;
  std::vector<uint8_t> blocked;

  void build(const mjModel * m, double padding_m)
  {
    blocked.assign(nx * ny, 0);
    for (int g = 0; g < m->ngeom; ++g) {
      const char * name = mj_id2name(m, mjOBJ_GEOM, g);
      if (!name || std::strncmp(name, "arena_obs_", 10) != 0) continue;
      const double cx = m->geom_pos[3 * g + 0];
      const double cy = m->geom_pos[3 * g + 1];
      const double hx = m->geom_size[3 * g + 0] + padding_m;
      const double hy = m->geom_size[3 * g + 1] + padding_m;
      const int c0 = std::max(0, static_cast<int>(std::floor((cx - hx - xmin) / res)));
      const int c1 = std::min(nx - 1, static_cast<int>(std::floor((cx + hx - xmin) / res)));
      const int r0 = std::max(0, static_cast<int>(std::floor((cy - hy - ymin) / res)));
      const int r1 = std::min(ny - 1, static_cast<int>(std::floor((cy + hy - ymin) / res)));
      for (int r = r0; r <= r1; ++r) {
        for (int c = c0; c <= c1; ++c) {
          blocked[r * nx + c] = 1;
        }
      }
    }
  }

  std::pair<int, int> to_cell(double x, double y) const
  {
    int c = std::clamp(static_cast<int>(std::floor((x - xmin) / res)), 0, nx - 1);
    int r = std::clamp(static_cast<int>(std::floor((y - ymin) / res)), 0, ny - 1);
    return {c, r};
  }

  std::pair<double, double> to_world(int c, int r) const
  {
    return {xmin + (c + 0.5) * res, ymin + (r + 0.5) * res};
  }

  std::vector<std::pair<double, double>> plan(double sx, double sy, double gx, double gy) const
  {
    auto [sc, sr] = to_cell(sx, sy);
    auto [gc, gr] = to_cell(gx, gy);
    if (blocked[sr * nx + sc] || blocked[gr * nx + gc]) return {};

    const int N = nx * ny;
    std::vector<int> parent(N, -1);
    std::vector<uint8_t> vis(N, 0);
    std::queue<int> q;
    const int sidx = sr * nx + sc;
    const int gidx = gr * nx + gc;
    vis[sidx] = 1;
    q.push(sidx);

    const int dc[8] = {1, -1, 0, 0, 1, 1, -1, -1};
    const int dr[8] = {0, 0, 1, -1, 1, -1, 1, -1};
    bool found = false;
    while (!q.empty()) {
      int cur = q.front();
      q.pop();
      if (cur == gidx) { found = true; break; }
      int cc = cur % nx, cr = cur / nx;
      for (int k = 0; k < 8; ++k) {
        int nc = cc + dc[k], nr = cr + dr[k];
        if (nc < 0 || nc >= nx || nr < 0 || nr >= ny) continue;
        int nidx = nr * nx + nc;
        if (vis[nidx] || blocked[nidx]) continue;
        if (k >= 4 && (blocked[cr * nx + nc] || blocked[nr * nx + cc])) continue;
        vis[nidx] = 1;
        parent[nidx] = cur;
        q.push(nidx);
      }
    }
    if (!found) return {};
    std::vector<std::pair<double, double>> path;
    for (int cur = gidx; cur != -1; cur = parent[cur]) {
      path.push_back(to_world(cur % nx, cur / nx));
    }
    std::reverse(path.begin(), path.end());
    if (!path.empty()) path.back() = {gx, gy};
    return path;
  }
};

int count_obs_contacts(const mjModel * m, const mjData * d)
{
  int cnt = 0;
  for (int i = 0; i < d->ncon; ++i) {
    const char * n1 = mj_id2name(m, mjOBJ_GEOM, d->contact[i].geom1);
    const char * n2 = mj_id2name(m, mjOBJ_GEOM, d->contact[i].geom2);
    if ((n1 && std::strncmp(n1, "arena_obs_", 10) == 0) ||
        (n2 && std::strncmp(n2, "arena_obs_", 10) == 0))
    {
      ++cnt;
    }
  }
  return cnt;
}

Objective make_zone(const std::string & id, double x, double y, unsigned owner,
  bool maintain = false, bool self_present = false)
{
  Objective o;
  o.id = id;
  o.kind = ObjectiveKind::Zone;
  o.terrain = Terrain::Ground;
  o.reachable = true;
  o.route_verified = true;
  o.risk_known = true;
  o.risk = 0.2;
  o.travel_time_s = 3.0;
  o.x = x;
  o.y = y;
  o.radius = 1.15;
  o.owner = owner;
  o.maintain_required = maintain;
  o.self_present = self_present;
  return o;
}

Objective make_supply(const std::string & id, double x, double y)
{
  Objective o;
  o.id = id;
  o.kind = ObjectiveKind::Recovery;
  o.terrain = Terrain::Ground;
  o.reachable = true;
  o.route_verified = true;
  o.risk_known = true;
  o.risk = 0.1;
  o.travel_time_s = 2.0;
  o.x = x;
  o.y = y;
  o.radius = 1.0;
  return o;
}

State base_state(double x, double y, double hp = 400.0)
{
  State st;
  st.enabled = true;
  st.game_fresh = st.robot_fresh = st.ammo_fresh = true;
  st.localization_fresh = st.objectives_fresh = true;
  st.game_type = 4;
  st.game_running = true;
  st.life_state_valid = true;
  st.hp = hp;
  st.max_hp = 400.0;
  st.ammo = 750;
  st.heat = 0.0;
  st.heat_limit = 260.0;
  st.shooter_enabled = true;
  st.team_color = 1;
  st.heavy.health_fresh = st.heavy.life_state_valid = true;
  st.heavy.hp = 450; st.heavy.max_hp = 450;
  st.infantry.health_fresh = st.infantry.life_state_valid = true;
  st.infantry.hp = 350; st.infantry.max_hp = 350;
  const bool at_central = std::hypot(x - 0.0, y - 0.0) <= 1.15;
  st.objectives = {
    make_supply("red_supply", -4.75, 3.0),
    make_supply("blue_supply", 4.75, -3.0),
    make_zone("central_zone", 0.0, 0.0, at_central ? 2u : 1u, at_central, at_central),
  };
  return st;
}

}  // namespace

int main()
{
  std::setvbuf(stdout, nullptr, _IONBF, 0);
  const char * local_appdata = std::getenv("LOCALAPPDATA");
  if (!local_appdata) {
    std::fprintf(stderr, "LOCALAPPDATA not set\n");
    return 1;
  }
  std::string model_path = std::string(local_appdata) + "\\rmul2027_mujoco\\rmul2027_3v3_sentry.xml";
  char err[1024] = {0};
  mjModel * m = mj_loadXML(model_path.c_str(), nullptr, err, sizeof(err));
  if (!m) {
    std::fprintf(stderr, "mj_loadXML failed: %s\n", err);
    return 1;
  }
  mjData * d = mj_makeData(m);
  const int base_id = mj_name2id(m, mjOBJ_BODY, "sentry_base");
  const int j_vx = mj_name2id(m, mjOBJ_ACTUATOR, "chassis_vx");
  const int j_vy = mj_name2id(m, mjOBJ_ACTUATOR, "chassis_vy");
  const int j_wz = mj_name2id(m, mjOBJ_ACTUATOR, "chassis_spin_wz");
  assert(base_id >= 0 && j_vx >= 0 && j_vy >= 0 && j_wz >= 0);

  GridPlanner planner;
  planner.build(m, 0.30);

  // 1. 物理碰撞验证：朝附近高地/墙体障碍持续推进，确认真实接触力阻挡且不穿墙
  d->qpos[0] = -3.8;
  d->qpos[1] = 1.6;
  mj_forward(m, d);
  int max_contacts = 0;
  for (int step = 0; step < 1200; ++step) {
    d->ctrl[j_vx] = 1.5;
    d->ctrl[j_vy] = -1.0;
    d->ctrl[j_wz] = 0.0;
    mj_step(m, d);
    max_contacts = std::max(max_contacts, count_obs_contacts(m, d));
  }
  std::printf("[TEST 1] Collision check: end=(%.2f, %.2f) max_obs_contacts=%d\n",
    d->xpos[3 * base_id + 0], d->xpos[3 * base_id + 1], max_contacts);
  assert(max_contacts > 0);

  // 重置到红方补给出生点 (-4.75, 3.0)
  mj_resetData(m, d);
  d->qpos[0] = -4.75;
  d->qpos[1] = 3.0;
  mj_forward(m, d);

  Policy policy(Config{Profile::Rmul3v3});

  // 2. 开赛前门控 (WaitGame)
  {
    State st = base_state(d->xpos[3 * base_id + 0], d->xpos[3 * base_id + 1]);
    st.game_running = false;
    Intent it = eval_6_branches(policy, st);
    std::printf("[TEST 2] Pre-match gate: mode=%s chassis=%s fire=%d\n",
      mode_name(it.mode), it.chassis_mode_request.c_str(), it.fire_allowed);
    assert(it.mode == Mode::WaitGame && it.chassis_mode_request == "normal" && !it.fire_allowed);
  }

  // 3. 开赛抢占中央区 + 小陀螺 (Capture + Spin) 闭环导航
  auto drive_to = [&](double tx, double ty, bool expect_spin, Mode expect_mode, double hp) {
    auto path = planner.plan(d->xpos[3 * base_id + 0], d->xpos[3 * base_id + 1], tx, ty);
    assert(!path.empty());
    size_t wp = 0;
    int obs_hits = 0;
    double last_wz = 0.0;
    for (int tick = 0; tick < 250; ++tick) {  // 25s @ 10Hz 决策 + 500Hz 物理
      const double x = d->xpos[3 * base_id + 0];
      const double y = d->xpos[3 * base_id + 1];
      State st = base_state(x, y, hp);
      Intent it = eval_6_branches(policy, st);
      assert(it.mode == expect_mode || (expect_mode == Mode::Capture && it.mode == Mode::Hold));

      while (wp + 1 < path.size() && std::hypot(path[wp].first - x, path[wp].second - y) < 0.35) {
        ++wp;
      }
      const double dx = path[wp].first - x;
      const double dy = path[wp].second - y;
      const double dist = std::hypot(dx, dy);
      const double speed = dist > 0.25 ? 1.5 : 0.6;
      d->ctrl[j_vx] = dist > 0.05 ? speed * (dx / dist) : 0.0;
      d->ctrl[j_vy] = dist > 0.05 ? speed * (dy / dist) : 0.0;
      d->ctrl[j_wz] = (it.chassis_mode_request == "spin") ? 6.0 : 0.0;
      for (int s = 0; s < 50; ++s) {  // 0.1s physics
        mj_step(m, d);
        obs_hits += count_obs_contacts(m, d);
      }
      last_wz = d->qvel[2];
      if (std::hypot(tx - d->xpos[3 * base_id + 0], ty - d->xpos[3 * base_id + 1]) < 0.35) {
        break;
      }
    }
    const double ex = d->xpos[3 * base_id + 0];
    const double ey = d->xpos[3 * base_id + 1];
    const double err_m = std::hypot(tx - ex, ty - ey);
    std::printf("[NAV] target=(%.2f, %.2f) reached=(%.2f, %.2f) err=%.3fm wz=%.2f rad/s obs_hits=%d\n",
      tx, ty, ex, ey, err_m, last_wz, obs_hits);
    assert(err_m < 0.40);
    if (expect_spin) assert(std::abs(last_wz) > 2.0);
    else assert(std::abs(last_wz) < 0.5);
  };

  drive_to(0.0, 0.0, true, Mode::Capture, 400.0);

  // 4. 到达中央区守点 (Hold) + 热量边界校验
  {
    const double x = d->xpos[3 * base_id + 0];
    const double y = d->xpos[3 * base_id + 1];
    State st = base_state(x, y, 400.0);
    st.heat = 250.0;
    Intent it_ok = eval_6_branches(policy, st);
    assert(it_ok.mode == Mode::Hold && it_ok.chassis_mode_request == "spin" && it_ok.fire_allowed);
    st.heat = 255.0;
    Intent it_hot = eval_6_branches(policy, st);
    assert(it_hot.mode == Mode::Hold && !it_hot.fire_allowed);
    std::printf("[TEST 4] Hold & Heat margin: mode=%s spin=%s fire(250)=%d fire(255)=%d\n",
      mode_name(it_ok.mode), it_ok.chassis_mode_request.c_str(),
      it_ok.fire_allowed, it_hot.fire_allowed);
  }

  // 5. 低血撤退补给 (Resupply) + 滞回验证
  drive_to(-4.75, 3.0, false, Mode::Resupply, 80.0);
  {
    const double x = d->xpos[3 * base_id + 0];
    const double y = d->xpos[3 * base_id + 1];
    State st_mid = base_state(x, y, 200.0);
    Intent it_mid = eval_6_branches(policy, st_mid);
    assert(it_mid.mode == Mode::Resupply && !it_mid.fire_allowed);
    State st_full = base_state(x, y, 340.0);
    Intent it_full = eval_6_branches(policy, st_full);
    assert(it_full.mode == Mode::Capture);
    std::printf("[TEST 5] Resupply hysteresis: hp200->%s, hp340->%s\n",
      mode_name(it_mid.mode), mode_name(it_full.mode));
  }

  // 6. 战亡 -> 复活虚弱 -> 定位丢失急停
  {
    const double x = d->xpos[3 * base_id + 0];
    const double y = d->xpos[3 * base_id + 1];
    State st = base_state(x, y, 0.0);
    assert(eval_6_branches(policy, st).mode == Mode::Dead);
    st.hp = 80.0;
    st.weakened = true;
    Intent weak = eval_6_branches(policy, st);
    assert(weak.mode == Mode::Resupply && weak.reason == "post_revive_weakness");

    // 模拟高速移动中突然定位丢失 -> 立即急停
    d->ctrl[j_vx] = 1.5; d->ctrl[j_vy] = -1.0;
    for (int s = 0; s < 50; ++s) mj_step(m, d);
    st.weakened = false; st.hp = 400.0; st.localization_fresh = false;
    Intent lost = eval_6_branches(policy, st);
    assert(lost.mode == Mode::LocalizationLost && lost.chassis_mode_request == "normal");
    d->ctrl[j_vx] = 0.0; d->ctrl[j_vy] = 0.0; d->ctrl[j_wz] = 0.0;
    for (int s = 0; s < 250; ++s) mj_step(m, d);  // 0.5s 刹停
    const double v = std::hypot(d->qvel[0], d->qvel[1]);
    std::printf("[TEST 6] Dead/Weakness/LocLost stop: v=%.4f m/s\n", v);
    assert(v < 0.05);
  }

  mj_deleteData(d);
  mj_deleteModel(m);
  std::printf("ALL_MUJOCO_CLOSED_LOOP_TESTS_PASSED\n");
  return 0;
}
