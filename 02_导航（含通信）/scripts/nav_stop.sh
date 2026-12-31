#!/usr/bin/env bash
PATTERN="run_live_exploration|live_mapping\.launch|livox_ros_driver2|pointlio_mapping|point_lio|lio_frames|gimbal_tf_bridge|live_map_recorder|live_map_origin|motion_gate|chassis_node|sync_slam_toolbox_node|slam_toolbox|controller_server|planner_server|bt_navigator|behavior_server|lifecycle_manager|frontier_explorer|waypoint_manager|waypoint_through_nav2|live_base_link_alias|map_server|small_gicp_relocalization|terrainAnalysis|pb_real_nav|rviz2|pointcloud_to_laserscan"
pkill -TERM -f "$PATTERN" 2>/dev/null || true
sleep 2
pkill -KILL -f "$PATTERN" 2>/dev/null || true
sleep 0.5
REMAIN=$(pgrep -af "$PATTERN" 2>/dev/null || true)
if [[ -n "$REMAIN" ]]; then
  echo "nav_stop: WARNING remaining:"
  echo "$REMAIN"
  exit 1
fi
echo "nav_stop: done"
