#ifndef NAV_JOINT_CONFIG_H
#define NAV_JOINT_CONFIG_H
/* Navigation needs only the yaw joint because the radar follows the yaw axis
 * and pitch does not move it. 2026-12-20 operator confirmation for the real
 * robot: yaw mechanical zero is the forward-facing position, positive yaw is
 * counter-clockwise seen from above, and yaw encoder feedback is valid.
 * The encoder value is still anchored at power-on: start with the gimbal
 * pointing forward, or replace the zero below with a measured chassis-relative
 * zero. The pitch joint is intentionally not claimed as calibrated here. */
#define NAV_JOINT_CALIBRATED 1
#define NAV_YAW_JOINT_ZERO_DEG 0.0f
#define NAV_YAW_JOINT_SIGN 1.0f
#endif
