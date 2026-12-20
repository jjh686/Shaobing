#include "gimbal.h"
#include <string.h>

uint32_t HAL_GetTick(void);

void GimbalGetState(GimbalState *out)
{
    if (!out) return;
    memset(out, 0, sizeof(*out));
    out->pose_valid = 1;
    out->yaw_ready = 1;
    out->yaw_mechanical_deg = 30.0f;
    out->yaw_mechanical_rate_rad_s = 0.25f;
    out->yaw_feedback_tick = HAL_GetTick();
}
