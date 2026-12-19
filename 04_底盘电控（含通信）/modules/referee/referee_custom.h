#ifndef REFEREE_CUSTOM_H
#define REFEREE_CUSTOM_H
#include "usart.h"
#include "referee_protocol.h"
#include "bsp_usart.h"
#include "FreeRTOS.h"

#include "robot_def.h"
#pragma pack(1)

typedef struct
{
   xFrameHeader FrameHeader;
   uint16_t CmdID;
   robot2client_data_t Controller_Data; // 2027图传链路上行仅保留 0x0310 (300字节)
   uint16_t frametail;
} Robot_Custom_ReFresh_t; // 机器人发往自定义终端数据 (0x0310)

#pragma pack()

void CustomDataRefresh(robot2client_data_t Robot_Data);

#endif
