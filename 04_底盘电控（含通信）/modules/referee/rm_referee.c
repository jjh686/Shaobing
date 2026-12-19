/**
 * @file rm_referee.C
 * @author kidneygood (you@domain.com)
 * @brief
 * @version 0.1
 * @date 2022-11-18
 *
 * @copyright Copyright (c) 2022
 *
 */

#include "rm_referee.h"
#include "string.h"
#include "crc_ref.h"
#include "bsp_usart.h"
#include "task.h"
#include "daemon.h"
#include "bsp_log.h"
#include "cmsis_os.h"

#define RE_RX_BUFFER_SIZE 255u       // 裁判系统串口单次DMA接收缓冲区大小(bsp_usart recv_buff_size为uint8_t)
#define RE_STREAM_BUFFER_SIZE 512u   // 常规链路流式拼包缓冲区(支持多帧粘包与跨IDLE拆包)
#define RE_MAX_STREAM_DATA_LEN 256u  // 常规链路允许跳过未知包的最大数据段长度(2027常规链路最大为0x0301的118B)

/* 编译期校验全部 2027 V1.0.0 结构体尺寸与协议表一致 */
_Static_assert(sizeof(xFrameHeader) == LEN_HEADER, "xFrameHeader size mismatch");
_Static_assert(sizeof(ext_game_state_t) == LEN_game_state, "0x0001 size mismatch");
_Static_assert(sizeof(ext_game_result_t) == LEN_game_result, "0x0002 size mismatch");
_Static_assert(sizeof(ext_game_robot_HP_t) == LEN_game_robot_HP, "0x0003 size mismatch");
_Static_assert(sizeof(ext_event_data_t) == LEN_event_data, "0x0101 size mismatch");
_Static_assert(sizeof(ext_referee_warning_t) == LEN_referee_warning_t, "0x0104 size mismatch");
_Static_assert(sizeof(ext_dart_info_t) == LEN_dart_info_t, "0x0105 size mismatch");
_Static_assert(sizeof(ext_game_robot_state_t) == LEN_game_robot_state, "0x0201 size mismatch");
_Static_assert(sizeof(ext_power_heat_data_t) == LEN_power_heat_data, "0x0202 size mismatch");
_Static_assert(sizeof(ext_game_robot_pos_t) == LEN_game_robot_pos, "0x0203 size mismatch");
_Static_assert(sizeof(ext_buff_musk_t) == LEN_buff_musk, "0x0204 size mismatch");
_Static_assert(sizeof(ext_robot_hurt_t) == LEN_robot_hurt, "0x0206 size mismatch");
_Static_assert(sizeof(ext_shoot_data_t) == LEN_shoot_data, "0x0207 size mismatch");
_Static_assert(sizeof(ext_projectile_allowance_t) == LEN_projectile_allowance_t, "0x0208 size mismatch");
_Static_assert(sizeof(ext_rfid_status_t) == LEN_rfid_status_t, "0x0209 size mismatch");
_Static_assert(sizeof(ext_ground_robot_position_t) == LEN_ground_robot_pos, "0x020B size mismatch");
_Static_assert(sizeof(ext_sentry_info_t) == LEN_sentry_info, "0x020D size mismatch");
_Static_assert(sizeof(ext_map_command_t) == LEN_map_interact_data, "0x0303 size mismatch");
_Static_assert(sizeof(sentry_cmd_t) == Sentry_Decision_LEN, "0x0120 sentry_cmd_t size mismatch");
_Static_assert(sizeof(Sentry_Decision_SendData_t) == (LEN_HEADER + LEN_CMDID + Interactive_Data_LEN_Head + Sentry_Decision_LEN + LEN_TAIL),
               "0x0120 tx frame size mismatch");

static USARTInstance *referee_usart_instance; // 裁判系统串口实例
static DaemonInstance *referee_daemon;		  // 裁判系统守护进程
static referee_info_t referee_info;			  // 裁判系统数据
static uint8_t referee_rx_stream[RE_STREAM_BUFFER_SIZE];
static uint16_t referee_rx_stream_len = 0u;

/**
 * @brief  分发一帧已通过帧头CRC8与整包CRC16校验的裁判系统数据
 * @param  frame: 指向SOF(0xA5)起始地址的完整帧
 * @param  data_len: 帧头中16位小端DataLength
 */
static void JudgeDispatchFrame(const uint8_t *frame, uint16_t data_len)
{
	memcpy(&referee_info.FrameHeader, frame, LEN_HEADER);
	referee_info.CmdID = (uint16_t)((uint16_t)frame[6] << 8 | frame[5]);

	/* 严格核对数据段长度与 2027 V1.0.0 协议一致后再拷贝, 防止越界读入CRC或错位 */
	switch (referee_info.CmdID)
	{
	case ID_game_state: // 0x0001 (11B)
		if (data_len == LEN_game_state)
			memcpy(&referee_info.GameState, frame + DATA_Offset, LEN_game_state);
		break;
	case ID_game_result: // 0x0002 (1B)
		if (data_len == LEN_game_result)
			memcpy(&referee_info.GameResult, frame + DATA_Offset, LEN_game_result);
		break;
	case ID_game_robot_survivors: // 0x0003 (24B)
		if (data_len == LEN_game_robot_HP)
			memcpy(&referee_info.GameRobotHP, frame + DATA_Offset, LEN_game_robot_HP);
		break;
	case ID_event_data: // 0x0101 (8B)
		if (data_len == LEN_event_data)
			memcpy(&referee_info.EventData, frame + DATA_Offset, LEN_event_data);
		break;
	case ID_referee_warning_t: // 0x0104 (3B)
		if (data_len == LEN_referee_warning_t)
			memcpy(&referee_info.WarnData, frame + DATA_Offset, LEN_referee_warning_t);
		break;
	case ID_dart_info_t: // 0x0105 (3B)
		if (data_len == LEN_dart_info_t)
			memcpy(&referee_info.DartData, frame + DATA_Offset, LEN_dart_info_t);
		break;
	case ID_game_robot_state: // 0x0201 (17B)
		if (data_len == LEN_game_robot_state)
			memcpy(&referee_info.GameRobotState, frame + DATA_Offset, LEN_game_robot_state);
		break;
	case ID_power_heat_data: // 0x0202 (14B)
		if (data_len == LEN_power_heat_data)
			memcpy(&referee_info.PowerHeatData, frame + DATA_Offset, LEN_power_heat_data);
		break;
	case ID_game_robot_pos: // 0x0203 (12B)
		if (data_len == LEN_game_robot_pos)
			memcpy(&referee_info.GameRobotPos, frame + DATA_Offset, LEN_game_robot_pos);
		break;
	case ID_buff_musk: // 0x0204 (7B)
		if (data_len == LEN_buff_musk)
			memcpy(&referee_info.BuffMusk, frame + DATA_Offset, LEN_buff_musk);
		break;
	case ID_robot_hurt: // 0x0206 (7B)
		if (data_len == LEN_robot_hurt)
			memcpy(&referee_info.RobotHurt, frame + DATA_Offset, LEN_robot_hurt);
		break;
	case ID_shoot_data: // 0x0207 (7B)
		if (data_len == LEN_shoot_data)
			memcpy(&referee_info.ShootData, frame + DATA_Offset, LEN_shoot_data);
		break;
	case ID_projectile_allowance_t: // 0x0208 (8B)
		if (data_len == LEN_projectile_allowance_t)
			memcpy(&referee_info.AllowanceData, frame + DATA_Offset, LEN_projectile_allowance_t);
		break;
	case ID_rfid_status_t: // 0x0209 (6B)
		if (data_len == LEN_rfid_status_t)
			memcpy(&referee_info.RFIDdata, frame + DATA_Offset, LEN_rfid_status_t);
		break;
	case ID_ground_robot_pos: // 0x020B (40B) 哨兵接收己方地面机器人坐标
		if (data_len == LEN_ground_robot_pos)
			memcpy(&referee_info.GroundRobotPos, frame + DATA_Offset, LEN_ground_robot_pos);
		break;
	case ID_sentry_info: // 0x020D (14B) 哨兵自主决策信息同步
		if (data_len == LEN_sentry_info)
			memcpy(&referee_info.SentryInfo, frame + DATA_Offset, LEN_sentry_info);
		break;
	case ID_student_interactive: // 0x0301 (6B交互头 + 0..112B内容, 总数据段<=118B)
		if (data_len >= Interactive_Data_LEN_Head && data_len <= REFEREE_INTERACTIVE_MAX_DATA_LEN)
		{
			uint16_t copy_len = (data_len < (uint16_t)sizeof(referee_info.ReceiveData))
									? data_len
									: (uint16_t)sizeof(referee_info.ReceiveData);
			memset(&referee_info.ReceiveData, 0, sizeof(referee_info.ReceiveData));
			memcpy(&referee_info.ReceiveData, frame + DATA_Offset, copy_len);
		}
		break;
	case ID_map_interact_data: // 0x0303 (12B)
		if (data_len == LEN_map_interact_data)
			memcpy(&referee_info.MapData, frame + DATA_Offset, LEN_map_interact_data);
		break;
	default:
		break;
	}
}

/**
 * @brief  流式解析裁判系统字节流(迭代无递归, 支持多帧粘包、跨DMA分包与错包重同步)
 * @param  buff: 本次DMA/IDLE收到的原始字节
 * @param  rx_len: 本次实际接收字节数
 */
static void JudgeFeedStream(const uint8_t *buff, uint16_t rx_len)
{
	if (buff == NULL || rx_len == 0u || rx_len > RE_STREAM_BUFFER_SIZE)
		return;

	if ((uint16_t)(referee_rx_stream_len + rx_len) > RE_STREAM_BUFFER_SIZE)
	{
		// 缓冲区积压溢出时丢弃陈旧半帧, 保留本次新鲜数据
		referee_rx_stream_len = 0u;
	}

	memcpy(referee_rx_stream + referee_rx_stream_len, buff, rx_len);
	referee_rx_stream_len = (uint16_t)(referee_rx_stream_len + rx_len);

	uint16_t offset = 0u;
	while (offset < referee_rx_stream_len)
	{
		if (referee_rx_stream[offset] != REFEREE_SOF)
		{
			offset++;
			continue;
		}

		uint16_t avail = (uint16_t)(referee_rx_stream_len - offset);
		if (avail < LEN_HEADER)
		{
			// 帧头尚未收齐, 保留尾部等待下一次DMA回调拼接
			break;
		}

		if (Verify_CRC8_Check_Sum(referee_rx_stream + offset, LEN_HEADER) != TRUE)
		{
			offset++;
			continue;
		}

		uint16_t data_len = (uint16_t)referee_rx_stream[offset + DATA_LENGTH] |
							((uint16_t)referee_rx_stream[offset + DATA_LENGTH + 1u] << 8);
		if (data_len > RE_MAX_STREAM_DATA_LEN)
		{
			offset++;
			continue;
		}

		uint16_t frame_len = (uint16_t)(data_len + LEN_HEADER + LEN_CMDID + LEN_TAIL);
		if (avail < frame_len)
		{
			// 合法帧头但帧体跨DMA拆包未收全, 保留等待下次拼接
			break;
		}

		if (Verify_CRC16_Check_Sum(referee_rx_stream + offset, frame_len) != TRUE)
		{
			offset++;
			continue;
		}

		JudgeDispatchFrame(referee_rx_stream + offset, data_len);
		offset = (uint16_t)(offset + frame_len);
	}

	if (offset > 0u)
	{
		uint16_t remain = (uint16_t)(referee_rx_stream_len - offset);
		if (remain > 0u)
			memmove(referee_rx_stream, referee_rx_stream + offset, remain);
		referee_rx_stream_len = remain;
	}
}

/*裁判系统串口接收回调函数,解析数据 */
static void RefereeRxCallback()
{
	DaemonReload(referee_daemon);
	uint16_t rx_len = referee_usart_instance->last_rx_size;
	if (rx_len > RE_RX_BUFFER_SIZE)
		rx_len = RE_RX_BUFFER_SIZE;
	JudgeFeedStream(referee_usart_instance->recv_buff, rx_len);
}
// 裁判系统丢失回调函数,重新初始化裁判系统串口
static void RefereeLostCallback(void *arg)
{
	(void)arg;
	referee_rx_stream_len = 0u;
	USARTServiceInit(referee_usart_instance);
	LOGWARNING("[rm_ref] lost referee data");
}

/* 裁判系统通信初始化 */
referee_info_t *RefereeInit(UART_HandleTypeDef *referee_usart_handle)
{
	USART_Init_Config_s conf;
	conf.module_callback = RefereeRxCallback;
	conf.usart_handle = referee_usart_handle;
	conf.recv_buff_size = RE_RX_BUFFER_SIZE; // mx 255(u8)
	referee_usart_instance = USARTRegister(&conf);

	Daemon_Init_Config_s daemon_conf = {
		.callback = RefereeLostCallback,
		.owner_id = referee_usart_instance,
		.reload_count = 30, // 0.3s没有收到数据,则认为丢失,重启串口接收
	};
	referee_daemon = DaemonRegister(&daemon_conf);

	return &referee_info;
}

/**
 * @brief 裁判系统数据发送函数
 * @param
 */
void RefereeSend(uint8_t *send, uint16_t tx_len)
{
	USARTSend(referee_usart_instance, send, tx_len, USART_TRANSFER_DMA);
	osDelay(34);
}

/**
 * @brief 发送0x0120哨兵自主决策指令(通过0x0301发给服务器0x8080)
 * @param cmd 哨兵决策指令位域结构体
 */
void RefereeSendSentryCmd(sentry_cmd_t cmd)
{
	static Sentry_Decision_SendData_t tx_pack;
	uint16_t data_len = Interactive_Data_LEN_Head + Sentry_Decision_LEN; // 6 + 4 = 10字节

	if (referee_info.GameRobotState.robot_id == 0)
		return; // 尚未收到自身ID时不发送

	tx_pack.FrameHeader.SOF = REFEREE_SOF;
	tx_pack.FrameHeader.DataLength = data_len;
	tx_pack.FrameHeader.Seq = UI_Seq++;
	tx_pack.FrameHeader.CRC8 = Get_CRC8_Check_Sum((uint8_t *)&tx_pack.FrameHeader, LEN_CRC8, 0xFF);

	tx_pack.CmdID = ID_student_interactive; // 0x0301

	tx_pack.datahead.data_cmd_id = Sentry_Decision_ID; // 0x0120
	tx_pack.datahead.sender_ID = referee_info.GameRobotState.robot_id; // 7(红哨兵) 或 107(蓝哨兵)
	tx_pack.datahead.receiver_ID = REFEREE_SERVER_ID;  // 0x8080 裁判系统服务器

	tx_pack.sentry_cmd = cmd;

	tx_pack.frametail = Get_CRC16_Check_Sum((uint8_t *)&tx_pack, LEN_HEADER + LEN_CMDID + data_len, 0xFFFF);

	RefereeSend((uint8_t *)&tx_pack, sizeof(Sentry_Decision_SendData_t));
}

referee_info_t *GetRefereeData(void)
{
	return &referee_info;
}
