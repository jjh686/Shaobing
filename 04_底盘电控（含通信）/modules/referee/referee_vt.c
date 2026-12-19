#include "referee_vt.h"
#include "string.h"
#include "crc_ref.h"
#include "bsp_usart.h"
#include "task.h"
#include "daemon.h"
#include "bsp_log.h"
#include "cmsis_os.h"
#define RE_VT_SUFFER_SIZE 255u       // 图传链路单次DMA接收缓冲区大小(2027接收仅0x0311, 整包69B)
#define RE_VT_STREAM_BUFFER_SIZE 256u // 图传链路流式拼包缓冲区大小
#define RE_VT_MAX_RX_DATA_LEN 60u    // 2027图传链路下行最大数据段长度(0x0311为60B)

_Static_assert(sizeof(client2robot_data_t) == LEN_selfclient2robot, "0x0311 size mismatch");
_Static_assert(sizeof(robot2client_data_t) == LEN_robot2selfclient_data, "0x0310 size mismatch");

static USARTInstance *referee_vt_usart_instance;
static DaemonInstance *referee_vt_daemon;
static referee_vt_info_t referee_vt_info;  //常规链路和图传链路的信息分开
static uint8_t referee_vt_stream[RE_VT_STREAM_BUFFER_SIZE];
static uint16_t referee_vt_stream_len = 0u;

static void JudgeVtDispatchFrame(const uint8_t *frame, uint16_t data_len)
{
	memcpy(&referee_vt_info.FrameHeader, frame, LEN_HEADER);
	referee_vt_info.CmdID = (uint16_t)((uint16_t)frame[6] << 8 | frame[5]);

	/* 2027 V1.0.0 图传链路下行仅保留 0x0311 (60字节), 已移除 0x0302/0x0304 */
	switch (referee_vt_info.CmdID)
	{
	case ID_selfclient2robot: // 0x0311
		if (data_len == LEN_selfclient2robot)
			memcpy(&referee_vt_info.SelfClient2Robot, frame + DATA_Offset, LEN_selfclient2robot);
		break;
	default:
		break;
	}
}

static void JudgeVtFeedStream(const uint8_t *vt_buff, uint16_t rx_len)
{
	if (vt_buff == NULL || rx_len == 0u || rx_len > RE_VT_STREAM_BUFFER_SIZE)
		return;

	if ((uint16_t)(referee_vt_stream_len + rx_len) > RE_VT_STREAM_BUFFER_SIZE)
		referee_vt_stream_len = 0u;

	memcpy(referee_vt_stream + referee_vt_stream_len, vt_buff, rx_len);
	referee_vt_stream_len = (uint16_t)(referee_vt_stream_len + rx_len);

	uint16_t offset = 0u;
	while (offset < referee_vt_stream_len)
	{
		if (referee_vt_stream[offset] != REFEREE_SOF)
		{
			offset++;
			continue;
		}

		uint16_t avail = (uint16_t)(referee_vt_stream_len - offset);
		if (avail < LEN_HEADER)
			break;

		if (Verify_CRC8_Check_Sum(referee_vt_stream + offset, LEN_HEADER) != TRUE)
		{
			offset++;
			continue;
		}

		/* 使用完整16位小端DataLength, 修复原低8位截断与无边界递归风险 */
		uint16_t data_len = (uint16_t)referee_vt_stream[offset + DATA_LENGTH] |
							((uint16_t)referee_vt_stream[offset + DATA_LENGTH + 1u] << 8);
		if (data_len > RE_VT_MAX_RX_DATA_LEN)
		{
			offset++;
			continue;
		}

		uint16_t frame_len = (uint16_t)(data_len + LEN_HEADER + LEN_CMDID + LEN_TAIL);
		if (avail < frame_len)
			break;

		if (Verify_CRC16_Check_Sum(referee_vt_stream + offset, frame_len) != TRUE)
		{
			offset++;
			continue;
		}

		JudgeVtDispatchFrame(referee_vt_stream + offset, data_len);
		offset = (uint16_t)(offset + frame_len);
	}

	if (offset > 0u)
	{
		uint16_t remain = (uint16_t)(referee_vt_stream_len - offset);
		if (remain > 0u)
			memmove(referee_vt_stream, referee_vt_stream + offset, remain);
		referee_vt_stream_len = remain;
	}
}
//图传链路需要发送一些东西
/**
 * @brief 裁判系统图传链路数据发送函数
 * @param
 */
void VT_SelfClient_RefereeSend(uint8_t *send, uint16_t tx_len)
{
	USARTSend(referee_vt_usart_instance, send, tx_len, USART_TRANSFER_DMA);
	osDelay(20);
}

void VT_Custom_RefereeSend(uint8_t *send, uint16_t tx_len)
{
	USARTSend(referee_vt_usart_instance, send, tx_len, USART_TRANSFER_DMA);
	osDelay(100);
}

static void RefereeVtCallback()
{
    DaemonReload(referee_vt_daemon);
    uint16_t rx_len = referee_vt_usart_instance->last_rx_size;
    if (rx_len > RE_VT_SUFFER_SIZE)
        rx_len = RE_VT_SUFFER_SIZE;
    JudgeVtFeedStream(referee_vt_usart_instance->recv_buff, rx_len);
}
// 裁判系统丢失处理
static void RefereeVtLost(void *arg)
{
    (void)arg;
    referee_vt_stream_len = 0u;
    USARTServiceInit(referee_vt_usart_instance);
    LOGWARNING("referee vt is jj");
}

referee_vt_info_t *RefereeVtInit(UART_HandleTypeDef *referee_vt_usart_handle)
{
  USART_Init_Config_s conf;
  conf.module_callback = RefereeVtCallback;
  conf.usart_handle = referee_vt_usart_handle;
  conf.recv_buff_size = RE_VT_SUFFER_SIZE;
  referee_vt_usart_instance = USARTRegister(&conf);
  Daemon_Init_Config_s daemon_conf = {
    .callback = RefereeVtLost,
    .owner_id = referee_vt_usart_instance,
    .reload_count = 30,
  };
  referee_vt_daemon = DaemonRegister(&daemon_conf);
    return &referee_vt_info;
}

