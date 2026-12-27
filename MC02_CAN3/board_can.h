#ifndef MC02_BOARD_CAN_H
#define MC02_BOARD_CAN_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 与原工程 MX_FDCAN3_Init 对齐。三块板只需在调用处传入不同板号。 */
#define BOARDCAN_CLOCK_HZ 120000000u
#ifndef BOARDCAN_BITRATE
#define BOARDCAN_BITRATE 1000000u
#endif
#if BOARDCAN_BITRATE != 1000000u
#error "Remove old BOARDCAN_BITRATE overrides. This package uses 1 Mbit/s."
#endif
#ifndef BOARDCAN_PERIOD_MS
#define BOARDCAN_PERIOD_MS 10u     /* Comm_Step 每 10 ms 广播一次 */
#endif
#if BOARDCAN_PERIOD_MS == 0
#error "BOARDCAN_PERIOD_MS must be positive."
#endif
#ifndef BOARDCAN_RAM_WORD
#define BOARDCAN_RAM_WORD 0x812u   /* 共享 SRAMCAN 的 32 位字偏移，共 62 个字 */
#endif
#ifndef BOARDCAN_TIMEOUT_MS
#define BOARDCAN_TIMEOUT_MS 30u    /* 发送排队和分片重组各自的时限 */
#endif
#define BOARDCAN_STATE_TOPIC 1u
#define COMM_DATA_LEN        8u
#define COMM_OFFLINE_MS    100u

#define BOARDCAN_MAX_TOPIC  15u
#define BOARDCAN_MAX_DATA   48u
#define BOARDCAN_TX_DEPTH    8u    /* 单位为物理 CAN 帧 */

typedef enum {
    BOARDCAN_OK = 0,
    BOARDCAN_BAD_ARG,
    BOARDCAN_NOT_READY,
    BOARDCAN_IN_USE,
    BOARDCAN_CLOCK_ERROR,
    BOARDCAN_TIMEOUT,
    BOARDCAN_TX_FULL,
    BOARDCAN_BUS_OFF
} BoardCAN_Result;

/* 一条完整的广播。received_ms 是本机轮询收到完整消息时的 HAL_GetTick()。 */
typedef struct {
    uint32_t received_ms;
    uint8_t src, topic, len;
    uint8_t data[BOARDCAN_MAX_DATA];
} BoardCAN_Frame;

typedef struct {
    uint32_t clock_hz, bitrate;  /* 时钟和据此计算的位速率（取整） */
    uint32_t tx_queued;          /* 已接收的物理帧数，含尚未完成的帧 */
    uint32_t tx_sent;            /* 控制器报告发送成功，不能证明两个应用都已收到 */
    uint32_t tx_retries;         /* 硬件报告未发出后，软件重新提交的次数 */
    uint32_t tx_full;            /* 因队满拒绝的整条广播次数 */
    uint32_t tx_dropped;         /* 已入队，后因超时或总线故障放弃的物理帧 */
    uint32_t rx_frames;          /* 通过基本检查的物理帧数 */
    uint32_t rx_messages;        /* 完整广播数 */
    uint32_t rx_replaced;        /* 同一来源、主题的未读旧值被新值替换 */
    uint32_t rx_rejected;        /* 非法帧、分片不匹配、超时或校验失败事件 */
    uint32_t rx_lost_events;     /* FIFO 溢出标志次数，多个丢帧可能合并为一次 */
    uint32_t bus_off_events;
    uint8_t tx_pending;          /* 包括正在发送的帧 */
    uint8_t tx_errors, rx_errors; /* 当前硬件 TEC、REC，不是累计值 */
    bool error_passive, bus_off;
} BoardCAN_Stats;

/* 入门用法：系统时钟就绪后 BoardCAN_Init(板号) 一次，返回 BOARDCAN_OK 后，
 * 在同一主循环或任务中每 1 ms 先写 my_data，再调 Comm_Step，最后读对端。
 * 不在中断、多个任务间并发调用。仅本包负责 CAN3，保留原 CAN1/2。 */
BoardCAN_Result BoardCAN_Init(uint8_t self); /* 板号 1、2、3，三板必须各不相同 */
extern uint8_t my_data[COMM_DATA_LEN];       /* 本板下次要发的 8 字节 */
extern BoardCAN_Frame peer_data[4];          /* 下标为来源板号，0 和本机下标不用 */
extern bool peer_online[4];                  /* 仅为 true 时使用对应 peer_data */
extern BoardCAN_Result last_send;            /* 最近一次定时广播入队的结果 */
void Comm_Step(void);                        /* 轮询、10 ms 广播、更新对端和在线状态 */

/* 兼容旧 examples 初始化入口。第二个参数已废弃，始终使用原工程的 PLL1Q。 */
BoardCAN_Result Comm_Init(uint8_t self, bool unused);

/* 自定义用法：用 BoardCAN_Poll 代替 Comm_Step，自己决定发送时机和读取方式。 */
/* 建议每 1 ms 或更快执行。推进收发、分片处理、超时取消和总线恢复。 */
void BoardCAN_Poll(void);

/* topic = 0..15，len = 1..48，非阻塞并立即复制数据。成功表示整条已入队。 */
BoardCAN_Result BoardCAN_Broadcast(uint8_t topic, const void *data, size_t len);

/* 两种读取共享“未读”标记，均只返回新数据，读取后清标记。无新值时 out 不变。 */
bool BoardCAN_Read(uint8_t src, uint8_t topic, BoardCAN_Frame *out);
bool BoardCAN_Receive(BoardCAN_Frame *out); /* 轮询取下一条未读广播，不限来源和主题 */
void BoardCAN_GetStats(BoardCAN_Stats *out);

#ifdef __cplusplus
}
#endif
#endif
