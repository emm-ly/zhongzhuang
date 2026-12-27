/* DM-MC02 / STM32H723. CAN3 独占，经典 CAN，11 位标准数据帧。
 * 寄存器及 Message RAM 布局见 ST RM0468 中 FDCAN 章节。
 * 使用 CMSIS 操作 FDCAN3，使未启用 HAL_FDCAN_MODULE_ENABLED 的工程也可移植。 */
#include "board_can.h"
#include "stm32h7xx_hal.h"
#include <string.h>

#if !defined(FDCAN3) || !defined(GPIO_AF5_FDCAN3)
#error "This driver requires STM32H723 FDCAN3 and GPIO AF5."
#endif

/* 对照原工程 Core/Src/fdcan.c。所有偏移按 32 位字计，元素均为 2 字头 + 8 B。 */
#define BC_STD_FILTERS 14u
#define BC_RX_DEPTH     4u
#define BC_TX_SLOTS     4u
#define BC_RX_WORD  (BOARDCAN_RAM_WORD + BC_STD_FILTERS)
#define BC_RX1_WORD (BC_RX_WORD + BC_RX_DEPTH * 4u)
#define BC_TX_WORD  (BC_RX1_WORD + BC_RX_DEPTH * 4u)
#define BC_END_WORD (BC_TX_WORD + BC_TX_SLOTS * 4u)
#define BC_BRP       3u
#define BC_SEG1     29u
#define BC_SEG2     10u
#define BC_SJW       1u
#if BOARDCAN_CLOCK_HZ != BOARDCAN_BITRATE * BC_BRP * (1u + BC_SEG1 + BC_SEG2)
#error "CAN3 clock and bit timing disagree."
#endif
#define BC_TOPICS   (BOARDCAN_MAX_TOPIC + 1u)
#define BC_STREAMS  (3u * BC_TOPICS)
#define BC_PREFIX   0x400u
#define BC_MASK     0x600u
#define BC_LAST     0x80u
#define BC_CCU_MASK (FDCANCCU_CCFG_BCC | FDCANCCU_CCFG_CDIV)

#if BOARDCAN_RAM_WORD > 2559u || BC_END_WORD > 2560u
#error "CAN3 message RAM exceeds the 10 KiB shared SRAMCAN."
#endif
#if BOARDCAN_TIMEOUT_MS == 0
#error "A nonzero message timeout is required."
#endif

typedef struct {
    uint32_t queued_ms;
    uint32_t words[4];   /* T0、T1、8 字节数据 */
} TxFrame;

typedef struct {
    uint32_t start_ms;
    uint8_t next, seq, len;
    uint8_t data[BOARDCAN_MAX_DATA];
} Assembly;

static struct {
    BoardCAN_Stats stats;
    TxFrame tx[BOARDCAN_TX_DEPTH];
    uint8_t self, head, seq, cursor;
    uint32_t tx_mask, last_send_ms;
    bool cancelling, retry;
    Assembly assembly[BC_STREAMS];
    BoardCAN_Frame latest[BC_STREAMS];
    bool unread[BC_STREAMS];
} link_state;

uint8_t my_data[COMM_DATA_LEN];
BoardCAN_Frame peer_data[4];
bool peer_online[4];
BoardCAN_Result last_send = BOARDCAN_NOT_READY;

static volatile uint32_t *ram(uint32_t word)
{
    return (volatile uint32_t *)(uintptr_t)SRAMCAN_BASE + word;
}

/* CAN1/2/3 共用内核时钟。已有外设启用时绝不改源、改分频或复位整个 FDCAN。 */
static BoardCAN_Result prepare_clock(void)
{
    PLL1_ClocksTypeDef pll = {0};
    if (!(RCC->CR & RCC_CR_PLL1RDY) || HAL_RCC_GetPCLK1Freq() < BOARDCAN_CLOCK_HZ)
        return BOARDCAN_CLOCK_ERROR;
    HAL_RCCEx_GetPLL1ClockFreq(&pll);
    if (pll.PLL1_Q_Frequency != BOARDCAN_CLOCK_HZ) return BOARDCAN_CLOCK_ERROR;
    if (!__HAL_RCC_FDCAN_IS_CLK_ENABLED()) {
        RCC_PeriphCLKInitTypeDef clk = {0};
        clk.PeriphClockSelection = RCC_PERIPHCLK_FDCAN;
        clk.FdcanClockSelection = RCC_FDCANCLKSOURCE_PLL;
        if (HAL_RCCEx_PeriphCLKConfig(&clk) != HAL_OK) return BOARDCAN_CLOCK_ERROR;
        __HAL_RCC_FDCAN_CLK_ENABLE();
    }
    if (__HAL_RCC_GET_FDCAN_SOURCE() != RCC_FDCANCLKSOURCE_PLL ||
        !(RCC->PLLCFGR & RCC_PLLCFGR_DIVQ1EN) ||
        HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_FDCAN) != BOARDCAN_CLOCK_HZ)
        return BOARDCAN_CLOCK_ERROR;
    return BOARDCAN_OK;
}

static bool wait_cccr(uint32_t mask, uint32_t value)
{
    const uint32_t start = HAL_GetTick();
    /* 同时限制循环次数，防止调用方暂时屏蔽系统节拍时卡死。 */
    uint32_t limit = 1000000u;
    while ((FDCAN3->CCCR & mask) != value) {
        if (--limit == 0u) return false;
        if (HAL_GetTick() - start >= 10u) return false;
    }
    return true;
}

BoardCAN_Result BoardCAN_Init(uint8_t self)
{
    if (self < 1u || self > 3u) return BOARDCAN_BAD_ARG;
    if (link_state.self) return BOARDCAN_IN_USE;

    BoardCAN_Result result = prepare_clock();
    if (result != BOARDCAN_OK) return result;
    /* 可以接在 MX_FDCAN3_Init 之后。已启动、挂起发送或开启中断时拒绝接管。 */
    if (!(FDCAN3->CCCR & FDCAN_CCCR_INIT) || FDCAN3->IE || FDCAN3->ILE ||
        FDCAN3->TXBRP || (FDCAN3->PSR & FDCAN_PSR_BO))
        return BOARDCAN_IN_USE;
    /* 仅处理空白或 RM0468 §61.7.2 的 CCU 复位值，且三路均须处于初始化状态。
     * CCU 写保护由 FDCAN1 控制。已有正常的共享时钟时完全跳过写操作。 */
    const uint32_t ccfg = FDCAN_CCU->CCFG;
    if (ccfg == 0u || ccfg == 0x04u) {
        const uint32_t saved = FDCAN1->CCCR;
        if (!(saved & FDCAN_CCCR_INIT) || !(FDCAN2->CCCR & FDCAN_CCCR_INIT))
            return BOARDCAN_CLOCK_ERROR;
        FDCAN1->CCCR = saved | FDCAN_CCCR_CCE;
        if (!(FDCAN1->CCCR & FDCAN_CCCR_CCE)) return BOARDCAN_CLOCK_ERROR;
        FDCAN_CCU->CCFG |= FDCANCCU_CCFG_BCC;
        FDCAN1->CCCR = saved;
    }
    if ((FDCAN_CCU->CCFG & BC_CCU_MASK) != FDCANCCU_CCFG_BCC)
        return BOARDCAN_CLOCK_ERROR;

    __HAL_RCC_GPIOD_CLK_ENABLE();
    GPIO_InitTypeDef io = {0};
    io.Pin = GPIO_PIN_12 | GPIO_PIN_13;
    io.Mode = GPIO_MODE_AF_PP;
    io.Pull = GPIO_NOPULL;
    io.Speed = GPIO_SPEED_FREQ_LOW;
    io.Alternate = GPIO_AF5_FDCAN3;
    HAL_GPIO_Init(GPIOD, &io);

    FDCAN3->CCCR &= ~FDCAN_CCCR_CSR;
    if (!wait_cccr(FDCAN_CCCR_CSA, 0u)) return BOARDCAN_TIMEOUT;
    FDCAN3->CCCR |= FDCAN_CCCR_CCE;
    if (!wait_cccr(FDCAN_CCCR_CCE, FDCAN_CCCR_CCE)) return BOARDCAN_TIMEOUT;
    /* CLASSIC、NORMAL、AutoRetransmission/TransmitPause/ProtocolException 均 DISABLE。
     * 位时序 120 MHz / 3 / (1 + 29 + 10) = 1 Mbit/s，采样点 75%。 */
    FDCAN3->CCCR = FDCAN_CCCR_INIT | FDCAN_CCCR_CCE | FDCAN_CCCR_DAR | FDCAN_CCCR_PXHD;
    FDCAN3->NBTP = ((BC_BRP - 1u) << FDCAN_NBTP_NBRP_Pos) |
                   ((BC_SEG1 - 1u) << FDCAN_NBTP_NTSEG1_Pos) |
                   ((BC_SEG2 - 1u) << FDCAN_NBTP_NTSEG2_Pos) |
                   ((BC_SJW - 1u) << FDCAN_NBTP_NSJW_Pos);
    FDCAN3->IE = 0u;
    FDCAN3->ILE = 0u;
    FDCAN3->GFC = (2u << FDCAN_GFC_ANFS_Pos) | (2u << FDCAN_GFC_ANFE_Pos) |
                  FDCAN_GFC_RRFS | FDCAN_GFC_RRFE;
    FDCAN3->SIDFC = (BC_STD_FILTERS << FDCAN_SIDFC_LSS_Pos) |
                    (BOARDCAN_RAM_WORD << FDCAN_SIDFC_FLSSA_Pos);
    FDCAN3->XIDFC = BC_RX_WORD << FDCAN_XIDFC_FLESA_Pos; /* 扩展滤波器数量 0 */
    FDCAN3->RXESC = 0u; /* 8 B，保留满 FIFO 中的数据，由 RF0L/RF1L 报告溢出 */
    FDCAN3->RXF0C = (BC_RX_DEPTH << FDCAN_RXF0C_F0S_Pos) |
                    (BC_RX_WORD << FDCAN_RXF0C_F0SA_Pos);
    FDCAN3->RXF1C = (BC_RX_DEPTH << FDCAN_RXF1C_F1S_Pos) |
                    (BC_RX1_WORD << FDCAN_RXF1C_F1SA_Pos);
    FDCAN3->RXBC = BC_TX_WORD << FDCAN_RXBC_RBSA_Pos;
    FDCAN3->TXESC = 0u;
    FDCAN3->TXEFC = BC_TX_WORD << FDCAN_TXEFC_EFSA_Pos; /* Tx 事件数量 0 */
    FDCAN3->TXBC = (BC_TX_SLOTS << FDCAN_TXBC_TFQS_Pos) |
                   (BC_TX_WORD << FDCAN_TXBC_TBSA_Pos);
    for (uint32_t i = BOARDCAN_RAM_WORD; i < BC_END_WORD; ++i) *ram(i) = 0u;
    /* 只收另外两块板。SFT=2，掩码 0x618 匹配前缀和源板号，SFEC=1/2 分流。 */
    uint32_t filter = 0u;
    for (uint32_t src = 1u; src <= 3u; ++src) {
        if (src == self) continue;
        *ram(BOARDCAN_RAM_WORD + filter) = (2u << 30) | ((filter + 1u) << 27) |
            ((BC_PREFIX | (src << 3)) << 16) | (BC_MASK | 0x18u);
        ++filter;
    }
    __DMB();
    FDCAN3->IR = FDCAN3->IR;  /* W1C */
    FDCAN3->CCCR &= ~FDCAN_CCCR_INIT;
    if (!wait_cccr(FDCAN_CCCR_INIT, 0u)) return BOARDCAN_TIMEOUT;
    link_state.stats.clock_hz = BOARDCAN_CLOCK_HZ;
    link_state.stats.bitrate = BOARDCAN_BITRATE;
    link_state.last_send_ms = HAL_GetTick();
    link_state.self = self;
    return BOARDCAN_OK;
}

/* 单帧直接发送原数据。多帧每片头 1 B（末片标记 + 7 位序号），
 * 整条数据的最后追加 CRC-8/SMBUS，防止误拼。不对用户结构体作任何假定。 */
static uint8_t crc8(const uint8_t *data, uint8_t len)
{
    uint8_t crc = 0u;
    for (uint8_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (unsigned b = 0; b < 8u; ++b) {
            uint8_t msb = crc & 0x80u;
            crc = (uint8_t)(crc << 1);
            if (msb) crc ^= 0x07u;
        }
    }
    return crc;
}

static void pop_tx(bool sent)
{
    if (sent) ++link_state.stats.tx_sent;
    else ++link_state.stats.tx_dropped;
    link_state.head = (link_state.head + 1u) % BOARDCAN_TX_DEPTH;
    --link_state.stats.tx_pending;
    link_state.tx_mask = 0u;
    link_state.retry = false;
    link_state.cancelling = false;
}

/* 原工程 Tx FIFO 有 4 格。每次按 TFQPI 投递一帧，确认其结果后再投下一帧。
 * DAR=1 时仲裁失败等可导致 TXBCF。仅在时限内重新提交，不在这里阻塞等待。 */
static void service_tx(uint32_t now)
{
    if (link_state.stats.bus_off) return;
    const uint32_t mask = link_state.tx_mask;
    if (mask) {
        const bool expired = now - link_state.tx[link_state.head].queued_ms >= BOARDCAN_TIMEOUT_MS;
        if (FDCAN3->TXBRP & mask) {
            if (expired && !link_state.cancelling) {
                const uint32_t get = (FDCAN3->TXFQS & FDCAN_TXFQS_TFGI) >> FDCAN_TXFQS_TFGI_Pos;
                /* 只取消仍处在 FIFO 队首的唯一在途项。 */
                if (mask == (1u << get)) {
                    FDCAN3->TXBCR = mask;
                    link_state.cancelling = true;
                }
            }
            return;
        }
        if (FDCAN3->TXBTO & mask) {
            pop_tx(true);
        } else if (FDCAN3->TXBCF & mask) {
            if (expired || link_state.cancelling) {
                pop_tx(false);
            } else {
                link_state.tx_mask = 0u;
                link_state.retry = true;
            }
        } else {
            return; /* 硬件尚未反馈该次请求的结果 */
        }
    }
    while (link_state.stats.tx_pending) {
        const TxFrame *t = &link_state.tx[link_state.head];
        if (now - t->queued_ms >= BOARDCAN_TIMEOUT_MS) {
            pop_tx(false);
            continue;
        }
        const uint32_t status = FDCAN3->TXFQS;
        const uint32_t put = (status & FDCAN_TXFQS_TFQPI) >> FDCAN_TXFQS_TFQPI_Pos;
        if ((status & FDCAN_TXFQS_TFQF) || put >= BC_TX_SLOTS) return;
        volatile uint32_t *dst = ram(BC_TX_WORD + 4u * put);
        for (unsigned i = 0; i < 4u; ++i) dst[i] = t->words[i];
        __DMB();
        link_state.tx_mask = 1u << put;
        FDCAN3->TXBAR = link_state.tx_mask;
        if (link_state.retry) ++link_state.stats.tx_retries;
        link_state.retry = false;
        break;
    }
}

static void enqueue(uint32_t now, uint32_t id, const uint8_t *data, uint8_t dlc)
{
    const unsigned tail = (link_state.head + link_state.stats.tx_pending) % BOARDCAN_TX_DEPTH;
    TxFrame *t = &link_state.tx[tail];
    t->queued_ms = now;
    t->words[0] = id << 18;
    t->words[1] = (uint32_t)dlc << 16;
    t->words[2] = t->words[3] = 0u;
    memcpy(&t->words[2], data, dlc);
    ++link_state.stats.tx_pending;
    ++link_state.stats.tx_queued;
}

BoardCAN_Result BoardCAN_Broadcast(uint8_t topic, const void *data, size_t len)
{
    if (!link_state.self) return BOARDCAN_NOT_READY;
    if (topic > BOARDCAN_MAX_TOPIC || !data || !len || len > BOARDCAN_MAX_DATA)
        return BOARDCAN_BAD_ARG;
    if (link_state.stats.bus_off || (FDCAN3->PSR & FDCAN_PSR_BO)) return BOARDCAN_BUS_OFF;

    const uint32_t now = HAL_GetTick();
    service_tx(now);
    const unsigned count = len <= 8u ? 1u : ((unsigned)len + 7u) / 7u;
    if (link_state.stats.tx_pending + count > BOARDCAN_TX_DEPTH) {
        ++link_state.stats.tx_full;
        return BOARDCAN_TX_FULL;
    }
    const uint32_t id = BC_PREFIX | ((uint32_t)topic << 5) | ((uint32_t)link_state.self << 3);
    if (count == 1u) {
        enqueue(now, id, data, (uint8_t)len);
    } else {
        uint8_t bytes[BOARDCAN_MAX_DATA + 1u];
        memcpy(bytes, data, len);
        bytes[len] = crc8(bytes, (uint8_t)len);
        const uint8_t seq = link_state.seq++ & 0x7fu;
        for (unsigned part = 1u; part <= count; ++part) {
            const unsigned pos = (part - 1u) * 7u;
            const bool last = part == count;
            const unsigned size = last ? (unsigned)len + 1u - pos : 7u;
            uint8_t fragment[8];
            fragment[0] = seq | (last ? BC_LAST : 0u);
            memcpy(fragment + 1, bytes + pos, size);
            enqueue(now, id | part, fragment, (uint8_t)(size + 1u));
        }
    }
    service_tx(now);
    return BOARDCAN_OK;
}

static unsigned stream_id(uint8_t src, uint8_t topic)
{
    return (src - 1u) * BC_TOPICS + topic;
}

static void publish(uint8_t src, uint8_t topic, const uint8_t *data, uint8_t len, uint32_t now)
{
    const unsigned index = stream_id(src, topic);
    BoardCAN_Frame *f = &link_state.latest[index];
    if (link_state.unread[index]) ++link_state.stats.rx_replaced;
    *f = (BoardCAN_Frame){.received_ms = now, .src = src, .topic = topic, .len = len};
    memcpy(f->data, data, len);
    link_state.unread[index] = true;
    ++link_state.stats.rx_messages;
}

static void reject(Assembly *a)
{
    a->next = 0u;
    ++link_state.stats.rx_rejected;
}

static void unpack(uint32_t id, const uint8_t *data, uint8_t dlc, uint32_t now)
{
    const uint8_t src = (id >> 3) & 3u;
    const uint8_t topic = (id >> 5) & BOARDCAN_MAX_TOPIC;
    const uint8_t part = id & 7u;
    if ((id & BC_MASK) != BC_PREFIX || !src || src == link_state.self ||
        !dlc || dlc > 8u) {
        ++link_state.stats.rx_rejected;
        return;
    }
    ++link_state.stats.rx_frames;
    Assembly *a = &link_state.assembly[stream_id(src, topic)];
    if (part <= 1u && a->next) reject(a);
    if (!part) {
        publish(src, topic, data, dlc, now);
        return;
    }

    const bool last = (data[0] & BC_LAST) != 0u;
    const uint8_t seq = data[0] & 0x7fu;
    if (part == 1u) {
        a->start_ms = now;
        a->next = 1u;
        a->len = 0u;
        a->seq = seq;
    }
    if (part != a->next || seq != a->seq || now - a->start_ms >= BOARDCAN_TIMEOUT_MS ||
        (last && (part == 1u || dlc < 2u)) || (!last && (part == 7u || dlc != 8u))) {
        reject(a);
        return;
    }
    const uint8_t n = (uint8_t)(dlc - (last ? 2u : 1u));
    if (a->len + n > BOARDCAN_MAX_DATA) {
        reject(a);
        return;
    }
    memcpy(a->data + a->len, data + 1, n);
    a->len += n;
    if (!last) {
        ++a->next;
        return;
    }
    if (a->len <= 8u || crc8(a->data, a->len) != data[dlc - 1u]) {
        reject(a);
        return;
    }
    a->next = 0u;
    publish(src, topic, a->data, a->len, now);
}

/* 限制单次工作量。只读实际分配的两个数据字，即使对端传入非法 DLC。 */
static void service_rx(uint32_t now, bool fifo1)
{
    uint32_t count = fifo1 ? (FDCAN3->RXF1S & FDCAN_RXF1S_F1FL)
                           : (FDCAN3->RXF0S & FDCAN_RXF0S_F0FL);
    if (count > BC_RX_DEPTH) count = BC_RX_DEPTH;
    while (count--) {
        const uint32_t index = fifo1
            ? ((FDCAN3->RXF1S & FDCAN_RXF1S_F1GI) >> FDCAN_RXF1S_F1GI_Pos)
            : ((FDCAN3->RXF0S & FDCAN_RXF0S_F0GI) >> FDCAN_RXF0S_F0GI_Pos);
        if (index >= BC_RX_DEPTH) return;
        const volatile uint32_t *slot = ram((fifo1 ? BC_RX1_WORD : BC_RX_WORD) + 4u * index);
        const uint32_t r0 = slot[0], r1 = slot[1];
        const uint32_t words[2] = {slot[2], slot[3]};
        __DMB();
        if (fifo1) FDCAN3->RXF1A = index;
        else FDCAN3->RXF0A = index;
        /* R0.XTD / RTR 与 R1.FDF / BRS 必须为 0。 */
        if ((r0 & (3u << 29)) || (r1 & (3u << 20))) {
            ++link_state.stats.rx_rejected;
            continue;
        }
        unpack((r0 >> 18) & 0x7ffu, (const uint8_t *)words, (r1 >> 16) & 15u, now);
    }
}

void BoardCAN_Poll(void)
{
    if (!link_state.self) return;
    const uint32_t now = HAL_GetTick();
    BoardCAN_Stats *s = &link_state.stats;
    const uint32_t psr = FDCAN3->PSR;
    const uint32_t ecr = FDCAN3->ECR;
    s->error_passive = (psr & FDCAN_PSR_EP) != 0u;
    s->tx_errors = (uint8_t)(ecr & FDCAN_ECR_TEC);
    s->rx_errors = (uint8_t)((ecr & FDCAN_ECR_REC) >> FDCAN_ECR_REC_Pos);
    const uint32_t lost = FDCAN3->IR & (FDCAN_IR_RF0L | FDCAN_IR_RF1L);
    if (lost) {
        FDCAN3->IR = lost;
        if (lost & FDCAN_IR_RF0L) ++s->rx_lost_events;
        if (lost & FDCAN_IR_RF1L) ++s->rx_lost_events;
    }
    if (psr & FDCAN_PSR_BO) {
        if (!s->bus_off) {
            s->bus_off = true;
            ++s->bus_off_events;
            s->tx_dropped += s->tx_pending;
            s->tx_pending = 0u;
            link_state.tx_mask = 0u;
            link_state.retry = false;
            link_state.cancelling = false;
            memset(link_state.assembly, 0, sizeof link_state.assembly);
            memset(link_state.unread, 0, sizeof link_state.unread);
        }
        if (FDCAN3->CCCR & FDCAN_CCCR_INIT) {
            /* 进入配置态清空硬件挂起项，防止重连后补发旧值。退出 INIT 请求重新同步。 */
            FDCAN3->CCCR |= FDCAN_CCCR_CCE;
            if (FDCAN3->CCCR & FDCAN_CCCR_CCE)
                FDCAN3->CCCR &= ~FDCAN_CCCR_INIT;
        }
        return;
    }
    s->bus_off = false;
    service_tx(now);
    for (unsigned i = 0u; i < BC_STREAMS; ++i) {
        Assembly *a = &link_state.assembly[i];
        if (a->next && now - a->start_ms >= BOARDCAN_TIMEOUT_MS) reject(a);
    }
    service_rx(now, false);
    service_rx(now, true);
}

bool BoardCAN_Read(uint8_t src, uint8_t topic, BoardCAN_Frame *out)
{
    if (!out || src < 1u || src > 3u || topic > BOARDCAN_MAX_TOPIC) return false;
    const unsigned index = stream_id(src, topic);
    if (!link_state.unread[index]) return false;
    *out = link_state.latest[index];
    link_state.unread[index] = false;
    return true;
}

bool BoardCAN_Receive(BoardCAN_Frame *out)
{
    if (!out) return false;
    for (unsigned n = 0u; n < BC_STREAMS; ++n) {
        const unsigned i = link_state.cursor;
        link_state.cursor = (i + 1u) % BC_STREAMS;
        if (link_state.unread[i]) {
            *out = link_state.latest[i];
            link_state.unread[i] = false;
            return true;
        }
    }
    return false;
}

void BoardCAN_GetStats(BoardCAN_Stats *out)
{
    if (out) *out = link_state.stats;
}

BoardCAN_Result Comm_Init(uint8_t self, bool unused)
{
    (void)unused;
    return BoardCAN_Init(self);
}

void Comm_Step(void)
{
    if (!link_state.self) return;
    BoardCAN_Poll();
    const uint32_t now = HAL_GetTick();
    if (now - link_state.last_send_ms >= BOARDCAN_PERIOD_MS) {
        link_state.last_send_ms = now;
        last_send = BoardCAN_Broadcast(BOARDCAN_STATE_TOPIC, my_data, sizeof my_data);
    }
    for (uint8_t src = 1u; src <= 3u; ++src) {
        if (src == link_state.self) continue;
        BoardCAN_Frame f;
        if (BoardCAN_Read(src, BOARDCAN_STATE_TOPIC, &f) && f.len == sizeof my_data) {
            peer_data[src] = f;
            peer_online[src] = true;
        }
        if (link_state.stats.bus_off || now - peer_data[src].received_ms >= COMM_OFFLINE_MS)
            peer_online[src] = false;
    }
}
