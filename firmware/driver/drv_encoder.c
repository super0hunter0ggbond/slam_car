/**
 * 编码器驱动移植，2026-11-05。
 * 来源：26H/car/UserCode/UserDrives/encoder_driver.c/h、ext_cb.c。
 * 保留4倍频表、1456PPR和6.5cm轮径。方向按实车校正。
 */
#include "drv_encoder.h"
#include "drv_time.h"
#include "ti_msp_dl_config.h"
#include <limits.h>
#include <stddef.h>
#include <string.h>

#define DRV_ENCODER_ALL_PINS (ENCODER_ENCODER_RA_PIN | ENCODER_ENCODER_RB_PIN | \
                              ENCODER_ENCODER_LA_PIN | ENCODER_ENCODER_LB_PIN)
#define DRV_ENCODER_PI 3.14159265f
#define DRV_ENCODER_PERIOD_MS 10U

typedef struct {
    volatile int32_t pending;
    volatile uint32_t invalid;
    uint8_t previous;
    drv_encoder_state_t sample;
} drv_encoder_channel_t;

/* 保留全局符号，便于 Keil Watch 查看原始编码器采样。 */
drv_encoder_channel_t drv_encoder_channels[DRV_ENCODER_COUNT];
static volatile int32_t drv_encoder_latched[DRV_ENCODER_COUNT];
static volatile uint32_t drv_encoder_periods;
static volatile uint32_t drv_encoder_latched_ms;
static uint32_t drv_encoder_sample_ms, drv_encoder_sample_periods, drv_encoder_sample_id;
static bool drv_encoder_sample_valid;
static const uint32_t drv_encoder_a[DRV_ENCODER_COUNT] = {
    ENCODER_ENCODER_LA_PIN, ENCODER_ENCODER_RA_PIN
};
static const uint32_t drv_encoder_b[DRV_ENCODER_COUNT] = {
    ENCODER_ENCODER_LB_PIN, ENCODER_ENCODER_RB_PIN
};
/* 按左轮、右轮排列，true 表示对原始计数取反；与电机整车反向保持一致，使PID反馈极性匹配输出。 */
static const bool drv_encoder_reverse[DRV_ENCODER_COUNT] = {true, true};
static const int8_t drv_encoder_quad_table[16] = {
    0, 1, -1, 0, -1, 0, 0, 1,
    1, 0, 0, -1, 0, -1, 1, 0
};

static uint32_t drv_encoder_critical_enter(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    return mask;
}

static void drv_encoder_critical_exit(uint32_t mask)
{
    __set_PRIMASK(mask);
}

static uint8_t drv_encoder_ab(unsigned int index, uint32_t pins)
{
    return (uint8_t) (((pins & drv_encoder_a[index]) != 0U ? 2U : 0U) |
                      ((pins & drv_encoder_b[index]) != 0U ? 1U : 0U));
}

static void drv_encoder_edge(unsigned int index, uint32_t pins)
{
    drv_encoder_channel_t *channel = &drv_encoder_channels[index];
    uint8_t current = drv_encoder_ab(index, pins);
    int8_t delta = drv_encoder_quad_table[(channel->previous << 2) | current];
    if (delta > 0 && channel->pending < INT32_MAX) {
        channel->pending++;
    } else if (delta < 0 && channel->pending > -INT32_MAX) {
        channel->pending--;
    }
    if (delta == 0 && current != channel->previous) {
        channel->invalid++;
    }
    channel->previous = current;
}

static void drv_encoder_handle_gpio(void)
{
    uint32_t pending = DL_GPIO_getEnabledInterruptStatus(ENCODER_PORT, DRV_ENCODER_ALL_PINS);
    /* 先确认本次标志，缩短解码过程中再次到来边沿被清除的窗口。 */
    DL_GPIO_clearInterruptStatus(ENCODER_PORT, pending);
    uint32_t pins = DL_GPIO_readPins(ENCODER_PORT, DRV_ENCODER_ALL_PINS);
    for (unsigned int i = 0; i < DRV_ENCODER_COUNT; i++) {
        if ((pending & (drv_encoder_a[i] | drv_encoder_b[i])) != 0U) {
            drv_encoder_edge(i, pins);
        }
    }
}

void GROUP1_IRQHandler(void)
{
    while (DL_Interrupt_getPendingGroup(DL_INTERRUPT_GROUP_1) == ENCODER_INT_IIDX) {
        drv_encoder_handle_gpio();
    }
}

void drv_encoder_reset(void)
{
    uint32_t mask = drv_encoder_critical_enter();
    DL_GPIO_clearInterruptStatus(ENCODER_PORT, DRV_ENCODER_ALL_PINS);
    uint32_t pins = DL_GPIO_readPins(ENCODER_PORT, DRV_ENCODER_ALL_PINS);
    for (unsigned int i = 0; i < DRV_ENCODER_COUNT; i++) {
        drv_encoder_channels[i].pending = 0;
        drv_encoder_latched[i] = 0;
        drv_encoder_channels[i].invalid = 0;
        drv_encoder_channels[i].previous = drv_encoder_ab(i, pins);
        memset(&drv_encoder_channels[i].sample, 0, sizeof(drv_encoder_state_t));
    }
    drv_encoder_periods = 0;
    drv_encoder_sample_valid = false;
    drv_encoder_sample_id = 0U;
    drv_encoder_critical_exit(mask);
}

void drv_encoder_init(void)
{
    uint32_t mask = drv_encoder_critical_enter();
    drv_encoder_reset();
    NVIC_SetPriority(ENCODER_INT_IRQN, 1U);
    NVIC_ClearPendingIRQ(ENCODER_INT_IRQN);
    NVIC_EnableIRQ(ENCODER_INT_IRQN);
    drv_encoder_critical_exit(mask);
}

static int32_t drv_encoder_add_total(int32_t total, int32_t count)
{
    int64_t sum = (int64_t) total + count;
    if (sum > INT32_MAX) {
        return INT32_MAX;
    }
    if (sum < INT32_MIN) {
        return INT32_MIN;
    }
    return (int32_t) sum;
}

static void drv_encoder_update_sample(unsigned int index, int32_t count, uint32_t elapsed_ms)
{
    drv_encoder_state_t *state = &drv_encoder_channels[index].sample;
    state->count = count;
    state->total_count = drv_encoder_add_total(state->total_count, count);
    float revolutions = (float) count / DRV_ENCODER_PPR;
    float seconds = (float) elapsed_ms / 1000.0f;
    state->motor_rpm = revolutions * 60.0f / seconds;
    state->speed_mps = revolutions * (DRV_ENCODER_PI * DRV_ENCODER_WHEEL_DIAMETER_M) / seconds;
}

/* 调用方在短临界区内取走脉冲。原始计数限幅保证取负安全。 */
static int32_t drv_encoder_take_count(unsigned int index)
{
    int32_t count = drv_encoder_channels[index].pending;
    drv_encoder_channels[index].pending = 0;
    return drv_encoder_reverse[index] ? -count : count;
}

bool drv_encoder_sample(uint32_t elapsed_ms)
{
    if (elapsed_ms == 0U) {
        return false;
    }
    int32_t counts[DRV_ENCODER_COUNT];
    uint32_t mask = drv_encoder_critical_enter();
    for (unsigned int i = 0; i < DRV_ENCODER_COUNT; i++) {
        counts[i] = drv_encoder_take_count(i);
        drv_encoder_channels[i].sample.invalid_transitions = drv_encoder_channels[i].invalid;
    }
    drv_encoder_critical_exit(mask);
    for (unsigned int i = 0; i < DRV_ENCODER_COUNT; i++) {
        drv_encoder_update_sample(i, counts[i], elapsed_ms);
    }
    drv_encoder_sample_ms = drv_time_ms();
    drv_encoder_sample_periods = 1U;
    drv_encoder_sample_id++;
    drv_encoder_sample_valid = true;
    return true;
}

void drv_encoder_start_periodic(void)
{
    uint32_t mask = drv_encoder_critical_enter();
    drv_encoder_reset();
    DL_TimerG_clearInterruptStatus(SPEED_TICK_INST, DL_TIMERG_INTERRUPT_ZERO_EVENT);
    NVIC_SetPriority(SPEED_TICK_INST_INT_IRQN, 2U);
    NVIC_ClearPendingIRQ(SPEED_TICK_INST_INT_IRQN);
    NVIC_EnableIRQ(SPEED_TICK_INST_INT_IRQN);
    DL_TimerG_startCounter(SPEED_TICK_INST);
    drv_encoder_critical_exit(mask);
}

void SPEED_TICK_INST_IRQHandler(void)
{
    if (DL_TimerG_getPendingInterrupt(SPEED_TICK_INST) != DL_TIMER_IIDX_ZERO) {
        return;
    }
    uint32_t mask = drv_encoder_critical_enter();
    for (unsigned int i = 0; i < DRV_ENCODER_COUNT; i++) {
        drv_encoder_latched[i] = drv_encoder_add_total(drv_encoder_latched[i], drv_encoder_take_count(i));
    }
    if (drv_encoder_periods < UINT32_MAX / DRV_ENCODER_PERIOD_MS) {
        drv_encoder_periods++;
    }
    drv_encoder_latched_ms = drv_time_ms();
    drv_encoder_critical_exit(mask);
}

uint32_t drv_encoder_poll_periodic(void)
{
    if (drv_encoder_periods == 0U) {
        return 0U;
    }
    int32_t counts[DRV_ENCODER_COUNT];
    uint32_t mask = drv_encoder_critical_enter();
    uint32_t periods = drv_encoder_periods;
    uint32_t sample_ms = drv_encoder_latched_ms;
    drv_encoder_periods = 0U;
    for (unsigned int i = 0; i < DRV_ENCODER_COUNT; i++) {
        counts[i] = drv_encoder_latched[i];
        drv_encoder_latched[i] = 0;
        drv_encoder_channels[i].sample.invalid_transitions = drv_encoder_channels[i].invalid;
    }
    drv_encoder_critical_exit(mask);
    for (unsigned int i = 0; i < DRV_ENCODER_COUNT; i++) {
        drv_encoder_update_sample(i, counts[i], periods * DRV_ENCODER_PERIOD_MS);
    }
    drv_encoder_sample_ms = sample_ms;
    drv_encoder_sample_periods = periods;
    drv_encoder_sample_id++;
    drv_encoder_sample_valid = true;
    return periods;
}

bool drv_encoder_get_state(drv_encoder_id_t encoder, drv_encoder_state_t *state)
{
    if ((unsigned int) encoder >= (unsigned int) DRV_ENCODER_COUNT || state == NULL) {
        return false;
    }
    *state = drv_encoder_channels[encoder].sample;
    return true;
}

bool drv_encoder_get_snapshot(drv_encoder_snapshot_t *snapshot)
{
    if (snapshot == NULL) { return false; }
    for (unsigned int i = 0; i < DRV_ENCODER_COUNT; i++) {
        snapshot->channel[i] = drv_encoder_channels[i].sample;
    }
    snapshot->t_ms = drv_encoder_sample_ms;
    snapshot->periods = drv_encoder_sample_periods;
    snapshot->sample_id = drv_encoder_sample_id;
    snapshot->valid = drv_encoder_sample_valid;
    return true;
}
