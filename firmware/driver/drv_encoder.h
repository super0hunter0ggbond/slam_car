#ifndef DRV_ENCODER_H
#define DRV_ENCODER_H

#include <stdbool.h>
#include <stdint.h>

#define DRV_ENCODER_PPR 1456.0f
#define DRV_ENCODER_WHEEL_DIAMETER_M 0.065f

/* 以下公开接口仅在主循环调用；GPIO ISR只负责原始计数。 */

typedef enum {
    DRV_ENCODER_LEFT = 0,
    DRV_ENCODER_RIGHT,
    DRV_ENCODER_COUNT
} drv_encoder_id_t;

typedef struct {
    int32_t count;               /* 本次采样增量，方向已修正 */
    int32_t total_count;         /* 累计计数，达到int32边界后饱和 */
    float motor_rpm;            /* 减速器输出轴RPM */
    float speed_mps;            /* 轮缘线速度 */
    uint32_t invalid_transitions; /* 同时改变两位的非法AB跳变次数 */
} drv_encoder_state_t;

typedef struct {
    drv_encoder_state_t channel[DRV_ENCODER_COUNT];
    uint32_t t_ms;       /* 最新窗口结束时ISR读取的毫秒时基，精度约1ms。 */
    uint32_t periods;    /* 本次快照合并的10ms窗口数。 */
    uint32_t sample_id;
    bool valid;
} drv_encoder_snapshot_t;

/* 在SYSCFG_DL_init后调用，建立AB初始状态并启用GPIOB组中断。 */
void drv_encoder_init(void);
/* 主循环调用，原子取出两轮增量，按实际采样间隔计算；0ms返回false。 */
bool drv_encoder_sample(uint32_t elapsed_ms);
/* 初始化编码器后开启 TIMG0。启用后由 poll 读取，避免重复采样。 */
void drv_encoder_start_periodic(void);
/* 更新测速快照，返回累计的 10ms 窗口数，0 表示暂无新样本。 */
uint32_t drv_encoder_poll_periodic(void);
bool drv_encoder_get_state(drv_encoder_id_t encoder, drv_encoder_state_t *state);
void drv_encoder_reset(void);
/* 只读主循环已消费的快照，不重新采样，不清计数。 */
bool drv_encoder_get_snapshot(drv_encoder_snapshot_t *snapshot);

#endif
