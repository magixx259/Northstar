#include "ext_imu.h"

#include <math.h>
#include <string.h>

#define EXT_IMU_RX_CAPACITY         2048U
#define EXT_IMU_HEADER_SIZE         6U
#define EXT_IMU_SYNC0               0x5AU
#define EXT_IMU_SYNC1               0xA5U
#define EXT_IMU_HI91_TAG            0x91U
#define EXT_IMU_HI91_PAYLOAD        76U
#define EXT_IMU_HI91_STATUS_OFF     1U
#define EXT_IMU_HI91_MAG_AIDING     (1U << 10)
#define EXT_IMU_HI91_TEMP_OFF       3U
#define EXT_IMU_HI91_TIME_OFF       8U
#define EXT_IMU_HI91_ACC_OFF        12U
#define EXT_IMU_HI91_GYR_OFF        24U
#define EXT_IMU_HI91_ROLL_OFF       48U
#define EXT_IMU_HI91_PITCH_OFF      52U
#define EXT_IMU_HI91_YAW_OFF        56U
#define EXT_IMU_HI91_QUAT_OFF       60U
#define EXT_IMU_TIMEOUT_MS          100U
#define EXT_IMU_RATE_WIN_MS         300U
#define EXT_IMU_G                   9.80665f
#define EXT_IMU_RAD2DEG             57.295779513f
#define EXT_IMU_MIN_HORIZONTAL      0.1f

#ifndef MC02_HI91_CALIBRATION
/*九点安装矩阵按水平仪实测姿态绕俯仰轴校正*/
static const float imu_to_gimbal[3][3] = {
    {-0.999716044f,  0.006917158f, -0.022803172f},
    { 0.006803978f,  0.999964166f,  0.005037211f},
    { 0.022837198f,  0.004880628f, -0.999727284f}
};
static float yaw_zero_deg;
#endif

UART_HandleTypeDef huart1;
DMA_HandleTypeDef hdma_usart1_rx;
volatile ext_imu_state_t ext_imu_state;

/*接收缓冲区放在DMA可访问的D2内存*/
static uint8_t ext_rx_buf[EXT_IMU_RX_CAPACITY]
    __attribute__((section(".usart1_rx_dma"), aligned(32)));
static uint8_t ext_frame[EXT_IMU_HEADER_SIZE + EXT_IMU_HI91_PAYLOAD];
static uint16_t rx_read_idx;
static uint16_t frame_idx;
static uint32_t last_imu_ts_ms;
static uint8_t yaw_zero_set, stream_break;
static uint32_t rate_start_ms, rate_start_count;
static volatile uint8_t restart_req;

static uint16_t rd_u16(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static float rd_f32(const uint8_t *p)
{
    uint32_t bits = (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
                    ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
    float v;
    memcpy(&v, &bits, sizeof(v));
    return v;
}

static float wrap_deg(float a)
{
    while (a > 180.0f) { a -= 360.0f; }
    while (a < -180.0f) { a += 360.0f; }
    return a;
}

static uint16_t crc16_xmodem(uint16_t crc, const uint8_t *data, uint32_t size)
{
    for (uint32_t i = 0U; i < size; ++i) {
        crc ^= (uint16_t)data[i] << 8;
        for (uint8_t b = 0U; b < 8U; ++b) {
            crc = (crc & 0x8000U) ? (uint16_t)((crc << 1) ^ 0x1021U) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

static void apply_hi91(const uint8_t *p, uint32_t now_ms)
{
    /*拒绝已经融合地磁的姿态和标定样本*/
    if (rd_u16(p + EXT_IMU_HI91_STATUS_OFF) & EXT_IMU_HI91_MAG_AIDING) {
        ext_imu_state.online = 0U;
        ext_imu_state.attitude_valid = 0U;
        ext_imu_state.config_status = EXT_IMU_CFG_MAG_AIDING;
        ext_imu_state.startup_rate_hz = 0U;
        ext_imu_state.error_count++;
        rate_start_ms = now_ms;
        rate_start_count = ext_imu_state.sample_count;
        stream_break = 1U;
        yaw_zero_set = 0U;
        return;
    }
    float acc[3], gyr[3], q[4];
    /*给三轴旋转、俯仰投影和千倍整数遥测保留数值余量*/
    const float axis_limit = (float)INT32_MAX / 2000.0f;
    for (uint8_t k = 0U; k < 3U; ++k) {
        acc[k] = rd_f32(p + EXT_IMU_HI91_ACC_OFF + k * 4U) * EXT_IMU_G;
        gyr[k] = rd_f32(p + EXT_IMU_HI91_GYR_OFF + k * 4U);
        if (!(fabsf(acc[k]) <= axis_limit && fabsf(gyr[k]) <= axis_limit * EXT_IMU_MIN_HORIZONTAL)) {
            ext_imu_state.error_count++;
            return;
        }
    }
    float roll = rd_f32(p + EXT_IMU_HI91_ROLL_OFF);
    float pitch = rd_f32(p + EXT_IMU_HI91_PITCH_OFF);
    float yaw = rd_f32(p + EXT_IMU_HI91_YAW_OFF);
    float qnorm2 = 0.0f;
    for (uint8_t k = 0U; k < 4U; ++k) {
        q[k] = rd_f32(p + EXT_IMU_HI91_QUAT_OFF + k * 4U);
        if (!isfinite(q[k])) {
            ext_imu_state.error_count++;
            return;
        }
        qnorm2 += q[k] * q[k];
    }
    if (qnorm2 <= 0.5f || qnorm2 >= 1.5f) {
        ext_imu_state.error_count++;
        return;
    }

    if (ext_imu_state.config_status == EXT_IMU_CFG_MAG_AIDING) {
        ext_imu_state.config_status = EXT_IMU_CFG_PENDING;
    }
    uint32_t ts_ms = (uint32_t)p[EXT_IMU_HI91_TIME_OFF] |
                     ((uint32_t)p[EXT_IMU_HI91_TIME_OFF + 1U] << 8) |
                     ((uint32_t)p[EXT_IMU_HI91_TIME_OFF + 2U] << 16) |
                     ((uint32_t)p[EXT_IMU_HI91_TIME_OFF + 3U] << 24);
    uint32_t dt_ms = ts_ms - last_imu_ts_ms;
    int reset = ext_imu_state.sample_count && dt_ms > 0x7fffffffU;
    if (reset || (ext_imu_state.online && now_ms - ext_imu_state.last_sample_ms > EXT_IMU_TIMEOUT_MS)) {
        stream_break = 1U;
        if (reset) { yaw_zero_set = 0U; }
    }
    last_imu_ts_ms = ts_ms;

    for (unsigned k = 0; k < 3; ++k) {
        ext_imu_state.accel_mps2[k] = acc[k];
        ext_imu_state.gyro_dps[k] = gyr[k];
    }
    for (unsigned k = 0; k < 4; ++k) { ext_imu_state.quat[k] = q[k]; }
    ext_imu_state.temperature_c = (float)(int8_t)p[EXT_IMU_HI91_TEMP_OFF];
    ext_imu_state.raw_roll_deg  = isfinite(roll)  ? wrap_deg(roll)  : 0.0f;
    ext_imu_state.raw_pitch_deg = isfinite(pitch) ? wrap_deg(pitch) : 0.0f;
    ext_imu_state.raw_yaw_deg   = isfinite(yaw)   ? wrap_deg(yaw)   : 0.0f;

#ifndef MC02_HI91_CALIBRATION
    float inv_n = 1.0f / sqrtf(qnorm2);
    float qw = q[0] * inv_n, qx = q[1] * inv_n, qy = q[2] * inv_n, qz = q[3] * inv_n;
    float r00 = 1.0f - 2.0f * (qy * qy + qz * qz);
    float r01 = 2.0f * (qx * qy - qw * qz);
    float r02 = 2.0f * (qx * qz + qw * qy);
    float r10 = 2.0f * (qx * qy + qw * qz);
    float r11 = 1.0f - 2.0f * (qx * qx + qz * qz);
    float r12 = 2.0f * (qy * qz - qw * qx);
    float r20 = 2.0f * (qx * qz - qw * qy);
    float r21 = 2.0f * (qy * qz + qw * qx);
    float r22 = 1.0f - 2.0f * (qx * qx + qy * qy);

    /*姿态右乘安装矩阵的转置，角速度左乘安装矩阵*/
    const float *forward = imu_to_gimbal[0];
    float fx = r00 * forward[0] + r01 * forward[1] + r02 * forward[2];
    float fy = r10 * forward[0] + r11 * forward[1] + r12 * forward[2];
    float horizontal = hypotf(fx, fy);
    float up[3], omega[3];
    for (unsigned k = 0; k < 3; ++k) {
        const float *m = imu_to_gimbal[k];
        up[k] = r20 * m[0] + r21 * m[1] + r22 * m[2];
        omega[k] = m[0] * gyr[0] + m[1] * gyr[1] + m[2] * gyr[2];
        ext_imu_state.gimbal_acc_g[k] = (m[0] * acc[0] + m[1] * acc[1] + m[2] * acc[2]) / EXT_IMU_G;
        ext_imu_state.gimbal_gyro_dps[k] = omega[k];
    }
    float gravity = (acc[0] * r20 + acc[1] * r21 + acc[2] * r22 >= 0.0f) ? EXT_IMU_G : -EXT_IMU_G;
    ext_imu_state.lin_acc_mps2[0] = acc[0] - r20 * gravity;
    ext_imu_state.lin_acc_mps2[1] = acc[1] - r21 * gravity;
    ext_imu_state.lin_acc_mps2[2] = acc[2] - r22 * gravity;

    /*接近竖直时航向不确定，仍保留原始标定样本*/
    if (horizontal >= EXT_IMU_MIN_HORIZONTAL) {
        float sin_roll = up[1] / horizontal, cos_roll = up[2] / horizontal;
        float yaw_rate = (sin_roll * omega[1] + cos_roll * omega[2]) / horizontal;
        float pitch_rate = sin_roll * omega[2] - cos_roll * omega[1];
        float roll_rate = omega[0] - up[0] * yaw_rate;
        float heading = atan2f(fy, fx) * EXT_IMU_RAD2DEG;
        if (!yaw_zero_set) {
            yaw_zero_deg = heading;
            yaw_zero_set = 1U;
        }
        ext_imu_state.yaw_deg = wrap_deg(heading - yaw_zero_deg);
        ext_imu_state.pitch_up_deg = atan2f(up[0], horizontal) * EXT_IMU_RAD2DEG;
        ext_imu_state.roll_deg = atan2f(up[1], up[2]) * EXT_IMU_RAD2DEG;
        float alpha = (ext_imu_state.attitude_valid && !stream_break && dt_ms && dt_ms <= EXT_IMU_TIMEOUT_MS)
                    ? (float)dt_ms / (EXT_IMU_RATE_FILTER_MS + (float)dt_ms) : 1.0f;
        ext_imu_state.yaw_rate_dps += alpha * (yaw_rate - ext_imu_state.yaw_rate_dps);
        ext_imu_state.pitch_rate_dps += alpha * (pitch_rate - ext_imu_state.pitch_rate_dps);
        ext_imu_state.roll_rate_dps += alpha * (roll_rate - ext_imu_state.roll_rate_dps);
        float awx = r00 * acc[0] + r01 * acc[1] + r02 * acc[2];
        float awy = r10 * acc[0] + r11 * acc[1] + r12 * acc[2];
        ext_imu_state.lin_acc_horiz[0] = (fx * awx + fy * awy) / horizontal;
        ext_imu_state.lin_acc_horiz[1] = (fx * awy - fy * awx) / horizontal;
        ext_imu_state.attitude_valid = 1U;
    } else {
        ext_imu_state.attitude_valid = 0U;
    }
#endif
    ext_imu_state.online = 1U;
    ext_imu_state.last_sample_ms = now_ms;
    ext_imu_state.sample_count++;
}

static void push_byte(uint8_t b)
{
    if (ext_imu_state.rx_bytes < sizeof(ext_imu_state.raw_sample)) {
        ext_imu_state.raw_sample[ext_imu_state.rx_bytes] = b;
    }
    ext_imu_state.rx_bytes++;

    if (!frame_idx && b != EXT_IMU_SYNC0) { return; }
    ext_frame[frame_idx++] = b;
    while (frame_idx >= 2U) {
        if (ext_frame[1] == EXT_IMU_SYNC1) {
            if (frame_idx < 4U) { return; }
            const uint8_t *payload = ext_frame + EXT_IMU_HEADER_SIZE;
            if (rd_u16(ext_frame + 2) == EXT_IMU_HI91_PAYLOAD &&
                (frame_idx <= EXT_IMU_HEADER_SIZE || payload[0] == EXT_IMU_HI91_TAG)) {
                if (frame_idx < sizeof(ext_frame)) { return; }
                uint16_t crc = crc16_xmodem(0U, ext_frame, 4U);
                if (crc16_xmodem(crc, payload, EXT_IMU_HI91_PAYLOAD) == rd_u16(ext_frame + 4)) {
                    apply_hi91(payload, HAL_GetTick());
                    frame_idx = 0U;
                    return;
                }
            }
            ++ext_imu_state.error_count;
        }
        /*保留坏帧中可能出现的下一帧帧头*/
        uint16_t next = 1U;
        while (next < frame_idx && ext_frame[next] != EXT_IMU_SYNC0) { ++next; }
        frame_idx -= next;
        if (frame_idx) { memmove(ext_frame, ext_frame + next, frame_idx); }
    }
}

static void restart_rx_dma(void)
{
    HAL_NVIC_DisableIRQ(USART1_IRQn);
    HAL_NVIC_DisableIRQ(DMA1_Stream0_IRQn);
    restart_req = 0U;
    rx_read_idx = 0U;
    frame_idx = 0U;
    HAL_StatusTypeDef st = HAL_UART_AbortReceive(&huart1);
    /*关闭传输完成中断后，异步中止的流需要重新初始化*/
    if (st == HAL_OK && huart1.hdmarx->State != HAL_DMA_STATE_READY) {
        st = HAL_DMA_Init(huart1.hdmarx);
    }
    if (st == HAL_OK && HAL_UART_Receive_DMA(&huart1, ext_rx_buf, sizeof(ext_rx_buf)) == HAL_OK) {
        __HAL_DMA_DISABLE_IT(huart1.hdmarx, DMA_IT_HT | DMA_IT_TC);
    } else {
        restart_req = 1U;
    }
    HAL_NVIC_EnableIRQ(DMA1_Stream0_IRQn);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
}

static void poll_dma(void)
{
    if (huart1.hdmarx == NULL) { return; }
    if (restart_req || huart1.RxState == HAL_UART_STATE_READY) {
        ext_imu_state.error_count++;
        restart_rx_dma();
        return;
    }
    uint16_t write_idx = (uint16_t)(EXT_IMU_RX_CAPACITY - __HAL_DMA_GET_COUNTER(huart1.hdmarx));
    if (write_idx >= EXT_IMU_RX_CAPACITY) {
        write_idx = 0U;
    }
    if (rx_read_idx == write_idx) { return; }
    if ((SCB->CCR & SCB_CCR_DC_Msk) != 0U) {
        SCB_InvalidateDCache_by_Addr((uint32_t *)(void *)ext_rx_buf, sizeof(ext_rx_buf));
    }
    __DSB();
    while (rx_read_idx != write_idx) {
        push_byte(ext_rx_buf[rx_read_idx]);
        rx_read_idx = (uint16_t)((rx_read_idx + 1U) % EXT_IMU_RX_CAPACITY);
    }
}

void ext_imu_init(void)
{
    RCC_PeriphCLKInitTypeDef pclk = {0};
    GPIO_InitTypeDef gpio = {0};

    memset((void *)&ext_imu_state, 0, sizeof(ext_imu_state));
    restart_req = 0U;
    last_imu_ts_ms = 0U;
    yaw_zero_set = stream_break = 0U;
    rate_start_count = 0U;

    __HAL_RCC_D2SRAM1_CLK_ENABLE();
    memset(ext_rx_buf, 0, sizeof(ext_rx_buf));
    if ((SCB->CCR & SCB_CCR_DC_Msk) != 0U) {
        SCB_CleanDCache_by_Addr((uint32_t *)(void *)ext_rx_buf, sizeof(ext_rx_buf));
    }

    pclk.PeriphClockSelection = RCC_PERIPHCLK_USART1;
    pclk.Usart16ClockSelection = RCC_USART16910CLKSOURCE_D2PCLK2;
    if (HAL_RCCEx_PeriphCLKConfig(&pclk) != HAL_OK) {
        ext_imu_state.config_status = EXT_IMU_CFG_UART_ERROR;
        return;
    }

    __HAL_RCC_USART1_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();

    gpio.Pin = GPIO_PIN_10;
    gpio.Mode = GPIO_MODE_AF_PP;
    /* 上拉：HI14R3 未接时 RX 保持空闲高电平。悬空会收到噪声字节，使 rx_bytes 非零，
     * 主循环据此永远不切到板载 BMI088。 */
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF7_USART1;
    HAL_GPIO_Init(GPIOA, &gpio);

    hdma_usart1_rx.Instance = DMA1_Stream0;
    hdma_usart1_rx.Init.Request = DMA_REQUEST_USART1_RX;
    hdma_usart1_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;
    hdma_usart1_rx.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_usart1_rx.Init.MemInc = DMA_MINC_ENABLE;
    hdma_usart1_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_usart1_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    hdma_usart1_rx.Init.Mode = DMA_CIRCULAR;
    hdma_usart1_rx.Init.Priority = DMA_PRIORITY_HIGH;
    hdma_usart1_rx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&hdma_usart1_rx) != HAL_OK) {
        ext_imu_state.config_status = EXT_IMU_CFG_UART_ERROR;
        return;
    }
    __HAL_LINKDMA(&huart1, hdmarx, hdma_usart1_rx);

    huart1.Instance = USART1;
    huart1.Init.BaudRate = 921600U;
    huart1.Init.WordLength = UART_WORDLENGTH_8B;
    huart1.Init.StopBits = UART_STOPBITS_1;
    huart1.Init.Parity = UART_PARITY_NONE;
    huart1.Init.Mode = UART_MODE_RX;
    huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart1.Init.OverSampling = UART_OVERSAMPLING_16;
    huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
    huart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
    huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
    if (HAL_UART_Init(&huart1) != HAL_OK || HAL_UARTEx_DisableFifoMode(&huart1) != HAL_OK) {
        ext_imu_state.config_status = EXT_IMU_CFG_UART_ERROR;
        return;
    }
    ext_imu_state.baud_rate = huart1.Init.BaudRate;
    HAL_NVIC_SetPriority(DMA1_Stream0_IRQn, 1U, 0U);
    HAL_NVIC_EnableIRQ(DMA1_Stream0_IRQn);
    HAL_NVIC_SetPriority(USART1_IRQn, 1U, 0U);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
    rate_start_ms = HAL_GetTick();
    restart_rx_dma();
}

void ext_imu_update(void)
{
    if (ext_imu_state.config_status == EXT_IMU_CFG_UART_ERROR) { return; }
    stream_break = 0U;
    poll_dma();
    uint32_t now = HAL_GetTick();
    if (ext_imu_state.online && now - ext_imu_state.last_sample_ms > EXT_IMU_TIMEOUT_MS) {
        ext_imu_state.online = 0U;
        ext_imu_state.attitude_valid = 0U;
        ext_imu_state.config_status = EXT_IMU_CFG_NO_DATA;
        ext_imu_state.startup_rate_hz = 0U;
        rate_start_ms = now;
        rate_start_count = ext_imu_state.sample_count;
    }
    uint32_t dt = now - rate_start_ms;
    if (ext_imu_state.config_status != EXT_IMU_CFG_OK_921600 && dt >= EXT_IMU_RATE_WIN_MS) {
        uint32_t hz = (ext_imu_state.sample_count - rate_start_count) * 1000U / dt;
        ext_imu_state.startup_rate_hz = hz;
        if (!ext_imu_state.online) {
            ext_imu_state.config_status = EXT_IMU_CFG_NO_DATA;
        } else {
            ext_imu_state.config_status = hz >= 900U && hz <= 1100U ?
                EXT_IMU_CFG_OK_921600 : EXT_IMU_CFG_RATE_ERROR;
        }
        rate_start_ms = now;
        rate_start_count = ext_imu_state.sample_count;
    }
}

void ext_imu_uart_error_callback(UART_HandleTypeDef *huart)
{
    if (huart == NULL || huart->Instance != USART1) {
        return;
    }
    restart_req = 1U;
}
