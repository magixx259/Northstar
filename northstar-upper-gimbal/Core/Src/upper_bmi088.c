#include "upper_bmi088.h"
#include "ext_imu.h"
#include "main.h"

#include <math.h>
#include <string.h>

/*
 * Onboard BMI088 SPI2 driver & 1000 Hz Mahony AHRS for Upper MC02-H7 (STM32H723VG @ 520 MHz)
 * Per Bosch BMI088 Datasheet Rev 1.9:
 *   - Accel: ODR 800 Hz (0x40=0xAB), +/-6g (0x41=0x01), active (0x7D=0x04, 0x7C=0x00)
 *   - Gyro:  ODR 1000 Hz / BW 116 Hz (0x10=0x02), +/-2000 dps (0x0F=0x00), normal (0x11=0x00)
 *   - Boot Gyro BIST (reg 0x3C) + config register readback verification
 *   - Startup stationary bias calibration using min-max spread (not absolute magnitude)
 *     followed by out-of-range bias fault check (> 5.0 dps)
 *   - Runtime health checks: 1.28 s temperature polling (filter 0x0400 invalid / all-zero),
 *     over-temp >= 75 C cutoff, SPI sliding-window + consecutive error check,
 *     all-0x00 / all-0xFF detection, 1000 Hz Gyro stuck detection, 500 ms CHIP_ID &
 *     config register verification, NaN/Inf & sustained accel-norm protection.
 *   - No blind online ZARU or gyro deadzone (preserves true slow yaw motion for auto-aim).
 *
 * Verified DM-MC02 pins:
 *   SPI2_SCK  = PB13 (AF5)
 *   SPI2_MOSI = PC1  (AF5)
 *   SPI2_MISO = PC2  (AF5)
 *   ACC_CSB1  = PC0  (GPIO Out)
 *   GYRO_CSB2 = PC3  (GPIO Out)
 */

#define BMI_G                       9.80665f
#define BMI_DEG2RAD                 0.01745329252f
#define BMI_RAD2DEG                 57.295779513f
#define BMI_ACC_SCALE_G             (6.0f / 32768.0f)      /* +/-6g range (0x41 = 0x01) */
#define BMI_GYRO_SCALE_DPS          (2000.0f / 32768.0f)   /* +/-2000 dps range (0x0F = 0x00) */

#define BMI_ACC_CHIP_ID_VAL         0x1EU
#define BMI_GYRO_CHIP_ID_VAL        0x0FU
#define BMI_ACC_PWR_CTRL_ON         0x04U
#define BMI_ACC_PWR_CONF_ACTIVE     0x00U
#define BMI_ACC_RANGE_6G            0x01U
#define BMI_ACC_CONF_800HZ_NORM     0xABU
#define BMI_GYRO_RANGE_2000DPS      0x00U
#define BMI_GYRO_BW_1000HZ_116HZ    0x02U
#define BMI_GYRO_LPM1_NORMAL        0x00U

#define BMI_CAL_SAMPLES             1000UL  /* 1.0 s @ 1000 Hz Gyro ODR */
#define BMI_CAL_TIMEOUT_MS          10000UL /* Flag timeout if unsettled after 10 s */
#define BMI_CAL_GYRO_SPREAD_MAX_DPS 2.0f    /* Peak-to-peak stillness gate (bias-independent) */
#define BMI_CAL_ACC_SPREAD_MAX_G    0.08f   /* Peak-to-peak accel stillness gate */
#define BMI_CAL_ACC_NORM_TOL_G      0.045f  /* |acc_norm - 1g| stillness gate */
#define BMI_BIAS_MAX_ABS_DPS        5.0f    /* Post-cal abnormal static bias limit */

#define BMI_TEMP_PERIOD_MS          1280UL  /* Bosch datasheet p.28: temp updates every 1.28 s */
#define BMI_OVER_TEMP_C             75.0f
#define BMI_HEALTH_PERIOD_MS        500UL   /* Periodic CHIP_ID + config readback */
#define BMI_SPI_CONSEC_ERR_LIMIT    5U
#define BMI_SPI_WIN_SIZE            64U
#define BMI_SPI_WIN_ERR_LIMIT       8U
#define BMI_ZERO_FF_LIMIT           10U
#define BMI_GYRO_STUCK_LIMIT        50U     /* 50 consecutive 1000 Hz samples identical */
#define BMI_ACC_NORM_BAD_LIMIT      50U     /* 50 ms sustained invalid accel norm */

/* Critical faults that must immediately invalidate attitude (enter SAFE) */
#define BMI_CRITICAL_FAULT_MASK     (UPPER_BMI_FAULT_CHIP_ID      | \
                                     UPPER_BMI_FAULT_GYRO_BIST    | \
                                     UPPER_BMI_FAULT_CFG_VERIFY   | \
                                     UPPER_BMI_FAULT_SPI_ERR      | \
                                     UPPER_BMI_FAULT_DATA_ZERO_FF | \
                                     UPPER_BMI_FAULT_GYRO_STUCK   | \
                                     UPPER_BMI_FAULT_OVER_TEMP    | \
                                     UPPER_BMI_FAULT_BIAS_OOR     | \
                                     UPPER_BMI_FAULT_NUMERIC)

/* Sensor-to-Gimbal mounting matrix (+X forward, +Y left, +Z up).
 * Verified live on Northstar Upper MC02 (2027-01-01):
 *   Pose 1 (Yaw +27.4 deg, Pitch -23.3 deg): acc_raw=(-0.0925, +0.1487, +0.9664)g
 *   Pose 2 (Yaw  -1.3 deg, Pitch +20.2 deg): acc_raw=(-0.0060, -0.5878, +0.7864)g, yaw delta=-28.85 deg
 *   => +X_gimbal = -Y_bmi, +Y_gimbal = +X_bmi, +Z_gimbal = +Z_bmi (det = +1). */
static const float k_bmi_to_gimbal[3][3] = {
    {  0.0f, -1.0f,  0.0f },
    {  1.0f,  0.0f,  0.0f },
    {  0.0f,  0.0f,  1.0f }
};

volatile upper_bmi088_diag_t g_upper_bmi_diag;

static uint32_t s_last_ms = 0U;
static uint32_t s_cal_start_ms = 0U;
static uint32_t s_last_temp_ms = 0U;
static uint32_t s_last_health_ms = 0U;

static float    s_q0 = 1.0f, s_q1 = 0.0f, s_q2 = 0.0f, s_q3 = 0.0f;
static float    s_ix = 0.0f, s_iy = 0.0f, s_iz = 0.0f;
static float    s_bias_sum[3] = {0.0f, 0.0f, 0.0f};
static float    s_cal_gyr_min[3] = {0.0f, 0.0f, 0.0f};
static float    s_cal_gyr_max[3] = {0.0f, 0.0f, 0.0f};
static float    s_cal_acc_min[3] = {0.0f, 0.0f, 0.0f};
static float    s_cal_acc_max[3] = {0.0f, 0.0f, 0.0f};
static float    s_yaw_zero_deg = 0.0f;
static uint8_t  s_quat_inited = 0U;
static uint8_t  s_yaw_zero_set = 0U;

static uint8_t  s_spi_consec_err = 0U;
static uint64_t s_spi_err_win = 0ULL;
static uint8_t  s_spi_err_win_cnt = 0U;
static uint8_t  s_zero_ff_cnt = 0U;
static uint8_t  s_gyro_stuck_cnt = 0U;
static uint8_t  s_acc_norm_bad_cnt = 0U;
static uint8_t  s_prev_gyro_valid = 0U;
static int16_t  s_prev_gyro_raw[3] = {0, 0, 0};

static void bmi_delay_us(uint32_t us)
{
    /* Conservative busy-wait at 520 MHz (~130 loop iterations per us) */
    volatile uint32_t n = us * 130UL;
    while (n-- > 0UL) {
        __NOP();
    }
}

static inline void acc_cs(int low)
{
    GPIOC->BSRR = low ? (1UL << (0U + 16U)) : (1UL << 0U);
}

static inline void gyro_cs(int low)
{
    GPIOC->BSRR = low ? (1UL << (3U + 16U)) : (1UL << 3U);
}

static int spi2_xfer_byte(uint8_t tx, uint8_t *rx_out)
{
    uint32_t guard = 200000UL;
    SPI2->CR2 = 1UL; /* TSIZE = 1 */
    SPI2->CR1 |= (SPI_CR1_SPE | SPI_CR1_SSI);
    SPI2->CR1 |= SPI_CR1_CSTART;
    while (((SPI2->SR & SPI_SR_TXP) == 0UL) && guard > 0UL) { --guard; }
    if (guard == 0UL) {
        SPI2->IFCR = 0x0FF8UL;
        SPI2->CR1 &= ~SPI_CR1_SPE;
        return 0;
    }
    *(volatile uint8_t *)&SPI2->TXDR = tx;
    guard = 200000UL;
    while (((SPI2->SR & SPI_SR_RXP) == 0UL) && guard > 0UL) { --guard; }
    if (guard == 0UL) {
        SPI2->IFCR = 0x0FF8UL;
        SPI2->CR1 &= ~SPI_CR1_SPE;
        return 0;
    }
    uint8_t rx = *(volatile uint8_t *)&SPI2->RXDR;
    guard = 200000UL;
    while (((SPI2->SR & SPI_SR_EOT) == 0UL) && guard > 0UL) { --guard; }
    SPI2->IFCR = 0x0FF8UL;
    SPI2->CR1 &= ~SPI_CR1_SPE;
    if (guard == 0UL) {
        return 0;
    }
    if (rx_out != NULL) {
        *rx_out = rx;
    }
    return 1;
}

static int bmi_write_reg(int is_gyro, uint8_t reg, uint8_t val)
{
    if (is_gyro) { gyro_cs(1); } else { acc_cs(1); }
    int ok = spi2_xfer_byte((uint8_t)(reg & 0x7FU), NULL) &&
             spi2_xfer_byte(val, NULL);
    if (is_gyro) { gyro_cs(0); } else { acc_cs(0); }
    bmi_delay_us(50U);
    return ok;
}

static int bmi_read_burst(int is_gyro, uint8_t reg, uint8_t *buf, uint32_t len)
{
    if (is_gyro) { gyro_cs(1); } else { acc_cs(1); }
    int ok = spi2_xfer_byte((uint8_t)(reg | 0x80U), NULL);
    if (ok && !is_gyro) {
        ok = spi2_xfer_byte(0x00U, NULL); /* BMI088 Accel SPI dummy byte */
    }
    for (uint32_t i = 0UL; ok && i < len; ++i) {
        ok = spi2_xfer_byte(0x00U, &buf[i]);
    }
    if (is_gyro) { gyro_cs(0); } else { acc_cs(0); }
    return ok;
}

static int bmi_is_all_byte(const uint8_t *buf, uint32_t len, uint8_t val)
{
    for (uint32_t i = 0UL; i < len; ++i) {
        if (buf[i] != val) {
            return 0;
        }
    }
    return 1;
}

static float wrap_deg_f(float a)
{
    while (a >  180.0f) { a -= 360.0f; }
    while (a < -180.0f) { a += 360.0f; }
    return a;
}

static void bmi_record_spi_result(int ok)
{
    /* 64-sample sliding window error counter */
    if ((s_spi_err_win & (1ULL << (BMI_SPI_WIN_SIZE - 1U))) != 0ULL) {
        if (s_spi_err_win_cnt > 0U) {
            s_spi_err_win_cnt--;
        }
    }
    s_spi_err_win <<= 1U;
    if (!ok) {
        s_spi_err_win |= 1ULL;
        s_spi_err_win_cnt++;
        g_upper_bmi_diag.spi_err_total++;
        if (s_spi_consec_err < 255U) {
            s_spi_consec_err++;
        }
        if (s_spi_consec_err >= BMI_SPI_CONSEC_ERR_LIMIT ||
            s_spi_err_win_cnt >= BMI_SPI_WIN_ERR_LIMIT) {
            g_upper_bmi_diag.fault_flags |= UPPER_BMI_FAULT_SPI_ERR;
        }
    } else {
        s_spi_consec_err = 0U;
    }
}

static void bmi_mark_fault_safe(int offline)
{
    ext_imu_state.attitude_valid = 0U;
    if (offline) {
        ext_imu_state.online = 0U;
    }
}

static void bmi_reset_cal_window(void)
{
    s_bias_sum[0] = s_bias_sum[1] = s_bias_sum[2] = 0.0f;
    g_upper_bmi_diag.bias_count = 0UL;
}

static int bmi_verify_config_regs(uint8_t *aid_out, uint8_t *gid_out)
{
    uint8_t aid = 0U, gid = 0U;
    uint8_t acc_pwr = 0U, acc_pconf = 0U, acc_rng = 0U, acc_cfg = 0U;
    uint8_t gyr_rng = 0U, gyr_bw = 0U, gyr_lpm = 0U;

    int ok = bmi_read_burst(0, 0x00U, &aid, 1UL) &&
             bmi_read_burst(1, 0x00U, &gid, 1UL) &&
             bmi_read_burst(0, 0x7DU, &acc_pwr, 1UL) &&
             bmi_read_burst(0, 0x7CU, &acc_pconf, 1UL) &&
             bmi_read_burst(0, 0x41U, &acc_rng, 1UL) &&
             bmi_read_burst(0, 0x40U, &acc_cfg, 1UL) &&
             bmi_read_burst(1, 0x0FU, &gyr_rng, 1UL) &&
             bmi_read_burst(1, 0x10U, &gyr_bw, 1UL) &&
             bmi_read_burst(1, 0x11U, &gyr_lpm, 1UL);
    bmi_record_spi_result(ok);
    if (!ok) {
        return 0;
    }
    if (aid_out != NULL) { *aid_out = aid; }
    if (gid_out != NULL) { *gid_out = gid; }

    if (aid != BMI_ACC_CHIP_ID_VAL || gid != BMI_GYRO_CHIP_ID_VAL) {
        g_upper_bmi_diag.fault_flags |= UPPER_BMI_FAULT_CHIP_ID;
        return 0;
    }
    /* Note: GYRO_BANDWIDTH bit 7 is fixed 1 on readback in BMI088 (0x80 | 0x02) */
    if (acc_pwr != BMI_ACC_PWR_CTRL_ON ||
        acc_pconf != BMI_ACC_PWR_CONF_ACTIVE ||
        acc_rng != BMI_ACC_RANGE_6G ||
        acc_cfg != BMI_ACC_CONF_800HZ_NORM ||
        gyr_rng != BMI_GYRO_RANGE_2000DPS ||
        (gyr_bw & 0x0FU) != BMI_GYRO_BW_1000HZ_116HZ ||
        gyr_lpm != BMI_GYRO_LPM1_NORMAL) {
        g_upper_bmi_diag.fault_flags |= UPPER_BMI_FAULT_CFG_VERIFY;
        return 0;
    }
    return 1;
}

static int bmi_run_gyro_bist(void)
{
    /* Bosch BMI088 Datasheet Rev 1.9 Section 4.6.2 (p.17) & Reg 0x3C (p.42):
     *   bit0 = trig_bist (write 1 to start)
     *   bit1 = bist_rdy  (1 when finished)
     *   bit2 = bist_fail (0 = pass, 1 = fail)
     *   bit4 = rate_ok   (1 = sensor rate ok) */
    if (!bmi_write_reg(1, 0x3CU, 0x01U)) {
        return 0;
    }
    for (unsigned i = 0U; i < 100U; ++i) {
        bmi_delay_us(1000U);
        uint8_t st = 0U;
        if (!bmi_read_burst(1, 0x3CU, &st, 1UL)) {
            return 0;
        }
        if ((st & 0x02U) != 0U) {
            return ((st & 0x04U) == 0U && (st & 0x10U) != 0U) ? 1 : 0;
        }
    }
    return 0;
}

static void bmi_poll_temperature(uint32_t now_ms, int acc_all_zero)
{
    /* Bosch BMI088 Datasheet p.28: Accel temperature updates every 1.28 s.
     * Raw 0x0400 (tbuf[0]=0x80, tbuf[1]&0xE0=0x00 -> int11=-1024) is invalid. */
    uint8_t tbuf[2] = {0U, 0U};
    if (!bmi_read_burst(0, 0x22U, tbuf, 2UL)) {
        bmi_record_spi_result(0);
        return;
    }
    s_last_temp_ms = now_ms;

    if (acc_all_zero && tbuf[0] == 0x00U && tbuf[1] == 0x00U) {
        g_upper_bmi_diag.temp_valid = 0U;
        return;
    }
    if (tbuf[0] == 0xFFU && tbuf[1] == 0xFFU) {
        g_upper_bmi_diag.temp_valid = 0U;
        return;
    }

    uint16_t temp_u11 = (uint16_t)(((uint16_t)tbuf[0] << 3U) | ((uint16_t)tbuf[1] >> 5U));
    if (temp_u11 == 0x0400U) {
        g_upper_bmi_diag.temp_valid = 0U;
        return;
    }

    int16_t temp_s11 = (temp_u11 > 1023U) ? (int16_t)((int32_t)temp_u11 - 2048) : (int16_t)temp_u11;
    float temp_c = (float)temp_s11 * 0.125f + 23.0f;
    g_upper_bmi_diag.temp_c     = temp_c;
    g_upper_bmi_diag.temp_valid = 1U;

    if (temp_c >= BMI_OVER_TEMP_C) {
        g_upper_bmi_diag.fault_flags |= UPPER_BMI_FAULT_OVER_TEMP;
    }
}

int UpperBmi088_Init(void)
{
    memset((void *)&g_upper_bmi_diag, 0, sizeof(g_upper_bmi_diag));
    s_last_ms = 0U;
    s_cal_start_ms = 0U;
    s_last_temp_ms = 0U;
    s_last_health_ms = 0U;
    s_q0 = 1.0f; s_q1 = 0.0f; s_q2 = 0.0f; s_q3 = 0.0f;
    s_ix = s_iy = s_iz = 0.0f;
    s_bias_sum[0] = s_bias_sum[1] = s_bias_sum[2] = 0.0f;
    s_quat_inited = 0U;
    s_yaw_zero_set = 0U;
    s_spi_consec_err = 0U;
    s_spi_err_win = 0ULL;
    s_spi_err_win_cnt = 0U;
    s_zero_ff_cnt = 0U;
    s_gyro_stuck_cnt = 0U;
    s_acc_norm_bad_cnt = 0U;
    s_prev_gyro_valid = 0U;

    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    /* Select PLL1Q (260 MHz) for SPI123 kernel clock (D2CCIP1R[14:12] = 0) */
    MODIFY_REG(RCC->D2CCIP1R, RCC_D2CCIP1R_SPI123SEL, 0UL);
    __HAL_RCC_SPI2_CLK_ENABLE();

    /* PC0 (ACC_CS), PC3 (GYRO_CS) Push-Pull HIGH */
    GPIOC->BSRR = (1UL << 0U) | (1UL << 3U);
    GPIO_InitTypeDef gpio = {0};
    gpio.Pin   = GPIO_PIN_0 | GPIO_PIN_3;
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    HAL_GPIO_Init(GPIOC, &gpio);

    /* PB13=SCK, PC1=MOSI, PC2=MISO (AF5) */
    gpio.Pin       = GPIO_PIN_13;
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_NOPULL;
    gpio.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF5_SPI2;
    HAL_GPIO_Init(GPIOB, &gpio);

    gpio.Pin       = GPIO_PIN_1 | GPIO_PIN_2;
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_NOPULL;
    gpio.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF5_SPI2;
    HAL_GPIO_Init(GPIOC, &gpio);

    /* SPI2 Master, 8-bit, Mode 0, MBR=/128 -> 260 MHz / 128 = 2.03 MHz */
    SPI2->CR1  = SPI_CR1_SSI;
    SPI2->CFG1 = (6UL << SPI_CFG1_MBR_Pos) | 7UL; /* MBR=/128, DSIZE=8-bit */
    SPI2->CFG2 = SPI_CFG2_SSM | SPI_CFG2_MASTER;

    uint8_t aid = 0U, gid = 0U;
    for (unsigned attempt = 0U; attempt < 3U; ++attempt) {
        (void)bmi_read_burst(0, 0x00U, &aid, 1UL);
        bmi_delay_us(2000U);
        (void)bmi_write_reg(0, 0x7EU, 0xB6U); /* Accel soft reset */
        (void)bmi_write_reg(1, 0x14U, 0xB6U); /* Gyro soft reset */
        bmi_delay_us(30000U);
        (void)bmi_read_burst(0, 0x00U, &aid, 1UL); /* Dummy read -> SPI mode */
        bmi_delay_us(2000U);
        (void)bmi_read_burst(0, 0x00U, &aid, 1UL);
        (void)bmi_read_burst(1, 0x00U, &gid, 1UL);
        if (aid == BMI_ACC_CHIP_ID_VAL && gid == BMI_GYRO_CHIP_ID_VAL) {
            break;
        }
    }

    g_upper_bmi_diag.acc_id  = aid;
    g_upper_bmi_diag.gyro_id = gid;
    if (aid != BMI_ACC_CHIP_ID_VAL || gid != BMI_GYRO_CHIP_ID_VAL) {
        g_upper_bmi_diag.fault_flags |= UPPER_BMI_FAULT_CHIP_ID;
        g_upper_bmi_diag.inited = 0U;
        return 0;
    }

    /* Accel: normal mode, +/-6g, 800 Hz */
    (void)bmi_write_reg(0, 0x7DU, BMI_ACC_PWR_CTRL_ON);
    bmi_delay_us(2000U);
    (void)bmi_write_reg(0, 0x7CU, BMI_ACC_PWR_CONF_ACTIVE);
    bmi_delay_us(5000U);
    (void)bmi_write_reg(0, 0x41U, BMI_ACC_RANGE_6G);
    (void)bmi_write_reg(0, 0x40U, BMI_ACC_CONF_800HZ_NORM);

    /* Gyro: +/-2000 dps, 1000 Hz BW 116 Hz, normal */
    (void)bmi_write_reg(1, 0x0FU, BMI_GYRO_RANGE_2000DPS);
    (void)bmi_write_reg(1, 0x10U, BMI_GYRO_BW_1000HZ_116HZ);
    (void)bmi_write_reg(1, 0x11U, BMI_GYRO_LPM1_NORMAL);
    bmi_delay_us(5000U);

    /* Official Bosch Gyro Built-In Self-Test (BIST) */
    if (!bmi_run_gyro_bist()) {
        g_upper_bmi_diag.bist_ok = 0U;
        g_upper_bmi_diag.fault_flags |= UPPER_BMI_FAULT_GYRO_BIST;
        g_upper_bmi_diag.inited = 0U;
        return 0;
    }
    g_upper_bmi_diag.bist_ok = 1U;

    /* Verify all written range/ODR/power registers via readback */
    if (!bmi_verify_config_regs(&aid, &gid)) {
        g_upper_bmi_diag.inited = 0U;
        return 0;
    }

    g_upper_bmi_diag.inited = 1U;
    return 1;
}

void UpperBmi088_Update(uint32_t now_ms)
{
    if (!g_upper_bmi_diag.inited ||
        (g_upper_bmi_diag.fault_flags & BMI_CRITICAL_FAULT_MASK) != 0U) {
        bmi_mark_fault_safe(1);
        return;
    }
    if (s_last_ms != 0U && (now_ms - s_last_ms) < 1U) {
        return;
    }
    float dt_s = (s_last_ms == 0U) ? 0.001f : ((float)(now_ms - s_last_ms) * 0.001f);
    if (dt_s <= 0.0f || dt_s > 0.02f) {
        dt_s = 0.001f;
    }
    s_last_ms = now_ms;

    uint8_t abuf[6], gbuf[6];
    int spi_ok = bmi_read_burst(0, 0x12U, abuf, 6UL) &&
                 bmi_read_burst(1, 0x02U, gbuf, 6UL);
    bmi_record_spi_result(spi_ok);
    if (!spi_ok) {
        if ((g_upper_bmi_diag.fault_flags & UPPER_BMI_FAULT_SPI_ERR) != 0U) {
            bmi_mark_fault_safe(1);
        }
        return;
    }

    int acc_zero = bmi_is_all_byte(abuf, 6UL, 0x00U);
    int acc_ff   = bmi_is_all_byte(abuf, 6UL, 0xFFU);
    int gyr_zero = bmi_is_all_byte(gbuf, 6UL, 0x00U);
    int gyr_ff   = bmi_is_all_byte(gbuf, 6UL, 0xFFU);
    if (acc_zero || acc_ff || gyr_zero || gyr_ff) {
        if (s_zero_ff_cnt < 255U) {
            s_zero_ff_cnt++;
        }
        if (s_zero_ff_cnt >= BMI_ZERO_FF_LIMIT) {
            g_upper_bmi_diag.fault_flags |= UPPER_BMI_FAULT_DATA_ZERO_FF;
            bmi_mark_fault_safe(1);
            return;
        }
    } else {
        s_zero_ff_cnt = 0U;
    }

    /* Periodic temperature poll at 1.28 s (matches Bosch BMI088 hardware update rate) */
    if (s_last_temp_ms == 0U || (now_ms - s_last_temp_ms) >= BMI_TEMP_PERIOD_MS) {
        bmi_poll_temperature(now_ms, acc_zero);
        if ((g_upper_bmi_diag.fault_flags & UPPER_BMI_FAULT_OVER_TEMP) != 0U) {
            bmi_mark_fault_safe(0);
            return;
        }
    }

    /* Periodic CHIP_ID + config register verification every 500 ms */
    if (s_last_health_ms == 0U) {
        s_last_health_ms = now_ms;
    } else if ((now_ms - s_last_health_ms) >= BMI_HEALTH_PERIOD_MS) {
        s_last_health_ms = now_ms;
        uint8_t aid = 0U, gid = 0U;
        if (!bmi_verify_config_regs(&aid, &gid)) {
            g_upper_bmi_diag.acc_id  = aid;
            g_upper_bmi_diag.gyro_id = gid;
            bmi_mark_fault_safe(1);
            return;
        }
    }

    int16_t ax_r = (int16_t)((uint16_t)abuf[0] | ((uint16_t)abuf[1] << 8U));
    int16_t ay_r = (int16_t)((uint16_t)abuf[2] | ((uint16_t)abuf[3] << 8U));
    int16_t az_r = (int16_t)((uint16_t)abuf[4] | ((uint16_t)abuf[5] << 8U));
    int16_t gx_r = (int16_t)((uint16_t)gbuf[0] | ((uint16_t)gbuf[1] << 8U));
    int16_t gy_r = (int16_t)((uint16_t)gbuf[2] | ((uint16_t)gbuf[3] << 8U));
    int16_t gz_r = (int16_t)((uint16_t)gbuf[4] | ((uint16_t)gbuf[5] << 8U));

    /* Stuck-sample check on 1000 Hz Gyro only (Accel ODR is 800 Hz so repeats are normal) */
    if (s_prev_gyro_valid &&
        gx_r == s_prev_gyro_raw[0] &&
        gy_r == s_prev_gyro_raw[1] &&
        gz_r == s_prev_gyro_raw[2]) {
        if (s_gyro_stuck_cnt < 255U) {
            s_gyro_stuck_cnt++;
        }
        if (s_gyro_stuck_cnt >= BMI_GYRO_STUCK_LIMIT) {
            g_upper_bmi_diag.fault_flags |= UPPER_BMI_FAULT_GYRO_STUCK;
            bmi_mark_fault_safe(1);
            return;
        }
    } else {
        s_gyro_stuck_cnt = 0U;
    }
    s_prev_gyro_raw[0] = gx_r;
    s_prev_gyro_raw[1] = gy_r;
    s_prev_gyro_raw[2] = gz_r;
    s_prev_gyro_valid  = 1U;

    float acc_raw[3] = {
        (float)ax_r * BMI_ACC_SCALE_G,
        (float)ay_r * BMI_ACC_SCALE_G,
        (float)az_r * BMI_ACC_SCALE_G
    };
    float gyr_raw[3] = {
        (float)gx_r * BMI_GYRO_SCALE_DPS,
        (float)gy_r * BMI_GYRO_SCALE_DPS,
        (float)gz_r * BMI_GYRO_SCALE_DPS
    };

    for (unsigned k = 0U; k < 3U; ++k) {
        g_upper_bmi_diag.acc_raw_g[k]    = acc_raw[k];
        g_upper_bmi_diag.gyro_raw_dps[k] = gyr_raw[k];
        ext_imu_state.accel_mps2[k]      = acc_raw[k] * BMI_G;
        ext_imu_state.gyro_dps[k]        = gyr_raw[k];
    }
    g_upper_bmi_diag.sample_count++;

    float raw_anorm = sqrtf(acc_raw[0] * acc_raw[0] +
                            acc_raw[1] * acc_raw[1] +
                            acc_raw[2] * acc_raw[2]);

    /* Startup 1000-sample (~1.0 s) stationary gyro bias calibration.
     * Uses peak-to-peak spread (independent of absolute bias) so a high-offset
     * chip still settles and is caught by the post-cal > 5.0 dps check. */
    if (!g_upper_bmi_diag.bias_ready) {
        if (s_cal_start_ms == 0U) {
            s_cal_start_ms = now_ms;
        }
        int still_ok = (fabsf(raw_anorm - 1.0f) < BMI_CAL_ACC_NORM_TOL_G);
        if (still_ok) {
            if (g_upper_bmi_diag.bias_count == 0UL) {
                for (unsigned k = 0U; k < 3U; ++k) {
                    s_cal_gyr_min[k] = s_cal_gyr_max[k] = gyr_raw[k];
                    s_cal_acc_min[k] = s_cal_acc_max[k] = acc_raw[k];
                }
            } else {
                for (unsigned k = 0U; k < 3U; ++k) {
                    if (gyr_raw[k] < s_cal_gyr_min[k]) { s_cal_gyr_min[k] = gyr_raw[k]; }
                    if (gyr_raw[k] > s_cal_gyr_max[k]) { s_cal_gyr_max[k] = gyr_raw[k]; }
                    if (acc_raw[k] < s_cal_acc_min[k]) { s_cal_acc_min[k] = acc_raw[k]; }
                    if (acc_raw[k] > s_cal_acc_max[k]) { s_cal_acc_max[k] = acc_raw[k]; }
                    if ((s_cal_gyr_max[k] - s_cal_gyr_min[k]) > BMI_CAL_GYRO_SPREAD_MAX_DPS ||
                        (s_cal_acc_max[k] - s_cal_acc_min[k]) > BMI_CAL_ACC_SPREAD_MAX_G) {
                        still_ok = 0;
                    }
                }
            }
        }

        if (still_ok) {
            s_bias_sum[0] += gyr_raw[0];
            s_bias_sum[1] += gyr_raw[1];
            s_bias_sum[2] += gyr_raw[2];
            g_upper_bmi_diag.bias_count++;
            if (g_upper_bmi_diag.bias_count >= BMI_CAL_SAMPLES) {
                int bias_oor = 0;
                for (unsigned k = 0U; k < 3U; ++k) {
                    float b = s_bias_sum[k] / (float)BMI_CAL_SAMPLES;
                    g_upper_bmi_diag.gyro_bias_dps[k] = b;
                    if (!isfinite(b) || fabsf(b) > BMI_BIAS_MAX_ABS_DPS) {
                        bias_oor = 1;
                    }
                }
                g_upper_bmi_diag.fault_flags &= (uint16_t)(~UPPER_BMI_FAULT_BIAS_TIMEOUT);
                if (bias_oor) {
                    g_upper_bmi_diag.fault_flags |= UPPER_BMI_FAULT_BIAS_OOR;
                    bmi_mark_fault_safe(0);
                    return;
                }
                g_upper_bmi_diag.bias_ready = 1U;
            }
        } else {
            if (g_upper_bmi_diag.bias_count > 0UL) {
                g_upper_bmi_diag.bias_reset_count++;
            }
            bmi_reset_cal_window();
        }

        if (!g_upper_bmi_diag.bias_ready && (now_ms - s_cal_start_ms) >= BMI_CAL_TIMEOUT_MS) {
            g_upper_bmi_diag.fault_flags |= UPPER_BMI_FAULT_BIAS_TIMEOUT;
        }
        ext_imu_state.online         = 1U;
        ext_imu_state.attitude_valid = 0U;
        ext_imu_state.last_sample_ms = now_ms;
        ext_imu_state.sample_count   = g_upper_bmi_diag.sample_count;
        return;
    }

    /* Sustained invalid accel norm guard (catches accel hang/saturation) */
    if (!isfinite(raw_anorm) || raw_anorm < 0.15f || raw_anorm > 5.5f) {
        if (s_acc_norm_bad_cnt < 255U) {
            s_acc_norm_bad_cnt++;
        }
        if (s_acc_norm_bad_cnt >= BMI_ACC_NORM_BAD_LIMIT) {
            g_upper_bmi_diag.fault_flags |= UPPER_BMI_FAULT_NUMERIC;
            bmi_mark_fault_safe(0);
            return;
        }
    } else {
        s_acc_norm_bad_cnt = 0U;
    }

    /* Rotate sensor frame -> Gimbal frame (+X forward, +Y left, +Z up) */
    float acc[3], omega_dps[3];
    for (unsigned k = 0U; k < 3U; ++k) {
        const float *m = k_bmi_to_gimbal[k];
        acc[k] = m[0] * acc_raw[0] + m[1] * acc_raw[1] + m[2] * acc_raw[2];
        float g0 = gyr_raw[0] - g_upper_bmi_diag.gyro_bias_dps[0];
        float g1 = gyr_raw[1] - g_upper_bmi_diag.gyro_bias_dps[1];
        float g2 = gyr_raw[2] - g_upper_bmi_diag.gyro_bias_dps[2];
        omega_dps[k] = m[0] * g0 + m[1] * g1 + m[2] * g2;
        ext_imu_state.gimbal_acc_g[k]    = acc[k];
        ext_imu_state.gimbal_gyro_dps[k] = omega_dps[k];
    }

    float anorm = sqrtf(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);
    if (!s_quat_inited) {
        if (anorm > 0.5f && anorm < 1.5f) {
            float ax = acc[0] / anorm, ay = acc[1] / anorm, az = acc[2] / anorm;
            float roll0  = atan2f(ay, az);
            float pitch0 = atan2f(-ax, sqrtf(ay * ay + az * az));
            float cr = cosf(0.5f * roll0),  sr = sinf(0.5f * roll0);
            float cp = cosf(0.5f * pitch0), sp = sinf(0.5f * pitch0);
            s_q0 = cr * cp;
            s_q1 = sr * cp;
            s_q2 = cr * sp;
            s_q3 = -sr * sp;
            s_quat_inited = 1U;
        }
    }

    float gx = omega_dps[0] * BMI_DEG2RAD;
    float gy = omega_dps[1] * BMI_DEG2RAD;
    float gz = omega_dps[2] * BMI_DEG2RAD;

    /* Mahony 6-axis AHRS (Kp=1.2, Ki=0.02 when |acc| close to 1g) */
    if (anorm > 0.75f && anorm < 1.25f) {
        float ax = acc[0] / anorm, ay = acc[1] / anorm, az = acc[2] / anorm;
        /* Estimated gravity direction in body frame (row 2 of R_world_body) */
        float vx = 2.0f * (s_q1 * s_q3 - s_q0 * s_q2);
        float vy = 2.0f * (s_q0 * s_q1 + s_q2 * s_q3);
        float vz = 1.0f - 2.0f * (s_q1 * s_q1 + s_q2 * s_q2);

        float ex = ay * vz - az * vy;
        float ey = az * vx - ax * vz;
        float ez = ax * vy - ay * vx;

        s_ix += 0.02f * ex * dt_s;
        s_iy += 0.02f * ey * dt_s;
        s_iz += 0.02f * ez * dt_s;
        gx += 1.2f * ex + s_ix;
        gy += 1.2f * ey + s_iy;
        gz += 1.2f * ez + s_iz;
    }

    float dq0 = 0.5f * (-s_q1 * gx - s_q2 * gy - s_q3 * gz);
    float dq1 = 0.5f * ( s_q0 * gx + s_q2 * gz - s_q3 * gy);
    float dq2 = 0.5f * ( s_q0 * gy - s_q1 * gz + s_q3 * gx);
    float dq3 = 0.5f * ( s_q0 * gz + s_q1 * gy - s_q2 * gx);
    s_q0 += dq0 * dt_s;
    s_q1 += dq1 * dt_s;
    s_q2 += dq2 * dt_s;
    s_q3 += dq3 * dt_s;

    float qn = sqrtf(s_q0 * s_q0 + s_q1 * s_q1 + s_q2 * s_q2 + s_q3 * s_q3);
    if (!isfinite(qn) || qn <= 1e-6f) {
        g_upper_bmi_diag.fault_flags |= UPPER_BMI_FAULT_NUMERIC;
        bmi_mark_fault_safe(0);
        return;
    }
    s_q0 /= qn; s_q1 /= qn; s_q2 /= qn; s_q3 /= qn;

    /* Extract world Euler angles matching ext_imu.c conventions:
     *   yaw_deg: CCW positive
     *   pitch_up_deg: nose-up positive (+X pointing up => up[0] > 0) */
    float fx = 1.0f - 2.0f * (s_q2 * s_q2 + s_q3 * s_q3);
    float fy = 2.0f * (s_q1 * s_q2 + s_q0 * s_q3);
    float horizontal = hypotf(fx, fy);
    float up0 = 2.0f * (s_q1 * s_q3 - s_q0 * s_q2);
    float up1 = 2.0f * (s_q2 * s_q3 + s_q0 * s_q1);
    float up2 = 1.0f - 2.0f * (s_q1 * s_q1 + s_q2 * s_q2);

    ext_imu_state.quat[0] = s_q0;
    ext_imu_state.quat[1] = s_q1;
    ext_imu_state.quat[2] = s_q2;
    ext_imu_state.quat[3] = s_q3;

    if (horizontal >= 0.1f) {
        float sin_roll   = up1 / horizontal;
        float cos_roll   = up2 / horizontal;
        float yaw_rate   = (sin_roll * omega_dps[1] + cos_roll * omega_dps[2]) / horizontal;
        float pitch_rate = sin_roll * omega_dps[2] - cos_roll * omega_dps[1];
        float roll_rate  = omega_dps[0] - up0 * yaw_rate;
        float heading    = atan2f(fy, fx) * BMI_RAD2DEG;
        if (!isfinite(heading) || !isfinite(yaw_rate) || !isfinite(pitch_rate)) {
            g_upper_bmi_diag.fault_flags |= UPPER_BMI_FAULT_NUMERIC;
            bmi_mark_fault_safe(0);
            return;
        }
        if (!s_yaw_zero_set) {
            s_yaw_zero_deg = heading;
            s_yaw_zero_set = 1U;
        }
        ext_imu_state.yaw_deg       = wrap_deg_f(heading - s_yaw_zero_deg);
        ext_imu_state.pitch_up_deg  = atan2f(up0, horizontal) * BMI_RAD2DEG;
        ext_imu_state.roll_deg      = atan2f(up1, up2) * BMI_RAD2DEG;
        ext_imu_state.raw_roll_deg  = ext_imu_state.roll_deg;
        ext_imu_state.raw_pitch_deg = ext_imu_state.pitch_up_deg;
        ext_imu_state.raw_yaw_deg   = ext_imu_state.yaw_deg;

        float alpha = dt_s / (0.001f + dt_s);
        ext_imu_state.yaw_rate_dps   += alpha * (yaw_rate   - ext_imu_state.yaw_rate_dps);
        ext_imu_state.pitch_rate_dps += alpha * (pitch_rate - ext_imu_state.pitch_rate_dps);
        ext_imu_state.roll_rate_dps  += alpha * (roll_rate  - ext_imu_state.roll_rate_dps);
        ext_imu_state.attitude_valid  = 1U;
    } else {
        ext_imu_state.attitude_valid = 0U;
    }

    ext_imu_state.online          = 1U;
    ext_imu_state.config_status   = EXT_IMU_CFG_OK_921600;
    ext_imu_state.startup_rate_hz = 1000U;
    ext_imu_state.last_sample_ms  = now_ms;
    ext_imu_state.sample_count    = g_upper_bmi_diag.sample_count;
}
