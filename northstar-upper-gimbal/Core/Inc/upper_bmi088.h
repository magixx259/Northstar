#ifndef NORTHSTAR_UPPER_BMI088_H_
#define NORTHSTAR_UPPER_BMI088_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Upper BMI088 health / fault bitmask (visible via SWD g_upper_bmi_diag.fault_flags) */
#define UPPER_BMI_FAULT_CHIP_ID      (1U << 0)  /* Accel/Gyro CHIP_ID mismatch */
#define UPPER_BMI_FAULT_GYRO_BIST    (1U << 1)  /* Boot Gyro BIST (reg 0x3C) failed */
#define UPPER_BMI_FAULT_CFG_VERIFY   (1U << 2)  /* Range/ODR/PWR config readback mismatch */
#define UPPER_BMI_FAULT_SPI_ERR      (1U << 3)  /* SPI consecutive or sliding-window failure */
#define UPPER_BMI_FAULT_DATA_ZERO_FF (1U << 4)  /* Raw Accel/Gyro frame stuck at all 0x00 or 0xFF */
#define UPPER_BMI_FAULT_GYRO_STUCK   (1U << 5)  /* 1000 Hz Gyro raw int16 unchanged >= 50 samples */
#define UPPER_BMI_FAULT_OVER_TEMP    (1U << 6)  /* Die temperature >= 75 C */
#define UPPER_BMI_FAULT_BIAS_OOR     (1U << 7)  /* Post-calibration static bias > 5.0 dps */
#define UPPER_BMI_FAULT_BIAS_TIMEOUT (1U << 8)  /* Startup calibration unsettled > 10 s */
#define UPPER_BMI_FAULT_NUMERIC      (1U << 9)  /* NaN/Inf or sustained invalid accel norm */

typedef struct {
    uint8_t  acc_id;
    uint8_t  gyro_id;
    uint8_t  inited;
    uint8_t  bist_ok;
    uint8_t  bias_ready;
    uint8_t  temp_valid;
    uint16_t fault_flags;
    uint32_t sample_count;
    uint32_t bias_count;
    uint32_t bias_reset_count;
    uint32_t spi_err_total;
    float    temp_c;
    float    acc_raw_g[3];
    float    gyro_raw_dps[3];
    float    gyro_bias_dps[3];
} upper_bmi088_diag_t;

extern volatile upper_bmi088_diag_t g_upper_bmi_diag;

int  UpperBmi088_Init(void);
void UpperBmi088_Update(uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* NORTHSTAR_UPPER_BMI088_H_ */
