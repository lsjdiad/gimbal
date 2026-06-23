/**
 * @file    bmi088.c
 * @brief   Minimal BMI088 SPI driver for DM-MC02 board.
 */
#include "bmi088.h"
#include "gimbal_config.h"
#include "spi.h"

BMI088_State_t bmi088_state = {0};

#define BMI088_ACC_CHIP_ID        0x00U
#define BMI088_ACC_CHIP_ID_VALUE  0x1EU
#define BMI088_ACC_X_L            0x12U
#define BMI088_TEMP_M             0x22U
#define BMI088_ACC_CONF           0x40U
#define BMI088_ACC_RANGE          0x41U
#define BMI088_ACC_PWR_CONF       0x7CU
#define BMI088_ACC_PWR_CTRL       0x7DU
#define BMI088_ACC_SOFTRESET      0x7EU

#define BMI088_GYRO_CHIP_ID       0x00U
#define BMI088_GYRO_CHIP_ID_VALUE 0x0FU
#define BMI088_GYRO_X_L           0x02U
#define BMI088_GYRO_RANGE         0x0FU
#define BMI088_GYRO_BANDWIDTH     0x10U
#define BMI088_GYRO_LPM1          0x11U
#define BMI088_GYRO_SOFTRESET     0x14U

#define BMI088_OK                 0x00U
#define BMI088_ERR_ACC_ID         0x01U
#define BMI088_ERR_GYRO_ID        0x02U
#define BMI088_ERR_SPI            0x04U

/* Same configuration as Damiao MC02 sample: accel +/-3g, gyro +/-2000 dps. */
#define BMI088_ACC_SEN_G          0.000091552734375f
#define BMI088_GYRO_SEN_RAD       0.001065264436f

static uint8_t spi_rw(uint8_t tx)
{
    uint8_t rx = 0;
    if (HAL_SPI_TransmitReceive(&hspi2, &tx, &rx, 1, 100U) != HAL_OK)
    {
        bmi088_state.init_error |= BMI088_ERR_SPI;
    }
    return rx;
}

static void acc_cs(uint8_t level)
{
    HAL_GPIO_WritePin(ACC_CS_GPIO_Port, ACC_CS_Pin, level ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void gyro_cs(uint8_t level)
{
    HAL_GPIO_WritePin(GYRO_CS_GPIO_Port, GYRO_CS_Pin, level ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void acc_write(uint8_t reg, uint8_t value)
{
    acc_cs(0);
    (void)spi_rw(reg);
    (void)spi_rw(value);
    acc_cs(1);
}

static uint8_t acc_read(uint8_t reg)
{
    uint8_t value;

    acc_cs(0);
    (void)spi_rw(reg | 0x80U);
    (void)spi_rw(0x55U); /* accelerometer read has one dummy byte */
    value = spi_rw(0x55U);
    acc_cs(1);
    return value;
}

static void acc_read_multi(uint8_t reg, uint8_t *buf, uint8_t len)
{
    acc_cs(0);
    (void)spi_rw(reg | 0x80U);
    (void)spi_rw(0x55U);
    while (len-- != 0U)
    {
        *buf++ = spi_rw(0x55U);
    }
    acc_cs(1);
}

static void gyro_write(uint8_t reg, uint8_t value)
{
    gyro_cs(0);
    (void)spi_rw(reg);
    (void)spi_rw(value);
    gyro_cs(1);
}

static uint8_t gyro_read(uint8_t reg)
{
    uint8_t value;

    gyro_cs(0);
    (void)spi_rw(reg | 0x80U);
    value = spi_rw(0x55U);
    gyro_cs(1);
    return value;
}

static void gyro_read_multi(uint8_t reg, uint8_t *buf, uint8_t len)
{
    gyro_cs(0);
    (void)spi_rw(reg | 0x80U);
    while (len-- != 0U)
    {
        *buf++ = spi_rw(0x55U);
    }
    gyro_cs(1);
}

uint8_t BMI088_Init(void)
{
    uint8_t id;

    acc_cs(1);
    gyro_cs(1);
    HAL_Delay(2);

    /* Switch accelerometer to SPI mode. First read after power-up is invalid. */
    (void)acc_read(BMI088_ACC_CHIP_ID);
    HAL_Delay(2);

    acc_write(BMI088_ACC_SOFTRESET, 0xB6U);
    HAL_Delay(80);
    gyro_write(BMI088_GYRO_SOFTRESET, 0xB6U);
    HAL_Delay(80);

    id = acc_read(BMI088_ACC_CHIP_ID);
    if (id != BMI088_ACC_CHIP_ID_VALUE)
    {
        bmi088_state.init_error |= BMI088_ERR_ACC_ID;
    }

    id = gyro_read(BMI088_GYRO_CHIP_ID);
    if (id != BMI088_GYRO_CHIP_ID_VALUE)
    {
        bmi088_state.init_error |= BMI088_ERR_GYRO_ID;
    }

    acc_write(BMI088_ACC_PWR_CTRL, 0x04U);
    HAL_Delay(5);
    acc_write(BMI088_ACC_PWR_CONF, 0x00U);
    HAL_Delay(5);
    acc_write(BMI088_ACC_CONF, 0xABU);  /* normal filter, 800 Hz */
    acc_write(BMI088_ACC_RANGE, 0x00U); /* +/-3g */

    gyro_write(BMI088_GYRO_RANGE, 0x00U);     /* +/-2000 dps */
    gyro_write(BMI088_GYRO_BANDWIDTH, 0x82U); /* 1000 Hz, 116 Hz BW */
    gyro_write(BMI088_GYRO_LPM1, 0x00U);

    BMI088_ResetIntegral();
    bmi088_state.online = (bmi088_state.init_error == BMI088_OK) ? 1U : 0U;
    return bmi088_state.init_error;
}

uint8_t BMI088_Update(float dt_s)
{
    uint8_t buf[8];
    int16_t raw;

    if (dt_s <= 0.0f) dt_s = 0.001f;

    acc_read_multi(BMI088_ACC_X_L, buf, 6);
    raw = (int16_t)(((uint16_t)buf[1] << 8) | buf[0]);
    bmi088_state.accel_g[0] = (float)raw * BMI088_ACC_SEN_G;
    raw = (int16_t)(((uint16_t)buf[3] << 8) | buf[2]);
    bmi088_state.accel_g[1] = (float)raw * BMI088_ACC_SEN_G;
    raw = (int16_t)(((uint16_t)buf[5] << 8) | buf[4]);
    bmi088_state.accel_g[2] = (float)raw * BMI088_ACC_SEN_G;

    gyro_read_multi(BMI088_GYRO_X_L, buf, 6);
    raw = (int16_t)(((uint16_t)buf[1] << 8) | buf[0]);
    bmi088_state.gyro_rad_s[0] = (float)raw * BMI088_GYRO_SEN_RAD;
    raw = (int16_t)(((uint16_t)buf[3] << 8) | buf[2]);
    bmi088_state.gyro_rad_s[1] = (float)raw * BMI088_GYRO_SEN_RAD;
    raw = (int16_t)(((uint16_t)buf[5] << 8) | buf[4]);
    bmi088_state.gyro_rad_s[2] = (float)raw * BMI088_GYRO_SEN_RAD;

    acc_read_multi(BMI088_TEMP_M, buf, 2);
    raw = (int16_t)(((uint16_t)buf[0] << 3) | (buf[1] >> 5));
    if (raw > 1023) raw -= 2048;
    bmi088_state.temperature_c = (float)raw * 0.125f + 23.0f;

    bmi088_state.yaw_delta_deg += bmi088_state.gyro_rad_s[GIMBAL_IMU_YAW_AXIS] *
                                  GIMBAL_IMU_YAW_SIGN * dt_s * 57.2957795f;
    bmi088_state.pitch_delta_rad += bmi088_state.gyro_rad_s[GIMBAL_IMU_PITCH_AXIS] *
                                    GIMBAL_IMU_PITCH_SIGN * dt_s;
    bmi088_state.update_count++;
    bmi088_state.last_update_tick = HAL_GetTick();
    bmi088_state.online = (bmi088_state.init_error == BMI088_OK) ? 1U : 0U;
    return bmi088_state.online;
}

void BMI088_ResetIntegral(void)
{
    bmi088_state.yaw_delta_deg = 0.0f;
    bmi088_state.pitch_delta_rad = 0.0f;
}

uint8_t BMI088_IsOnline(void)
{
    return bmi088_state.online;
}
