/**
 * @file    bmi088_driver.c
 * @brief   BMI088 驱动实现（原 Robot_IMU/BMI088driver.c + Middleware 移植）
 * @note    SPI 片选/收发走 BSP，毫秒延时走 OSAL，微秒忙等/时间戳走 BSP 时间接口；
 *          原始寄存器定义见 bmi088_reg.h，标定常量见 E_Common/Config/imu_config.h。
 */
#include "bmi088_driver.h"
#include "bmi088_reg.h"
#include "imu_config.h"
#include "bsp_gpio.h"
#include "bsp_spi.h"
#include "bsp_time.h"
#include "osal_time.h"
#include <math.h>
#include <string.h>

#define BMI088_SPI_READ_FLAG        (0x80u)
#define BMI088_SPI_DUMMY_BYTE        (0x55u)
#define BMI088_READ_LEN_ACCEL        (6u)
#define BMI088_READ_LEN_GYRO         (8u)
#define BMI088_READ_LEN_TEMP         (2u)
#define BMI088_TEMP_SIGN_BITS        (11u)
#define BMI088_TEMP_SIGN_THRESHOLD   (1023)

/** 模块私有状态：唯一写者为 Init/Read，跨任务读取通过 Read 快照 */
typedef struct {
    float accel_scale;
    float gyro_offset[3];
    float accel_offset[3];
    float g_norm;
    float temp_when_cali;
    uint8_t use_offset;
    uint8_t initialized;
} bmi088_state_t;

static bmi088_state_t s_bmi088;
static uint8_t s_bmi088_spi_error;

/* ---------------- BSP/OSAL 适配（原 BMI088Middleware） ---------------- */

static void Bmi088_CsSet(bsp_gpio_id_e id, bsp_gpio_level_e level)
{
    (void)Bsp_Gpio_Write(id, level);
}

static uint8_t Bmi088_SpiRwByte(uint8_t tx_data)
{
    uint8_t rx_data = 0xFFu;

    if (Bsp_Spi_Transfer(BSP_SPI_CH_IMU, &tx_data, &rx_data, 1u) != BSP_OK) {
        s_bmi088_spi_error = 1u;
    }
    return rx_data;
}

static void Bmi088_WriteSingleReg(uint8_t reg, uint8_t data)
{
    (void)Bmi088_SpiRwByte(reg);
    (void)Bmi088_SpiRwByte(data);
}

static uint8_t Bmi088_ReadSingleReg(uint8_t reg)
{
    (void)Bmi088_SpiRwByte((uint8_t)(reg | BMI088_SPI_READ_FLAG));
    return Bmi088_SpiRwByte(BMI088_SPI_DUMMY_BYTE);
}

static void Bmi088_ReadMultiReg(uint8_t reg, uint8_t *buf, uint8_t len)
{
    (void)Bmi088_SpiRwByte((uint8_t)(reg | BMI088_SPI_READ_FLAG));
    while (len != 0u) {
        *buf = Bmi088_SpiRwByte(BMI088_SPI_DUMMY_BYTE);
        buf++;
        len--;
    }
}

static void Bmi088_AccelWriteReg(uint8_t reg, uint8_t data)
{
    Bmi088_CsSet(BSP_GPIO_ID_ACC_CS, BSP_GPIO_LEVEL_LOW);
    Bmi088_WriteSingleReg(reg, data);
    Bmi088_CsSet(BSP_GPIO_ID_ACC_CS, BSP_GPIO_LEVEL_HIGH);
}

static uint8_t Bmi088_AccelReadReg(uint8_t reg)
{
    uint8_t data;

    Bmi088_CsSet(BSP_GPIO_ID_ACC_CS, BSP_GPIO_LEVEL_LOW);
    data = Bmi088_ReadSingleReg(reg);
    Bmi088_CsSet(BSP_GPIO_ID_ACC_CS, BSP_GPIO_LEVEL_HIGH);
    return data;
}

static void Bmi088_AccelReadMulti(uint8_t reg, uint8_t *buf, uint8_t len)
{
    Bmi088_CsSet(BSP_GPIO_ID_ACC_CS, BSP_GPIO_LEVEL_LOW);
    Bmi088_ReadMultiReg(reg, buf, len);
    Bmi088_CsSet(BSP_GPIO_ID_ACC_CS, BSP_GPIO_LEVEL_HIGH);
}

static void Bmi088_GyroWriteReg(uint8_t reg, uint8_t data)
{
    Bmi088_CsSet(BSP_GPIO_ID_GYRO_CS, BSP_GPIO_LEVEL_LOW);
    Bmi088_WriteSingleReg(reg, data);
    Bmi088_CsSet(BSP_GPIO_ID_GYRO_CS, BSP_GPIO_LEVEL_HIGH);
}

static uint8_t Bmi088_GyroReadReg(uint8_t reg)
{
    uint8_t data;

    Bmi088_CsSet(BSP_GPIO_ID_GYRO_CS, BSP_GPIO_LEVEL_LOW);
    data = Bmi088_ReadSingleReg(reg);
    Bmi088_CsSet(BSP_GPIO_ID_GYRO_CS, BSP_GPIO_LEVEL_HIGH);
    return data;
}

static void Bmi088_GyroReadMulti(uint8_t reg, uint8_t *buf, uint8_t len)
{
    Bmi088_CsSet(BSP_GPIO_ID_GYRO_CS, BSP_GPIO_LEVEL_LOW);
    Bmi088_ReadMultiReg(reg, buf, len);
    Bmi088_CsSet(BSP_GPIO_ID_GYRO_CS, BSP_GPIO_LEVEL_HIGH);
}

/* ---------------- 寄存器配置表 ---------------- */

#define BMI088_ACCEL_CFG_NUM        (6u)
#define BMI088_GYRO_CFG_NUM         (6u)

typedef struct {
    uint8_t reg;
    uint8_t value;
    uint8_t err_bit;
} bmi088_reg_cfg_t;

static const bmi088_reg_cfg_t s_bmi088_accel_cfg[BMI088_ACCEL_CFG_NUM] = {
    { BMI088_ACC_PWR_CTRL, BMI088_ACC_ENABLE_ACC_ON, 0x01u },
    { BMI088_ACC_PWR_CONF, BMI088_ACC_PWR_ACTIVE_MODE, 0x02u },
    { BMI088_ACC_CONF, BMI088_ACC_NORMAL | BMI088_ACC_800_HZ | BMI088_ACC_CONF_MUST_Set, 0x03u },
    { BMI088_ACC_RANGE, BMI088_ACC_RANGE_6G, 0x05u },
    { BMI088_INT1_IO_CTRL, BMI088_ACC_INT1_IO_ENABLE | BMI088_ACC_INT1_GPIO_PP | BMI088_ACC_INT1_GPIO_LOW, 0x06u },
    { BMI088_INT_MAP_DATA, BMI088_ACC_INT1_DRDY_INTERRUPT, 0x07u }
};

static const bmi088_reg_cfg_t s_bmi088_gyro_cfg[BMI088_GYRO_CFG_NUM] = {
    { BMI088_GYRO_RANGE, BMI088_GYRO_2000, 0x08u },
    { BMI088_GYRO_BANDWIDTH, BMI088_GYRO_2000_230_HZ | BMI088_GYRO_BANDWIDTH_MUST_Set, 0x09u },
    { BMI088_GYRO_LPM1, BMI088_GYRO_NORMAL_MODE, 0x0Au },
    { BMI088_GYRO_CTRL, BMI088_DRDY_ON, 0x0Bu },
    { BMI088_GYRO_INT3_INT4_IO_CONF, BMI088_GYRO_INT3_GPIO_PP | BMI088_GYRO_INT3_GPIO_LOW, 0x0Cu },
    { BMI088_GYRO_INT3_INT4_IO_MAP, BMI088_GYRO_DRDY_IO_INT3, 0x0Du }
};

static uint8_t Bmi088_InitAccel(void)
{
    uint8_t i;
    uint8_t err = 0u;

    (void)Bmi088_AccelReadReg(BMI088_ACC_CHIP_ID);
    (void)Osal_Time_DelayMs(IMU_REG_WRITE_DELAY_MS);
    (void)Bmi088_AccelReadReg(BMI088_ACC_CHIP_ID);
    (void)Osal_Time_DelayMs(IMU_REG_WRITE_DELAY_MS);

    Bmi088_AccelWriteReg(BMI088_ACC_SOFTRESET, BMI088_ACC_SOFTRESET_VALUE);
    (void)Osal_Time_DelayMs(IMU_RESET_DELAY_MS);

    if (Bmi088_AccelReadReg(BMI088_ACC_CHIP_ID) != BMI088_ACC_CHIP_ID_VALUE) {
        return BMI088_ERR_NO_SENSOR;
    }
    (void)Osal_Time_DelayMs(IMU_REG_WRITE_DELAY_MS);

    for (i = 0u; i < BMI088_ACCEL_CFG_NUM; i++) {
        Bmi088_AccelWriteReg(s_bmi088_accel_cfg[i].reg, s_bmi088_accel_cfg[i].value);
        (void)Osal_Time_DelayMs(IMU_REG_WRITE_DELAY_MS);
        if (Bmi088_AccelReadReg(s_bmi088_accel_cfg[i].reg) != s_bmi088_accel_cfg[i].value) {
            err |= s_bmi088_accel_cfg[i].err_bit;
        }
        (void)Osal_Time_DelayMs(IMU_REG_WRITE_DELAY_MS);
    }
    return (err == 0u) ? BMI088_OK : BMI088_ERR_CONFIG;
}

static uint8_t Bmi088_InitGyro(void)
{
    uint8_t i;
    uint8_t err = 0u;

    (void)Bmi088_GyroReadReg(BMI088_GYRO_CHIP_ID);
    (void)Osal_Time_DelayMs(IMU_REG_WRITE_DELAY_MS);
    (void)Bmi088_GyroReadReg(BMI088_GYRO_CHIP_ID);
    (void)Osal_Time_DelayMs(IMU_REG_WRITE_DELAY_MS);

    Bmi088_GyroWriteReg(BMI088_GYRO_SOFTRESET, BMI088_GYRO_SOFTRESET_VALUE);
    (void)Osal_Time_DelayMs(IMU_RESET_DELAY_MS);

    if (Bmi088_GyroReadReg(BMI088_GYRO_CHIP_ID) != BMI088_GYRO_CHIP_ID_VALUE) {
        return BMI088_ERR_NO_SENSOR;
    }
    (void)Osal_Time_DelayMs(IMU_REG_WRITE_DELAY_MS);

    for (i = 0u; i < BMI088_GYRO_CFG_NUM; i++) {
        Bmi088_GyroWriteReg(s_bmi088_gyro_cfg[i].reg, s_bmi088_gyro_cfg[i].value);
        (void)Osal_Time_DelayMs(IMU_REG_WRITE_DELAY_MS);
        if (Bmi088_GyroReadReg(s_bmi088_gyro_cfg[i].reg) != s_bmi088_gyro_cfg[i].value) {
            err |= s_bmi088_gyro_cfg[i].err_bit;
        }
        (void)Osal_Time_DelayMs(IMU_REG_WRITE_DELAY_MS);
    }
    return (err == 0u) ? BMI088_OK : BMI088_ERR_CONFIG;
}

/* ---------------- 标定（原 Calibrate_MPU_Offset） ---------------- */

static void Bmi088_ApplyDefaultOffsets(void)
{
    s_bmi088.gyro_offset[0] = IMU_GYRO_OFFSET_X;
    s_bmi088.gyro_offset[1] = IMU_GYRO_OFFSET_Y;
    s_bmi088.gyro_offset[2] = IMU_GYRO_OFFSET_Z;
    s_bmi088.accel_offset[0] = IMU_ACCEL_OFFSET_X;
    s_bmi088.accel_offset[1] = IMU_ACCEL_OFFSET_Y;
    s_bmi088.accel_offset[2] = IMU_ACCEL_OFFSET_Z;
    s_bmi088.g_norm = IMU_GNORM_DEFAULT;
    s_bmi088.temp_when_cali = IMU_CALI_TEMP_CALI;
    s_bmi088.accel_scale = IMU_GRAVITY_M_S2 / s_bmi088.g_norm;
}

static void Bmi088_CalibrateOffsets(void)
{
    uint8_t buf[8];
    int16_t raw_temp;
    float gyro_sample[3], gyro_max[3], gyro_min[3];
    float g_norm_temp, g_norm_max, g_norm_min;
    float gyro_diff[3] = { 0.0f, 0.0f, 0.0f };
    float g_norm_diff = 0.0f;
    uint64_t start_us;
    uint16_t i;
    uint8_t j;

    start_us = Bsp_Time_GetUs64();
    do {
        if ((Bsp_Time_GetUs64() - start_us) > IMU_CALI_TIMEOUT_US) {
            Bmi088_ApplyDefaultOffsets();
            return;
        }

        Bsp_Time_DelayUs(IMU_CALI_SETTLE_DELAY_US);
        s_bmi088.g_norm = 0.0f;
        for (j = 0u; j < 3u; j++) {
            s_bmi088.gyro_offset[j] = 0.0f;
        }

        for (i = 0u; i < IMU_CALI_SAMPLE_COUNT; i++) {
            Bmi088_AccelReadMulti(BMI088_ACCEL_XOUT_L, buf, BMI088_READ_LEN_ACCEL);
            raw_temp = (int16_t)((uint16_t)buf[1] << 8) | buf[0];
            s_bmi088.accel_offset[0] = (float)raw_temp * IMU_ACC_SEN_6G;
            raw_temp = (int16_t)((uint16_t)buf[3] << 8) | buf[2];
            s_bmi088.accel_offset[1] = (float)raw_temp * IMU_ACC_SEN_6G;
            raw_temp = (int16_t)((uint16_t)buf[5] << 8) | buf[4];
            s_bmi088.accel_offset[2] = (float)raw_temp * IMU_ACC_SEN_6G;
            g_norm_temp = sqrtf(s_bmi088.accel_offset[0] * s_bmi088.accel_offset[0] +
                                s_bmi088.accel_offset[1] * s_bmi088.accel_offset[1] +
                                s_bmi088.accel_offset[2] * s_bmi088.accel_offset[2]);
            s_bmi088.g_norm += g_norm_temp;

            Bmi088_GyroReadMulti(BMI088_GYRO_CHIP_ID, buf, BMI088_READ_LEN_GYRO);
            if (buf[0] == BMI088_GYRO_CHIP_ID_VALUE) {
                raw_temp = (int16_t)((uint16_t)buf[3] << 8) | buf[2];
                gyro_sample[0] = (float)raw_temp * IMU_GYRO_SEN_2000;
                raw_temp = (int16_t)((uint16_t)buf[5] << 8) | buf[4];
                gyro_sample[1] = (float)raw_temp * IMU_GYRO_SEN_2000;
                raw_temp = (int16_t)((uint16_t)buf[7] << 8) | buf[6];
                gyro_sample[2] = (float)raw_temp * IMU_GYRO_SEN_2000;
                for (j = 0u; j < 3u; j++) {
                    s_bmi088.gyro_offset[j] += gyro_sample[j];
                }
            } else {
                /* 陀螺仪 ID 异常时不会更新零偏，按超时路径处理 */
                break;
            }

            if (i == 0u) {
                g_norm_max = g_norm_temp;
                g_norm_min = g_norm_temp;
                for (j = 0u; j < 3u; j++) {
                    gyro_max[j] = gyro_sample[j];
                    gyro_min[j] = gyro_sample[j];
                }
            } else {
                if (g_norm_temp > g_norm_max) { g_norm_max = g_norm_temp; }
                if (g_norm_temp < g_norm_min) { g_norm_min = g_norm_temp; }
                for (j = 0u; j < 3u; j++) {
                    if (gyro_sample[j] > gyro_max[j]) { gyro_max[j] = gyro_sample[j]; }
                    if (gyro_sample[j] < gyro_min[j]) { gyro_min[j] = gyro_sample[j]; }
                }
            }

            g_norm_diff = g_norm_max - g_norm_min;
            for (j = 0u; j < 3u; j++) {
                gyro_diff[j] = fabsf(gyro_max[j] - gyro_min[j]);
            }
            if ((g_norm_diff > IMU_CALI_GNORM_JITTER_MAX) ||
                (gyro_diff[0] > IMU_CALI_GYRO_JITTER_MAX) ||
                (gyro_diff[1] > IMU_CALI_GYRO_JITTER_MAX) ||
                (gyro_diff[2] > IMU_CALI_GYRO_JITTER_MAX)) {
                break;
            }
            Bsp_Time_DelayUs(IMU_CALI_SETTLE_DELAY_US);
        }

        s_bmi088.g_norm /= (float)IMU_CALI_SAMPLE_COUNT;
        for (j = 0u; j < 3u; j++) {
            s_bmi088.gyro_offset[j] /= (float)IMU_CALI_SAMPLE_COUNT;
        }

        Bmi088_AccelReadMulti(BMI088_TEMP_M, buf, BMI088_READ_LEN_TEMP);
        raw_temp = (int16_t)(((uint16_t)buf[0] << 3) | ((uint16_t)buf[1] >> 5));
        if (raw_temp > BMI088_TEMP_SIGN_THRESHOLD) {
            raw_temp -= (int16_t)(1u << BMI088_TEMP_SIGN_BITS);
        }
        s_bmi088.temp_when_cali = (float)raw_temp * IMU_TEMP_FACTOR + IMU_TEMP_OFFSET;
    } while ((g_norm_diff > IMU_CALI_GNORM_JITTER_MAX) ||
             (fabsf(s_bmi088.g_norm - IMU_CALI_GNORM_TARGET) > IMU_CALI_GNORM_JITTER_MAX) ||
             (gyro_diff[0] > IMU_CALI_GYRO_JITTER_MAX) ||
             (gyro_diff[1] > IMU_CALI_GYRO_JITTER_MAX) ||
             (gyro_diff[2] > IMU_CALI_GYRO_JITTER_MAX) ||
             (fabsf(s_bmi088.gyro_offset[0]) > IMU_CALI_GYRO_BIAS_MAX) ||
             (fabsf(s_bmi088.gyro_offset[1]) > IMU_CALI_GYRO_BIAS_MAX) ||
             (fabsf(s_bmi088.gyro_offset[2]) > IMU_CALI_GYRO_BIAS_MAX));

    s_bmi088.accel_scale = IMU_GRAVITY_M_S2 / s_bmi088.g_norm;
    for (i = 0u; i < IMU_CALI_SAMPLE_COUNT; i++) {
        Bmi088_AccelReadMulti(BMI088_ACCEL_XOUT_L, buf, BMI088_READ_LEN_ACCEL);
        raw_temp = (int16_t)((uint16_t)buf[1] << 8) | buf[0];
        s_bmi088.accel_offset[0] = s_bmi088.accel_offset[0] * 0.8f +
                                   (float)raw_temp * IMU_ACC_SEN_6G * s_bmi088.accel_scale * 0.2f;
        raw_temp = (int16_t)((uint16_t)buf[3] << 8) | buf[2];
        s_bmi088.accel_offset[1] = s_bmi088.accel_offset[1] * 0.8f +
                                   (float)raw_temp * IMU_ACC_SEN_6G * s_bmi088.accel_scale * 0.2f;
        raw_temp = (int16_t)((uint16_t)buf[5] << 8) | buf[4];
        s_bmi088.accel_offset[2] = s_bmi088.accel_offset[2] * 0.8f +
                                   (float)raw_temp * IMU_ACC_SEN_6G * s_bmi088.accel_scale * 0.2f;
        Bsp_Time_DelayUs(IMU_CALI_SETTLE_DELAY_US);
    }
}

/* ---------------- 对外接口 ---------------- */

bmi088_status_e Bmi088_Init(uint8_t use_offset)
{
    uint8_t status;

    if (s_bmi088.initialized != 0u) {
        return BMI088_OK;
    }
    if ((Bsp_Spi_Init(BSP_SPI_CH_IMU) != BSP_OK) ||
        (Bsp_Gpio_Init() != BSP_OK)) {
        return BMI088_ERR_SPI;
    }

    s_bmi088_spi_error = 0u;
    status = Bmi088_InitAccel();
    if (status == BMI088_OK) {
        status = Bmi088_InitGyro();
    }
    if ((status != BMI088_OK) || (s_bmi088_spi_error != 0u)) {
        return (status != BMI088_OK) ? (bmi088_status_e)status : BMI088_ERR_SPI;
    }

    s_bmi088.use_offset = (use_offset != 0u) ? 1u : 0u;
    if (s_bmi088.use_offset != 0u) {
        Bmi088_CalibrateOffsets();
    } else {
        Bmi088_ApplyDefaultOffsets();
    }

    if (s_bmi088_spi_error != 0u) {
        return BMI088_ERR_SPI;
    }
    s_bmi088.initialized = 1u;
    return BMI088_OK;
}

bmi088_status_e Bmi088_Read(bmi088_data_t *out)
{
    uint8_t buf[8];
    int16_t raw_temp;
    uint8_t i;

    if (out == NULL) {
        return BMI088_ERR_SPI;
    }
    memset(out, 0, sizeof(*out));
    if (s_bmi088.initialized == 0u) {
        return BMI088_ERR_SPI;
    }

    s_bmi088_spi_error = 0u;
    Bmi088_AccelReadMulti(BMI088_ACCEL_XOUT_L, buf, BMI088_READ_LEN_ACCEL);
    for (i = 0u; i < 3u; i++) {
        raw_temp = (int16_t)((uint16_t)buf[(uint8_t)(i * 2u + 1u)] << 8) |
                   buf[i * 2u];
        out->accel[i] = (float)raw_temp * IMU_ACC_SEN_6G * s_bmi088.accel_scale;
        if (s_bmi088.use_offset != 0u) {
            /* Z 轴偏置包含重力分量，按原实现不扣除 */
            if (i < 2u) {
                out->accel[i] -= s_bmi088.accel_offset[i];
            }
        }
    }

    Bmi088_GyroReadMulti(BMI088_GYRO_CHIP_ID, buf, BMI088_READ_LEN_GYRO);
    if (buf[0] == BMI088_GYRO_CHIP_ID_VALUE) {
        for (i = 0u; i < 3u; i++) {
            raw_temp = (int16_t)((uint16_t)buf[(uint8_t)(i * 2u + 3u)] << 8) |
                       buf[i * 2u + 2u];
            out->gyro[i] = (float)raw_temp * IMU_GYRO_SEN_2000;
            if (s_bmi088.use_offset != 0u) {
                out->gyro[i] -= s_bmi088.gyro_offset[i];
            }
        }
    } else {
        return BMI088_ERR_NO_SENSOR;
    }

    Bmi088_AccelReadMulti(BMI088_TEMP_M, buf, BMI088_READ_LEN_TEMP);
    raw_temp = (int16_t)(((uint16_t)buf[0] << 3) | ((uint16_t)buf[1] >> 5));
    if (raw_temp > BMI088_TEMP_SIGN_THRESHOLD) {
        raw_temp -= (int16_t)(1u << BMI088_TEMP_SIGN_BITS);
    }
    out->temperature = (float)raw_temp * IMU_TEMP_FACTOR + IMU_TEMP_OFFSET;

    return (s_bmi088_spi_error != 0u) ? BMI088_ERR_SPI : BMI088_OK;
}
