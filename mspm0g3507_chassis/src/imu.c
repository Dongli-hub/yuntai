#include "imu.h"
#include "board.h"

#include <math.h>

#define MPU_REG_SMPLRT_DIV       0x19u
#define MPU_REG_CONFIG           0x1Au
#define MPU_REG_GYRO_CONFIG      0x1Bu
#define MPU_REG_INT_ENABLE       0x38u
#define MPU_REG_GYRO_ZOUT_H      0x47u
#define MPU_REG_PWR_MGMT_1       0x6Bu
#define MPU_REG_WHO_AM_I         0x75u

#define MPU_PWR_MGMT_1_RESET     0x80u
#define MPU_PWR_MGMT_1_WAKE      0x01u
#define MPU_SMPLRT_DIV_VAL       0x04u
#define MPU_CONFIG_VAL           0x03u
#define MPU_GYRO_CONFIG_VAL      0x10u
#define MPU_GYRO_LSB_PER_DPS     32.8f
#define MPU_WHO_AM_I_EXPECTED    0x68u

#define IMU_DT_SEC               0.005f
#define IMU_GYRO_LPF_ALPHA       0.50f
#define IMU_ERR_LIMIT            5u

#define IMU_SCL_PIN              GPIO_IMU_IMU_SCL_PIN
#define IMU_SDA_PIN              GPIO_IMU_IMU_SDA_PIN

static uint8_t g_mpu_addr;
static uint8_t g_who_am_i;
static uint8_t g_online;
static uint8_t g_error_streak;
static uint16_t g_error_total;
static float g_gyro_bias;
static float g_gyro_lp;
static float g_yaw_deg;
static float g_gyro_raw_dps;

static void imu_delay(void)
{
    /* About 200 kHz SCL after the input/output reconfiguration overhead. */
    delay_cycles(64u);
}

static void imu_pin_release(uint32_t pin, uint32_t iomux)
{
    DL_GPIO_disableOutput(GPIOB, pin);
    DL_GPIO_setPins(GPIOB, pin);
    DL_GPIO_initDigitalInputFeatures(
        iomux, DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_UP,
        DL_GPIO_HYSTERESIS_ENABLE, DL_GPIO_WAKEUP_DISABLE);
}

static void imu_pin_low(uint32_t pin, uint32_t iomux)
{
    DL_GPIO_clearPins(GPIOB, pin);
    DL_GPIO_initDigitalOutput(iomux);
    DL_GPIO_enableOutput(GPIOB, pin);
}

static uint8_t imu_pin_read(uint32_t pin)
{
    return (DL_GPIO_readPins(GPIOB, pin) != 0u) ? 1u : 0u;
}

static void scl_high(void) {
    imu_pin_release(IMU_SCL_PIN, GPIO_IMU_IMU_SCL_IOMUX);
}
static void scl_low(void) {
    imu_pin_low(IMU_SCL_PIN, GPIO_IMU_IMU_SCL_IOMUX);
}
static void sda_high(void) {
    imu_pin_release(IMU_SDA_PIN, GPIO_IMU_IMU_SDA_IOMUX);
}
static void sda_low(void) {
    imu_pin_low(IMU_SDA_PIN, GPIO_IMU_IMU_SDA_IOMUX);
}
static uint8_t scl_level(void) { return imu_pin_read(IMU_SCL_PIN); }
static uint8_t sda_level(void) { return imu_pin_read(IMU_SDA_PIN); }

static uint8_t i2c_scl_high(void)
{
    uint16_t timeout = 0u;

    scl_high();
    while ((scl_level() == 0u) && (timeout < 500u)) {
        timeout++;
    }
    imu_delay();
    return (timeout < 500u) ? 1u : 0u;
}

static void i2c_start(void)
{
    sda_high();
    (void)i2c_scl_high();
    imu_delay();
    sda_low();
    imu_delay();
    scl_low();
    imu_delay();
}

static void i2c_stop(void)
{
    sda_low();
    imu_delay();
    (void)i2c_scl_high();
    imu_delay();
    sda_high();
    imu_delay();
}

static uint8_t i2c_write_byte(uint8_t value)
{
    uint8_t bit;
    uint8_t ack;

    for (bit = 0u; bit < 8u; bit++) {
        if ((value & 0x80u) != 0u) {
            sda_high();
        } else {
            sda_low();
        }
        value <<= 1;
        imu_delay();
        if (i2c_scl_high() == 0u) {
            return 0u;
        }
        scl_low();
        imu_delay();
    }
    sda_high();
    imu_delay();
    if (i2c_scl_high() == 0u) {
        return 0u;
    }
    ack = (sda_level() == 0u) ? 1u : 0u;
    scl_low();
    imu_delay();
    return ack;
}

static uint8_t i2c_read_byte(uint8_t ack)
{
    uint8_t bit;
    uint8_t value = 0u;

    sda_high();
    for (bit = 0u; bit < 8u; bit++) {
        value <<= 1;
        imu_delay();
        if (i2c_scl_high() == 0u) {
            return 0u;
        }
        if (sda_level() != 0u) {
            value |= 1u;
        }
        scl_low();
        imu_delay();
    }
    if (ack != 0u) {
        sda_low();
    } else {
        sda_high();
    }
    imu_delay();
    (void)i2c_scl_high();
    scl_low();
    imu_delay();
    sda_high();
    return value;
}

static void i2c_bus_recover(void)
{
    uint8_t i;

    sda_high();
    for (i = 0u; i < 9u; i++) {
        scl_low();
        imu_delay();
        scl_high();
        imu_delay();
    }
    i2c_stop();
}

static uint8_t mpu_write_reg(uint8_t reg, uint8_t value)
{
    uint8_t ok = 0u;

    i2c_start();
    if ((i2c_write_byte((uint8_t)(g_mpu_addr << 1)) != 0u) &&
        (i2c_write_byte(reg) != 0u) &&
        (i2c_write_byte(value) != 0u)) {
        ok = 1u;
    }
    i2c_stop();
    return ok;
}

static uint8_t mpu_read_regs(uint8_t reg, uint8_t *buffer, uint8_t length)
{
    uint8_t i;
    uint8_t ok = 0u;

    if ((buffer == NULL) || (length == 0u)) {
        return 0u;
    }
    i2c_start();
    if ((i2c_write_byte((uint8_t)(g_mpu_addr << 1)) != 0u) &&
        (i2c_write_byte(reg) != 0u)) {
        i2c_start();
        if (i2c_write_byte((uint8_t)(
                ((uint16_t)g_mpu_addr << 1) | 1u)) != 0u) {
            for (i = 0u; i < length; i++) {
                buffer[i] = i2c_read_byte((uint8_t)((i + 1u) < length));
            }
            ok = 1u;
        }
    }
    i2c_stop();
    return ok;
}

static uint8_t i2c_ack_addr(uint8_t address)
{
    uint8_t ack;

    i2c_start();
    ack = i2c_write_byte((uint8_t)(address << 1));
    i2c_stop();
    return ack;
}

uint8_t IMU_Init(void)
{
    uint8_t candidates[2] = {0x68u, 0x69u};
    uint8_t value = 0u;
    uint8_t i;

    g_online = 0u;
    g_who_am_i = 0u;
    g_mpu_addr = 0u;
    g_error_streak = 0u;
    g_error_total = 0u;
    g_gyro_bias = 0.0f;
    g_gyro_lp = 0.0f;
    g_yaw_deg = 0.0f;

    scl_high();
    sda_high();
    Board_DelayMs(100u);

    for (i = 0u; i < 2u; i++) {
        g_mpu_addr = candidates[i];
        if (mpu_read_regs(MPU_REG_WHO_AM_I, &value, 1u) != 0u) {
            if ((value != 0x00u) && (value != 0xFFu)) {
                g_who_am_i = value;
                break;
            }
        }
        g_mpu_addr = 0u;
    }
    if (g_mpu_addr == 0u) {
        i2c_bus_recover();
        return 0u;
    }

    (void)mpu_write_reg(MPU_REG_PWR_MGMT_1, MPU_PWR_MGMT_1_RESET);
    Board_DelayMs(100u);
    if (mpu_write_reg(MPU_REG_PWR_MGMT_1, MPU_PWR_MGMT_1_WAKE) == 0u) {
        i2c_bus_recover();
        return 0u;
    }
    Board_DelayMs(10u);
    if ((mpu_write_reg(MPU_REG_SMPLRT_DIV, MPU_SMPLRT_DIV_VAL) == 0u) ||
        (mpu_write_reg(MPU_REG_CONFIG, MPU_CONFIG_VAL) == 0u) ||
        (mpu_write_reg(MPU_REG_GYRO_CONFIG, MPU_GYRO_CONFIG_VAL) == 0u)) {
        i2c_bus_recover();
        return 0u;
    }
    (void)mpu_write_reg(MPU_REG_INT_ENABLE, 0x00u);
    Board_DelayMs(50u);
    g_online = 1u;
    return 1u;
}

void IMU_CalibrateGyro(uint16_t samples, uint32_t sample_period_ms)
{
    uint8_t buffer[2];
    int32_t sum = 0;
    uint16_t valid = 0u;
    uint16_t i;

    if (samples == 0u) {
        return;
    }
    for (i = 0u; i < samples; i++) {
        if (mpu_read_regs(MPU_REG_GYRO_ZOUT_H, buffer, 2u) != 0u) {
            sum += (int32_t)(int16_t)(
                ((uint16_t)buffer[0] << 8) | (uint16_t)buffer[1]);
            valid++;
        }
        if (sample_period_ms != 0u) {
            Board_DelayMs(sample_period_ms);
        }
    }
    if (valid != 0u) {
        g_gyro_bias = ((float)sum / (float)valid) / MPU_GYRO_LSB_PER_DPS;
    }
    g_gyro_lp = 0.0f;
    g_yaw_deg = 0.0f;
}

void IMU_Update(void)
{
    uint8_t buffer[2];
    int16_t raw;
    float gyro;

    if (mpu_read_regs(MPU_REG_GYRO_ZOUT_H, buffer, 2u) == 0u) {
        if (g_error_streak < 250u) {
            g_error_streak++;
        }
        if (g_error_total < 0xFFFFu) {
            g_error_total++;
        }
        if (g_error_streak >= IMU_ERR_LIMIT) {
            g_online = 0u;
            if (g_error_streak == IMU_ERR_LIMIT) {
                i2c_bus_recover();
            }
        }
        return;
    }

    g_error_streak = 0u;
    g_online = 1u;
    raw = (int16_t)(((uint16_t)buffer[0] << 8) | (uint16_t)buffer[1]);
    g_gyro_raw_dps = (float)raw / MPU_GYRO_LSB_PER_DPS;
    gyro = (g_gyro_raw_dps - g_gyro_bias) * IMU_GYRO_Z_SIGN;
    g_gyro_lp += (gyro - g_gyro_lp) * IMU_GYRO_LPF_ALPHA;
    g_yaw_deg += g_gyro_lp * IMU_DT_SEC;
}

void IMU_TrimBias(void)
{
    if (fabsf(g_gyro_raw_dps) < 5.0f) {
        g_gyro_bias += (g_gyro_raw_dps - g_gyro_bias) * 0.0005f;
    }
}

float IMU_GetYawDeg(void) { return g_yaw_deg; }
float IMU_GetGyroZDps(void) { return g_gyro_lp; }
void IMU_ResetYaw(void) { g_yaw_deg = 0.0f; }
uint8_t IMU_IsOnline(void) { return g_online; }
uint8_t IMU_GetWhoAmI(void) { return g_who_am_i; }
uint16_t IMU_GetErrorCount(void) { return g_error_total; }
uint8_t IMU_IsExpected(void) {
    return (g_who_am_i == MPU_WHO_AM_I_EXPECTED) ? 1u : 0u;
}
uint8_t IMU_GetAddress(void) { return g_mpu_addr; }

uint8_t IMU_BusCheck(void)
{
    uint8_t result = 0u;

    sda_high();
    scl_high();
    delay_cycles(1000u);
    if (scl_level() != 0u) result |= 0x01u;
    if (sda_level() != 0u) result |= 0x02u;
    return result;
}

uint8_t IMU_ProbeBus(uint8_t *list, uint8_t max_count)
{
    uint8_t address;
    uint8_t count = 0u;

    for (address = 0x08u; address <= 0x77u; address++) {
        if (i2c_ack_addr(address) != 0u) {
            if ((list != NULL) && (count < max_count)) {
                list[count] = address;
            }
            count++;
        }
    }
    return count;
}
