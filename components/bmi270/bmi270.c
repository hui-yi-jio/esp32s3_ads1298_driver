#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "driver/i2c_master.h"
#include "bmi270.h"
#include "bmi270_config_file.h"

/* ---------------- 硬件参数（可编译时覆盖） ---------------- */
#define BMI270_I2C_SDA_GPIO   GPIO_NUM_2
#define BMI270_I2C_SCL_GPIO   GPIO_NUM_1
#define BMI270_I2C_ADDR       0x68
/* BMI270 支持 I2C fast-mode plus（最高	1 MHz），400 kHz 为稳妥默认值 */
#define BMI270_I2C_FREQ_HZ    1000000
#define BMI270_CHIP_ID          0x24
#define BMI270_I2C_TIMEOUT_MS   100
#define BMI270_CONFIG_CHUNK     32     /* 配置固件单次写入最大字节数 */
#define BMI270_SOFT_RESET_CMD   0xB6
#define BMI270_CONFIG_LOAD_OK   0x01   /* INTERNAL_STATUS[3:0] 初始化成功 */

#define BMI270_REG_CHIP_ID         0x00
#define BMI270_REG_ERR             0x02
#define BMI270_REG_STATUS          0x03
#define BMI270_REG_ACC_X_LSB       0x0C
#define BMI270_REG_GYR_X_LSB       0x12
#define BMI270_REG_EVENT           0x1B
#define BMI270_REG_INTERNAL_STATUS 0x21
#define BMI270_REG_TEMPERATURE_0   0x22
#define BMI270_REG_ACC_CONF        0x40
#define BMI270_REG_ACC_RANGE       0x41
#define BMI270_REG_GYR_CONF        0x42
#define BMI270_REG_GYR_RANGE       0x43
#define BMI270_REG_INIT_CTRL       0x59
#define BMI270_REG_INIT_ADDR_0     0x5B
#define BMI270_REG_INIT_ADDR_1     0x5C
#define BMI270_REG_INIT_DATA       0x5E
#define BMI270_REG_PWR_CONF        0x7C
#define BMI270_REG_PWR_CTRL        0x7D
#define BMI270_REG_CMD             0x7E

#define BMI270_DEFAULT_ACC_ODR    0x08  /* 100 Hz  (ACC_CONF[3:0]) */
#define BMI270_DEFAULT_ACC_RANGE  0x01  /* ±4 g    (ACC_RANGE[1:0]) */
#define BMI270_DEFAULT_ACC_BWP    0x02  /* normal  (ACC_CONF[6:4]) */
#define BMI270_DEFAULT_GYR_ODR    0x08  /* 100 Hz  (GYR_CONF[3:0]) */
#define BMI270_DEFAULT_GYR_RANGE  0x01  /* ±1000 dps (GYR_RANGE[2:0]) */
#define BMI270_DEFAULT_GYR_BWP    0x02  /* normal  (GYR_CONF[5:4]) */

static i2c_master_bus_handle_t s_bus = NULL;
static i2c_master_dev_handle_t s_dev = NULL;

/* 原始值 -> 物理量换算系数（由默认量程决定） */
static float s_acc_lsb_per_g = 8192.0f;     /* ±4 g  */
static float s_gyr_lsb_per_dps = 32.768f;   /* ±1000 dps */

static void reg_write(uint8_t reg, const uint8_t *data, size_t len)
{
    uint8_t buf[1 + BMI270_CONFIG_CHUNK];
    buf[0] = reg;
    memcpy(&buf[1], data, len);
    i2c_master_transmit(s_dev, buf, len + 1, BMI270_I2C_TIMEOUT_MS);
}

static void reg_write_u8(uint8_t reg, uint8_t value)
{
    reg_write(reg, &value, 1);
}

static void reg_read(uint8_t reg, uint8_t *data, size_t len)
{
    i2c_master_transmit_receive(s_dev, &reg, 1, data, len, BMI270_I2C_TIMEOUT_MS);
}

static void reg_read_u8(uint8_t reg, uint8_t *value)
{
    reg_read(reg, value, 1);
}

static int16_t le16(const uint8_t *p)
{
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static void bmi270_i2c_init(void)
{
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = BMI270_I2C_SDA_GPIO,
        .scl_io_num = BMI270_I2C_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    i2c_new_master_bus(&bus_cfg, &s_bus);
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = BMI270_I2C_ADDR,
        .scl_speed_hz = BMI270_I2C_FREQ_HZ,
    };
    i2c_master_bus_add_device(s_bus, &dev_cfg, &s_dev);
}

static void bmi270_probe_chip(void)
{
    uint8_t chip_id = 0;
    for (int attempt = 0; attempt < 10; attempt++) {
        reg_read_u8(BMI270_REG_CHIP_ID, &chip_id);
        esp_rom_delay_us(5000);
    }
}

static void bmi270_load_config_file(void)
{
    reg_write_u8(BMI270_REG_PWR_CONF, 0x00);
    esp_rom_delay_us(450);
    reg_write_u8(BMI270_REG_INIT_CTRL, 0x00);
    for (size_t offset = 0; offset < sizeof(bmi270_config_file); offset += BMI270_CONFIG_CHUNK) {
        uint16_t word_addr = (uint16_t)(offset / 2);
        uint8_t addr_bytes[2] = {
            (uint8_t)(word_addr & 0x0F),
            (uint8_t)(word_addr >> 4),
        };
        reg_write(BMI270_REG_INIT_ADDR_0, addr_bytes, sizeof(addr_bytes));
        reg_write(BMI270_REG_INIT_DATA, &bmi270_config_file[offset], BMI270_CONFIG_CHUNK);
    }
    reg_write_u8(BMI270_REG_INIT_CTRL, 0x01);
    /* 轮询 INTERNAL_STATUS，直到 message = 0x01 (init_ok)，最长约 300 ms */
    uint8_t status = 0;
    for (int attempt = 0; attempt < 15; attempt++) {
        vTaskDelay(pdMS_TO_TICKS(20));
        reg_read_u8(BMI270_REG_INTERNAL_STATUS, &status);
    }
}

void bmi270_init(void)
{
    bmi270_i2c_init();
    vTaskDelay(pdMS_TO_TICKS(10));
    bmi270_probe_chip();
    reg_write_u8(BMI270_REG_CMD, BMI270_SOFT_RESET_CMD);
    esp_rom_delay_us(2000);
    bmi270_load_config_file();
    /*
     * 加速度计配置（ACC_CONF 0x40 / ACC_RANGE 0x41 连续写）：
     *   bit7    acc_filter_perf = 1 (高性能滤波模式)
     *   [6:4]   acc_bwp
     *   [3:0]   acc_odr
     */
    uint8_t acc_regs[2] = {
        (uint8_t)(0x80 | (BMI270_DEFAULT_ACC_BWP << 4) | (BMI270_DEFAULT_ACC_ODR & 0x0F)),
        (uint8_t)(BMI270_DEFAULT_ACC_RANGE & 0x03),
    };
    reg_write(BMI270_REG_ACC_CONF, acc_regs, sizeof(acc_regs));
    /*
     * 陀螺仪配置（GYR_CONF 0x42 / GYR_RANGE 0x43 连续写）：
     *   bit7    gyr_filter_perf = 1 (高性能滤波模式)
     *   bit6    gyr_noise_perf  = 1 (低噪声)
     *   [5:4]   gyr_bwp
     *   [3:0]   gyr_odr
     *   GYR_RANGE[2:0] = gyr_range，bit3 (ois_range) = 0
     */
    uint8_t gyr_regs[2] = {
        (uint8_t)(0x80 | 0x40 | (BMI270_DEFAULT_GYR_BWP << 4) | (BMI270_DEFAULT_GYR_ODR & 0x0F)),
        (uint8_t)(BMI270_DEFAULT_GYR_RANGE & 0x07),
    };
    reg_write(BMI270_REG_GYR_CONF, gyr_regs, sizeof(gyr_regs));
    /*
     * 检查传感器是否接受了上述配置：EVENT[4:2] error_code
     *   0 = 无错误, 1 = ACC_CONF 非法, 2 = GYR_CONF 非法, 3 = 两者均非法
     */
    vTaskDelay(pdMS_TO_TICKS(5));
    uint8_t event = 0;
    reg_read_u8(BMI270_REG_EVENT, &event);
    reg_write_u8(BMI270_REG_PWR_CTRL, 0x04 | 0x02 | 0x08);
    vTaskDelay(pdMS_TO_TICKS(50));
    s_acc_lsb_per_g = 32768.0f / (float)(2u << BMI270_DEFAULT_ACC_RANGE);
    s_gyr_lsb_per_dps = 32768.0f / (2000.0f / (float)(1u << BMI270_DEFAULT_GYR_RANGE));
}

void bmi270_read(float *data)
{
    /* 0x0C~0x11 加速度计 X/Y/Z，0x12~0x17 陀螺仪 X/Y/Z，小端 */
    uint8_t buf[12];
    reg_read(BMI270_REG_ACC_X_LSB, buf, sizeof(buf));
    data[0] = (float)le16(&buf[0]) / s_acc_lsb_per_g;
    data[1] = (float)le16(&buf[2]) / s_acc_lsb_per_g;
    data[2] = (float)le16(&buf[4]) / s_acc_lsb_per_g;
    data[3] = (float)le16(&buf[6]) / s_gyr_lsb_per_dps;
    data[4] = (float)le16(&buf[8]) / s_gyr_lsb_per_dps;
    data[5] = (float)le16(&buf[10]) / s_gyr_lsb_per_dps;
}

void bmi270_read_temperature(float *temp_c)
{
    uint8_t buf[2];
    reg_read(BMI270_REG_TEMPERATURE_0, buf, sizeof(buf));
    /* 0x0000 = 23 °C，分辨率 1/512 °C/LSB（有符号，0x8000 为无效值） */
    int16_t raw = le16(buf);
    *temp_c = (float)raw / 512.0f + 23.0f;
}

void bmi270_read_chip_id(uint8_t *chip_id)
{
    reg_read_u8(BMI270_REG_CHIP_ID, chip_id);
}
