#include <stdio.h>
#include <string.h>
#include "spi.h"
#include "bmi270.h"
#include "wifi.h"
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "esp_rom_sys.h"
#define START  9
#define PMISO  13
#define SCLK   12
#define PMOSI  11
#define DRDY   14 
#define CS     10
#define RESET  21
static spi_device_handle_t spi_handle;
static QueueHandle_t gpio_evt_queue = NULL;

static u8 spi_byte(u8 tx){
	u8 rx = 0;
	spi_transaction_t t ={
		.length = 8,
		.tx_buffer = &tx,
		.rx_buffer = &rx,
	};
	spi_device_polling_transmit(spi_handle, &t);
	return rx;
}
static void IRAM_ATTR gpio_isr_handler(void *arg)
{
    u32 gpio_num = (u32)arg;
    xQueueSendFromISR(gpio_evt_queue, &gpio_num, NULL);
}
void gpio_init(){
	gpio_config_t out_conf = {
		.pin_bit_mask = ((1ULL << CS) | (1ULL << RESET) | (1ULL << START)),
		.mode = GPIO_MODE_OUTPUT,
		.pull_up_en = GPIO_PULLUP_DISABLE,
		.pull_down_en = GPIO_PULLDOWN_DISABLE,
		.intr_type = GPIO_INTR_DISABLE,
	};
	gpio_config(&out_conf);
	gpio_set_level(CS, 1);
	gpio_config_t in_conf = {
		.pin_bit_mask = (1ULL << DRDY),
		.mode = GPIO_MODE_INPUT,
		.pull_up_en = GPIO_PULLUP_ENABLE,
		.pull_down_en = GPIO_PULLDOWN_DISABLE,
		.intr_type = GPIO_INTR_NEGEDGE,
	};
	gpio_config(&in_conf);
	gpio_evt_queue = xQueueCreate(256, sizeof(uint32_t));
	gpio_install_isr_service(0);
	gpio_isr_handler_add(DRDY, gpio_isr_handler, (void*)DRDY);
}

void spi_dma_init() {
	spi_bus_config_t buscfg = {
	    .miso_io_num = PMISO,
	    .mosi_io_num = PMOSI,
	    .sclk_io_num = SCLK,
	    .quadwp_io_num = -1,
	    .quadhd_io_num = -1,
	    .max_transfer_sz = 256,
	};
	spi_bus_initialize(SPI2_HOST, &buscfg, SPI_DMA_DISABLED);
	spi_device_interface_config_t devcfg = {
	    .clock_speed_hz = 4000000,
	    .mode = 1,
	    .spics_io_num = -1,
	    .queue_size = 4,
	};
	spi_bus_add_device(SPI2_HOST, &devcfg, &spi_handle);
}
static i32 sign24(u32 v) {
	if (v & 0x800000u) v |= 0xFF000000u;
	return (i32)v;
}
static void ads1298_read_regs(u8 addr, u8 *out, u8 n)
{
	spi_byte(0x20 | (addr & 0x1F));   /* RREG opcode 1 */
	esp_rom_delay_us(3);
	spi_byte(n - 1);                  /* opcode 2: count - 1 */
	esp_rom_delay_us(3);
	for (u8 i = 0; i < n; i++) {
		out[i] = spi_byte(0x00);
		esp_rom_delay_us(3);
	}
}
static bool ads1298_config_and_check(void)
{
	gpio_set_level(RESET, 0);
	vTaskDelay(pdMS_TO_TICKS(20));    /* tRST >= 2 tCLK */
	gpio_set_level(RESET, 1);
	esp_rom_delay_us(20);             /* 释放复位后等 >= 18 tCLK (~8.8us) */
	gpio_set_level(START, 0);

	spi_byte(0x11);                   /* SDATAC: 退出默认 RDATAC 模式 */
	esp_rom_delay_us(10);             /* tSDECODE >= 4 tCLK */

	u8 tx[] = {
		0x41,0x10,0xC6,0x02,0xDC,0x00,
		0x60,0x60,0x60,0x60,0x60,0x60,0x60,0x60,0x01,0x01,0x00,0x00,0x00,
	};
	for (u8 i = 0; i < sizeof(tx); i++) {
		spi_byte(tx[i]);
		esp_rom_delay_us(3);
	}
	esp_rom_delay_us(10);

	u8 id = 0, cfg[3] = {0};
	ads1298_read_regs(0x00, &id, 1);
	ads1298_read_regs(0x01, cfg, 3);
	printf("ADS1298 ID=%02X CONFIG1=%02X CONFIG2=%02X CONFIG3=%02X\n",
	       id, cfg[0], cfg[1], cfg[2]);
	return (id == 0x92) && (cfg[0] == 0xC6);
}

void ads1298_init(){
	gpio_set_level(START, 0);
	gpio_set_level(CS, 0);
	gpio_set_level(RESET, 0);         /* 上电期间保持复位，等待 VCAP1 充电 */

	/*
	 * 冷上电时 VCAP1(22uF) 需要充到 >=1.1V 后才能释放复位/写寄存器。
	 * 内部经约 12.5kOhm 充电，RC ≈ 275ms，1.1V 通常需要 600ms 以上；
	 * 之前只等 100ms，冷上电时配置写不进去，CONFIG1 保持默认 0x06(250SPS)。
	 * 烧录/热复位时 ADS1298 一直带电，VCAP1 已充好，所以表现为 500Hz。
	 */
	vTaskDelay(pdMS_TO_TICKS(1000));

	for (int attempt = 0; attempt < 5; attempt++) {
		if (ads1298_config_and_check()) {
			spi_byte(0x08);           /* START */
			esp_rom_delay_us(10);
			spi_byte(0x10);           /* RDATAC */
			esp_rom_delay_us(10);
			gpio_set_level(START, 1);
			return;
		}
		printf("ADS1298 config failed, retry %d\n", attempt + 1);
		vTaskDelay(pdMS_TO_TICKS(200));
	}
	/* 兜底：即使读回异常也进入 RDATAC，避免上层读不到数据 */
	spi_byte(0x08);
	esp_rom_delay_us(10);
	spi_byte(0x10);
	esp_rom_delay_us(10);
	gpio_set_level(START, 1);
}
static void ads1298_read(i32 *a) {
	u8 tx[27] = {0};
	u8 rx[27] = {0};
	spi_transaction_t t ={
		.length = sizeof(tx) * 8,
		.rxlength = sizeof(rx) * 8,
		.tx_buffer = tx,
		.rx_buffer = rx,
	};
	spi_device_polling_transmit(spi_handle, &t);
	for(u8 i = 0;i < 8;i++)
		a[i] = sign24(((u32)rx[3*(i+1)] << 16) | ((u32)rx[3*(i+1)+1] << 8) | rx[3*(i+1)+2]);
}
adc_udp_pkt_t pkt;
bool drdy_flag;
void gpio_print_task(void *arg)
{
	u32 io_num;
	u32 seq = 0;
	xQueueReset(gpio_evt_queue);
	while (1) {
		if (xQueueReceive(gpio_evt_queue, &io_num, portMAX_DELAY)) {
			i32 raw[8];
			ads1298_read(raw);
			for(u8 i = 0;i < 8;i++)
				pkt.val[i] = (float)raw[i] * 0x1p-23f;
			pkt.seq = ++seq;
			drdy_flag = 1;
		}
	}
}
