#pragma once
typedef __UINT8_TYPE__ u8;
typedef __UINT32_TYPE__ u32;
typedef __INT32_TYPE__ i32;
typedef struct __attribute__((packed)) {
	u32 seq;
	float val[8];
	float i1[6];
	float i2[6];
} adc_udp_pkt_t;
extern adc_udp_pkt_t pkt;
extern bool drdy_flag;
void gpio_init();
void spi_dma_init(); 
void ads1298_init();
void gpio_print_task(void *arg);
