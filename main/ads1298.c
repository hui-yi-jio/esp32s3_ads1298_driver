#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "spi.h"
#include "bmi270.h"
#include "wifi.h"

void imu_get_task(void *arg){
	float imu1[6];
	float imu2[6];
	for(;;){
	bmi270_read(imu1); memcpy(&pkt.i1, imu1, sizeof(imu1));
	if(wifi_imu_get(imu2)) memcpy(&pkt.i2, imu2, sizeof(imu2));
	if(drdy_flag){
		wifi_udp_send(&pkt, sizeof(pkt));
		drdy_flag = 0;
	}
	}
}
void app_main(void)
{
//	uart_set_baudrate(UART_NUM_0, 921600);
	gpio_init();
	spi_dma_init(); 
	ads1298_init();
	bmi270_init();
	wifi_init();
	xTaskCreatePinnedToCore(gpio_print_task, "ads1298_task", 8192, NULL, 10, NULL, 1);
	xTaskCreatePinnedToCore(udp_rx_task, "udp_rx_task", 4096, NULL, 5, NULL, 0);
	xTaskCreatePinnedToCore(imu_get_task, "imu_get_task", 4096, NULL, 6, NULL, 0);
	while(1)vTaskDelay(1000);
}
