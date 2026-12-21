#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "spi.h"
#include "wifi.h"
void app_main(void)
{
	uart_set_baudrate(UART_NUM_0, 921600);
	gpio_init();
	spi_dma_init(); 
	ads1298_init();
	wifi_init();
	xTaskCreatePinnedToCore(gpio_print_task, "ads1298_task", 8192, NULL, 10, NULL, 1);
	while(1) vTaskDelay(1000);
}
