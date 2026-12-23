#pragma once
void wifi_init();
void wifi_udp_send(const void *data, size_t len);
bool wifi_imu_get(float out[6]);
void udp_rx_task(void *arg);
