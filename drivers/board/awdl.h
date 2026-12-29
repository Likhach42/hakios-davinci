/*
 * HakiOS software AWDL (Apple Wireless Direct Link) interface for WCN3990.
 * Stub header for the kernel side; the protocol engine is in awdl_proto.h.
 */
#ifndef _HAKIOS_AWDL_H_
#define _HAKIOS_AWDL_H_
#include <stdint.h>
void hakios_awdl_radio_ready(const uint8_t *sta_mac);
int  hakios_awdl_rx_action(const uint8_t *f, uint32_t len, int rssi, unsigned freq);
int  hakios_awdl_rx_data(const uint8_t *f, uint32_t len, unsigned hdr, unsigned freq);
bool hakios_awdl_up(void);
#endif
