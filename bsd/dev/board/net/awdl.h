/*
 * HakiOS software AWDL (Apple Wireless Direct Link) interface for WCN3990.
 * Stub header for the kernel side; the protocol engine is in awdl_proto.h.
 */
#ifndef _DARWIN_AWDL_H_
#define _DARWIN_AWDL_H_
#include <stdint.h>
void darwin_awdl_radio_ready(const uint8_t *sta_mac);
int  darwin_awdl_rx_action(const uint8_t *f, uint32_t len, int rssi, unsigned freq);
int  darwin_awdl_rx_data(const uint8_t *f, uint32_t len, unsigned hdr, unsigned freq);
bool darwin_awdl_up(void);
#endif
