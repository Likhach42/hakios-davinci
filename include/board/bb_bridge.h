#ifndef _SYS_BOARD_BB_BRIDGE_H_
#define _SYS_BOARD_BB_BRIDGE_H_
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
void hakios_bb_bridge_start(void);
void hakios_bb_bridge_ready(void);
void hakios_bb_bridge_server(uint32_t service, uint32_t instance_word, uint32_t node, uint32_t port, int arrived);
int hakios_bb_bridge_qrtr(uint32_t dst_port, uint32_t src_node, uint32_t src_port, const void *body, uint32_t size);
int hakios_mpss_bb_send_qrtr(uint32_t local_port, uint32_t node, uint32_t port, const void *body, uint32_t size);
void hakios_mpss_bb_release_client(uint32_t local_port);
int hakios_mpss_bb_announce(uint32_t service, uint32_t version, uint32_t instance, uint32_t port);
#ifdef __cplusplus
}
#endif
#endif
