/* SPDX-License-Identifier: BSD-2-Clause
 *
 * The call's sound (Phase C) on the Redmi K40 (alioth): the interfaces between the voice worker (the baseband
 * bridge, umi_voice_audio_control.inc), the DSP's voice services (darwin.adsp.c, umi_voice_audio_apr.inc), the sound
 * (darwin.sound.c, darwin.voice.inc), the microphone (darwin.mic.c) and the amplifiers (darwin.speaker.c).
 *
 * After the Mi 10 (umi) port's umi_voice_audio.h (xm6661885/darwin-xnu-kernel-umi-fixes, BSD-2-Clause). Differences:
 * the mailbox comes from the modem's own allocator (alioth_mdm.c, darwin_mdm_dma_allocate()) -- already in the
 * modem's SMMU window, so there is no separate MHI-thread mapping step -- and there is no WCD938x receiver path (the
 * K40's earpiece is the CS35L41 @40 on the same port as the loudspeaker).
 *
 * Boot-args (all read when a call starts):
 *   voice_audio=N   0/absent: nothing at all (the kill-switch: the call is silent, as before Phase C)
 *                   1: the mailbox only (SET_MAILBOX_MEMORY_CONFIG), nothing else
 *                   2: ... and the passive MVM/CVS sessions (no AFE, no amplifiers, iOS's sound untouched)
 *                   3: ... and the vocproc, the route, the microphone and START_VOICE: the call is heard
 *   voice_route=R   0: earpiece amp only (default), 1: both amps (loudspeaker)
 *   voice_route_ios=1  follow the iOS call route when available; voice_route is the fallback
 *   voice_volume=P  0..100, the call's downlink volume (default 70)
 *   voice_below=N   eighths of a dB, the loudest the amplifiers may be during a call (default 240 = -30 dB; >= 96)
 *   voice_mic=0     no microphone (downlink only)
 *   voice_vsid=X    the voice system ID as a number (default 0x11c05000, VoiceMMode1); see PLAN.md
 *   voice_cvp=N     CVP media-format API (2, default, or 1)
 *   voice_topo=1    the stock EC/NS uplink topology (0x10f89) instead of pass-through (0x10f70): echo cancellation
 *                   and noise suppression on the call's microphone; needs the ACDB calibration data, so off by default
 *   voice_qrtr_fwd=1  (3d) forward QRTR between the SDX55 (MHI IPCR) and the audio DSP (GLINK IPCRTR), as Android's
 *                   kernel does on kona (mhi_qrtr net-id 3, adsp_qrtr net-id 2, net: qrtr: forwarding by net id):
 *                   each side learns the other's services and their datagrams cross the AP. Default 0 (off).
 * And, for a phone with a writable /var, the same as files /var/db/darwin-voice/{vsid,tx-topology,rx-topology,
 * cvp-api,volume-steps} (the Mi 10's), which win over the boot-args.
 */
#ifndef UMI_VOICE_AUDIO_H
#define UMI_VOICE_AUDIO_H
#include <stdint.h>
#include <stdbool.h>
#include <sys/errno.h>
#define UVA_MAILBOX_BYTES (128u * 1024u)
#define UVA_MAILBOX_COMMAND 0x0001333bu
#define UVA_MAILBOX_PORT 0x0103u /* voice_mhi.c: global mailbox registration, not a q6voice session index */
#define UVA_APR_SERVICE 9u /* ADSP MVM, not modem MVM (4 / ADSP AFE). */
#ifdef __cplusplus
extern "C" {
#endif
enum umi_voice_network { UMI_VOICE_GSM = 1, UMI_VOICE_LTE = 2 };
enum umi_voice_route { UMI_VOICE_RECEIVER = 0, UMI_VOICE_SPEAKER = 1 };
/* Private transport interfaces, called only by the serialized voice worker. */
int umi_voice_audio_memory_alioth(uint64_t *adsp, uint64_t *pcie);
int umi_voice_mailbox_config(uint64_t adsp, uint64_t pcie, uint32_t *dsp_result);
struct uva_reply { uint32_t result, bytes; uint16_t port; uint8_t data[64]; };
int umi_voice_apr(uint8_t service, uint16_t local_port, uint16_t dsp_port, uint32_t opcode,
    const void *data, uint32_t bytes, struct uva_reply *reply);
/* Serialized worker only. take parks media ASM/ADM and claims the port;
 * release restores media. No iOS PCM is fed into the modem speech path. */
int umi_voice_route_take(void);
int umi_voice_route_set(enum umi_voice_route route, uint32_t percent);
int umi_voice_route_switch(enum umi_voice_route route);
int umi_voice_route_release(void);
int umi_voice_route_health(void);
bool umi_voice_route_mic(void);
int umi_voice_mic_take(void);
int umi_voice_mic_release(void);
int umi_voice_rx_take(void);       /* WCD937x receiver path (RX macro + RX SoundWire + EAR), davinci */
int umi_voice_rx_set_volume(uint32_t percent);
int umi_voice_rx_release(void);
int umi_voice_rx_available(void);
/* (3d) diagnostics, read-only on the AP side, logged as "voice-audio: diag ..." */
void umi_voice_diag_begin(uint32_t call, unsigned direction, unsigned rat);
void umi_voice_diag_mailbox(const char *when, bool started, enum umi_voice_route route);
void umi_voice_diag_replay(void); /* loader return, after the other cores are stopped */
void umi_voice_apr_events_log(void);                    /* umi_voice_audio_apr.inc: the DSP's unsolicited voice packets */
void darwin_adsp_qrtr_report(void);                     /* darwin.adsp.c: the DSP's services, lookups, forwarding */
void darwin_mdm_qrtr_report(void);
void darwin_mdm_sat_report(void); /* full6 diag: offload ids touched by ADSP */                      /* alioth_mdm.c: the modem's lookups, forwarding */
/* (3d) voice_qrtr_fwd: the SDX55 <-> audio DSP QRTR route (alioth_mdm.c <-> darwin.adsp.c) */
bool darwin_qrtr_fwd_on(void);
bool darwin_servreg_fwd_on(void); /* full9: forward only servreg (64) between PDs */
bool darwin_mdm_is_servreg(uint32_t node, uint32_t port);
bool darwin_adsp_is_servreg(uint32_t node, uint32_t port);
void darwin_mdm_fwd_sync_request(void);
int darwin_mdm_fwd_queue(uint32_t type, uint32_t src_node, uint32_t src_port, uint32_t confirm, uint32_t dst_node,
    uint32_t dst_port, const void *payload, uint32_t size);
int darwin_adsp_fwd_queue(uint32_t type, uint32_t src_node, uint32_t src_port, uint32_t confirm, uint32_t dst_node,
    uint32_t dst_port, const void *payload, uint32_t size);
uint32_t darwin_adsp_fwd_node(void);
uint32_t darwin_mdm_fwd_node(void);
/* service, version | instance << 8, node, port of each known server; returns how many were written */
unsigned darwin_adsp_fwd_servers(uint32_t (*out)[4], unsigned room);
unsigned darwin_mdm_fwd_servers(uint32_t (*out)[4], unsigned room);
/* darwin.speaker.c: the loudspeaker amplifier (@41) muted (true) or not; the earpiece (@40) is left as it is */
bool umi_speaker_voice_receiver(bool receiver);
/* ADSP <-> SDX55 MHI satellite offload bridge (alioth_mdm.c <-> darwin.adsp.c) */
#define DARWIN_MHI_SAT_DEV_ID   0x03062010u     /* SDX55 (0x0306), PCIe2 domain 2, bus 1, slot 0 */
#define DARWIN_MHI_SAT_BAR_PHYS 0x64300000ull
#define DARWIN_MHI_SAT_ER_BASE  4u
#define DARWIN_MHI_SAT_NUM_ER   1u
bool darwin_mdm_sat_ready(void);
void darwin_mdm_sat_arm(const char *reason);
void darwin_voice_early_kick(void); /* full8 */ /* sat-diag: late gated activation at first conversation */
int darwin_mdm_iommu_map(uint64_t phys, uint32_t size, uint64_t *iova_out);
int darwin_mdm_sat_update_ctxt(bool is_er, unsigned id, uint64_t ctxt_base, uint64_t ctxt_size);
int darwin_mdm_sat_chan_cmd(unsigned cmd, unsigned channel);
void darwin_adsp_mhi_sat_notify(void);
/* QMI Service Registry (service 64) response builder shared with ADSP */
#define DARWIN_SERVREG_SERVICE  64u
#define DARWIN_SERVREG_INSTANCE 257u
#define DARWIN_SERVREG_PORT     0x3002u
uint32_t darwin_servreg_build_reply(const uint8_t *req, uint32_t req_len, uint8_t *rsp, uint32_t rsp_room,
    char *wanted_out, uint32_t wanted_room, uint32_t *found_out);
#ifdef __cplusplus
}
#endif
#endif
