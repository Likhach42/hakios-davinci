/*
 * HakiOS software Apple Wireless Direct Link (AWDL) interface for WCN3990 + Linux ath10k.
 *
 * The radio driver lives in kernel/lx (Linux ath10k compiled on our LinuxKPI layer);
 * this file owns the AWDL protocol state/interface (awdl0) and asks the lx layer for
 * raw 802.11 management/data transmit and off-channel dwells through lx_awdl_*().
 * All work is opt-in behind boot-arg awdl=1 (or wifi_awdl=1).
 *
 * Boot args (all off unless awdl=1 or wifi_awdl=1 is given):
 *   awdl=1 or wifi_awdl=1  enable the software AWDL interface awdl0 and its Apple80211 P2P capabilities.
 *   awdl_tx=0|1            allow raw AWDL management/data TX (default 1 when AWDL is enabled).
 *   awdl_chan=N            override the social channel (6, 44 or 149; default follows the station channel, 149 at 5 GHz).
 *   awdl_dwell_ms=N        dwell time on the AWDL channel in milliseconds, 10..200 (default 40).
 *   awdl_dwell_interval_ms=N  time between dwells in milliseconds, at least 50 (default 2000).
 */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/kernel.h>
#include <sys/kpi_mbuf.h>
#include <sys/socket.h>
#include <sys/sockio.h>
#include <sys/sysctl.h>
#include <sys/errno.h>
#include <sys/time.h>
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <mach/vm_param.h>
#include <net/bpf.h>
#include <net/ethernet.h>
#include <net/if.h>
#include <net/if_ether.h>
#include <net/if_media.h>
#include <net/if_types.h>
#include <net/if_private.h>
#include <net/kpi_interface.h>
#include <netinet/in.h>
#include <netinet6/in6_ifattach.h>
#include <pexpert/pexpert.h>
#include <sys/board/lx.h>
#include <sys/board/net.h>
#include "awdl.h"
#include "awdl_proto.h"

#ifndef SIOCSA80211
#define SIOCSA80211             0x802869c8u
#define SIOCGA80211             0xc02869c9u
#endif
extern void DarwinWLANAwdlStart(const char *interface, const uint8_t *address);

#define AWDL_NAME          "awdl"
#define AWDL_LOCAL_MTU     1484U
#define AWDL_PSF_MS        110U
#define AWDL_MIF_EVERY     4U
#define AWDL_DEFAULT_DWELL_MS       40U
#define AWDL_DEFAULT_DWELL_INT_MS   2000U
#define AWDL_TX_QUEUE      8U
#define AWDL_MAX_FRAME     (AWDL_LOCAL_MTU + 64U)

static LCK_GRP_DECLARE(awdl_lock_grp, "darwin-awdl");
static LCK_MTX_DECLARE(awdl_lock, &awdl_lock_grp);
static LCK_MTX_DECLARE(awdl_tx_lock, &awdl_lock_grp);

struct awdl_packet {
	uint16_t len;
	uint8_t data[AWDL_MAX_FRAME];
};

static struct {
	int boot_checked;
	bool enabled, tx_enabled, attached, thread_started;
	uint8_t sta_mac[6];
	uint8_t mac[6];
	uint8_t chan_override;
	uint16_t freq;
	uint32_t dwell_ms, dwell_interval_ms;
	uint64_t last_psf_ms, last_dwell_ms, last_report_ms;
	uint32_t psf_tx, mif_tx, tx_err, tx_ok, tx_ack, tx_fail, af_rx, data_tx, data_rx, data_drop;
	uint8_t mif_tick;
	struct awdl_proto_state proto;
	ifnet_t ifp;
	struct awdl_packet q[AWDL_TX_QUEUE];
	unsigned q_head, q_tail, q_count;
	uint32_t last_chan_log;
} awdl = {
	.chan_override = 0,
	.freq = 5745,
	.dwell_ms = AWDL_DEFAULT_DWELL_MS,
	.dwell_interval_ms = AWDL_DEFAULT_DWELL_INT_MS,
};

static uint64_t
awdl_now_ms(void)
{
	uint64_t ns = 0;
	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns / 1000000ULL;
}

static uint32_t
awdl_now_tu(void)
{
	uint64_t ns = 0;
	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return (uint32_t)((ns / 1024000ULL) & 0xffffffffU);
}

static void
awdl_put_mac(const uint8_t *m)
{
	if (m == NULL) return;
	awdl.sta_mac[0] = m[0]; awdl.sta_mac[1] = m[1]; awdl.sta_mac[2] = m[2];
	awdl.sta_mac[3] = m[3]; awdl.sta_mac[4] = m[4]; awdl.sta_mac[5] = m[5];
	memcpy(awdl.mac, m, 6);
	awdl.mac[0] = (uint8_t)((awdl.mac[0] | 0x02U) & ~0x01U);
	awdl.mac[5] ^= 0x02U;
}

static uint8_t
awdl_pick_chan(unsigned sta_freq)
{
	if (awdl.chan_override != 0) return awdl.chan_override;
	if (sta_freq == 2437U) return 6U;
	if (sta_freq == 5220U) return 44U;
	if (sta_freq == 5745U) return 149U;
	if (sta_freq >= 5000U) return 149U;
	if (sta_freq != 0U) return 6U;
	return 149U;
}

static void
awdl_parse_args(void)
{
	uint32_t v = 0, has = 0;

	if (awdl.boot_checked) return;
	awdl.boot_checked = 1;
	if (PE_parse_boot_argn("awdl", &v, sizeof(v)) && v != 0) has = 1;
	v = 0;
	if (PE_parse_boot_argn("wifi_awdl", &v, sizeof(v)) && v != 0) has = 1;
	awdl.enabled = has != 0;
	if (!awdl.enabled) return;
	awdl.tx_enabled = true;
	if (PE_parse_boot_argn("awdl_tx", &v, sizeof(v))) awdl.tx_enabled = v != 0;
	v = 0;
	if (PE_parse_boot_argn("awdl_chan", &v, sizeof(v))) {
		if (v == 6U || v == 44U || v == 149U) awdl.chan_override = (uint8_t)v;
	}
	v = 0;
	if (PE_parse_boot_argn("awdl_dwell_ms", &v, sizeof(v))) {
		if (v < 10U) v = 10U;
		if (v > 200U) v = 200U;
		awdl.dwell_ms = v;
	}
	v = 0;
	if (PE_parse_boot_argn("awdl_dwell_interval_ms", &v, sizeof(v))) {
		if (v < 50U) v = 50U;
		awdl.dwell_interval_ms = v;
	}
	printf("awdl: armed: tx=%d chan=%u dwell=%ums interval=%ums\n", awdl.tx_enabled ? 1 : 0,
	    awdl.chan_override, awdl.dwell_ms, awdl.dwell_interval_ms);
}

static errno_t
awdl_ifnet_output(ifnet_t ifp, mbuf_t m)
{
	uint8_t eth[AWDL_LOCAL_MTU + ETHER_HDR_LEN + 16];
	uint8_t f80211[40 + AWDL_LOCAL_MTU + 16];
	size_t len;
	uint32_t flen;
	uint8_t *p;
	struct awdl_packet *slot;

	if (m == NULL) return 0;
	len = mbuf_pkthdr_len(m);
	if (!awdl.enabled || len < ETHER_HDR_LEN || len > AWDL_LOCAL_MTU + ETHER_HDR_LEN ||
	    mbuf_copydata(m, 0, len, eth) != 0) {
		awdl.data_drop++;
		mbuf_freem(m);
		return 0;
	}
	bpf_tap_out(ifp, DLT_EN10MB, m, NULL, 0);
	mbuf_freem(m);

	lck_mtx_lock(&awdl_lock);
	flen = awdl_proto_encap_eth(&awdl.proto, eth, (uint32_t)len, f80211, sizeof(f80211));
	lck_mtx_unlock(&awdl_lock);
	if (flen == 0 || flen > AWDL_MAX_FRAME) {
		awdl.data_drop++;
		return 0;
	}

	lck_mtx_lock(&awdl_tx_lock);
	if (awdl.q_count >= AWDL_TX_QUEUE) {
		awdl.q_head = (awdl.q_head + 1) % AWDL_TX_QUEUE;
		awdl.q_count--;
		awdl.data_drop++;
	}
	slot = &awdl.q[awdl.q_tail];
	memcpy(slot->data, f80211, flen);
	slot->len = (uint16_t)flen;
	awdl.q_tail = (awdl.q_tail + 1) % AWDL_TX_QUEUE;
	awdl.q_count++;
	lck_mtx_unlock(&awdl_tx_lock);
	return 0;
}

static errno_t
awdl_ifnet_ioctl(ifnet_t ifp, unsigned long cmd, void *data)
{
	struct ifreq *request = data;
	struct ifmediareq *media_request = data;
	const int media[] = { IFM_IEEE80211 | IFM_AUTO };
	user_addr_t list;

	switch (cmd) {
	case SIOCSIFADDR:
		ifnet_set_flags(ifp, IFF_UP, IFF_UP);
		break;
	case SIOCSIFFLAGS:
		ifnet_set_flags(ifp, (ifnet_flags(ifp) & IFF_UP) ? IFF_RUNNING : 0, IFF_RUNNING);
		break;
	case SIOCGIFMEDIA32:
	case SIOCGIFMEDIA64:
		list = cmd == SIOCGIFMEDIA64 ? ((struct ifmediareq64 *)media_request)->ifmu_ulist :
		    CAST_USER_ADDR_T(((struct ifmediareq32 *)media_request)->ifmu_ulist);
		media_request->ifm_active = media_request->ifm_current = media[0];
		media_request->ifm_mask = 0;
		media_request->ifm_status = IFM_AVALID | (awdl.attached ? IFM_ACTIVE : 0);
		if (list != USER_ADDR_NULL && media_request->ifm_count > 0) {
			return copyout(media, list, sizeof(media));
		}
		media_request->ifm_count = 1;
		break;
	case SIOCGIFDEVMTU:
		request->ifr_devmtu.ifdm_current = ifnet_mtu(ifp);
		request->ifr_devmtu.ifdm_max = ETHERMTU;
		request->ifr_devmtu.ifdm_min = IF_MINMTU;
		break;
	case SIOCSIFMTU:
		return request->ifr_mtu > ETHERMTU || request->ifr_mtu < IF_MINMTU ? EINVAL : ifnet_set_mtu(ifp, request->ifr_mtu);
	case SIOCADDMULTI:
	case SIOCDELMULTI:
		break;
	case SIOCGA80211:
	case SIOCSA80211:
		return darwin_apple80211_ioctl(cmd, data, true);
	default:
		return EOPNOTSUPP;
	}
	return 0;
}

static int
awdl_iface_create(void)
{
	struct ifnet_init_eparams init = {
		.ver = IFNET_INIT_CURRENT_VERSION,
		.len = sizeof(init),
		.flags = IFNET_INIT_LEGACY | IFNET_INIT_NX_NOAUTO,
		.name = AWDL_NAME,
		.unit = 0,
		.family = IFNET_FAMILY_ETHERNET,
		.subfamily = IFNET_SUBFAMILY_WIFI,
		.type = IFT_ETHER,
		.output = awdl_ifnet_output,
		.demux = ether_demux,
		.add_proto = ether_add_proto,
		.del_proto = ether_del_proto,
		.check_multi = ether_check_multi,
		.framer_extended = ether_frameout_extended,
		.ioctl = awdl_ifnet_ioctl,
		.broadcast_addr = etherbroadcastaddr,
		.broadcast_len = ETHER_ADDR_LEN,
	};
	ifnet_t ifp = NULL;
	errno_t err;

	if (!awdl.enabled) return 0;
	lck_mtx_lock(&awdl_lock);
	if (awdl.ifp != NULL) {
		lck_mtx_unlock(&awdl_lock);
		return 0;
	}
	lck_mtx_unlock(&awdl_lock);
	err = ifnet_allocate_extended(&init, &ifp);
	if (err != 0) {
		printf("awdl: ifnet_allocate_extended failed: %d\n", err);
		return err;
	}
	ifnet_set_capabilities_enabled(ifp, 0, -1);
	ifnet_set_addrlen(ifp, ETHER_ADDR_LEN);
	ifnet_set_baudrate(ifp, 100 * 1000 * 1000);
	ifnet_set_mtu(ifp, AWDL_LOCAL_MTU);
	ifnet_set_flags(ifp, IFF_UP | IFF_RUNNING | IFF_BROADCAST | IFF_MULTICAST | IFF_SIMPLEX, 0xffff);
	ifnet_set_hdrlen(ifp, ETHER_HDR_LEN);
	ifnet_set_offload(ifp, 0);
	(void)ifnet_set_lladdr(ifp, awdl.mac, ETHER_ADDR_LEN);
	err = ifnet_attach(ifp, NULL);
	if (err != 0) {
		printf("awdl: ifnet_attach awdl0 failed: %d\n", err);
		ifnet_release(ifp);
		return err;
	}
	(void)ifnet_set_eflags(ifp, IFEF_AWDL, IFEF_AWDL);
	in6_domifattach(ifp);
	bpfattach(ifp, DLT_EN10MB, ETHER_HDR_LEN);
	lck_mtx_lock(&awdl_lock);
	awdl.ifp = ifp;
	awdl.attached = true;
	lck_mtx_unlock(&awdl_lock);
	printf("awdl: awdl0 attached (%02x:%02x:%02x:%02x:%02x:%02x) freq=%u\n",
	    awdl.mac[0], awdl.mac[1], awdl.mac[2], awdl.mac[3], awdl.mac[4], awdl.mac[5], awdl.freq);
	DarwinWLANAwdlStart("awdl0", awdl.mac);
	return 0;
}

bool
darwin_awdl_up(void)
{
	return awdl.enabled && awdl.attached;
}

int
darwin_awdl_rx_action(const uint8_t *f, uint32_t len, int rssi, unsigned freq)
{
	struct awdl_proto_parsed_af af;
	uint64_t now;
	uint32_t active = 0;
	bool is_new;

	awdl_parse_args();
	if (!awdl.enabled || f == NULL || len < 40) return 0;
	if (!awdl_proto_parse_af(f, len, (uint8_t)(freq ? (freq < 2484U ? (freq - 2407U) / 5U : (freq - 5000U) / 5U) : 0U), &af)) {
		return 0;
	}
	now = awdl_now_ms();
	lck_mtx_lock(&awdl_lock);
	awdl.af_rx++;
	is_new = awdl_proto_peer_update(&awdl.proto, &af, (int16_t)rssi, now, &active);
	if (is_new) {
		printf("awdl: peer %02x:%02x:%02x:%02x:%02x:%02x ch=%u rssi=%d master=%02x:%02x:%02x:%02x:%02x:%02x metric=%u dist=%u\n",
		    af.sa[0], af.sa[1], af.sa[2], af.sa[3], af.sa[4], af.sa[5], af.channel, rssi,
		    af.master_addr[0], af.master_addr[1], af.master_addr[2], af.master_addr[3], af.master_addr[4], af.master_addr[5],
		    af.master_metric, af.distance);
	}
	lck_mtx_unlock(&awdl_lock);
	return 1;
}

int
darwin_awdl_rx_data(const uint8_t *f, uint32_t len, unsigned hdr, unsigned freq __unused)
{
	uint8_t eth[AWDL_LOCAL_MTU + ETHER_HDR_LEN + 16];
	uint32_t elen;
	uint16_t etype = 0, dseq = 0;
	mbuf_t m = NULL;
	unsigned chunks = 1;
	const uint8_t *body;
	uint32_t blen;
	uint8_t *out;
	struct ifnet_stat_increment_param stats;
	ifnet_t ifp;

	awdl_parse_args();
	if (!awdl.enabled || f == NULL) return 0;
	elen = awdl_proto_decap_80211(f, len, AWDL_PROTO_DECAP_NATIVE_WIFI, hdr, eth, sizeof(eth), &etype, &dseq);
	if (elen == 0) return 0;
	awdl.data_rx++;
	lck_mtx_lock(&awdl_lock);
	ifp = awdl.ifp;
	lck_mtx_unlock(&awdl_lock);
	if (ifp == NULL) return 1;
	blen = elen - ETHER_HDR_LEN;
	body = eth + ETHER_HDR_LEN;
	if (mbuf_allocpacket(MBUF_DONTWAIT, elen, &chunks, &m) != 0 || m == NULL) {
		awdl.data_drop++;
		return 1;
	}
	if (mbuf_copyback(m, 0, elen, eth, MBUF_DONTWAIT) != 0) {
		mbuf_freem(m);
		awdl.data_drop++;
		return 1;
	}
	out = mbuf_data(m);
	mbuf_pkthdr_setrcvif(m, ifp);
	mbuf_pkthdr_setheader(m, out);
	mbuf_pkthdr_adjustlen(m, -ETHER_HDR_LEN);
	mbuf_setdata(m, out + ETHER_HDR_LEN, blen);
	bpf_tap_in(ifp, DLT_EN10MB, m, out, ETHER_HDR_LEN);
	memset(&stats, 0, sizeof(stats));
	stats.packets_in = 1;
	stats.bytes_in = elen;
	(void)ifnet_input(ifp, m, &stats);
	return 1;
}

void
darwin_awdl_tx_complete(const uint8_t *frame, unsigned length, int ack)
{
	awdl_parse_args();
	if (!awdl.enabled || frame == NULL || length < 32) return;
	if (ack) awdl.tx_ack++; else awdl.tx_fail++;
	if (awdl.tx_ack + awdl.tx_fail <= 8) {
		printf("awdl: mgmt tx completion sub=%u len=%u ack=%d\n", frame[30], length, ack);
	}
}

static int
awdl_mgmt_send(uint8_t subtype)
{
	uint8_t frame[512];
	uint32_t flen;
	int rc;

	lck_mtx_lock(&awdl_lock);
	flen = awdl_proto_build_af(&awdl.proto, frame, sizeof(frame), subtype, awdl_now_tu());
	lck_mtx_unlock(&awdl_lock);
	if (flen == 0) return -1;
	rc = lx_awdl_mgmt_tx(frame, flen);
	if (rc == 0) {
		awdl.tx_ok++;
		if (subtype == AWDL_PROTO_SUBTYPE_PSF) awdl.psf_tx++; else awdl.mif_tx++;
	} else {
		awdl.tx_err++;
	}
	return rc;
}

static void
awdl_flush_queue(void)
{
	while (awdl.q_count != 0) {
		struct awdl_packet pkt;
		lck_mtx_lock(&awdl_tx_lock);
		pkt = awdl.q[awdl.q_head];
		awdl.q_head = (awdl.q_head + 1) % AWDL_TX_QUEUE;
		awdl.q_count--;
		lck_mtx_unlock(&awdl_tx_lock);
		if (lx_awdl_data_tx(pkt.data, pkt.len) == 0) awdl.data_tx++; else awdl.data_drop++;
	}
}

static void
awdl_thread(__unused void *parameter, __unused wait_result_t result)
{
	uint64_t last_psf = 0, last_dwell = 0, last_report = 0, last_dwell_fail_log = 0;
	uint32_t last_sta_freq = 0;

	for (;;) {
		uint64_t now = awdl_now_ms();
		unsigned sta_freq = lx_awdl_sta_freq();
		uint8_t chan;
		bool same;

		if (!awdl.enabled) {
			delay_for_interval(100U * 1000U, NSEC_PER_USEC);
			continue;
		}
		if (awdl.ifp == NULL) {
			(void)awdl_iface_create();
		}
		if (sta_freq != last_sta_freq) {
			last_sta_freq = sta_freq;
			printf("awdl: station channel %u MHz\n", sta_freq);
		}
		chan = awdl_pick_chan(sta_freq);
		awdl.freq = awdl_proto_chan_to_freq(chan);
		lck_mtx_lock(&awdl_lock);
		awdl.proto.chan = chan;
		awdl.proto.freq = awdl.freq;
		lck_mtx_unlock(&awdl_lock);
		same = (sta_freq != 0 && sta_freq == awdl.freq);

		if (same) {
			if (awdl.tx_enabled && now - last_psf >= AWDL_PSF_MS) {
				last_psf = now;
				if (++awdl.mif_tick % AWDL_MIF_EVERY == 0) (void)awdl_mgmt_send(AWDL_PROTO_SUBTYPE_MIF);
				else (void)awdl_mgmt_send(AWDL_PROTO_SUBTYPE_PSF);
			}
			awdl_flush_queue();
		} else if (now - last_dwell >= awdl.dwell_interval_ms) {
			int drc;

			last_dwell = now;
			drc = lx_awdl_dwell_start(awdl.freq, awdl.dwell_ms, awdl.mac);
			if (drc == 0) {
				if (awdl.tx_enabled) {
					(void)awdl_mgmt_send(AWDL_PROTO_SUBTYPE_PSF);
					if (++awdl.mif_tick % AWDL_MIF_EVERY == 0) (void)awdl_mgmt_send(AWDL_PROTO_SUBTYPE_MIF);
				}
				awdl_flush_queue();
				delay_for_interval(awdl.dwell_ms * 1000U, NSEC_PER_USEC);
				lx_awdl_dwell_stop();
			} else if (now - last_dwell_fail_log >= 5000U) {
				last_dwell_fail_log = now;
				printf("awdl: dwell on %u MHz failed: %d\n", awdl.freq, drc);
			}
		}
		if (now - last_report >= 5000U) {
			last_report = now;
			printf("awdl: ch=%u freq=%u same_sta=%d tx_ok=%u ack=%u fail=%u tx_err=%u psf=%u mif=%u af_rx=%u peers=%u data_tx=%u data_rx=%u drop=%u\n",
			    chan, awdl.freq, same ? 1 : 0, awdl.tx_ok, awdl.tx_ack, awdl.tx_fail, awdl.tx_err, awdl.psf_tx, awdl.mif_tx, awdl.af_rx,
			    awdl.proto.peers[0].used || awdl.proto.peers[1].used || awdl.proto.peers[2].used || awdl.proto.peers[3].used ?
			    1 : 0, awdl.data_tx, awdl.data_rx, awdl.data_drop);
		}
		/*
		 * Sleep until the next thing is due instead of polling every 10 ms: on the AWDL channel the
		 * PSF cadence is 110 ms; on the station's channel wait for the next dwell (checked at most
		 * every 250 ms so a station channel change is noticed quickly). This cuts ~100 wakeups/s down
		 * to a handful while idle.
		 */
		{
			uint64_t wake = 0;

			if (same && awdl.tx_enabled) {
				uint64_t due = last_psf + AWDL_PSF_MS;
				wake = due > now ? due - now : 5;
			} else if (!same) {
				uint64_t due = last_dwell + awdl.dwell_interval_ms;
				wake = due > now ? due - now : 5;
				if (wake > 250) wake = 250;
			} else {
				wake = 200;
			}
			if (wake < 5) wake = 5;
			delay_for_interval((uint32_t)wake * 1000U, NSEC_PER_USEC);
		}
	}
}

void
darwin_awdl_radio_ready(const uint8_t *sta_mac)
{
	thread_t thread;

	awdl_parse_args();
	if (!awdl.enabled || awdl.thread_started) return;
	awdl_put_mac(sta_mac);
	awdl_proto_state_init(&awdl.proto, awdl.mac, awdl.chan_override != 0 ? awdl.chan_override : 149U);
	awdl.freq = awdl_proto_chan_to_freq(awdl.proto.chan);
	(void)awdl_iface_create();
	if (kernel_thread_start(awdl_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_set_thread_name(thread, "awdl");
		thread_deallocate(thread);
		awdl.thread_started = true;
	} else {
		printf("awdl: no thread for the AWDL engine\n");
	}
}

/* Published as awdl0 by BoardWLAN when it is built with the AirLink reader; weak here so a kernel without it links. */
__attribute__((weak)) void
DarwinWLANAwdlStart(const char *interface, const uint8_t *address)
{
	(void)interface;
	(void)address;
}
