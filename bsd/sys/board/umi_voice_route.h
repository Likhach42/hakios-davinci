#ifdef KERNEL
/* SPDX-License-Identifier: BSD-2-Clause
 *
 * Davinci (Xiaomi Mi 9T, SM7150) side of the Q6Voice call audio path.
 * Included at the end of board/sound.c so it can take the media playback path
 * and the TFA9874 amplifier away from Darwin's sound for the duration of a call.
 *
 * Adapted from the Redmi K40 port's darwin.voice.inc. Davinci has one TFA9874
 * on PRIMARY_MI2S_RX (AFE port 0x1000); the earpiece codec path is not wired
 * here yet, so both receiver and speaker routes use the TFA9874 speaker.
 */
/* Call-route boot args:
 * voice_mic=0         run the call downlink only, without taking the microphone.
 * voice_below=N       amplifier attenuation floor in 1/8 dB, 96..816 (default 240).
 */
#include <sys/errno.h>
#include <sys/board/umi_voice_audio.h>

static bool uva_media_suspended, uva_mic_claim, uva_output_on, uva_rx_active;

/* weak defaults so host sound-only tests link; the strong definitions are in mic.c */
#if defined(__GNUC__) || defined(__clang__)
__attribute__((weak)) int umi_voice_mic_take(void) { return ENXIO; }
__attribute__((weak)) int umi_voice_mic_release(void) { return 0; }
#endif

/* No host voice_mhi on the internal SM7150 modem. Kept for the interface. */
int
umi_voice_audio_memory_alioth(uint64_t *adsp, uint64_t *pcie)
{
	if (adsp != NULL) *adsp = 0;
	if (pcie != NULL) *pcie = 0;
	return 0;
}

int
umi_voice_route_take(void)
{
	uint32_t mic = 1;

	if (!running || taken_down || level != 4) {
		say("voice-audio: owner media->voice rc=%d (no sound=4 run)\n", ENXIO);
		return ENXIO;
	}
	__atomic_store_n(&voice_claimed, true, __ATOMIC_RELEASE);
	uva_media_suspended = true;
	for (unsigned ms = 0; ms < 3000; ms++) {
		if ((!feeder_runs || __atomic_load_n(&voice_feeder_parked, __ATOMIC_ACQUIRE)) &&
		    (!watcher_runs || __atomic_load_n(&voice_watcher_parked, __ATOMIC_ACQUIRE))) {
			break;
		}
		if (ms == 2999) {
			say("voice-audio: owner media->voice rc=%d (the feeder or the watcher did not park)\n", ETIMEDOUT);
			return ETIMEDOUT;
		}
		sleep_ms(1);
	}
	lck_mtx_lock(&sound_lock);
	stream_off();
	lck_mtx_unlock(&sound_lock);
	PE_parse_boot_argn("voice_mic", &mic, sizeof(mic));
	if (mic != 0) {
		int error = umi_voice_mic_take();

		uva_mic_claim = true;
		if (error != 0) {
			say("voice-audio: mic rc=%d: the call goes on without the microphone (downlink only)\n", error);
			if (umi_voice_mic_release() == 0) {
				uva_mic_claim = false;
			}
		} else {
			say("voice-audio: mic rc=0 (TX_CDC_DMA_TX_3 0xb037 running for the call)\n");
		}
	} else {
		say("voice-audio: mic skipped (voice_mic=0): downlink only\n");
	}
	say("voice-audio: owner media->voice rc=0\n");
	return 0;
}

bool
umi_voice_route_mic(void)
{
	return uva_mic_claim;
}

int
umi_voice_route_set(enum umi_voice_route route, uint32_t percent)
{
	uint32_t floor = 240, attenuation;
	int error = 0;

	if (!uva_media_suspended) {
		return EBUSY;
	}
	if (route == UMI_VOICE_RECEIVER && umi_voice_rx_available()) {
		if (!uva_rx_active) {
			if (uva_output_on) {
				darwin_speaker_stop();
				uva_output_on = false;
			}
			error = umi_voice_rx_take();
			if (error == 0) {
				uva_rx_active = true;
				uva_output_on = true;
			}
		}
		if (error == 0) {
			error = umi_voice_rx_set_volume(percent);
		}
		say("voice-audio: route=0 (receiver WCD937x EAR) volume=%u rc=%d\n", percent, error);
		return error;
	}
	if (uva_rx_active) {
		(void)umi_voice_rx_release();
		uva_rx_active = false;
		uva_output_on = false;
	}
	PE_parse_boot_argn("voice_below", &floor, sizeof(floor));
	floor = floor < 96 ? 96 : floor > 816 ? 816 : floor;
	lck_mtx_lock(&sound_lock);
	if (!port_on && !afe_on()) {
		error = EIO;
	}
	lck_mtx_unlock(&sound_lock);
	if (error == 0 && !uva_output_on) {
		uva_output_on = true;
		if (!darwin_speaker_start()) {
			error = EIO;
		}
	}
	attenuation = floor + (100 - percent) * 4;
	if (attenuation > 816) {
		attenuation = 816;
	}
	if (percent == 0) {
		attenuation = 816;
	}
	if (error == 0 && !darwin_speaker_call_volume(percent)) {
		error = EIO;
	}
	say("voice-audio: route=%u (%s) volume=%u attenuation=%u.%03u dB rc=%d\n", (unsigned)route,
	    route == UMI_VOICE_RECEIVER ? "receiver (WCD937x EAR unavailable)" : "speaker (TFA9874)", percent,
	    attenuation / 8, attenuation % 8 * 125, error);
	return error;
}

int
umi_voice_route_switch(enum umi_voice_route route)
{
	if (!uva_media_suspended || !uva_output_on) return EBUSY;
	(void)route;    /* both routes share the TFA9874 path on davinci for now */
	return 0;
}

int
umi_voice_route_release(void)
{
	int error = 0;

	if (uva_rx_active) {
		error = umi_voice_rx_release();
		uva_rx_active = false;
		uva_output_on = false;
		if (error != 0) {
			return error;
		}
	} else if (uva_output_on) {
		darwin_speaker_stop();
		uva_output_on = false;
	}
	if (uva_mic_claim) {
		error = umi_voice_mic_release();
		if (error != 0) {
			return error;
		}
		uva_mic_claim = false;
	}
	if (!uva_media_suspended && !__atomic_load_n(&voice_claimed, __ATOMIC_ACQUIRE)) {
		return 0;
	}
	lck_mtx_lock(&sound_lock);
	stream_off();
	if (!port_on && !afe_on()) {
		error = EIO;
	}
	if (error == 0 && !stream_on()) {
		error = EIO;
	}
	ring_tail = ring_head;
	last_sound_us = 0;
	uva_media_suspended = false;
	__atomic_store_n(&voice_claimed, false, __ATOMIC_RELEASE);
	lck_mtx_unlock(&sound_lock);
	say("voice-audio: owner voice->media rc=%d\n", error);
	return error;
}

int
umi_voice_route_health(void)
{
	if (uva_rx_active) {
		return 0;
	}
	return uva_output_on && !darwin_speaker_healthy() ? EIO : 0;
}

/* diagnostics kept small: davinci has no host voice mailbox; one summary line on return */
struct uva_call_summary {
	uint32_t id, direction, rat;
	int route, mic;
};
#define UVA_HISTORY 8u
static struct uva_call_summary uva_history[UVA_HISTORY];
static unsigned uva_history_count;

void
umi_voice_diag_begin(uint32_t call, unsigned direction, unsigned rat)
{
	unsigned n = uva_history_count;
	uva_history[n % UVA_HISTORY] = (struct uva_call_summary){ .id = call, .direction = direction,
	    .rat = rat, .route = -1, .mic = -1 };
	__atomic_store_n(&uva_history_count, n + 1, __ATOMIC_RELEASE);
}

void
umi_voice_diag_mailbox(const char *when, bool started, enum umi_voice_route route)
{
	if (uva_history_count) {
		struct uva_call_summary *h = &uva_history[(uva_history_count - 1) % UVA_HISTORY];
		if (started) { h->route = route; h->mic = umi_voice_route_mic(); }
	}
	say("voice-audio: diag %s: running=%u route=%u mic=%u (internal modem, no host mailbox)\n", when,
	    started ? 1u : 0u, (unsigned)route, umi_voice_route_mic() ? 1u : 0u);
}

void
umi_voice_diag_replay(void)
{
	unsigned n = __atomic_load_n(&uva_history_count, __ATOMIC_ACQUIRE);
	for (unsigned left = n < UVA_HISTORY ? n : UVA_HISTORY; left; left--) {
		unsigned i = n - left;
		const struct uva_call_summary *h = &uva_history[i % UVA_HISTORY];
		say("voice-audio: summary #%u id=%u dir=%u RAT=%u route=%d mic=%d\n", i + 1, h->id, h->direction, h->rat, h->route, h->mic);
	}
}

void
umi_voice_codec_replay(void)
{
}

#endif /* KERNEL */
