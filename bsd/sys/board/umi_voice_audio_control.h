#ifdef KERNEL
/* SPDX-License-Identifier: BSD-2-Clause
 * Request state: bb_lock. Firmware/route state: serialized switch worker only.
 *
 * The call's sound (Phase C) on the Redmi K40: from the Mi 10 (umi) port's umi_voice_audio_control.inc
 * (xm6661885/darwin-xnu-kernel-umi-fixes), replacing darwin-thyme's empty stub. Differences:
 *   - the kill-switch: nothing at all unless boot-arg voice_audio=N (1..3, umi_voice_audio.h) -- 0 or absent is the
 *     call exactly as before Phase C (silent), whatever /var/db/darwin-voice/on or mdm_voice=1 say;
 *   - the mailbox from the modem's allocator (darwin.voice.inc), no separate MHI mapping step;
 *   - a call in CONVERSATION on any RAT (the K40's CS calls are RAT 3, UMTS: modem-boot.log 2026-12-03), stopped at
 *     DISCONNECTING (8) or END (9);
 *   - the route from voice_route / /var/db/darwin-voice/route; optionally follows iOS during the call;
 *   - two failed calls (or one transport/unknown failure) latch it off until reboot: a broken DSP path is not retried
 *     every call. Nothing here touches the modem's data path: the only modem-side thing is the mailbox's 128 KB.
 * Log lines: "voice-audio: <stage> rc=<errno> dsp=<DSP status> running=<0|1>" (darwin_tl), the APR's
 * "voice-audio: apr send/result ..." (darwin.adsp.c) and the sound's "voice-audio: owner/route/mic ..." lines.
 */
/* Call-sound boot args:
 * voice_audio=N       0/absent off, 1 mailbox only, 2 mailbox + passive MVM/CVS sessions, 3 full call sound.
 * voice_route=0|1     0 receiver, 1 speaker (fallback when voice_route_ios is not set).
 * voice_route_ios=1   follow InCallService's route selection during a call.
 * voice_volume=P      call downlink volume 0..100 (default 70).
 */
#include <sys/errno.h>
#include <sys/uio.h>
#include <sys/kauth.h>
#include <sys/proc.h>
#include <sys/sysctl.h>
#include <sys/vnode.h>
#include <sys/board/alioth_call_route.h>
#include <sys/board/umi_voice_audio.h>
#include <sys/board/audio.h>
#define UVA_LOG(...) darwin_tl("voice-audio: " __VA_ARGS__)
static struct {
 bool active, known;
 uint32_t call, generation, completed;
 unsigned rat, direction;
 int32_t requested_route, applied_route;
 uint32_t route_request, volume_request;
 unsigned muted, volume;
 int result;
} uva_control;
static bool uva_mailbox_ready;
static int uva_transport_error;
static unsigned uva_failures;
#include <sys/board/umi_voice_audio_session.h>

/* boot-arg voice_audio=N, read once: 0 (absent) = off, the default */
static uint32_t uva_stage(void)
{
 static bool read;
 static uint32_t stage;
 if (!read) {
  read = true;
  if (!PE_parse_boot_argn("voice_audio", &stage, sizeof(stage))) stage = 0;
  if (stage > 3) stage = 3;
  if (stage) UVA_LOG("voice_audio=%u: %s\n", stage, stage == 1 ? "the mailbox only" :
      stage == 2 ? "the mailbox and the passive voice sessions" : "the call's sound (sessions, route, START)");
 }
 return stage;
}
static uint32_t uva_arg(const char *name, uint32_t value)
{
 uint32_t parsed;
 return PE_parse_boot_argn(name, &parsed, sizeof(parsed)) ? parsed : value;
}

/* Only the system's call screen can select a route as an unprivileged client. */
static bool uva_route_client(struct proc *p)
{
 if (kauth_cred_getuid(kauth_cred_get()) == 0) return true;
 if (!p) return false;
 vnode_t vp = proc_getexecutablevnode(p);
 if (vp == nullptr) return false;
 char path[96];
 int size = sizeof(path);
 bool accepted = vn_getpath(vp, path, &size) == 0 && strcmp(path, "/Applications/InCallService.app/InCallService") == 0;
 vnode_put(vp);
 return accepted;
}

static int uva_route_sysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req)
{
 if (uva_arg("voice_route_ios", 0) != 1 || uva_arg("voice_audio", 0) < 3) return ENOTSUP;
 if (!uva_route_client(req->p)) return EPERM;
 if (!bb_published || !voice_switch_call) return ENXIO;
 struct alioth_call_route route;
 if (!req->newptr) {
  IOLockLock(bb_lock);
  route.generation = uva_control.active ? uva_control.generation : 0;
  route.route = route.generation ? uva_control.applied_route : -1;
  IOLockUnlock(bb_lock);
  return SYSCTL_OUT(req, &route, sizeof(route));
 }
 if (req->newlen != sizeof(route)) return EINVAL;
 int error = SYSCTL_IN(req, &route, sizeof(route));
 if (error) return error;
 if (route.route != UMI_VOICE_RECEIVER && route.route != UMI_VOICE_SPEAKER) return EINVAL;
 IOLockLock(bb_lock);
 if (!uva_control.active || !route.generation || uva_control.generation != route.generation) error = EAGAIN;
 else if (uva_control.requested_route != route.route || uva_control.applied_route != route.route) {
  uva_control.requested_route = route.route;
  uva_control.route_request++;
  thread_call_enter(voice_switch_call);
 }
 IOLockUnlock(bb_lock);
 return error;
}
static int uva_volume_sysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req)
{
 if (!uva_route_client(req->p)) return EPERM;
 uint32_t percent = 0;
 if (!req->newptr) {
  bool muted = false;
  uint32_t generation = 0;
  (void)darwin_audio_call_volume(&percent, &muted, &generation);
  return SYSCTL_OUT(req, &percent, sizeof(percent));
 }
 if (req->newlen != sizeof(percent)) return EINVAL;
 int error = SYSCTL_IN(req, &percent, sizeof(percent));
 if (error) return error;
 if (percent > 100) return EINVAL;
 darwin_audio_set_call_volume(percent, percent == 0);
 return 0;
}
SYSCTL_DECL(_kern_darwin);
SYSCTL_PROC(_kern_darwin, OID_AUTO, call_audio_route, CTLTYPE_OPAQUE | CTLFLAG_RW | CTLFLAG_ANYBODY | CTLFLAG_LOCKED,
    nullptr, 0, uva_route_sysctl, "S,alioth_call_route", "InCallService route selection for the active voice session");
SYSCTL_PROC(_kern_darwin, OID_AUTO, call_volume, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_ANYBODY | CTLFLAG_LOCKED,
    nullptr, 0, uva_volume_sysctl, "I", "call downlink volume 0..100 from InCallService");

static int uva_configure_mailbox(const char **stage, uint32_t *dsp_result)
{
 /* Davinci's SM7150 modem is internal: no voice_mhi / host mailbox mapping is needed. */
 *stage = "internal-modem";
 if (dsp_result != NULL) *dsp_result = 0;
 uva_mailbox_ready = true;
 UVA_LOG("internal modem: no host voice mailbox needed\n");
 return 0;
}

/* The vendor configures the mailbox when the modem and DSP are up. Try that
 * ordering on the same serialized worker, with the call-time setup as fallback. */
static unsigned uva_early_attempts;
static int uva_early_last_rc;
static void uva_try_early_mailbox(void) { /* no host mailbox on the internal modem */ }

static uint32_t uva_option(const char *name, uint32_t value, unsigned base)
{
 char path[96], text[32] = {0}; vnode_t node;
 snprintf(path, sizeof(path), "/var/db/darwin-voice/%s", name);
 if (vnode_lookup(path, 0, &node, vfs_context_kernel())) return value;
 int residual = 0;
 int error = vnode_vtype(node) == VREG ? vn_rdwr(UIO_READ, node, text, sizeof(text)-1, 0,
     UIO_SYSSPACE, 0, vfs_context_ucred(vfs_context_kernel()), &residual, vfs_context_proc(vfs_context_kernel())) : EINVAL;
 vnode_put(node);
 if (error) { UVA_LOG("option %s rc=%d\n", name, error); return value; }
 char *end;
 unsigned long parsed = strtoul(text, &end, base);
 if (end == text || parsed > UINT32_MAX) { UVA_LOG("option %s rc=%d\n", name, EINVAL); return value; }
 UVA_LOG("option %s=%lu\n", name, parsed);
 return (uint32_t)parsed;
}
static void uva_queue(void)
{
 uva_control.generation++;
 uva_control.result = EINPROGRESS;
 if (voice_switch_call) thread_call_enter(voice_switch_call);
}
static int uva_start_locked(uint32_t call, unsigned rat, unsigned direction)
{
 if (!voice_switch_wanted || !uva_stage()) return EPERM;
 if (uva_control.active) return uva_control.call != call ? EBUSY : uva_control.result;
 if (uva_control.generation != uva_control.completed) return EBUSY;
 uva_control.known = uva_control.active = true; uva_control.call = call;
 uva_control.rat = rat; uva_control.direction = direction;
 uva_control.requested_route = uva_control.applied_route = -1;
 uva_control.route_request = 0;
 uva_control.volume_request = 0;
 uva_control.muted = 0;
 uva_control.volume = 70;
 uva_queue(); return EINPROGRESS;
}
static void uva_stop_locked(uint32_t call)
{
 if (!uva_control.active || uva_control.call != call) return;
 uva_control.active = false; uva_queue();
}
/*
 * Each call of an all-call-status indication (QMI VOICE 0x2e, TLV 0x01: id, state, type, direction, mode/RAT, ...;
 * umi_voice.inc). State 3 CONVERSATION, type 0 voice or 2 (as the Mi 10's); RAT 4 LTE / 9 NR5G counted as the
 * IMS/LTE network, every other as GSM/UMTS (the network is only logged: the passive path does not need it).
 */
static void uva_call_state(const uint8_t *call)
{
 UVA_LOG("call %u state %u type %u dir %u rat %u\n", call[0], call[1], call[2], call[3], call[4]);
 if (call[1] == 8 || call[1] == 9) uva_stop_locked(call[0]);
 if (call[1] != 3 || (call[2] != 0 && call[2] != 2)) return;
 (void)uva_start_locked(call[0], call[4], call[3]);
}

/*
 * (2026-12-04, Phase C 3d) Diagnostics while a call's sound runs, from the worker's ~1 s re-entry: the mailbox sampled
 * (does the modem write into it at all?), the DSP's unsolicited voice events, and once in a while the QRTR route
 * between the SDX55 and the audio DSP. Read-only on the AP side; nothing is sent to the DSP or the modem here.
 */
static unsigned uva_diag_ticks;
static uint32_t uva_diag_at;
static uint32_t uva_route_attempted, uva_volume_attempted;

static void uva_live_volume(uint32_t generation, uint32_t request, unsigned volume)
{
 if (request == uva_volume_attempted) return;
 uva_volume_attempted = request;
 if (!uva_session.started) return;
 int error = uva_set_volume(volume);
 UVA_LOG("iOS volume %u rc=%d\n", volume, error);
}

static void uva_live_route(uint32_t generation, uint32_t request, int32_t route)
{
 if (request == uva_route_attempted) return;
 uva_route_attempted = request;
 if (route < 0 || route == (int32_t)uva_session.output || !uva_session.started) return;
 /* On davinci the receiver (RX_CDC_DMA_RX_0, WCD937x EAR) and the speaker (PRIMARY_MI2S_RX,
  * TFA9874) are different AFE ports, so the vocproc must be recreated with the new rx_port.
  * While both routes use the same port (the TFA9874 path, voice_rx off) only the route
  * bookkeeping changes: a stop/start here would drop the call's sound for seconds. */
 uint16_t new_port = (route == UMI_VOICE_RECEIVER && umi_voice_rx_available()) ? 0xb030u : UVA_RX_PORT;
 if (new_port == uva_session.rx_port) {
  (void)umi_voice_route_switch((enum umi_voice_route)route);
  uva_session.output = (enum umi_voice_route)route;
  IOLockLock(bb_lock);
  if (generation == uva_control.generation) uva_control.applied_route = route;
  IOLockUnlock(bb_lock);
  UVA_LOG("iOS route %s rc=0 (same AFE port)\n", route == UMI_VOICE_RECEIVER ? "receiver" : "speaker");
  return;
 }
 struct uva_config config = uva_session.config;
 unsigned volume = uva_control.volume, muted = uva_control.muted;
 int error = uva_session_stop();
 if (!error) error = uva_session_start(config, (enum umi_voice_route)route, muted, volume);
 if (!error) {
  uva_session.output = (enum umi_voice_route)route;
  IOLockLock(bb_lock);
  if (generation == uva_control.generation) uva_control.applied_route = route;
  IOLockUnlock(bb_lock);
 } else {
  int cleanup = uva_session_stop();
  UVA_LOG("route switch cleanup rc=%d\n", cleanup);
 }
 UVA_LOG("iOS route %s rc=%d\n", route == UMI_VOICE_RECEIVER ? "receiver" : "speaker", error);
}

static void uva_diag(const char *when)
{
 umi_voice_diag_mailbox(when, uva_session.started, uva_session.output);
 umi_voice_apr_events_log();
}
static void uva_diag_full(const char *when)
{
 (void)uva_early_attempts; (void)uva_early_last_rc;
 uva_diag(when);
}
static void uva_work_serial(void);
/*
 * (2026-12-04, Phase C 3d) The duplicate start: voice_switch_call is a plain thread_call_allocate() thread call, entered
 * about once a second (voice_schedule_switch); XNU may run a second instance while the first is still inside the
 * stage-3 start (the microphone alone takes over a second), and that second run saw generation != completed and did
 * the whole start again over the first one's objects (estagio3b earpiece log: a second "call 1 in conversation", MVM
 * handle 36, the microphone's SoundWire failure, attach EHANDLE, latched off). One run at a time: a run that finds
 * another in progress returns at once; the next ~1 s re-entry looks again.
 */
static volatile uint32_t uva_running_now;
static void uva_work(void)
{
 static unsigned skipped;
 if (!__sync_bool_compare_and_swap(&uva_running_now, 0u, 1u)) {
  if (skipped++ < 16) UVA_LOG("busy: the worker is already running (a start in progress), this run skipped\n");
  return;
 }
 uva_work_serial();
 __atomic_store_n(&uva_running_now, 0u, __ATOMIC_RELEASE);
}
static void uva_work_serial(void)
{
 IOLockLock(bb_lock);
 bool wanted = voice_switch_wanted;
 if (!wanted && uva_control.active) uva_stop_locked(uva_control.call);
 auto request = uva_control;
 IOLockUnlock(bb_lock);
 if (request.generation == request.completed) {
  if (!request.active) {
   if (wanted) uva_try_early_mailbox();
   return;
   }
   if (!uva_session.started) return;
   uva_live_route(request.generation, request.route_request, request.requested_route);
   uva_live_volume(request.generation, request.volume_request, request.volume);
   uint32_t now = bb_now_ms();
   if (now - uva_diag_at >= 1000) {
    uva_diag_at = now;
    if (++uva_diag_ticks % 2 == 0) {
     char when[24];
     snprintf(when, sizeof(when), "call+%us", uva_diag_ticks);
     if (uva_diag_ticks % 10 == 0) uva_diag_full(when); else uva_diag(when);
    }
   }
  int health = umi_voice_route_health();
  if (!health) return;
  int cleanup = uva_session_stop();
  IOLockLock(bb_lock);
   if (request.generation == uva_control.generation) {
    uva_control.result = health;
    uva_control.applied_route = -1;
   }
  IOLockUnlock(bb_lock);
  UVA_LOG("route-health rc=%d cleanup=%d\n", health, cleanup);
  return;
 }
 int error = 0;
 const char *stage = "stop";
 uint32_t dsp_result = UINT32_MAX;
 struct uva_config config = {};
 bool current;
 enum umi_voice_route route;
 unsigned volume;
 if (!request.active) { error = uva_session_stop(); if (error == EBUSY) uva_transport_error = EBUSY; goto done; }
 umi_voice_diag_begin(request.call, request.direction, request.rat);
 if (uva_transport_error) { error = uva_transport_error; stage = "latched-off"; goto done; }
 UVA_LOG("call %u in conversation (%s): stage %u\n", request.call, (request.rat == 4 || request.rat == 9) ? "LTE/NR" :
     "GSM/UMTS", uva_stage());
 if (!uva_mailbox_ready) {
  error = uva_configure_mailbox(&stage, &dsp_result);
  if (error) goto transport;
 }
 uva_diag_full("before-session");
 if (uva_stage() < 2) { stage = "mailbox-only"; goto done; }
 IOLockLock(bb_lock);
 current = voice_switch_wanted && uva_control.active && request.generation == uva_control.generation;
 request.requested_route = uva_control.requested_route;
 request.route_request = uva_control.route_request;
 IOLockUnlock(bb_lock);
 if (!current) return;
 stage = "session";
 route = (enum umi_voice_route)(uva_option("route", uva_arg("voice_route", 0), 10) ? 1 : 0);
 uva_route_attempted = request.route_request;
 uva_volume_attempted = request.volume_request;
 if (request.requested_route >= 0) route = (enum umi_voice_route)request.requested_route;
 volume = uva_option("volume", uva_arg("voice_volume", 70), 10);
 {
  uint32_t call_percent = 70, call_generation = 0;
  bool call_muted = false;
  if (darwin_audio_call_volume(&call_percent, &call_muted, &call_generation) && call_generation != 0) {
   volume = call_percent;
   request.muted = call_muted ? 1u : 0u;
  }
 }
 if (volume > 100) volume = 100;
 IOLockLock(bb_lock);
 if (request.generation == uva_control.generation) {
  uva_control.volume = volume;
  uva_control.muted = request.muted;
 }
 IOLockUnlock(bb_lock);
 if (uva_session.mvm || uva_session.route) error = uva_session_stop();
 if (!error) {
  config.vsid = uva_option("vsid", uva_arg("voice_vsid", 0x11c05000), 16);
  config.tx_topology = uva_option("tx-topology", uva_arg("voice_topo", 0) ? 0x10f89 : 0x10f70, 16);
  config.rx_topology = uva_option("rx-topology", 0x10f77, 16);
  config.cvp_version = uva_option("cvp-api", uva_arg("voice_cvp", 2), 10);
  config.volume_steps = uva_option("volume-steps", 5, 10);
  config.stage = uva_stage();
  error = uva_session_start(config, route, request.muted, volume);
   if (!error && uva_session.started) { uva_diag_ticks = 0; uva_diag_at = bb_now_ms(); uva_diag_full("after-START"); }
  if (error) {
   int cleanup = uva_session_stop();
   UVA_LOG("unwind rc=%d\n", cleanup);
  }
 }
 if (error) {
  if (uva_session.unknown || ++uva_failures >= 2) {
   uva_transport_error = error;
   UVA_LOG("latched-off after %u failed call(s): calls stay silent until reboot\n", uva_failures);
  }
 }
 goto done;
transport:
 uva_transport_error = error;
 UVA_LOG("latched-off at %s rc=%d: calls stay silent until reboot\n", stage, error);
done:
 IOLockLock(bb_lock);
 if (request.generation == uva_control.generation) {
  uva_control.completed = request.generation; uva_control.result = error;
  uva_control.applied_route = !error && request.active && uva_session.started ? (int32_t)uva_session.output : -1;
 }
 IOLockUnlock(bb_lock);
 UVA_LOG("%s rc=%d dsp=%u running=%u\n", error ? stage : request.active ? (uva_stage() >= 3 ? "running" : "ready") :
     "stopped", error, dsp_result, uva_session.started ? 1u : 0u);
}

#endif /* KERNEL */
