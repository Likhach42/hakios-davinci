/*
 * The microphones on a WCD938x codec, through the audio DSP. The codec's reset pin is the board's
 * mic { }, the LPASS blocks the SoC file's lpass { }. The numbers below were found on the first phone,
 * from Android's own live device tree, its mixer paths (fw-audio/android/) and the vendor's open kernel (techpack/audio: asoc/codecs/bolero/, asoc/codecs/wcd938x/,
 * soc/swr-mstr-ctrl.c, soc/pinctrl-lpi.c, dsp/q6afe.c, asoc/codecs/audio-ext-clk-up.c). Nothing
 * here happens unless boot-arg mic=N asks for it, with adsp=1 (board/adsp.c), which calls
 * darwin_mic_dsp_up() once the DSP's audio services are up.
 *
 * The main microphone under Android (mixer paths "handset-mic" = "amic1", "audio-record"): the
 * analog microphone at ADC1 of the WCD938x codec, whose samples go over SoundWire (the TX master
 * of the LPASS's digital codec, "bolero") into decimator 1 of the TX macro, out of it through the
 * codec DMA interface TX_CDC_DMA_TX_3, the AFE's port, into a stream that is read (ASM). Before any
 * of it: the LPASS's own clocks, which the DSP gives out (Android's audio-ref-clk nodes):
 *   lpass_core_hw_vote   AFE_CMD_REMOTE_LPASS_CORE_HW_VOTE_REQUEST, block 3 ("LPASS_HW_MACRO")
 *   lpass_audio_hw_vote  the same, block 4 ("LPASS_HW_DCODEC")
 *   tx_core_clk          AFE clock 0x30c at 19.2 MHz (qcom,codec-lpass-clk-id, -ext-clk-freq)
 *   tx_npl_clk           AFE clock 0x30d at 19.2 MHz
 * Without them the macros' registers are not to be touched at all: an access to a block without
 * its clock may hang the bus.
 *
 *   mic=1    a look: the votes and the two clocks asked for, then -- only if all four were given --
 *            the registers of the TX and VA macros, of the TX SoundWire master, of the LPASS pins
 *            the master uses and of the codec's reset pin read (nothing written to any of them);
 *            then the clocks and the votes given back
 *   mic=2    ... and the codec brought up far enough to answer on SoundWire, nothing of it set:
 *            its supplies as the boot chain leaves them (L18B and BoB are on: the codec answers; nothing
 *            of the PMICs is touched), its reset released (GPIO83 low 20 us, then high, 16 mA:
 *            msm-cdc-pinctrl's two states), the master's pins to their active state (LPASS GPIOs
 *            0, 1, 2, 14: function 1, 2 mA, slew rate 1; the clock without a pull, the data with a
 *            keeper), the TX macro's clocks as tx_macro_tx_va_mclk_enable() starts them (bolero's
 *            "fs-gen-sequence" in the VA macro, FREQ_MCLK, MCLK_CONTROL, FS_CNT_CONTROL, the
 *            SoundWire clock with a reset), the master started as swrm_runtime_resume() and
 *            swrm_master_init() start it (the frame 50 rows x 2 columns, auto-enumeration, its
 *            interrupts' masks), the codec's TX device waited for (ID 0x000d01170223, the tree's
 *            wcd938x-tx-slave) and its chip ID read over SoundWire. Then all of it undone, in reverse:
 *            the codec back in reset, the pins and registers as they were found
 *   mic=3    ... and the main microphone listened to for mic_secs seconds (default 10, at most 600)
 *            the way Android records from it: the codec set up as wcd938x_bind() and
 *            wcd938x_init_reg() set it up (its interrupts as edges, the mic biases' 2750 mV, its
 *            bias and sleep registers); the DSP's side (a stream read through our memory, ASM
 *            session 2; a device path for recording, ADM; the codec DMA port TX_CDC_DMA_TX_3, AFE
 *            port 0xB037, 48 kHz, 16 bits, one channel: decimator 1); the TX macro's decimator 1 fed
 *            from SWR_MIC0 (the mixer controls "TX DEC1 MUX" SWR_MIC, "TX SMIC MUX1" SWR_MIC0, and
 *            tx_macro_enable_dec()); "MIC BIAS1" and ADC1 in "low power" mode, "ADC1 Volume" 6 (Xiaomi's
 *            mixer paths); the SoundWire port with the bus as Android has it for its handset
 *            microphones (see datapath_on()); then the decimator unmuted after 200 ms and its
 *            filter settled after 300 ms, as tx-macro's delayed work does. Each second's level goes
 *            to the log; with rec_sound=N rec_sound_mic=1 the samples go into the recording that
 *            ./bench sound fetches. Every register write is read back (a few registers that read 0
 *            whatever is written, as on Android, are said so); any mismatch or a DSP command
 *            refused stops it all. Tests: mic_input=0 (decimator 1 fed from ZERO: exact silence),
 *            mic_adc=0 (ADC1 left off), mic_test=1 (no mic bias), mic_test=2 (ADC1's input held),
 *            mic_main=1 (the bus and ports of Android's one-microphone tables: a tone, not the room),
 *            mic_tap=1 with haptic=5 (the vibration motor from 2 s to 3 s of listening, once in a run:
 *            the motor's 175.5 Hz in the samples)
 *
 * What is asked for is given back at the end, and before the DSP is shut down (darwin_mic_dsp_down()).
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <libkern/OSAtomic.h>
#include <vm/memory_types.h>
#include <kern/kalloc.h>
#include <mach/mach_types.h>
#include <machine/machine_routines.h>
#include <miscfs/devfs/devfs.h>
#include <pexpert/pexpert.h>
#include <sys/conf.h>
#include <sys/board/drivers.h>
#include <sys/board/audio.h>
#include <sys/board/input.h>
#include <sys/systm.h>
#include <sys/uio.h>

#include "kernel.h"
#include "cache.h"
#include "board.h"
#include "time.h"

static LCK_GRP_DECLARE(mic_lock_group, "hakios-mic");
static LCK_MTX_DECLARE(mic_lock, &mic_lock_group);      /* what is asked for, and given back */

static uint32_t level;
static bool running;
static bool voice_claimed;              /* umi_voice_mic_take/release: the call's microphone owns the path */

static int say(const char *format, ...) __printflike(1, 2);

/*
 * Every line is kept as well, and all of them said again at the run's end (darwin_mic_quiesce()):
 * the log of a run keeps its beginning and its end, and this happens in between.
 */
#define KEPT_LINES              400
static char kept[KEPT_LINES][168];
static unsigned kept_count;

static int
say(const char *format, ...)
{
	char line[400];
	va_list list;
	int length;

	va_start(list, format);
	length = vsnprintf(line, sizeof(line), format, list);
	va_end(list);
	if (ml_get_interrupts_enabled()) {
		printf("%s", line);
	} else {
		for (const char *c = line; *c != 0; c++) {
			loader_log_putc(*c);
		}
	}
	strlcpy(kept[kept_count++ % KEPT_LINES], line, sizeof(kept[0]));
	return length;
}

/* A line that says all went as it should: not said again in Darwin's later recordings (mic=4), where it is the same each time. */
static bool quiet;
#define note(...)       do { if (!quiet) { say(__VA_ARGS__); } } while (0)

void
darwin_mic_quiesce(void)
{
	if (kept_count == 0) {
		return;
	}
	for (const char *c = "mic: what happened in this run, again:\n"; *c != 0; c++) {
		loader_log_putc(*c);
	}
	for (unsigned i = kept_count > KEPT_LINES ? kept_count - KEPT_LINES : 0; i < kept_count; i++) {
		loader_log_putc('>');
		loader_log_putc(' ');
		const char *line = kept[i % KEPT_LINES];
		size_t length = strlen(line);

		for (const char *c = line; *c != 0; c++) {
			loader_log_putc(*c);
		}
		if (length == 0 || line[length - 1] != '\n') {
			loader_log_putc('\n');
		}
	}
}

#define DARWIN_MMIO_EXACT
#include "mmio.h"
#include "cmd_db.h"
#include "rpmh.h"

static bool broken;                     /* a write that did not read back: nothing more is written, all is undone */
static char last_write[120] = "nothing written";

struct block {
	const char *name;
	uint32_t phys, size;
	vm_offset_t base;
};

static uint32_t
get(struct block *b, const char *name, uint32_t offset)
{
	uint32_t value;

	if (b->base == 0) {
		b->base = ml_io_map(b->phys, b->size);
	}
	value = rd(b->base + offset);
	note("mic: %s %s (%#x) = %#x\n", b->name, name, b->phys + offset, value);
	return value;
}

/*
 * A register written (and read back, unless `check' is 0: some bits clear themselves). A write that
 * does not read back as written (in the bits of `check') stops the bring-up.
 */
static bool
put(struct block *b, const char *name, uint32_t offset, uint32_t value, uint32_t check)
{
	uint32_t back;

	if (broken) {
		return false;
	}
	if (b->base == 0) {
		b->base = ml_io_map(b->phys, b->size);
	}
	snprintf(last_write, sizeof(last_write), "%#x to %s %s (%#x)", value, b->name, name, b->phys + offset);
	wr(b->base + offset, value);
	back = rd(b->base + offset);
	if ((back & check) != (value & check)) {
		say("mic: %s %s (%#x) <- %#x, but it reads %#x: STOPPING HERE\n", b->name, name, b->phys + offset, value, back);
		broken = true;
		return false;
	}
	note("mic: %s %s (%#x) <- %#x%s\n", b->name, name, b->phys + offset, value, check ? ", reads back" : "");
	return true;
}

/* only the bits of `mask' changed */
static bool
put_bits(struct block *b, const char *name, uint32_t offset, uint32_t mask, uint32_t value)
{
	uint32_t now;

	if (b->base == 0) {
		b->base = ml_io_map(b->phys, b->size);
	}
	now = rd(b->base + offset);
	return put(b, name, offset, (now & ~mask) | (value & mask), mask);
}

/* ---- the DSP: votes and clocks ------------------------------------------------------------------- */

#define APR_SVC_AFE                             4
#define APR_BASIC_RSP_RESULT                    0x000110e8u
#define APR_WAIT_MS                             1000
#define AFE_SVC_CMD_SET_PARAM                   0x000100f3u
#define AFE_MODULE_CLOCK_SET                    0x0001028fu
#define AFE_PARAM_ID_CLOCK_SET                  0x00010290u
#define AFE_CMD_REMOTE_LPASS_CORE_HW_VOTE_REQUEST       0x000100f4u
#define AFE_CMD_RSP_REMOTE_LPASS_CORE_HW_VOTE_REQUEST   0x000100f5u
#define AFE_CMD_REMOTE_LPASS_CORE_HW_DEVOTE_REQUEST     0x000100f6u
#define LPASS_HW_MACRO_BLOCK                    3
#define LPASS_HW_DCODEC_BLOCK                   4
#define CLOCK_TX_CORE                           0x30c
#define CLOCK_TX_NPL                            0x30d
#define CLOCK_RX_CORE                           0x30e
#define CLOCK_RX_NPL                            0x30f
#define CLOCK_HZ                                19200000
#define CLOCK_COUPLE_NO                         1

static bool unanswered;                 /* the last command() had no answer (the DSP may have done it all the same) */

/*
 * The DSP did not answer a request whose answer carries the handle it is given back with (a vote, our
 * memory's map, a device path): if it was done, it cannot be undone. Nothing more is asked of the DSP
 * for the microphone until the run ends, so that no more of it is left held.
 */
static bool dsp_held;

static void
held(const char *what)
{
	say("mic: %s: NO ANSWER; if the DSP did it, it cannot be given back without the answer's handle: the microphone "
	    "stays off until the run ends\n", what);
	dsp_held = true;
	broken = true;
}

static bool
command(const char *what, uint8_t service, uint32_t opcode, const void *payload, uint32_t length, uint32_t wanted,
    struct darwin_apr_answer *answer)
{
	struct darwin_apr_answer local;

	if (answer == NULL) {
		answer = &local;
	}
	unanswered = !darwin_adsp_apr(service, 0, 0, opcode, payload, length, APR_WAIT_MS, answer);
	if (unanswered) {
		say("mic: %s (opcode %#x): NO ANSWER\n", what, opcode);
		return false;
	}
	if (answer->opcode == APR_BASIC_RSP_RESULT && answer->words[0] == opcode) {
		if (answer->words[1] == 0) {
			note("mic: %s: done\n", what);
		} else {
			say("mic: %s: REFUSED: %s\n", what, darwin_apr_status_name(answer->words[1]));
		}
		return answer->words[1] == 0 && wanted == 0;
	}
	if (wanted != 0 && answer->opcode == wanted) {
		return true;
	}
	say("mic: %s: an answer not expected: opcode %#x, %u bytes: %#x %#x\n", what, answer->opcode, answer->length,
	    answer->words[0], answer->words[1]);
	return false;
}

struct afe_param {
	uint32_t module, param;
	uint16_t size, reserved;
} __attribute__((packed));

struct afe_clock_set {
	uint32_t version, id, hz;
	uint16_t attribute, root;
	uint32_t enable;
} __attribute__((packed));

static bool
afe_service_param(const char *what, uint32_t module, uint32_t param, const void *data, uint16_t size)
{
	uint8_t packet[16 + sizeof(struct afe_param) + 64];
	uint32_t *head = (uint32_t *)packet;
	struct afe_param *p = (struct afe_param *)(packet + 16);

	bzero(packet, sizeof(packet));
	head[0] = (uint32_t)sizeof(*p) + size;          /* payload size; address 0 and handle 0: in band */
	p->module = module;
	p->param = param;
	p->size = size;
	memcpy(packet + 16 + sizeof(*p), data, size);
	return command(what, APR_SVC_AFE, AFE_SVC_CMD_SET_PARAM, packet, 16 + (uint32_t)sizeof(*p) + size, 0, NULL);
}

static bool
afe_clock_hz(const char *what, uint32_t id, uint32_t hz, bool on)
{
	struct afe_clock_set clock = { 1, id, hz, CLOCK_COUPLE_NO, 0, on };

	return afe_service_param(what, AFE_MODULE_CLOCK_SET, AFE_PARAM_ID_CLOCK_SET, &clock, sizeof(clock));
}

static bool
afe_clock(const char *what, uint32_t id, bool on)
{
	return afe_clock_hz(what, id, CLOCK_HZ, on);
}

static uint32_t vote_handle[5];
static bool voted[5], core_clock, npl_clock;

static bool
vote(uint32_t block, const char *client)
{
	struct {
		uint32_t block;
		char client[8];
	} __attribute__((packed)) request = { block, { 0 } };
	struct darwin_apr_answer answer;
	char what[80];

	strlcpy(request.client, client, sizeof(request.client));
	snprintf(what, sizeof(what), "the LPASS's vote for block %u (\"%s\")", block, client);
	if (!command(what, APR_SVC_AFE, AFE_CMD_REMOTE_LPASS_CORE_HW_VOTE_REQUEST, &request, sizeof(request),
	    AFE_CMD_RSP_REMOTE_LPASS_CORE_HW_VOTE_REQUEST, &answer)) {
		if (unanswered) {
			held(what);
		}
		return false;
	}
	vote_handle[block] = answer.words[0];
	voted[block] = true;
	say("mic: %s: given, handle %u\n", what, vote_handle[block]);
	return true;
}

static void
devote(uint32_t block)
{
	uint32_t request[2] = { block, vote_handle[block] };
	char what[64];

	if (!voted[block]) {
		return;
	}
	snprintf(what, sizeof(what), "the LPASS's vote for block %u, given back", block);
	(void)command(what, APR_SVC_AFE, AFE_CMD_REMOTE_LPASS_CORE_HW_DEVOTE_REQUEST, request, sizeof(request), 0, NULL);
	voted[block] = false;
}

static bool
clocks_on(void)
{
	if (!vote(LPASS_HW_MACRO_BLOCK, "LPASS_HW_MACRO")) {
		return false;
	}
	/*
	 * SM7150's AFE (version 0x260000 on davinci; its tree has only lpass_core_hw_vote, no
	 * lpass_audio_hw_vote) refuses block 4 as unsupported. It is not needed there, so carry on;
	 * a DSP that did not answer at all is still fatal (vote() marks it held).
	 */
	if (!vote(LPASS_HW_DCODEC_BLOCK, "LPASS_HW_DCODEC")) {
		if (unanswered) {
			return false;
		}
		say("mic: block 4 is not supported by this AFE; continuing with block 3 only\n");
	}
	/*
	 * Each clock taken before it is asked for: one the DSP did not answer for may be on all the same,
	 * and is turned off with the rest (an off for one that is not on is refused, and no harm)
	 */
	core_clock = true;
	if (!afe_clock("the TX macro's core clock (0x30c) at 19.2 MHz, on", CLOCK_TX_CORE, true)) {
		return false;
	}
	npl_clock = true;
	return afe_clock("the TX macro's NPL clock (0x30d) at 19.2 MHz, on", CLOCK_TX_NPL, true);
}

static void
clocks_off(void)
{
	if (npl_clock) {
		(void)afe_clock("the TX macro's NPL clock, off", CLOCK_TX_NPL, false);
		npl_clock = false;
	}
	if (core_clock) {
		(void)afe_clock("the TX macro's core clock, off", CLOCK_TX_CORE, false);
		core_clock = false;
	}
	devote(LPASS_HW_DCODEC_BLOCK);
	devote(LPASS_HW_MACRO_BLOCK);
}

/* ---- the blocks, read ------------------------------------------------------------------------------ */

/* (where each is: the SoC file's lpass { }, at the start) */
static struct block rx_macro = { "the RX macro", 0, 0x1000 };
static struct block rx_swr = { "the RX SoundWire master", 0, 0x2000 };
static struct block tx_macro = { "the TX macro", 0, 0x1000 };
static struct block va_macro = { "the VA macro", 0, 0x1000 };
static struct block tx_swr = { "the TX SoundWire master", 0, 0x2000 };
static struct block tx_hctl = { "the TX SoundWire master's HCTL", 0, 0x1000 };        /* the page of its register ... */
#define HCTL                    (darwin_board()->lpass.tx_swr_hctl & 0xfffu)            /* ... and where in it that is */
static struct block lpi = { "the LPASS pins", 0, 0x10000 };
static struct block tlmm = { "the pin controller", 0, 0x100000 };       /* where: the SoC file's pins { }, at the start */
/* the TX SoundWire's pins (the SoC file's lpass { } swr-tx-pins): the clock without a pull, the data lines pulled down */
#define SWR_PINS                (darwin_board()->lpass.swr_tx_pin_count)
#define SWR_PIN(i)              ((unsigned)darwin_board()->lpass.swr_tx_pins[i])
#define SWR_SLEW_BIT(i)         ((unsigned)darwin_board()->lpass.swr_tx_slew[i])
#define SWR_PULL(i)             ((i) == 0 ? 0u : 2u)

/* The codec's reset: which of the SoC's pins it is on is the board's mic { } (the codec node's reset-gpios). */
#define RESET_PIN               ((uint32_t)darwin_board()->mic.codec_reset)
#define TLMM_CFG_RESET          (0x1000 * RESET_PIN)
#define TLMM_IO_RESET           (0x1000 * RESET_PIN + 4)
#define LPI_CFG_RESET           (0x1000 * RESET_PIN)
#define LPI_IO_RESET            (0x1000 * RESET_PIN + 4)
#define WCD937X                 (darwin_board_has(DARWIN_HAS_MIC_WCD937X))
#define HAVE_HCTL               (darwin_board()->lpass.tx_swr_hctl != 0)

/* "gpio83 " and what is said of it (for one line at a time: the text is the last asked for) */
static const char *
reset_name(const char *what)
{
	static char name[64];

	snprintf(name, sizeof(name), "gpio%u %s", RESET_PIN, what);
	return name;
}

static void
look(void)
{
	static const struct { const char *name; uint32_t offset; } tx[] = {
		{ "MCLK_CONTROL", 0x000 }, { "FS_CNT_CONTROL", 0x004 }, { "SWR_CONTROL", 0x008 }, { "TOP_CFG0", 0x080 },
		{ "SWR_CTRL", 0x088 }, { "FREQ_MCLK", 0x090 }, { "SWR_AMIC0_CTL", 0x0d0 }, { "SWR_AMIC1_CTL", 0x0d4 },
	}, va[] = {
		{ "MCLK_CONTROL", 0x000 }, { "FS_CNT_CONTROL", 0x004 }, { "TOP_CFG0", 0x080 },
	}, swr[] = {
		{ "COMP_HW_VERSION", 0x000 }, { "COMP_CFG", 0x004 }, { "COMP_STATUS", 0x014 }, { "COMP_PARAMS", 0x100 },
		{ "COMP_MASTER_ID", 0x104 }, { "INTERRUPT_STATUS", 0x200 }, { "ENUMERATOR_CFG", 0x500 },
		{ "ENUMERATOR_STATUS", 0x504 }, { "MCP_FRAME_CTRL_BANK0", 0x101c }, { "MCP_BUS_CTRL", 0x1044 },
		{ "MCP_CFG", 0x1048 }, { "MCP_STATUS", 0x104c }, { "MCP_SLV_STATUS", 0x1090 },
	};
	for (size_t i = 0; i < sizeof(tx) / sizeof(tx[0]); i++) {
		(void)get(&tx_macro, tx[i].name, tx[i].offset);
	}
	for (size_t i = 0; i < sizeof(va) / sizeof(va[0]); i++) {
		(void)get(&va_macro, va[i].name, va[i].offset);
	}
	for (unsigned i = 0; i < SWR_PINS; i++) {
		char name[48];

		snprintf(name, sizeof(name), "gpio%u config (SoundWire TX)", SWR_PIN(i));
		(void)get(&lpi, name, 0x1000 * SWR_PIN(i));
		snprintf(name, sizeof(name), "gpio%u in/out", SWR_PIN(i));
		(void)get(&lpi, name, 0x1000 * SWR_PIN(i) + 4);
	}
	if (darwin_board()->mic.codec_reset_lpi) {
		if (lpi.base == 0) {
			lpi.base = ml_io_map(lpi.phys, lpi.size);
		}
		(void)get(&lpi, "the codec's reset config (LPI)", LPI_CFG_RESET);
		(void)get(&lpi, "the codec's reset in/out (LPI)", LPI_IO_RESET);
	} else {
		(void)get(&tlmm, reset_name("config (the codec's reset)"), TLMM_CFG_RESET);
		(void)get(&tlmm, reset_name("in/out"), TLMM_IO_RESET);
	}
	/* (last: the master is a block of its own, and not yet known; with its version above 1.5.1 the votes are all it needs) */
	for (size_t i = 0; i < sizeof(swr) / sizeof(swr[0]); i++) {
		(void)get(&tx_swr, swr[i].name, swr[i].offset);
	}
	if (HAVE_HCTL) {
		(void)get(&tx_hctl, "HCTL", HCTL);
	} else {
		say("mic: no HCTL register in the board's lpass { } (tx-swr-hctl = 0): skipped\n");
	}
}

/* ---- the codec's reset, the master's pins ------------------------------------------------------------ */

static uint32_t found_reset_cfg, found_reset_io;
static bool reset_taken;

static bool
reset_release(void)
{
	struct block *b = darwin_board()->mic.codec_reset_lpi ? &lpi : &tlmm;
	uint32_t cfg = b == &lpi ? LPI_CFG_RESET : TLMM_CFG_RESET;
	uint32_t io = b == &lpi ? LPI_IO_RESET : TLMM_IO_RESET;

	if (b->base == 0) {
		b->base = ml_io_map(b->phys, b->size);
	}
	found_reset_cfg = rd(b->base + cfg);
	found_reset_io = rd(b->base + io);
	reset_taken = true;
	/*
	 * WCD937x on davinci: LPI pin6, function 2 (cdc_pdm_rx, the tree's lpi_wcd937x_reset states),
	 * 16 mA, no pull, output. A low pulse of 20-30 us, then high: wcd937x_reset().
	 * (On the TLMM the same: 16 mA, no pull, output, low 30 us, high 30 us.)
	 */
	if (!put(b, reset_name(b == &lpi ? "config: func2, 16 mA, no pull, output" : "config: gpio, 16 mA, no pull, output"),
	    cfg, b == &lpi ? 0x3c8 : 0x3c0, 0x3ff) ||
	    !put(b, reset_name("out: low (the codec in reset)"), io, 0, 2)) {
		return false;
	}
	spin_us(30);
	if (!put(b, reset_name("out: high (the codec out of reset)"), io, 2, 2)) {
		return false;
	}
	spin_us(30);
	return true;
}

static void
reset_restore(void)
{
	struct block *b = darwin_board()->mic.codec_reset_lpi ? &lpi : &tlmm;
	uint32_t cfg = b == &lpi ? LPI_CFG_RESET : TLMM_CFG_RESET;
	uint32_t io = b == &lpi ? LPI_IO_RESET : TLMM_IO_RESET;

	if (!reset_taken) {
		return;
	}
	broken = false;         /* (putting back is done whatever went before) */
	(void)put(b, reset_name("out: low (the codec in reset)"), io, 0, 2);
	(void)put(b, reset_name("config, as it was found"), cfg, found_reset_cfg, 0x3ff);
	(void)put(b, reset_name("out, as it was found"), io, found_reset_io & 2, 2);
	reset_taken = false;
}

static struct block lpi_slew = { "the LPASS pins' slew rates", 0, 0x1000 };     /* where: the SoC file's lpass { } */
static uint32_t found_pin_cfg[4], found_pin_dir[4], found_slew, found_slew2, slew_mask;   /* (the slew bits the pins have) */
static bool pins_taken;

/* where each block is: the SoC file's pins { } and lpass { } */
static void
blocks_from_board(void)
{
	tlmm.phys = darwin_board()->pins.tlmm;
	tx_macro.phys = darwin_board()->lpass.tx_macro;
	va_macro.phys = darwin_board()->lpass.va_macro;
	tx_swr.phys = darwin_board()->lpass.tx_swr;
	rx_macro.phys = darwin_board()->lpass.tx_macro + 0x20000u;
	rx_swr.phys = darwin_board()->lpass.tx_swr + 0x20000u;
	tx_hctl.phys = darwin_board()->lpass.tx_swr_hctl & ~0xfffu;
	lpi.phys = darwin_board()->lpass.lpi;
	lpi_slew.phys = darwin_board()->lpass.lpi_slew;
}

static bool
pins_on(void)
{
	uint32_t slew;

	if (lpi.base == 0) {
		lpi.base = ml_io_map(lpi.phys, lpi.size);
	}
	if (lpi_slew.base == 0) {
		lpi_slew.base = ml_io_map(lpi_slew.phys, lpi_slew.size);
	}
	for (unsigned i = 0; i < SWR_PINS; i++) {
		found_pin_cfg[i] = rd(lpi.base + 0x1000 * SWR_PIN(i));
		found_pin_dir[i] = rd(lpi.base + 0x1000 * SWR_PIN(i) + 4);
	}
	found_slew = rd(lpi_slew.base);
	pins_taken = true;
	if (WCD937X) {
		/*
		 * The tree's slew_rate_reg1/2, written by the vendor bolero-cdc.c (iowrite32): 0x3333 and 0x0f.
		 * The WCD937x's LPI pins are 0..13; these registers sit at 0x62b6f000 and 0x62b6f004.
		 */
		found_slew2 = rd(lpi_slew.base + 4);
		say("mic: the LPASS slew regs as found: %#x %#x; writing 0x3333 0x0f\n", found_slew, found_slew2);
		if (!put(&lpi_slew, "bolero slew_rate_reg1", 0, 0x3333, 0) ||
		    !put(&lpi_slew, "bolero slew_rate_reg2", 4, 0x0f, 0)) {
			return false;
		}
	} else {
		slew = found_slew;
		for (unsigned i = 0; i < SWR_PINS; i++) {
			slew = (slew & ~(3u << SWR_SLEW_BIT(i))) | (1u << SWR_SLEW_BIT(i));
			slew_mask |= 3u << SWR_SLEW_BIT(i);
		}
		if (!put(&lpi_slew, "slew rates: 1 for the SoundWire's pins", 0, slew, slew_mask)) {
			return false;
		}
	}
	for (unsigned i = 0; i < SWR_PINS; i++) {
		uint32_t cfg;

		/* [1:0] pull, [5:2] function, [8:6] drive (mA / 2 - 1), [9] output.
		 * davinci's WCD937x tree: func2/func3/func2, bus-hold on all, 8 mA, not an output. */
		if (WCD937X) {
			uint32_t func = i == 1 ? 3u : 2u;
			cfg = (found_pin_cfg[i] & ~0x3ffu) | 2u | func << 2 | 3u << 6;
		} else {
			cfg = (found_pin_cfg[i] & ~0x3ffu) | SWR_PULL(i) | 1u << 2;
		}
		if (!put(&lpi, i == 0 ? "the SoundWire TX clock's pin" : "a SoundWire TX data pin", 0x1000 * SWR_PIN(i), cfg, 0x3ff) ||
		    !put(&lpi, "its direction: in", 0x1000 * SWR_PIN(i) + 4, 0, 2)) {
			return false;
		}
	}
	return true;
}

static void
pins_restore(void)
{
	if (!pins_taken) {
		return;
	}
	broken = false;
	for (unsigned i = 0; i < SWR_PINS; i++) {
		(void)put(&lpi, "a pin, as it was found", 0x1000 * SWR_PIN(i), found_pin_cfg[i], 0x3ff);
		(void)put(&lpi, "its direction, as it was found", 0x1000 * SWR_PIN(i) + 4, found_pin_dir[i], 2);
	}
	(void)put(&lpi_slew, "slew rates, as they were found", 0, found_slew, WCD937X ? 0 : slew_mask);
	if (WCD937X) {
		(void)put(&lpi_slew, "bolero slew_rate_reg2, as it was found", 4, found_slew2, 0);
	}
	pins_taken = false;
}

/* ---- the TX macro's clocks, the SoundWire master ----------------------------------------------------- */

#define TX_MCLK_CONTROL         0x000
#define TX_FS_CNT_CONTROL       0x004
#define TX_SWR_CONTROL          0x008
#define TX_FREQ_MCLK            0x090
#define VA_MCLK_CONTROL         0x000
#define VA_FS_CNT_CONTROL       0x004
#define VA_TOP_CFG0             0x080

#define SWRM_COMP_CFG                   0x0004
#define SWRM_COMP_SW_RESET              0x0008
#define SWRM_COMP_STATUS                0x0014
#define SWRM_INTERRUPT_EN               0x0204
#define SWRM_INTERRUPT_CLEAR            0x0208
#define SWRM_CPU1_INTERRUPT_EN          0x0210
#define SWRM_CMD_FIFO_WR_CMD            0x0300
#define SWRM_CMD_FIFO_RD_CMD            0x0304
#define SWRM_CMD_FIFO_CMD               0x0308
#define SWRM_CMD_FIFO_STATUS            0x030c
#define SWRM_CMD_FIFO_CFG               0x0314
#define SWRM_CMD_FIFO_RD_FIFO           0x0318
#define SWRM_ENUMERATOR_CFG             0x0500
#define SWRM_ENUMERATOR_SLAVE_DEV_ID_1(m) (0x0530 + 0x8 * (m))
#define SWRM_ENUMERATOR_SLAVE_DEV_ID_2(m) (0x0534 + 0x8 * (m))
#define SWRM_MCP_FRAME_CTRL_BANK0       0x101c
#define SWRM_MCP_BUS_CTRL               0x1044
#define SWRM_MCP_CFG                    0x1048
#define SWRM_MCP_SLV_STATUS             0x1090
#define SWRM_INTERRUPT_STATUS_MASK      0x1fdfd
#define SWR_BUS_HZ                      9600000         /* MCLK_FREQ: FREQ_MCLK 1 is 9.6 MHz */
#define SWR_ROWS                        50
#define SWR_COLUMNS                     2
#define SWR_FRAME_SYNC_HZ               4000
#define CODEC_TX_ID                     0x000d01170223ull       /* the tree's wcd938x-tx-slave */
#define SWRS_SCP_INT_STATUS_MASK_1      0x41

static bool tx_clocks_taken, master_taken;
static uint32_t found_hctl;
static uint8_t read_id = 0;

static bool
tx_clocks_on(void)
{
	tx_clocks_taken = true;
	/* bolero_clk_rsc_fs_gen_request(): the tree's qcom,fs-gen-sequence, register, mask, value */
	return put_bits(&va_macro, "MCLK_CONTROL (fs-gen)", VA_MCLK_CONTROL, 0x01, 0x01) &&
	       put_bits(&va_macro, "FS_CNT_CONTROL (fs-gen)", VA_FS_CNT_CONTROL, 0x03, 0x03) &&
	       put_bits(&va_macro, "FS_CNT_CONTROL (fs-gen)", VA_FS_CNT_CONTROL, 0x03, 0x01) &&
	       put_bits(&va_macro, "TOP_CFG0 (fs-gen)", VA_TOP_CFG0, 0x02, 0x02) &&
	       /*
	        * tx_macro_mclk_enable(): "9.6 MHz MCLK" -- written as Android writes it; on the phone it reads
	        * 0 back whether the macro's clock runs or not (Android never reads it)
	        */
	       put(&tx_macro, "FREQ_MCLK: 9.6 MHz (it reads 0 back whatever is written)", TX_FREQ_MCLK, 1, 0) &&
	       put_bits(&tx_macro, "MCLK_CONTROL: on", TX_MCLK_CONTROL, 0x01, 0x01) &&
	       put_bits(&tx_macro, "FS_CNT_CONTROL: on", TX_FS_CNT_CONTROL, 0x01, 0x01) &&
	       /* tx_macro_tx_va_mclk_enable(): the SoundWire clock, with the first reset */
	       put_bits(&tx_macro, "SWR_CONTROL: reset", TX_SWR_CONTROL, 0x02, 0x02) &&
	       put_bits(&tx_macro, "SWR_CONTROL: clock on", TX_SWR_CONTROL, 0x01, 0x01) &&
	       put_bits(&tx_macro, "SWR_CONTROL: reset over", TX_SWR_CONTROL, 0x02, 0x00);
}

static void
tx_clocks_off(void)
{
	if (!tx_clocks_taken) {
		return;
	}
	broken = false;
	(void)put_bits(&tx_macro, "SWR_CONTROL: clock off", TX_SWR_CONTROL, 0x01, 0x00);
	(void)put_bits(&tx_macro, "FS_CNT_CONTROL: off", TX_FS_CNT_CONTROL, 0x01, 0x00);
	(void)put_bits(&tx_macro, "MCLK_CONTROL: off", TX_MCLK_CONTROL, 0x01, 0x00);
	(void)put(&tx_macro, "FREQ_MCLK: as at reset", TX_FREQ_MCLK, 0, 0);
	(void)put_bits(&va_macro, "TOP_CFG0 (fs-gen off)", VA_TOP_CFG0, 0x02, 0x00);
	(void)put_bits(&va_macro, "FS_CNT_CONTROL (fs-gen off)", VA_FS_CNT_CONTROL, 0x03, 0x00);
	(void)put_bits(&va_macro, "MCLK_CONTROL (fs-gen off)", VA_MCLK_CONTROL, 0x01, 0x00);
	tx_clocks_taken = false;
}

static uint32_t
swr_rd(uint32_t offset)
{
	if (tx_swr.base == 0) {
		tx_swr.base = ml_io_map(tx_swr.phys, tx_swr.size);
	}
	return rd(tx_swr.base + offset);
}

static bool
master_on(void)
{
	uint32_t ssp = SWR_BUS_HZ * 2 / (SWR_ROWS * SWR_COLUMNS * SWR_FRAME_SYNC_HZ), cfg;
	bool linked = false;

	master_taken = true;
	if (HAVE_HCTL) {
		if (tx_hctl.base == 0) {
			tx_hctl.base = ml_io_map(tx_hctl.phys, tx_hctl.size);
		}
		found_hctl = rd(tx_hctl.base + HCTL);
		/* "SW workaround to gate hw_ctl for SWR version >= 1.6" */
		if (!put(&tx_hctl, "HCTL: bit 1 cleared", HCTL, found_hctl & ~2u, 0x3)) {
			return false;
		}
		spin_us(505);
	} else {
		found_hctl = 0;
		say("mic: no HCTL register: skipping the HCTL workaround\n");
	}
	/* swrm_runtime_resume(): the reset written twice, as it does */
	if (!put(&tx_swr, "COMP_SW_RESET", SWRM_COMP_SW_RESET, 1, 0) || !put(&tx_swr, "COMP_SW_RESET", SWRM_COMP_SW_RESET, 1, 0) ||
	    !put(&tx_swr, "MCP_BUS_CTRL", SWRM_MCP_BUS_CTRL, 1, 0)) {
		return false;
	}
	/* swrm_master_init() */
	cfg = (swr_rd(SWRM_MCP_CFG) & ~0x3e0000u) | 0x1fu << 17;
	if (!put(&tx_swr, "MCP_FRAME_CTRL_BANK0: 50 rows, 2 columns", SWRM_MCP_FRAME_CTRL_BANK0, 1u << 3 | 0u | (ssp - 1) << 16,
	    0xffffffff) ||
	    !put(&tx_swr, "ENUMERATOR_CFG: auto", SWRM_ENUMERATOR_CFG, 1, 1) ||
	    !put(&tx_swr, "MCP_CFG: 31 pings", SWRM_MCP_CFG, cfg, 0x3e0000) ||
	    !put(&tx_swr, "CMD_FIFO_CFG: 3 retries", SWRM_CMD_FIFO_CFG, 3, 0xff) ||
	    !put(&tx_swr, "MCP_BUS_CTRL", SWRM_MCP_BUS_CTRL, 2, 0) ||
	    !put(&tx_swr, "COMP_CFG: interrupts as pulses", SWRM_COMP_CFG, 2, 0) ||
	    !put(&tx_swr, "INTERRUPT_CLEAR", SWRM_INTERRUPT_CLEAR, 0xffffffff, 0) ||
	    !put(&tx_swr, "INTERRUPT_EN", SWRM_INTERRUPT_EN, SWRM_INTERRUPT_STATUS_MASK, 0) ||
	    !put(&tx_swr, "CPU1_INTERRUPT_EN", SWRM_CPU1_INTERRUPT_EN, SWRM_INTERRUPT_STATUS_MASK, 0) ||
	    !put(&tx_swr, "COMP_CFG: on", SWRM_COMP_CFG, 3, 0)) {
		return false;
	}
	for (int i = 0; i < 100 && !linked; i++) {
		linked = swr_rd(SWRM_COMP_STATUS) & 1;
		if (!linked) {
			spin_us(510);
		}
	}
	say("mic: the SoundWire link %s (COMP_STATUS %#x)\n", linked ? "IS UP" : "DID NOT COME UP", swr_rd(SWRM_COMP_STATUS));
	if (!linked) {
		return false;
	}
	return put(&tx_swr, "CMD_FIFO_CFG: | 0x80000000", SWRM_CMD_FIFO_CFG, swr_rd(SWRM_CMD_FIFO_CFG) | 0x80000000u, 0);
}

static void
master_off(void)
{
	if (!master_taken) {
		return;
	}
	broken = false;
	(void)put(&tx_swr, "COMP_CFG: off", SWRM_COMP_CFG, 0, 0);
	(void)put(&tx_swr, "INTERRUPT_EN: none", SWRM_INTERRUPT_EN, 0, 0);
	(void)put(&tx_swr, "CPU1_INTERRUPT_EN: none", SWRM_CPU1_INTERRUPT_EN, 0, 0);
	(void)put(&tx_swr, "COMP_SW_RESET", SWRM_COMP_SW_RESET, 1, 0);
	if (HAVE_HCTL) {
		(void)put(&tx_hctl, "HCTL, as it was found", HCTL, found_hctl, 0x3);
	}
	master_taken = false;
}

/* A command to a device on the bus (SWR_REG_VAL_PACK): a register written. */
static bool
swr_write(uint8_t device, uint16_t reg, uint8_t value, uint8_t id)
{
	uint32_t command = reg | (uint32_t)id << 16 | (uint32_t)device << 20 | (uint32_t)value << 24;

	for (int i = 0; i < 20 && ((swr_rd(SWRM_CMD_FIFO_STATUS) >> 8) & 0x1f) >= 16; i++) {
		spin_us(500);
	}
	snprintf(last_write, sizeof(last_write), "SoundWire: device %u register %#x <- %#x", device, reg, value);
	wr(tx_swr.base + SWRM_CMD_FIFO_WR_CMD, command);
	spin_us(155);
	return true;
}

/* ... and one read: false if the answer does not come (or is not this command's) */
static bool
swr_read(uint8_t device, uint16_t reg, uint8_t *value)
{
	uint32_t answer = 0;

	read_id = read_id < 14 ? read_id + 1 : 0;
	wr(tx_swr.base + SWRM_CMD_FIFO_RD_CMD, reg | (uint32_t)read_id << 16 | (uint32_t)device << 20 | 1u << 24);
	spin_us(255);
	for (int tries = 0; tries < 4; tries++) {
		for (int i = 0; i < 20 && ((swr_rd(SWRM_CMD_FIFO_STATUS) >> 16) & 0x1f) == 0; i++) {
			spin_us(500);
		}
		answer = swr_rd(SWRM_CMD_FIFO_RD_FIFO);
		if (((answer >> 8) & 0xf) == read_id) {
			*value = (uint8_t)answer;
			return true;
		}
		spin_us(505);
	}
	say("mic: SoundWire: device %u register %#x: no answer (fifo %#x, last %#x)\n", device, reg, swr_rd(SWRM_CMD_FIFO_STATUS),
	    answer);
	return false;
}

static uint8_t codec_device;

/* the codec's TX device, enumerated: its device number, 0 if it did not show up */
static uint8_t
codec_wait(void)
{
	for (int waited = 0; waited < 200; waited++) {
		for (uint8_t d = 1; d <= 11; d++) {
			uint64_t id = (uint64_t)swr_rd(SWRM_ENUMERATOR_SLAVE_DEV_ID_2(d)) << 32 | swr_rd(SWRM_ENUMERATOR_SLAVE_DEV_ID_1(d));
			uint32_t status = (swr_rd(SWRM_MCP_SLV_STATUS) >> (2 * d)) & 3;

			/* WCD938x: 0x000d01170223; WCD937x (davinci): 0x000001170223: same lower 32 bits */
			if ((id & 0xffffffffull) == (CODEC_TX_ID & 0xffffffffull) && (status == 1 || status == 2)) {
				say("mic: the codec's TX device is device %u on the bus (ID %#llx, status %u) after %d ms\n", d,
				    id & 0xffffffffffffull, status, waited);
				return d;
			}
		}
		sleep_ms(1);
	}
	say("mic: the codec's TX device did not show up; the master has seen:\n");
	for (uint8_t d = 1; d <= 11; d++) {
		uint64_t id = (uint64_t)swr_rd(SWRM_ENUMERATOR_SLAVE_DEV_ID_2(d)) << 32 | swr_rd(SWRM_ENUMERATOR_SLAVE_DEV_ID_1(d));

		if (id != 0) {
			say("mic:   device %u: ID %#llx\n", d, id);
		}
	}
	say("mic:   slave status %#x\n", swr_rd(SWRM_MCP_SLV_STATUS));
	return 0;
}

static void
codec_look(void)
{
	static const struct { const char *name; uint16_t reg; } regs[] = {
		{ "DIGITAL_CHIP_ID0", 0x3401 }, { "DIGITAL_CHIP_ID1", 0x3402 }, { "DIGITAL_CHIP_ID2", 0x3403 },
		{ "DIGITAL_CHIP_ID3", 0x3404 }, { "EFUSE_REG_0 (chip id: bits 4:1)", 0x34b0 },
		{ "SCP DEVICE_ID_0", 0x0050 }, { "SCP DEVICE_ID_1", 0x0051 },
	};

	for (size_t i = 0; i < sizeof(regs) / sizeof(regs[0]); i++) {
		uint8_t value;

		if (swr_read(codec_device, regs[i].reg, &value)) {
			say("mic: the codec's %s (%#x) = %#x\n", regs[i].name, regs[i].reg, value);
		}
	}
}


/* ---- mic=3: the codec set up as Android sets it up for the main microphone ----------------------------- */

#define WCD_ANA_BIAS                    0x3001
#define WCD_ANA_TX_CH1                  0x300e
#define WCD_ANA_TX_CH2                  0x300f
#define WCD_ANA_TX_CH3                  0x3010
#define WCD_ANA_TX_CH3_HPF              0x3011
#define WCD_ANA_MICB1                   0x3022
#define WCD_ANA_MICB2                   0x3023
#define WCD_ANA_MICB3                   0x3025
#define WCD_ANA_MICB4                   0x3026
#define WCD_BIAS_VBG_FINE_ADJ           0x3029
#define WCD_MICB1_TEST_CTL_1            0x306b
#define WCD_MICB1_TEST_CTL_2            0x306c
#define WCD_MICB2_TEST_CTL_1            0x306e
#define WCD_MICB2_TEST_CTL_2            0x306f
#define WCD_MICB3_TEST_CTL_1            0x3071
#define WCD_MICB3_TEST_CTL_2            0x3072
#define WCD_MICB4_TEST_CTL_1            0x3074
#define WCD_MICB4_TEST_CTL_2            0x3075
#define WCD_TX_3_4_TEST_BLK_EN2         0x308f
#define WCD_HPH_REFBUFF_UHQA_CTL        0x30dd
#define WCD_HPH_SURGE_HPHLR_SURGE_EN    0x30e2
#define WCD_SLEEP_CTL                   0x3103
#define WCD_LDORXTX_CONFIG              0x312a
#define WCD_HPH_NEW_INT_RDAC_GAIN_CTL   0x3132
#define WCD_HPH_NEW_INT_RDAC_HD2_CTL_L  0x3140
#define WCD_HPH_NEW_INT_RDAC_HD2_CTL_R  0x3141
#define WCD937X_HPH_NEW_INT_RDAC_HD2_CTL_L 0x3133
#define WCD937X_HPH_NEW_INT_RDAC_HD2_CTL_R 0x3136
#define WCD_TXFE_ICTRL_STG2MAIN_ULP     0x31df
#define WCD_TXFE_ICTRL_STG2CASC_ULP     0x31e1
#define WCD_SWR_TX_CLK_RATE             0x3405
#define WCD_CDC_ANA_CLK_CTL             0x3408
#define WCD_CDC_DIG_CLK_CTL             0x3409
#define WCD_CDC_TX_ANA_MODE_0_1         0x3410
#define WCD_CDC_ANA_TX_CLK_CTL          0x3417
#define WCD_CDC_REQ_CTL                 0x3457
#define WCD_CDC_DMIC_CTL                0x345b
#define WCD_INTR_LEVEL_0                0x3474
#define WCD_EFUSE_REG_0                 0x34b0
#define WCD_EFUSE_REG_16                0x34c0
#define WCD_EFUSE_REG_17                0x34c1
#define WCD_EFUSE_REG_29                0x34cd
#define WCD_EFUSE_REG_30                0x34ce
#define WCD_TX_REQ_FB_CTL_0             0x34d0
#define SWRS_SCP_CONTROL                0x0044
#define SWRS_SCP_FRAME_CTRL_BANK(m)     (0x0060 + 0x10 * (m))
#define SWRS_SCP_HOST_CLK_DIV2_CTL_BANK(m) (0x00e0 + 0x10 * (m))
#define SWRS_DP_CHANNEL_ENABLE_BANK(n, m) (0x120 + 0x100 * (n) + 0x10 * (m))
#define SWRS_DP_SAMPLE_CONTROL_1_BANK(n, m) (0x122 + 0x100 * (n) + 0x10 * (m))
#define SWRS_DP_SAMPLE_CONTROL_2_BANK(n, m) (0x123 + 0x100 * (n) + 0x10 * (m))
#define SWRS_DP_OFFSET_CONTROL_1_BANK(n, m) (0x124 + 0x100 * (n) + 0x10 * (m))
#define SWRS_DP_OFFSET_CONTROL_2_BANK(n, m) (0x125 + 0x100 * (n) + 0x10 * (m))
#define SWRS_DP_LANE_CONTROL_BANK(n, m) (0x128 + 0x100 * (n) + 0x10 * (m))
#define SWRM_MCP_STATUS                 0x104c
#define SWRM_MCP_FRAME_CTRL_BANK(m)     (0x101c + 0x40 * (m))
#define SWRM_DP_PORT_CTRL_BANK(n, m)    (0x1024 + 0x100 * (n) + 0x40 * (m))
#define SWRM_DP_BLOCK_CTRL_1(n)         (0x102c + 0x100 * (n))
#define SWRM_DP_BLOCK_CTRL_3_BANK(n, m) (0x1038 + 0x100 * (n) + 0x40 * (m))
#define SWRS_DP_BLOCK_CONTROL_1(n)      (0x0103 + 0x100 * (n))
#define SWRS_DP_HCONTROL_BANK(n, m)     (0x0126 + 0x100 * (n) + 0x10 * (m))
#define SWRS_DP_BLOCK_CONTROL_3_BANK(n, m) (0x0127 + 0x100 * (n) + 0x10 * (m))
#define SWRM_DP_PORT_CTRL_2_BANK(n, m)  (0x1028 + 0x100 * (n) + 0x40 * (m))
#define SWRM_DP_PORT_HCTRL_BANK(n, m)   (0x1034 + 0x100 * (n) + 0x40 * (m))
#define SWRM_DP_SAMPLECTRL2_BANK(n, m)  (0x103c + 0x100 * (n) + 0x40 * (m))

static uint8_t write_id;

/* a register of the codec's (device codec_device on the bus) written and, unless `check' is 0, read back */
static bool
codec_put(uint16_t reg, uint8_t value, uint8_t check)
{
	uint8_t back = 0;

	if (broken) {
		return false;
	}
	write_id = write_id < 14 ? write_id + 1 : 0;
	swr_write(codec_device, reg, value, write_id);
	if (check == 0) {
		note("mic: the codec's 0x%04x <- 0x%02x\n", reg, value);
		return true;
	}
	if (!swr_read(codec_device, reg, &back) || (back & check) != (value & check)) {
		say("mic: the codec's 0x%04x <- 0x%02x, but it reads 0x%02x: STOPPING HERE\n", reg, value, back);
		broken = true;
		return false;
	}
	note("mic: the codec's 0x%04x <- 0x%02x, reads back\n", reg, value);
	return true;
}

static bool
codec_bits(uint16_t reg, uint8_t mask, uint8_t value)
{
	uint8_t now = 0;

	if (broken || !swr_read(codec_device, reg, &now)) {
		broken = true;
		return false;
	}
	return (now & mask) == (value & mask) || codec_put(reg, (uint8_t)((now & ~mask) | (value & mask)), mask);
}

/* a command to all devices on the bus (device 15, command id 15: Android's broadcasts) */
static void
broadcast(uint16_t reg, uint8_t value)
{
	swr_write(0xf, reg, value, 0xf);
	note("mic: SoundWire, to all: 0x%04x <- 0x%02x\n", reg, value);
	sleep_ms(10);           /* ("10 ms for the broadcast to complete", swrm_cmd_fifo_wr_cmd()) */
}

/* to all devices, with an ordinary command id (swrm_cmd_fifo_wr_cmd(..., 0xF, 0x00, ...)) */
static void
to_all(uint16_t reg, uint8_t value)
{
	write_id = write_id < 14 ? write_id + 1 : 0;
	swr_write(0xf, reg, value, write_id);
	note("mic: SoundWire, to all: 0x%04x <- 0x%02x\n", reg, value);
}

struct codec_default {
	uint16_t reg;
	uint8_t value;
};

/* The vendor wcd937x driver's regmap defaults (wcd937x-regmap.c), only the writable ones.
 * Its probe syncs all of them into the codec after reset; several analog defaults are not
 * the chip's power-on values (the LOHIFI RDAC bias at 0x3145, for one). */
static const struct codec_default codec_defaults_tbl[] = {
	{ 0x3001, 0x00 }, { 0x3008, 0x00 }, { 0x3009, 0x0c }, { 0x300a, 0x00 },
	{ 0x300b, 0x02 }, { 0x300e, 0x20 }, { 0x300f, 0x00 }, { 0x3010, 0x20 },
	{ 0x3011, 0x00 }, { 0x3012, 0x00 }, { 0x3013, 0x00 }, { 0x3014, 0x39 },
	{ 0x3015, 0x08 }, { 0x3016, 0x00 }, { 0x301a, 0x00 }, { 0x301b, 0x10 },
	{ 0x301c, 0x20 }, { 0x301d, 0x30 }, { 0x301e, 0x40 }, { 0x301f, 0x50 },
	{ 0x3020, 0x60 }, { 0x3021, 0x70 }, { 0x3022, 0x10 }, { 0x3023, 0x10 },
	{ 0x3024, 0x00 }, { 0x3025, 0x10 }, { 0x3028, 0x2a }, { 0x3029, 0x55 },
	{ 0x3040, 0x01 }, { 0x3041, 0x00 }, { 0x3056, 0x00 }, { 0x3057, 0x00 },
	{ 0x3058, 0x00 }, { 0x3059, 0x00 }, { 0x305a, 0x00 }, { 0x305c, 0x00 },
	{ 0x3067, 0x2b }, { 0x3068, 0x68 }, { 0x3069, 0x00 }, { 0x306a, 0x50 },
	{ 0x306b, 0x1a }, { 0x306c, 0x18 }, { 0x306d, 0xa4 }, { 0x306e, 0x1a },
	{ 0x306f, 0x18 }, { 0x3070, 0xa4 }, { 0x3071, 0x1a }, { 0x3072, 0x18 },
	{ 0x3073, 0xa4 }, { 0x3077, 0x39 }, { 0x3078, 0xc0 }, { 0x3079, 0x6f },
	{ 0x307a, 0x4f }, { 0x307b, 0x2e }, { 0x307c, 0x00 }, { 0x307d, 0xc7 },
	{ 0x307e, 0xff }, { 0x307f, 0xcc }, { 0x3080, 0x09 }, { 0x3081, 0x0a },
	{ 0x3082, 0x38 }, { 0x3083, 0xff }, { 0x3084, 0x00 }, { 0x3087, 0xcc },
	{ 0x3088, 0x09 }, { 0x3089, 0x0a }, { 0x308a, 0x38 }, { 0x308b, 0xff },
	{ 0x308c, 0x00 }, { 0x3097, 0x40 }, { 0x3098, 0x3a }, { 0x3099, 0x00 },
	{ 0x309a, 0x70 }, { 0x309b, 0x82 }, { 0x309c, 0x31 }, { 0x309d, 0x80 },
	{ 0x309e, 0x80 }, { 0x309f, 0x51 }, { 0x30a0, 0x00 }, { 0x30a1, 0x00 },
	{ 0x30a2, 0x77 }, { 0x30a3, 0x00 }, { 0x30a4, 0x4e }, { 0x30a5, 0x0b },
	{ 0x30a6, 0x45 }, { 0x30a7, 0x74 }, { 0x30a8, 0x7f }, { 0x30a9, 0x83 },
	{ 0x30aa, 0x98 }, { 0x30ab, 0xa9 }, { 0x30ac, 0x68 }, { 0x30ad, 0x64 },
	{ 0x30ae, 0xed }, { 0x30af, 0xf0 }, { 0x30b0, 0xa6 }, { 0x30b1, 0x65 },
	{ 0x30b2, 0x00 }, { 0x30b3, 0x00 }, { 0x30b4, 0x00 }, { 0x30b5, 0x32 },
	{ 0x30b6, 0x1f }, { 0x30b7, 0x77 }, { 0x30b8, 0xa0 }, { 0x30b9, 0xaa },
	{ 0x30ba, 0xa9 }, { 0x30bb, 0xaa }, { 0x30bc, 0x8a }, { 0x30bd, 0x88 },
	{ 0x30be, 0x82 }, { 0x30bf, 0x82 }, { 0x30c0, 0xa0 }, { 0x30c1, 0xaa },
	{ 0x30c2, 0x50 }, { 0x30c3, 0x00 }, { 0x30c4, 0x08 }, { 0x30c5, 0x44 },
	{ 0x30c6, 0x40 }, { 0x30c7, 0xaa }, { 0x30c8, 0x14 }, { 0x30cb, 0x80 },
	{ 0x30cc, 0x9a }, { 0x30cd, 0x14 }, { 0x30ce, 0x28 }, { 0x30cf, 0x16 },
	{ 0x30d0, 0x83 }, { 0x30d1, 0x46 }, { 0x30d2, 0x50 }, { 0x30d3, 0x80 },
	{ 0x30d4, 0xe0 }, { 0x30d5, 0x50 }, { 0x30d6, 0x80 }, { 0x30d7, 0xe0 },
	{ 0x30d8, 0x54 }, { 0x30d9, 0x99 }, { 0x30da, 0x9b }, { 0x30db, 0x33 },
	{ 0x30dc, 0x00 }, { 0x30dd, 0xa8 }, { 0x30de, 0x0e }, { 0x30df, 0x20 },
	{ 0x30e0, 0x20 }, { 0x30e1, 0x55 }, { 0x30e2, 0x19 }, { 0x30e3, 0xa0 },
	{ 0x30e9, 0x22 }, { 0x30ea, 0x44 }, { 0x30eb, 0xdb }, { 0x30ec, 0x80 },
	{ 0x30ed, 0xb2 }, { 0x30ee, 0x00 }, { 0x3101, 0x00 }, { 0x3102, 0x00 },
	{ 0x3103, 0x16 }, { 0x3104, 0x00 }, { 0x311f, 0x00 }, { 0x3120, 0x02 },
	{ 0x3121, 0x05 }, { 0x3122, 0xe9 }, { 0x3123, 0x0f }, { 0x3124, 0x00 },
	{ 0x3127, 0x00 }, { 0x3128, 0x00 }, { 0x3129, 0x0c }, { 0x312a, 0x10 },
	{ 0x312c, 0x00 }, { 0x3132, 0x40 }, { 0x3133, 0x81 }, { 0x3134, 0x10 },
	{ 0x3135, 0x00 }, { 0x3136, 0x81 }, { 0x3137, 0x22 }, { 0x3138, 0x00 },
	{ 0x3139, 0x00 }, { 0x313a, 0xfe }, { 0x313b, 0x02 }, { 0x313c, 0x4e },
	{ 0x313d, 0x54 }, { 0x313e, 0x00 }, { 0x313f, 0x00 }, { 0x3145, 0x62 },
	{ 0x3146, 0x01 }, { 0x3147, 0x11 }, { 0x31af, 0x57 }, { 0x31b1, 0x00 },
	{ 0x31b2, 0x00 }, { 0x31b7, 0xa8 }, { 0x31b8, 0x42 }, { 0x31b9, 0x22 },
	{ 0x31ba, 0x00 }, { 0x31bd, 0x00 }, { 0x31be, 0x06 }, { 0x31bf, 0xd2 },
	{ 0x31c0, 0x80 }, { 0x31c1, 0x50 }, { 0x31c2, 0x00 }, { 0x31c4, 0x00 },
	{ 0x31c5, 0x6e }, { 0x31c6, 0x50 }, { 0x31c7, 0x1c }, { 0x31c8, 0xff },
	{ 0x31c9, 0x1f }, { 0x31d0, 0x0a }, { 0x31d1, 0x0a }, { 0x31d3, 0x02 },
	{ 0x31d4, 0x60 }, { 0x3406, 0x03 }, { 0x3407, 0x00 }, { 0x3408, 0x00 },
	{ 0x3409, 0x00 }, { 0x340a, 0x00 }, { 0x340b, 0x55 }, { 0x340c, 0x00 },
	{ 0x340d, 0xfc }, { 0x340e, 0xfc }, { 0x340f, 0xfc }, { 0x3410, 0x55 },
	{ 0x3411, 0x55 }, { 0x3412, 0x55 }, { 0x3413, 0x01 }, { 0x3414, 0x00 },
	{ 0x3417, 0x66 }, { 0x3418, 0x00 }, { 0x3419, 0x01 }, { 0x341a, 0x63 },
	{ 0x341b, 0x04 }, { 0x341c, 0xac }, { 0x341d, 0x04 }, { 0x341e, 0x1a },
	{ 0x341f, 0x03 }, { 0x3420, 0xbc }, { 0x3421, 0x02 }, { 0x3422, 0xc7 },
	{ 0x3423, 0xf8 }, { 0x3424, 0x47 }, { 0x3425, 0x43 }, { 0x3426, 0xb1 },
	{ 0x3427, 0x17 }, { 0x3428, 0x4b }, { 0x3429, 0x26 }, { 0x342a, 0x32 },
	{ 0x342b, 0x57 }, { 0x342c, 0x63 }, { 0x342d, 0x7c }, { 0x342e, 0x57 },
	{ 0x342f, 0x00 }, { 0x3430, 0x01 }, { 0x3431, 0x96 }, { 0x3432, 0x09 },
	{ 0x3433, 0xab }, { 0x3434, 0x05 }, { 0x3435, 0x1c }, { 0x3436, 0x02 },
	{ 0x3437, 0x17 }, { 0x3438, 0x02 }, { 0x3439, 0xaa }, { 0x343a, 0xe3 },
	{ 0x343b, 0x69 }, { 0x343c, 0x54 }, { 0x343d, 0x02 }, { 0x343e, 0x15 },
	{ 0x343f, 0xa4 }, { 0x3440, 0xb5 }, { 0x3441, 0x86 }, { 0x3442, 0x85 },
	{ 0x3443, 0xaa }, { 0x3444, 0xe2 }, { 0x3445, 0x62 }, { 0x3446, 0x55 },
	{ 0x3447, 0xa9 }, { 0x3448, 0x3d }, { 0x3449, 0x2e }, { 0x344a, 0x01 },
	{ 0x344b, 0x00 }, { 0x344c, 0xfc }, { 0x344d, 0x01 }, { 0x344e, 0x00 },
	{ 0x344f, 0x00 }, { 0x3450, 0x00 }, { 0x3451, 0x00 }, { 0x3452, 0x00 },
	{ 0x3453, 0x68 }, { 0x3454, 0x68 }, { 0x3455, 0x68 }, { 0x3456, 0x00 },
	{ 0x3457, 0x01 }, { 0x345a, 0x07 }, { 0x345b, 0x00 }, { 0x345c, 0x01 },
	{ 0x345d, 0x01 }, { 0x345e, 0x01 }, { 0x345f, 0x2b }, { 0x3460, 0x00 },
	{ 0x3461, 0x00 }, { 0x3462, 0x00 }, { 0x3465, 0x00 }, { 0x3466, 0x00 },
	{ 0x3467, 0x00 }, { 0x346a, 0x00 }, { 0x346b, 0xff }, { 0x346c, 0xff },
	{ 0x346d, 0x0f }, { 0x3471, 0x00 }, { 0x3472, 0x00 }, { 0x3473, 0x00 },
	{ 0x3474, 0x00 }, { 0x3475, 0x00 }, { 0x3476, 0x00 }, { 0x3477, 0x00 },
	{ 0x3478, 0x00 }, { 0x3479, 0x00 }, { 0x347a, 0x00 }, { 0x347b, 0x00 },
	{ 0x347c, 0x00 }, { 0x347f, 0x00 }, { 0x3480, 0x00 }, { 0x3481, 0x00 },
	{ 0x3482, 0x00 }, { 0x3483, 0x00 }, { 0x3484, 0x00 }, { 0x3485, 0x40 },
	{ 0x3491, 0x40 }, { 0x3492, 0x00 }, { 0x3493, 0x00 }, { 0x3494, 0x00 },
	{ 0x3495, 0xf1 }, { 0x3496, 0xf1 }, { 0x3497, 0xf1 }, { 0x3498, 0xf1 },
	{ 0x3499, 0x00 }, { 0x349a, 0x00 }, { 0x349b, 0x00 }, { 0x349c, 0x00 },
	{ 0x349d, 0x00 }, { 0x349e, 0x1f }, { 0x349f, 0x10 }, { 0x34a0, 0x00 },
	{ 0x34a1, 0x00 }, { 0x34a2, 0x00 }, { 0x34a3, 0x00 }, { 0x34a4, 0x00 },
	{ 0x34a5, 0x00 }, { 0x34a6, 0x00 }, { 0x34a7, 0x00 }, { 0x34a8, 0x00 },
	{ 0x34a9, 0x48 }, { 0x34aa, 0x00 }, { 0x34ab, 0x00 }, { 0x34ac, 0x00 },
	{ 0x34ad, 0x00 }, { 0x34ae, 0x00 }, { 0x34af, 0x00 },
};

/* Sync the vendor regmap defaults into the codec (the equivalent of regcache_sync at probe). */
static void
codec_apply_defaults(void)
{
	for (unsigned i = 0; i < sizeof(codec_defaults_tbl) / sizeof(codec_defaults_tbl[0]); i++) {
		write_id = write_id < 14 ? write_id + 1 : 0;
		swr_write(codec_device, codec_defaults_tbl[i].reg, codec_defaults_tbl[i].value, write_id);
	}
	say("mic: WCD937x regmap defaults applied (%u registers)\n",
	    (unsigned)(sizeof(codec_defaults_tbl) / sizeof(codec_defaults_tbl[0])));
}

/* wcd937x_io_init(), wcd937x_set_micbias_data(), the interrupt level registers, as wcd937x.c does */
static bool
codec_init_wcd937x(void)
{
	uint8_t efuse16 = 0, efuse17 = 0, efuse29 = 0, efuse0 = 0, sleepval;

	if (!swr_read(codec_device, WCD_EFUSE_REG_16, &efuse16) || !swr_read(codec_device, WCD_EFUSE_REG_17, &efuse17) ||
	    !swr_read(codec_device, WCD_EFUSE_REG_29, &efuse29) || !swr_read(codec_device, WCD_EFUSE_REG_0, &efuse0)) {
		return false;
	}
	say("mic: WCD937x efuse 0 %#x (chip id %#x), 16 %#x, 17 %#x, 29 %#x\n", efuse0, (efuse0 & 0x1e) >> 1, efuse16, efuse17,
	    efuse29);
	codec_apply_defaults();
	/* Set all interrupts as edge triggered */
	if (!codec_put(WCD_INTR_LEVEL_0, 0, 0xff) || !codec_put(WCD_INTR_LEVEL_0 + 1, 0, 0xff) ||
	    !codec_put(WCD_INTR_LEVEL_0 + 2, 0, 0xff)) {
		return false;
	}
	sleepval = (efuse16 == 0x02 || efuse17 > 0x09) ? (efuse29 & 0x0f) : 0x0e;
	if (!codec_bits(WCD_SLEEP_CTL, 0x0e, sleepval) || !codec_bits(WCD_SLEEP_CTL, 0x80, 0x80)) {
		return false;
	}
	sleep_ms(1);
	if (!codec_bits(WCD_SLEEP_CTL, 0x40, 0x40)) {
		return false;
	}
	sleep_ms(1);
	if (!codec_bits(WCD_LDORXTX_CONFIG, 0x10, 0x00) || !codec_bits(WCD_BIAS_VBG_FINE_ADJ, 0xf0, 0x80) ||
	    !codec_bits(WCD_ANA_BIAS, 0x80, 0x80) || !codec_bits(WCD_ANA_BIAS, 0x40, 0x40)) {
		return false;
	}
	sleep_ms(10);
	if (!codec_bits(WCD_ANA_BIAS, 0x40, 0x00) || !codec_bits(0x30ce, 0xff, 0x3a) ||
	    !codec_bits(0x30b6, 0x0f, 0x02) || !codec_bits(WCD_HPH_SURGE_HPHLR_SURGE_EN, 0xff, 0xd9)) {
		return false;
	}
	/* vendor regmap defaults for the MICB test controls (mainline writes 0xfa/0x00; vendor leaves 0x1a/0x18) */
	if (!codec_bits(0x306b, 0xff, 0x1a) || !codec_bits(0x307b, 0xff, 0x1a) || !codec_bits(0x308b, 0xff, 0x1a) ||
	    !codec_bits(0x306c, 0xff, 0x18) || !codec_bits(0x307c, 0xff, 0x18) || !codec_bits(0x308c, 0xff, 0x18)) {
		return false;
	}
	if (efuse16 == 0x01) {
		if (!codec_bits(WCD_BIAS_VBG_FINE_ADJ, 0xf0, 0xb0)) {
			return false;
		}
	} else if (efuse16 == 0x02) {
		if (!codec_bits(WCD937X_HPH_NEW_INT_RDAC_HD2_CTL_L, 0x1f, 0x04) ||
		    !codec_bits(WCD937X_HPH_NEW_INT_RDAC_HD2_CTL_R, 0x1f, 0x04) ||
		    !codec_bits(WCD_BIAS_VBG_FINE_ADJ, 0xf0, 0xb0) ||
		    !codec_bits(WCD_HPH_NEW_INT_RDAC_GAIN_CTL, 0xf0, 0x50)) {
			return false;
		}
	}
	/* davinci's qcom,cdc-micbias1/2/3-mv: 2750, 1800, 2750 mV -> (mv - 1000) / 50 */
	if (!codec_bits(WCD_ANA_MICB1, 0x3f, (2750 - 1000) / 50) || !codec_bits(WCD_ANA_MICB2, 0x3f, (1800 - 1000) / 50) ||
	    !codec_bits(WCD_ANA_MICB3, 0x3f, (2750 - 1000) / 50)) {
		return false;
	}
	say("mic: the codec is set up as wcd937x_io_init() sets it up\n");
	return true;
}

/* wcd938x_bind(), wcd938x_set_micbias_data(), wcd938x_init_reg() */
static bool
codec_init(void)
{
	uint8_t efuse = 0;
	/* the tree's qcom,cdc-micbias1..4-mv: 2750 mV, (2750 - 1000) / 50 */
	const uint8_t vout = (2750 - 1000) / 50;

	if (WCD937X) {
		return codec_init_wcd937x();
	}
	if (!codec_put(WCD_INTR_LEVEL_0, 0, 0xff) || !codec_put(WCD_INTR_LEVEL_0 + 1, 0, 0xff) ||
	    !codec_put(WCD_INTR_LEVEL_0 + 2, 0, 0xff) ||
	    !codec_bits(WCD_ANA_MICB1, 0x3f, vout) || !codec_bits(WCD_ANA_MICB2, 0x3f, vout) ||
	    !codec_bits(WCD_ANA_MICB3, 0x3f, vout) || !codec_bits(WCD_ANA_MICB4, 0x3f, vout) ||
	    !codec_bits(WCD_SLEEP_CTL, 0x0e, 0x0e) || !codec_bits(WCD_SLEEP_CTL, 0x80, 0x80)) {
		return false;
	}
	sleep_ms(1);
	if (!codec_bits(WCD_SLEEP_CTL, 0x40, 0x40)) {
		return false;
	}
	sleep_ms(1);
	if (!codec_bits(WCD_LDORXTX_CONFIG, 0x10, 0x00) || !codec_bits(WCD_BIAS_VBG_FINE_ADJ, 0xf0, 0x80) ||
	    !codec_bits(WCD_ANA_BIAS, 0x80, 0x80) || !codec_bits(WCD_ANA_BIAS, 0x40, 0x40)) {
		return false;
	}
	sleep_ms(10);
	if (!codec_bits(WCD_ANA_BIAS, 0x40, 0x00) || !codec_bits(WCD_HPH_NEW_INT_RDAC_GAIN_CTL, 0xf0, 0x00) ||
	    !codec_bits(WCD_HPH_NEW_INT_RDAC_HD2_CTL_L, 0x1f, 0x15) || !codec_bits(WCD_HPH_NEW_INT_RDAC_HD2_CTL_R, 0x1f, 0x15) ||
	    !codec_bits(WCD_HPH_REFBUFF_UHQA_CTL, 0xc0, 0x80) || !codec_bits(WCD_CDC_DMIC_CTL, 0x02, 0x02) ||
	    !codec_bits(WCD_TXFE_ICTRL_STG2CASC_ULP, 0xff, 0x14) || !codec_bits(WCD_TXFE_ICTRL_STG2MAIN_ULP, 0x1f, 0x08) ||
	    !codec_bits(WCD_TX_REQ_FB_CTL_0, 0xff, 0x55) || !codec_bits(WCD_TX_REQ_FB_CTL_0 + 1, 0xff, 0x44) ||
	    !codec_bits(WCD_TX_REQ_FB_CTL_0 + 2, 0xff, 0x11) || !codec_bits(WCD_TX_REQ_FB_CTL_0 + 3, 0xff, 0x00) ||
	    !codec_bits(WCD_TX_REQ_FB_CTL_0 + 4, 0xff, 0x00) ||
	    !codec_bits(WCD_MICB1_TEST_CTL_1, 0xe0, 0xe0) || !codec_bits(WCD_MICB2_TEST_CTL_1, 0xe0, 0xe0) ||
	    !codec_bits(WCD_MICB3_TEST_CTL_1, 0xe0, 0xe0) || !codec_bits(WCD_MICB4_TEST_CTL_1, 0xe0, 0xe0) ||
	    !codec_bits(WCD_TX_3_4_TEST_BLK_EN2, 0x01, 0x00) || !swr_read(codec_device, WCD_EFUSE_REG_30, &efuse) ||
	    !codec_bits(WCD_SLEEP_CTL, 0x0e, (uint8_t)((efuse & 0x07) << 1)) ||
	    !codec_bits(WCD_HPH_SURGE_HPHLR_SURGE_EN, 0xc0, 0x00)) {
		return false;
	}
	say("mic: the codec is set up as wcd938x_init_reg() sets it up (efuse 30: %#x)\n", efuse);
	return true;
}

/*
 * The bus and ADC1's data port as Android has them while the phone records from its handset
 * microphones (the HAL's "handset-mic" = "handset-dmic-endfire": ADC1, the main microphone, and
 * ADC4, the top one, both in "low power" mode). With two ADCs on, wcd938x_codec_enable_adc() asks
 * for twice an ADC's 4.8 MHz, 9.6 MHz, and swr-mstr-ctrl adds its ports' rates up to the same: the
 * bus at 9.6 MHz (MCLK / 1), the frame 50 rows x 16 columns, the codec's TX clock rate "9.6 MHz".
 * The ports then come from the 9.6 MHz tables: the codec's (the tree's qcom,swr-phy-dev-addr makes
 * swrm_get_device_frame_shape() use swrdev_frame_params_9p6MHz: tx_wcd_9p6MHz TX1 { si 3, offsets
 * 0 0, lane 1 }) and the master's (sm_port_map_shima, usecase 0: tx_frame_params_shima TX1 { si 7,
 * offsets 0 0, lane 1 }). ADC1 alone is all that is on here; its port is the codec's port 0 (its
 * DP1), channel 1, to the master's port 1, channel 1. Written into the bank not in use, then the
 * banks switched, then the other bank.
 *
 * Android's tables for ADC1 alone (the "main-mic" path: a 4.8 MHz bus, si 7 on both sides) carry
 * half of what ADC1 makes in "low power" mode: what comes out of the decimator is then a loud,
 * clipped tone at about the bus clock / 560, whatever the microphone hears (mic_main=1 shows it).
 */
static uint8_t bank_now;
static uint32_t adc_on = 1;             /* boot-arg mic_adc=0 (a test): ADC1 and its mic bias left off, the port alone */
static uint32_t adc_sel = 0;            /* boot-arg mic_adcsel: 0 both (ADC1+ADC2), 1 ADC1/AMIC1, 2 ADC2/AMIC3, 3 ADC2/AMIC2 */
static uint32_t mic_gain = 20;          /* boot-arg mic_gain=N: the ADCs' analog gain (0..20) */
static uint32_t main_timing;            /* boot-arg mic_main=1 (a test): the bus and ports of Android's one-microphone tables */
static uint32_t tap;                    /* boot-arg mic_tap=1 (a test): the vibration motor (haptic=5) runs from 2 s to 3 s of listening */
static uint32_t test_bits;              /* boot-arg mic_test=N (tests): 1 no mic bias, 2 the ADC's input held (HPF init) */

#define TX_ADC_MUX1_CFG0                0x108
#define TX_ADC_MUX1_CFG1                0x10c
#define TX_ADC_MUX2_CFG0                0x110
#define TX_ADC_MUX2_CFG1                0x114
#define TX1_PATH_CTL                    0x480
#define TX1_PATH_CFG0                   0x484
#define TX1_VOL_CTL                     0x48c
#define TX1_PATH_SEC2                   0x498
#define TX2_PATH_CTL                    0x500
#define TX2_PATH_CFG0                   0x504
#define TX2_VOL_CTL                     0x50c
#define TX2_PATH_SEC2                   0x518

struct path_desc {
	unsigned sel, cport, mport;     /* 1 = ADC1/AMIC1, 2 = ADC2/AMIC3 (3: ADC2/AMIC2 uses the same hardware path) */
	uint8_t off1;                   /* master/slave OffsetCtrl1 */
	uint32_t mux0, mux1, ctl, cfg0, vol, sec2, smic;
};

static bool adc1_used(void) { return !WCD937X || adc_sel == 0 || adc_sel == 1; }
static bool adc2_used(void) { return WCD937X && (adc_sel == 0 || adc_sel == 2 || adc_sel == 3); }
static unsigned mic_channels_now(void) { return adc1_used() && adc2_used() ? 2u : 1u; }

static void
path_desc_of(unsigned sel, struct path_desc *p)
{
	if (sel == 1) {
		*p = (struct path_desc){ .sel = 1, .cport = 0u, .mport = WCD937X ? 2u : 1u,
		                         .off1 = WCD937X ? 1u : 0u, .mux0 = TX_ADC_MUX1_CFG0, .mux1 = TX_ADC_MUX1_CFG1,
		                         .ctl = TX1_PATH_CTL, .cfg0 = TX1_PATH_CFG0, .vol = TX1_VOL_CTL,
		                         .sec2 = TX1_PATH_SEC2, .smic = 1u };
	} else {
		*p = (struct path_desc){ .sel = sel, .cport = 1u, .mport = WCD937X ? 3u : 1u,
		                         .off1 = WCD937X ? 2u : 0u, .mux0 = TX_ADC_MUX2_CFG0, .mux1 = TX_ADC_MUX2_CFG1,
		                         .ctl = TX2_PATH_CTL, .cfg0 = TX2_PATH_CFG0, .vol = TX2_VOL_CTL,
		                         .sec2 = TX2_PATH_SEC2, .smic = 3u };
	}
}

static bool
port_config_one(const struct path_desc *p, uint8_t bank, bool first)
{
	uint8_t codec_interval = WCD937X ? 3 : (main_timing ? 7 : 3);
	uint8_t master_interval = WCD937X ? 3 : 7;
	uint8_t codec_off1 = WCD937X ? p->off1 : 0, master_off1 = WCD937X ? p->off1 : 0;
	uint8_t codec_lane = WCD937X ? 0 : 1, master_lane = WCD937X ? 0 : 1;

	if (first) {
		to_all(SWRS_SCP_HOST_CLK_DIV2_CTL_BANK(bank), 0x01);
	}
	write_id = write_id < 14 ? write_id + 1 : 0;
	swr_write(codec_device, SWRS_DP_CHANNEL_ENABLE_BANK(p->cport, bank), 0x01, write_id);
	write_id = write_id < 14 ? write_id + 1 : 0;
	swr_write(codec_device, SWRS_DP_SAMPLE_CONTROL_1_BANK(p->cport, bank), codec_interval, write_id);
	/* (not SWRS_DP_SAMPLE_CONTROL_2_BANK: the WCD937x does not take that write; the master's
	 * command FIFO stalls on it, and the vendor's swrm_copy_data_port_config() leaves it out too) */
	write_id = write_id < 14 ? write_id + 1 : 0;
	swr_write(codec_device, SWRS_DP_OFFSET_CONTROL_1_BANK(p->cport, bank), codec_off1, write_id);
	write_id = write_id < 14 ? write_id + 1 : 0;
	swr_write(codec_device, SWRS_DP_OFFSET_CONTROL_2_BANK(p->cport, bank), 0, write_id);
	write_id = write_id < 14 ? write_id + 1 : 0;
	swr_write(codec_device, SWRS_DP_LANE_CONTROL_BANK(p->cport, bank), codec_lane, write_id);
	note("mic: ADC%u: codec data port %u, bank %u: channel 1 on, sample interval %u, offsets %u 0, lane %u; master port %u\n",
	    p->sel, p->cport + 1, bank, codec_interval, codec_off1, codec_lane, p->mport);
	return put(&tx_swr, "DP_PORT_CTRL", SWRM_DP_PORT_CTRL_BANK(p->mport, bank),
	           0x01u << 24 | 0u << 16 | (uint32_t)master_off1 << 8 | master_interval, 0xffffffff) &&
	       (WCD937X || put(&tx_swr, "DP_SAMPLECTRL2", SWRM_DP_SAMPLECTRL2_BANK(p->mport, bank), 0, 0xff)) &&
	       put(&tx_swr, "DP_PORT_CTRL_2: lane", SWRM_DP_PORT_CTRL_2_BANK(p->mport, bank), master_lane, 0xff) &&
	       put(&tx_swr, "DP_PORT_HCTRL: hstop 15, hstart 0", SWRM_DP_PORT_HCTRL_BANK(p->mport, bank), 0xf0, 0);
}

static bool
port_config(uint8_t bank, bool first)
{
	struct path_desc p;
	bool first_here = first;

	if (adc1_used()) {
		path_desc_of(1, &p);
		if (!port_config_one(&p, bank, first_here)) {
			return false;
		}
		first_here = false;
	}
	if (adc2_used()) {
		path_desc_of(2, &p);
		if (!port_config_one(&p, bank, first_here)) {
			return false;
		}
	}
	return true;
}

static bool
datapath_on(void)
{
	/* the codec's TX clock rate: "9.6 MHz" (0) in both banks; "4.8 MHz" (1) for mic_main=1 */
	uint8_t current = 0, bank, rate = main_timing ? 1 : 0;
	uint32_t frame;

	/* wcd938x_codec_enable_adc(): the codec's TX clock rate in the bank about to be used */
	if (!swr_read(codec_device, SWRS_SCP_CONTROL, &current)) {
		return false;
	}
	bank = (current & 0x40) ? 0 : 1;
	/* WCD937x has no SWR_TX_CLK_RATE register (0x3405): its TX clock rate is fixed by the bus. */
	if (!WCD937X && !codec_bits(WCD_SWR_TX_CLK_RATE, bank ? 0xf0 : 0x0f, (uint8_t)(bank ? rate << 4 : rate))) {
		return false;
	}
	/* swrm_slvdev_datapath_control() */
	bank = (swr_rd(SWRM_MCP_STATUS) & 1) ? 0 : 1;
	if (!put(&tx_swr, "CPU1_INTERRUPT_EN", SWRM_CPU1_INTERRUPT_EN, SWRM_INTERRUPT_STATUS_MASK, 0) || !port_config(bank, true)) {
		return false;
	}
	/*
	 * 50 rows, 16 columns; the bus at 9.6 MHz: MCLK / 1, "ssp period" 9.6 MHz x 2 / (50 x 16 x 4000) = 6
	 * (mic_main=1: 4.8 MHz, MCLK / 2, 3)
	 */
	frame = (swr_rd(SWRM_MCP_FRAME_CTRL_BANK(bank)) & ~0xff07ffu) | 1u << 3 | 7u | (main_timing ? 1u : 0u) << 8 |
	    (main_timing ? 3u - 1 : 6u - 1) << 16;
	if (!put(&tx_swr, main_timing ? "MCP_FRAME_CTRL (the bank to come): 50 x 16, MCLK / 2" :
	    "MCP_FRAME_CTRL (the bank to come): 50 x 16, MCLK / 1", SWRM_MCP_FRAME_CTRL_BANK(bank), frame, 0xff07ff)) {
		return false;
	}
	broadcast(SWRS_SCP_FRAME_CTRL_BANK(bank), 1u << 3 | 7u);       /* (enable_bank_switch(): the switch itself) */
	for (int tries = 0; tries < 20; tries++) {
		bank_now = (swr_rd(SWRM_MCP_STATUS) & 1);
		if (bank_now == bank) {
			break;
		}
		sleep_ms(5);
	}
	say("mic: the banks switched: master MCP_STATUS %#x (bank_now %u, asked %u)\n", swr_rd(SWRM_MCP_STATUS), bank_now, bank);
	if (bank_now != bank || !port_config(bank ? 0 : 1, false)) {
		return false;
	}
	/* and the codec's rate in the other bank */
	if (!WCD937X && !codec_bits(WCD_SWR_TX_CLK_RATE, bank ? 0x0f : 0xf0, (uint8_t)(bank ? rate : rate << 4))) {
		return false;
	}
	/*
	 * No reads of the codec's SoundWire SCP/DP registers here: the WCD937x's command FIFO stalls on
	 * SCP_FRAMECTRL (0x60/0x70) reads, leaving the master unable to send the next read. Writes are
	 * not verified on the bus.
	 */
	return true;
}

/* WCD937x: wcd937x_micbias_control(MIC_BIAS_n, MICB_ENABLE), wcd937x_codec_enable_adc()+wcd937x_enable_req() */
static bool
adc_on_wcd937x(unsigned sel)
{
	uint16_t micb = sel == 1 ? WCD_ANA_MICB1 : (sel == 3 ? WCD_ANA_MICB2 : WCD_ANA_MICB3);
	uint16_t vreg = sel == 1 ? WCD_ANA_TX_CH1 : WCD_ANA_TX_CH2;
	uint8_t gain = (uint8_t)(mic_gain > 20 ? 20 : mic_gain);

	/* AMIC3 is INP3 of ADC2 (bit 7 of TX_NEW_TX_CH2_SEL), AMIC2 is INP2 (bit 7 clear) */
	if (sel == 2 && !codec_bits(0x3127, 0x80, 0x80)) {
		return false;
	}
	if (sel == 3 && !codec_bits(0x3127, 0x80, 0x00)) {
		return false;
	}
	if (!codec_bits(WCD_CDC_DIG_CLK_CTL, 0xf0, 0xf0) || !codec_bits(WCD_CDC_ANA_CLK_CTL, 0x10, 0x10) ||
	    !codec_bits(WCD_MICB1_TEST_CTL_2, 0x01, 0x01) || !codec_bits(WCD_MICB2_TEST_CTL_2, 0x01, 0x01) ||
	    !codec_bits(WCD_MICB3_TEST_CTL_2, 0x01, 0x01) ||
	    !codec_bits(micb, 0xc0, (test_bits & 1) ? 0x00 : 0x40)) {
		return false;
	}
	sleep_ms(1);
	/* ADC PRE_PMU */
	if (!codec_bits(WCD_CDC_DIG_CLK_CTL, 0x80, 0x80) || !codec_bits(WCD_CDC_ANA_CLK_CTL, 0x08, 0x08) ||
	    !codec_bits(WCD_CDC_ANA_CLK_CTL, 0x10, 0x10)) {
		return false;
	}
	/* ADC REQ (wcd937x_enable_req(), PRE_PMU) */
	if (!codec_bits(WCD_CDC_REQ_CTL, 0x02, 0x02) || !codec_bits(WCD_CDC_REQ_CTL, 0x01, 0x00) ||
	    !codec_bits(WCD_ANA_TX_CH2, 0x40, 0x40) || !codec_bits(WCD_ANA_TX_CH3_HPF, 0x40, 0x40) ||
	    !codec_bits(WCD_CDC_DIG_CLK_CTL, 0x70, 0x70) || !codec_bits(WCD_ANA_TX_CH1, 0x80, 0x80) ||
	    !codec_bits(WCD_ANA_TX_CH2, 0x40, (test_bits & 2) ? 0x40 : 0x00) ||
	    !codec_bits(WCD_ANA_TX_CH2, 0x80, 0x80) || !codec_bits(WCD_ANA_TX_CH3, 0x80, 0x80)) {
		return false;
	}
	/* "ADC1 Volume" / "ADC2 Volume" */
	return codec_bits(vreg, 0x1f, gain);
}

static bool adc1_on(void);

static bool
adc_on_all(void)
{
	if (WCD937X) {
		if (adc1_used() && !adc_on_wcd937x(1)) {
			return false;
		}
		if (adc2_used() && !adc_on_wcd937x(adc_sel == 3 ? 3 : 2)) {
			return false;
		}
		return true;
	}
	return adc1_on();
}

/* "MIC BIAS1" (wcd938x_micbias_control(MICB_ENABLE)), then ADC1's request (wcd938x_enable_req()) in "low power" mode */
static bool
adc1_on(void)
{
	return codec_bits(WCD_CDC_DIG_CLK_CTL, 0xf0, 0xf0) && codec_bits(WCD_CDC_ANA_CLK_CTL, 0x10, 0x10) &&
	       codec_bits(WCD_CDC_ANA_TX_CLK_CTL, 0x01, 0x01) && codec_bits(WCD_MICB1_TEST_CTL_2, 0x01, 0x01) &&
	       codec_bits(WCD_MICB2_TEST_CTL_2, 0x01, 0x01) && codec_bits(WCD_MICB3_TEST_CTL_2, 0x01, 0x01) &&
	       codec_bits(WCD_MICB4_TEST_CTL_2, 0x01, 0x01) && codec_bits(WCD_ANA_MICB1, 0xc0, (test_bits & 1) ? 0x00 : 0x40) &&
	       /* "ADC1 Volume" 6 (Xiaomi's mixer paths) */
	       codec_bits(WCD_ANA_TX_CH1, 0x1f, 6) &&
	       codec_bits(WCD_CDC_ANA_CLK_CTL, 0x08, 0x08) && codec_bits(WCD_CDC_ANA_CLK_CTL, 0x10, 0x10) &&
	       codec_bits(WCD_CDC_REQ_CTL, 0x02, 0x02) && codec_bits(WCD_CDC_REQ_CTL, 0x01, 0x00) &&
	       codec_bits(WCD_ANA_TX_CH2, 0x40, 0x40) && codec_bits(WCD_CDC_TX_ANA_MODE_0_1, 0x0f, 0x05) &&
	       codec_bits(WCD_CDC_DIG_CLK_CTL, 0x10, 0x10) && codec_bits(WCD_ANA_TX_CH2, 0x40, (test_bits & 2) ? 0x40 : 0x00);
}

/* ---- the TX macro's decimator 1 ------------------------------------------------------------------------- */

#define TX_TOP_CSR_SWR_CTRL             0x088
#define TX_SWR_MIC0_CTL                 0x0d0
#define TX_SWR_MIC1_CTL                 0x0d4
#define TX_SWR_MIC2_CTL                 0x0c0

#define VA_CORE_ID_0                    0x0c0
#define VA_CORE_ID_1                    0x0c4
#define VA_SWR_MIC_CTL0                 0x0d0
#define VA_SWR_MIC_CTL1                 0x0d4
#define VA_SWR_MIC_CTL2                 0x0d8

static uint32_t smic_input = 1;         /* boot-arg mic_input=N: TX SMIC MUX1's input (1 SWR_MIC0, Android's; 0 ZERO, a test) */
static bool dec_taken, va_mic_taken;
static unsigned bolero_version;         /* 20 or 21: the digital codec's own core ID (bolero_soc_codec_probe()) */

/*
 * (CFG0 and SEC2 among them: a recording that ends before the filter has settled leaves it at 150 Hz,
 * which the next would otherwise find and keep as the decimator's own)
 */
static const uint32_t dec_regs[] = {
	TX_TOP_CSR_SWR_CTRL, TX_SWR_MIC0_CTL, TX_SWR_MIC1_CTL, TX_SWR_MIC2_CTL, TX_SWR_MIC2_CTL + 4, TX_SWR_MIC2_CTL + 8,
	TX_SWR_MIC2_CTL + 12, TX_ADC_MUX1_CFG0, TX_ADC_MUX1_CFG1, TX1_PATH_CFG0, TX1_PATH_SEC2, TX1_PATH_CTL,
	TX_ADC_MUX2_CFG0, TX_ADC_MUX2_CFG1, TX2_PATH_CFG0, TX2_PATH_SEC2, TX2_PATH_CTL,
};
static uint32_t found_dec[sizeof(dec_regs) / sizeof(dec_regs[0])], found_va_mic[3];

/*
 * Which bolero this is: its core ID, as bolero_soc_codec_probe() reads it (01 0F: 2.0, 02 0E: 2.1),
 * whatever the tree says ("qcom,bolero-version" 4). 2.1 has the SoundWire mics' clock dividers in
 * the VA macro, which va_macro_init() sets (SWR_MIC_CTL0..2: 0xEE, 0xCC); 2.0 in the TX macro,
 * which tx_macro_enable_dec() sets.
 */
static bool
bolero_look(void)
{
	uint32_t id0 = get(&va_macro, "CORE_ID_0", VA_CORE_ID_0) & 0xff, id1 = get(&va_macro, "CORE_ID_1", VA_CORE_ID_1) & 0xff;
	uint32_t id2 = get(&va_macro, "CORE_ID_2", VA_CORE_ID_0 + 8) & 0xff;

	if (WCD937X) {
		/*
		 * davinci's SM7150 bolero is the older 1.x family (vendor bolero_cdc uses the count of macros
		 * for 1.0/1.1/1.2; here 3 macros = 1.2, and VA CORE_ID reads 0/0xf). It has no bolero 2.x
		 * VA/TX SWR_MIC clock dividers to set, and no core id 1/2 pair to match.
		 */
		bolero_version = 12;
		say("mic: the digital codec is bolero 1.x (CORE_ID %#x %#x %#x): no 2.x SWR_MIC divider setup\n", id0, id1, id2);
		return true;
	}
	bolero_version = id0 == 0x01 && id1 == 0x0f ? 20 : id0 == 0x02 && id1 == 0x0e ? 21 : 0;
	say("mic: the digital codec is bolero %s\n", bolero_version == 20 ? "2.0" : bolero_version == 21 ? "2.1" : "OF AN UNKNOWN VERSION");
	if (bolero_version != 21) {
		return bolero_version == 20;
	}
	for (unsigned i = 0; i < 3; i++) {
		found_va_mic[i] = get(&va_macro, "SWR_MIC_CTL (as found)", VA_SWR_MIC_CTL0 + 4 * i);
	}
	va_mic_taken = true;
	return put_bits(&va_macro, "SWR_MIC_CTL0 (va_macro_init())", VA_SWR_MIC_CTL0, 0xee, 0xcc) &&
	       put_bits(&va_macro, "SWR_MIC_CTL1", VA_SWR_MIC_CTL1, 0xee, 0xcc) &&
	       put_bits(&va_macro, "SWR_MIC_CTL2", VA_SWR_MIC_CTL2, 0xee, 0xcc);
}

/* the mixer controls' writes ("TX SMIC MUXn" ADC0/ADC2, "TX DECn MUX" SWR_MIC), hw_params' rate, and the decimator's PMU */
static bool
dec_used[2];                             /* [0] = decimator 1 (ADC1), [1] = decimator 2 (ADC2) */
static uint32_t dec_path_ctl[2], dec_path_cfg0[2], dec_path_sec2[2];
static uint8_t dec_hpf[2];

static bool
dec_on(unsigned sel)
{
	struct path_desc p;
	uint32_t cfg0, smic;
	unsigned idx = sel == 1 ? 0u : 1u;

	path_desc_of(sel, &p);
	if (!dec_taken) {
		for (size_t i = 0; i < sizeof(dec_regs) / sizeof(dec_regs[0]); i++) {
			found_dec[i] = get(&tx_macro, "(as found)", dec_regs[i]);
		}
		dec_taken = true;
	}
	dec_used[idx] = true;
	dec_path_ctl[idx] = p.ctl;
	dec_path_cfg0[idx] = p.cfg0;
	dec_path_sec2[idx] = p.sec2;
	smic = smic_input != 1 ? smic_input : p.smic;
	if (!put_bits(&tx_macro, "TX_PATH_CFG0: an analog mic", p.cfg0, 0x80, 0x00) ||
	    !put_bits(&tx_macro, "ADC_MUX_CFG0: SWR ADC input", p.mux0, 0x0f, smic & 0x0f) ||
	    !put_bits(&tx_macro, "ADC_MUX_CFG1: SWR_MIC", p.mux1, 0x03, 0x01) ||
	    !put_bits(&tx_macro, "TX_PATH_CTL: 48 kHz", p.ctl, 0x0f, 0x04) ||
	    /* PRE_PMU: the decimator's mode (0), its PGA muted */
	    !put_bits(&tx_macro, "TX_PATH_CFG0: mode 0", p.cfg0, 0x06, 0x00) ||
	    !put_bits(&tx_macro, "TX_PATH_CTL: muted", p.ctl, 0x10, 0x10) ||
	    /* POST_PMU: on; the high-pass filter at 150 Hz while it settles */
	    !put_bits(&tx_macro, "TX_PATH_CTL: on", p.ctl, 0x20, 0x20)) {
		return false;
	}
	cfg0 = get(&tx_macro, "TX_PATH_CFG0", p.cfg0);
	dec_hpf[idx] = (cfg0 & 0x60) >> 5;
	if (dec_hpf[idx] != 2 && !put_bits(&tx_macro, "TX_PATH_CFG0: high-pass 150 Hz", p.cfg0, 0x60, 2u << 5)) {
		return false;
	}
	if (dec_hpf[idx] != 2) {
		if (!put_bits(&tx_macro, "TX_PATH_SEC2: filter gate", p.sec2, 0x03, 0x02)) {
			return false;
		}
		sleep_ms(6);
		if (!put_bits(&tx_macro, "TX_PATH_SEC2", p.sec2, 0x02, 0x00)) {
			return false;
		}
	}
	/*
	 * the gain, written after the decimator is on: "TX_DECn Volume" 84 is 0 dB; the register's
	 * reset value 0 is -84 dB (almost mute), as the first test here showed (the microphone's
	 * signal died from a startup pop to -57 dBFS as soon as the decimator settled)
	 */
	if (!put(&tx_macro, "TX_VOL_CTL: 0 dB (84)", p.vol, 84, 0xff)) {
		return false;
	}
	if (bolero_version != 20) {
		return true;
	}
	/* bolero 2.0 only: the SoundWire mics' clocks */
	return put_bits(&tx_macro, "TOP_CSR_SWR_CTRL", TX_TOP_CSR_SWR_CTRL, 0x01, 0x01) &&
	       put_bits(&tx_macro, "SWR_MIC0_CTL", TX_SWR_MIC0_CTL, 0x0e, 0x0c) &&
	       put_bits(&tx_macro, "SWR_MIC1_CTL", TX_SWR_MIC1_CTL, 0x0e, 0x0c) &&
	       put_bits(&tx_macro, "SWR_MIC2_CTL", TX_SWR_MIC2_CTL, 0x0e, 0x00) &&
	       put_bits(&tx_macro, "SWR_MIC3_CTL", TX_SWR_MIC2_CTL + 4, 0x0e, 0x00) &&
	       put_bits(&tx_macro, "SWR_MIC4_CTL", TX_SWR_MIC2_CTL + 8, 0x0e, 0x00) &&
	       put_bits(&tx_macro, "SWR_MIC5_CTL", TX_SWR_MIC2_CTL + 12, 0x0e, 0x00);
}

/* after TX_MACRO_AMIC_UNMUTE_DELAY_MS: the PGAs unmuted */
static bool
dec1_unmute(void)
{
	bool ok = true;

	for (unsigned i = 0; i < 2; i++) {
		if (dec_used[i]) {
			ok = put_bits(&tx_macro, "TX_PATH_CTL: unmuted", dec_path_ctl[i], 0x10, 0x00) && ok;
		}
	}
	return ok;
}

/* after TX_MACRO_AMIC_HPF_DELAY_MS: the codec's hold let go, the filters back to where they were */
static bool
dec1_settled(void)
{
	bool ok = codec_bits(WCD_ANA_TX_CH2, 0x40, (test_bits & 2) ? 0x40 : 0x00);

	for (unsigned i = 0; i < 2; i++) {
		if (!dec_used[i]) {
			continue;
		}
		ok = put_bits(&tx_macro, "TX_PATH_CFG0: high-pass as it was", dec_path_cfg0[i], 0x60,
		              (uint32_t)dec_hpf[i] << 5) && ok;
		ok = put_bits(&tx_macro, "TX_PATH_SEC2: filter gate", dec_path_sec2[i], 0x03, 0x02) && ok;
		spin_us(21);
		ok = put_bits(&tx_macro, "TX_PATH_SEC2", dec_path_sec2[i], 0x03, 0x01) && ok;
	}
	return ok;
}

static void
dec1_off(void)
{
	if (!dec_taken) {
		return;
	}
	broken = false;
	for (unsigned i = 0; i < 2; i++) {
		if (dec_used[i]) {
			(void)put_bits(&tx_macro, "TX_PATH_CTL: muted", dec_path_ctl[i], 0x10, 0x10);
			(void)put_bits(&tx_macro, "TX_PATH_CTL: off", dec_path_ctl[i], 0x20, 0x00);
			dec_used[i] = false;
		}
	}
	for (size_t i = 0; i < sizeof(dec_regs) / sizeof(dec_regs[0]); i++) {
		(void)put(&tx_macro, "(put back as found)", dec_regs[i], found_dec[i], 0);
	}
	dec_taken = false;
}

static void
va_mic_off(void)
{
	if (!va_mic_taken) {
		return;
	}
	broken = false;
	for (unsigned i = 0; i < 3; i++) {
		(void)put(&va_macro, "SWR_MIC_CTL (put back as found)", VA_SWR_MIC_CTL0 + 4 * i, found_va_mic[i], 0);
	}
	va_mic_taken = false;
}

/* ---- the DSP: the codec DMA port, a device path for recording, a stream that is read ------------------ */

#define APR_SVC_ASM                             7
#define APR_SVC_ADM                             8
#define AFE_PORT_CMD_DEVICE_START               0x000100e5u
#define AFE_PORT_CMD_DEVICE_STOP                0x000100e6u
#define AFE_PORT_CMD_SET_PARAM_V2               0x000100efu
#define AFE_MODULE_AUDIO_DEV_INTERFACE          0x0001020cu
#define AFE_PARAM_ID_CODEC_DMA_CONFIG           0x000102b8u
#define MIC_PORT                                0xb037          /* TX_CDC_DMA_TX_3 */
#define ADM_CMD_DEVICE_OPEN_V5                  0x00010326u
#define ADM_CMDRSP_DEVICE_OPEN_V5               0x00010329u
#define ADM_CMD_DEVICE_CLOSE_V5                 0x00010327u
#define ADM_CMD_MATRIX_MAP_ROUTINGS_V5          0x00010325u
#define ADM_PATH_LIVE_RECORDING                 2
#define ADM_MATRIX_AUDIO_TX                     1
#define ADM_TOPOLOGY_NONE                       0x00010312u
#define ASM_CMD_SHARED_MEM_MAP_REGIONS          0x00010d92u
#define ASM_CMDRSP_SHARED_MEM_MAP_REGIONS       0x00010d93u
#define ASM_CMD_SHARED_MEM_UNMAP_REGIONS        0x00010d94u
#define ASM_STREAM_CMD_OPEN_READ_V3             0x00010db4u
#define ASM_STREAM_CMD_SET_ENCDEC_PARAM         0x00010c10u
#define ASM_PARAM_ID_ENCDEC_ENC_CFG_BLK_V2      0x00010da3u
#define ASM_SESSION_CMD_RUN_V2                  0x00010daau
#define ASM_DATA_CMD_READ_V2                    0x00010dacu
#define ASM_DATA_EVENT_READ_DONE_V2             0x00010d9au
#define ASM_STREAM_CMD_CLOSE                    0x00010bcdu
#define ASM_TOPOLOGY_NONE                       0x00010c68u
#define ASM_MEDIA_FMT_MULTI_CHANNEL_PCM_V2      0x00010da5u
#define ASM_SHMEM_4K_POOL                       3
#define MIC_SESSION                             2               /* (the speakers' is 1) */
#define MIC_STREAM_PORT                         (MIC_SESSION << 8 | 1)
#define READ_TOKEN                              0x40000000u     /* | the period */
#define PCM_CHANNEL_FL                          1
#define PCM_CHANNEL_FR                          2
#define PCM_CHANNEL_FC                          3
#define MIC_RATE                                48000
#define MIC_PERIODS                             8
#define MIC_PERIOD_FRAMES                       960             /* 20 ms, one channel of 16 bits */
#define MIC_PERIOD_BYTES(nch)                   (MIC_PERIOD_FRAMES * 2 * (nch))

static uintptr_t mic_memory;
static uint64_t mic_address;
static bool memory_taken, mic_mapped, mic_copp_open, mic_stream_open, mic_port_on;
static uint32_t mic_map_handle, mic_copp;
static volatile uint32_t read_ready, read_errors, reads_done;
static volatile uint32_t read_sizes[MIC_PERIODS];

static bool
mic_events(uint8_t service, __unused uint16_t port, uint32_t opcode, uint32_t token, const uint32_t *payload, uint32_t length)
{
	if (service != APR_SVC_ASM || !(token & READ_TOKEN) || (token & 0x3fffffff) >= MIC_PERIODS) {
		return false;
	}
	if (opcode == ASM_DATA_EVENT_READ_DONE_V2) {
		if (length < 24 || payload[0] != 0) {
			OSIncrementAtomic((volatile SInt32 *)&read_errors);
		}
		read_sizes[token & 0x3fffffff] = length >= 24 ? payload[4] : 0;
		OSIncrementAtomic((volatile SInt32 *)&reads_done);
		OSBitOrAtomic(1u << (token & 31), &read_ready);
		return true;
	}
	if (opcode == APR_BASIC_RSP_RESULT) {
		OSIncrementAtomic((volatile SInt32 *)&read_errors);
		OSBitOrAtomic(1u << (token & 31), &read_ready);
		read_sizes[token & 0x3fffffff] = 0;
		return true;
	}
	return false;
}

static bool
mic_read(unsigned period)
{
	uint32_t read[5] = { (uint32_t)(mic_address + 4096 * period), (uint32_t)((mic_address + 4096 * period) >> 32),
		             mic_map_handle, MIC_PERIOD_BYTES(mic_channels_now()), period };

	return darwin_adsp_apr(APR_SVC_ASM, MIC_STREAM_PORT, READ_TOKEN | period, ASM_DATA_CMD_READ_V2, read, sizeof(read), 0, NULL);
}

static bool
afe_port_param(uint32_t module, uint32_t param, const void *data, uint16_t size, const char *what)
{
	uint8_t packet[16 + sizeof(struct afe_param) + 64];
	struct afe_param *p = (struct afe_param *)(packet + 16);

	bzero(packet, sizeof(packet));
	*(uint16_t *)packet = MIC_PORT;
	*(uint16_t *)(packet + 2) = (uint16_t)(sizeof(*p) + size);
	p->module = module;
	p->param = param;
	p->size = size;
	memcpy(packet + 16 + sizeof(*p), data, size);
	return command(what, APR_SVC_AFE, AFE_PORT_CMD_SET_PARAM_V2, packet, 16 + (uint32_t)sizeof(*p) + size, 0, NULL);
}

/* a command of the stream's or the path's not done: refused (with what came back), or not answered at all */
static void
not_done(const char *what, bool answered, const struct darwin_apr_answer *answer, uint32_t status)
{
	if (answered) {
		say("mic: %s: REFUSED (%#x %#x)\n", what, answer->opcode, status);
	} else {
		say("mic: %s: NO ANSWER\n", what);
	}
}

/* the stream and the path, opened, mapped and routed (msm-pcm-q6 and q6adm/q6asm at a recording's open and prepare) */
static bool
dsp_path_on(void)
{
	struct {
		uint16_t pool, regions;
		uint32_t property, low, high, size;
	} __attribute__((packed)) map = { ASM_SHMEM_4K_POOL, 1, 0, 0, 0, 0 };
	struct {
		uint16_t flags, mode, endpoint1, endpoint2;
		uint32_t topology;
		uint16_t channels, bits;
		uint32_t rate;
		uint8_t map[8];
	} __attribute__((packed)) open = { 0, ADM_PATH_LIVE_RECORDING, MIC_PORT, 0xffff, ADM_TOPOLOGY_NONE, 1, 16, MIC_RATE,
		                           { PCM_CHANNEL_FC } };
	struct {
		uint32_t mode, endpoint, topology, format;
		uint16_t bits, reserved;
	} __attribute__((packed)) reading = { 0, 0, ASM_TOPOLOGY_NONE, ASM_MEDIA_FMT_MULTI_CHANNEL_PCM_V2, 16, 0 };
	struct {
		uint32_t param, size, frames_per_buffer, block_size;
		uint16_t channels, bits;
		uint32_t rate;
		uint16_t is_signed, reserved;
		uint8_t map[8];
	} __attribute__((packed)) encoder = { ASM_PARAM_ID_ENCDEC_ENC_CFG_BLK_V2, 28, 0, 20, 1, 16, MIC_RATE, 1, 0, { PCM_CHANNEL_FC } };
	unsigned nch = mic_channels_now();
	struct {
		uint32_t matrix, sessions;
		uint16_t session, copps;
		uint16_t copp[2];
	} __attribute__((packed)) route = { ADM_MATRIX_AUDIO_TX, 1, MIC_SESSION, 1, { 0, 0 } };
	struct darwin_apr_answer answer;
	uint32_t bytes = 0;
	bool answered;

	open.channels = (uint16_t)nch;
	encoder.channels = (uint16_t)nch;
	bzero(open.map, sizeof(open.map));
	bzero(encoder.map, sizeof(encoder.map));
	if (nch == 2) {
		open.map[0] = PCM_CHANNEL_FL;
		open.map[1] = PCM_CHANNEL_FR;
		encoder.map[0] = PCM_CHANNEL_FL;
		encoder.map[1] = PCM_CHANNEL_FR;
	} else {
		open.map[0] = PCM_CHANNEL_FC;
		encoder.map[0] = PCM_CHANNEL_FC;
	}
	if (!darwin_audio_dsp_memory(&mic_memory, &mic_address, &bytes) || bytes < MIC_PERIODS * 4096) {
		say("mic: no memory the DSP can see\n");
		return false;
	}
	memory_taken = true;
	map.low = (uint32_t)mic_address;
	map.high = (uint32_t)(mic_address >> 32);
	map.size = MIC_PERIODS * 4096;
	darwin_adsp_apr_events_second(mic_events);
	if (!command("our periods for the microphone, mapped for the DSP", APR_SVC_ASM, ASM_CMD_SHARED_MEM_MAP_REGIONS, &map,
	    sizeof(map), ASM_CMDRSP_SHARED_MEM_MAP_REGIONS, &answer)) {
		if (unanswered) {
			held("our periods for the microphone, mapped for the DSP");
		}
		return false;
	}
	mic_mapped = true;
	mic_map_handle = answer.words[0];
	say("mic: our %u KB at %#llx are the DSP's handle %#x\n", MIC_PERIODS * 4, mic_address, mic_map_handle);
	/* (open before it is asked for: a stream the DSP did not answer for may be open all the same, and is closed) */
	mic_stream_open = true;
	answered = darwin_adsp_apr(APR_SVC_ASM, MIC_STREAM_PORT, 0, ASM_STREAM_CMD_OPEN_READ_V3, &reading, sizeof(reading),
	    APR_WAIT_MS, &answer);
	if (!answered || answer.opcode != APR_BASIC_RSP_RESULT || answer.words[1] != 0) {
		not_done("the stream, opened for reading", answered, &answer, answer.words[1]);
		return false;
	}
	say("mic: the stream (session 2), opened for reading 16-bit linear PCM, no processing: done\n");
	answered = darwin_adsp_apr(APR_SVC_ASM, MIC_STREAM_PORT, 0, ASM_STREAM_CMD_SET_ENCDEC_PARAM, &encoder, sizeof(encoder),
	    APR_WAIT_MS, &answer);
	if (!answered || answer.opcode != APR_BASIC_RSP_RESULT || answer.words[1] != 0) {
		not_done("the stream's format", answered, &answer, answer.words[1]);
		return false;
	}
	say("mic: the stream's format: %u channel%s of 16 bits at 48 kHz: done\n", nch, nch == 1 ? "" : "s");
	answered = darwin_adsp_apr(APR_SVC_ADM, MIC_PORT, 0, ADM_CMD_DEVICE_OPEN_V5, &open, sizeof(open), APR_WAIT_MS, &answer);
	if (!answered) {
		held("a device path from the port");
		return false;
	}
	if (answer.opcode != ADM_CMDRSP_DEVICE_OPEN_V5 || answer.words[0] != 0) {
		not_done("a device path from the port", true, &answer, answer.words[0]);
		return false;
	}
	mic_copp_open = true;
	mic_copp = answer.words[1] & 0xffff;
	route.copp[0] = (uint16_t)mic_copp;
	say("mic: the device path from port %#x is open: COPP %u (live recording, no processing, %u channel%s, 16 bits, 48 kHz)\n",
	    MIC_PORT, mic_copp, nch, nch == 1 ? "" : "s");
	return command("the device path routed to session 2", APR_SVC_ADM, ADM_CMD_MATRIX_MAP_ROUTINGS_V5, &route, sizeof(route), 0,
	           NULL);
}

/* the codec DMA port: TX_CDC_DMA_TX_3, one channel of 16 bits at 48 kHz from decimator 1 */
static bool
dsp_port_on(void)
{
	struct {
		uint32_t version, rate;
		uint16_t bits, format, channels, mask;
	} __attribute__((packed)) config = { 1, MIC_RATE, 16, 0, 1, 1u << 1 };
	uint16_t start[2] = { MIC_PORT, 0 };

	config.channels = (uint16_t)mic_channels_now();
	config.mask = (adc1_used() ? 1u << 1 : 0) | (adc2_used() ? 1u << 2 : 0);
	if (!afe_port_param(AFE_MODULE_AUDIO_DEV_INTERFACE, AFE_PARAM_ID_CODEC_DMA_CONFIG, &config, sizeof(config),
	    "the port TX_CDC_DMA_TX_3 (0xb037): 16 bits at 48 kHz, the selected decimators")) {
		return false;
	}
	/* (on before it is asked for: a start the DSP did not answer may have been done, and is stopped) */
	mic_port_on = true;
	return command("the port 0xb037, started", APR_SVC_AFE, AFE_PORT_CMD_DEVICE_START, start, sizeof(start), 0, NULL);
}

static void
dsp_off(void)
{
	uint16_t stop[2] = { MIC_PORT, 0 };

	if (mic_stream_open) {
		(void)darwin_adsp_apr(APR_SVC_ASM, MIC_STREAM_PORT, 0, ASM_STREAM_CMD_CLOSE, NULL, 0, APR_WAIT_MS, NULL);
		say("mic: the stream, closed\n");
		mic_stream_open = false;
	}
	if (mic_copp_open) {
		(void)darwin_adsp_apr(APR_SVC_ADM, (uint16_t)mic_copp, 0, ADM_CMD_DEVICE_CLOSE_V5, NULL, 0, APR_WAIT_MS, NULL);
		say("mic: the device path, closed\n");
		mic_copp_open = false;
	}
	if (mic_port_on) {
		(void)command("the port 0xb037, stopped", APR_SVC_AFE, AFE_PORT_CMD_DEVICE_STOP, stop, sizeof(stop), 0, NULL);
		mic_port_on = false;
	}
	if (mic_mapped) {
		(void)command("our periods, unmapped", APR_SVC_ASM, ASM_CMD_SHARED_MEM_UNMAP_REGIONS, &mic_map_handle,
		    sizeof(mic_map_handle), 0, NULL);
		mic_mapped = false;
	}
	darwin_adsp_apr_events_second(NULL);
	if (memory_taken) {
		darwin_audio_dsp_memory_put();
		memory_taken = false;
	}
}

/* ---- mic=4: the microphone for Darwin ------------------------------------------------------------------- */

/*
 * What the microphone hears goes into a ring, and /dev/hakios-mic gives it to Darwin's audio server
 * (DarwinAudio.driver's device "Codec", components/audio/audio_plugin.c): 16-bit samples, one channel,
 * 48 kHz. The path is up only while the device is open (the audio server opens it when its input
 * starts and closes it when it stops), and a read never waits: it gives what has come, keeping the
 * reader about 40 ms behind the DSP (it comes in 20 ms periods), and nothing until that much is
 * there; the audio server makes up the rest with silence.
 */
#define RING_FRAMES             16384           /* 341 ms; a power of two */
#define RING_KEEP               1920            /* 40 ms: how far behind the DSP a reader is kept */
#define RING_MOST               4800            /* 100 ms: more than this waiting, and the oldest is skipped */

static int16_t *ring;
static unsigned ring_channels = 1;              /* channels per frame in /dev/hakios-mic (2: both microphones) */
static volatile uint64_t ring_written;          /* frames put into the ring since the device was made */
static uint64_t ring_read;                      /* frames taken from it (one reader: the audio server) */
static bool ring_primed;                        /* the reader is RING_KEEP behind; false after it ran dry */
static uint64_t ring_skipped, ring_dry;         /* frames skipped, reads that found too little: said when Darwin stops */
static volatile uint32_t darwin_wants;             /* the device is open */
static volatile bool stopping;                  /* the run ends (darwin_mic_dsp_down()) */

static void
ring_put(const int16_t *samples, uint32_t frames)
{
	uint64_t at = ring_written;
	unsigned nch = ring_channels;

	for (uint32_t f = 0; f < frames; f++) {
		uint64_t slot = ((at + f) % RING_FRAMES) * nch;

		for (unsigned c = 0; c < nch; c++) {
			ring[slot + c] = samples[f * nch + c];
		}
	}
	__atomic_store_n(&ring_written, at + frames, __ATOMIC_RELEASE);
}

static int
mic_dev_read(__unused dev_t dev, struct uio *uio, __unused int ioflag)
{
	uint64_t written = __atomic_load_n(&ring_written, __ATOMIC_ACQUIRE), avail, want;
	int error = 0;
	bool dry;

	unsigned nch = ring_channels;

	if (ring == NULL || uio_resid(uio) < (int)(2 * nch)) {
		return 0;
	}
	want = (uint64_t)uio_resid(uio) / (2 * nch);
	avail = written - ring_read;
	if (avail > RING_MOST) {
		ring_skipped += avail - RING_KEEP;
		ring_read = written - RING_KEEP;
		avail = RING_KEEP;
	}
	if (!ring_primed && avail < RING_KEEP) {
		return 0;
	}
	dry = avail < want;
	/* (what a fault kept from the reader is not taken: it is there for the next read, as if this one had not been) */
	while (want > 0 && avail > 0) {
		uint64_t at = ring_read % RING_FRAMES, n = want < avail ? want : avail;

		n = n < RING_FRAMES - at ? n : RING_FRAMES - at;
		error = uiomove((caddr_t)&ring[at * nch], (int)(n * 2 * nch), uio);
		if (error != 0) {
			return error;
		}
		ring_read += n;
		want -= n;
		avail -= n;
	}
	ring_dry += dry;
	ring_primed = !dry;
	return 0;
}

static int
mic_dev_open(__unused dev_t dev, __unused int flags, __unused int type, __unused struct proc *p)
{
	darwin_wants = 1;
	return 0;
}

/* (on the last close) */
static int
mic_dev_close(__unused dev_t dev, __unused int flags, __unused int type, __unused struct proc *p)
{
	darwin_wants = 0;
	return 0;
}

static const struct cdevsw mic_cdevsw = {
	.d_open = mic_dev_open, .d_close = mic_dev_close, .d_read = mic_dev_read, .d_write = eno_rdwrt,
	.d_ioctl = eno_ioctl, .d_stop = eno_stop, .d_reset = eno_reset, .d_select = eno_select,
	.d_mmap = eno_mmap, .d_strategy = eno_strat, .d_type = 0
};

/* ---- listening ---------------------------------------------------------------------------------------------- */

static uint32_t mic_secs = 10;

/*
 * The stream run, read for mic_secs (for_darwin: while Darwin has the device open): how loud it is, every
 * second (for Darwin: the first three, then every 30th); into the recording with rec_sound_mic=1; for
 * Darwin into the ring. False if it broke off: the stream not run, its reads not sent, nothing heard
 * for 1.5 s, or a write that did not read back.
 */
static bool
listen(bool for_darwin)
{
	unsigned nch = mic_channels_now();
	uint32_t run[3] = { 0, 0, 0 }, frames = 0, seconds = 0, peak[2] = { 0, 0 }, periods = 0, empty = 0;
	int64_t sum[2] = { 0, 0 };
	uint64_t squares[2] = { 0, 0 };
	unsigned next = 0;
	bool unmuted = false, settled = false, tapping = false, heard_nothing = false;
	uint64_t began = mach_absolute_time(), now, elapsed_ms, heard_ms = 0;   /* (heard_ms: the last period with samples) */
	struct darwin_apr_answer answer = { 0 };
	bool answered;

	read_ready = 0;
	reads_done = read_errors = 0;
	answered = darwin_adsp_apr(APR_SVC_ASM, MIC_STREAM_PORT, 0, ASM_SESSION_CMD_RUN_V2, run, sizeof(run), APR_WAIT_MS, &answer);
	if (!answered || answer.opcode != APR_BASIC_RSP_RESULT || answer.words[1] != 0) {
		not_done("the session, run", answered, &answer, answer.words[1]);
		return false;
	}
	say("mic: the session 2, run: done\n");
	for (unsigned p = 0; p < MIC_PERIODS; p++) {
		if (!mic_read(p)) {
			say("mic: a read could not be sent\n");
			return false;
		}
	}
	if (for_darwin) {
		say("mic: LISTENING for Darwin: %u reads of 20 ms given to the DSP (%u channel%s)\n", MIC_PERIODS, nch, nch == 1 ? "" : "s");
	} else {
		say("mic: LISTENING: %u reads of 20 ms given to the DSP (%u channel%s); for %u s\n", MIC_PERIODS, nch,
		    nch == 1 ? "" : "s", mic_secs);
	}
	for (;;) {
		absolutetime_to_nanoseconds(mach_absolute_time() - began, &now);
		elapsed_ms = now / NSEC_PER_MSEC;
		if (!unmuted && elapsed_ms >= 200) {            /* TX_MACRO_AMIC_UNMUTE_DELAY_MS */
			unmuted = dec1_unmute();
		}
		if (!settled && elapsed_ms >= 300) {            /* TX_MACRO_AMIC_HPF_DELAY_MS */
			settled = dec1_settled();
		}
		/* (once in a run: Darwin's later recordings, mic=4, are not shaken again) */
		if (tap == 1 && elapsed_ms >= 2000 && elapsed_ms < 3000) {
			darwin_haptic_pretend(20000);
			tapping = true;
		} else if (tap == 1 && elapsed_ms >= 3000) {
			darwin_haptic_pretend(0);
			tapping = false;
			tap = 2;
		}
		/* (and the run's end, at every level: darwin_mic_dsp_down() waits for this under mic_lock) */
		if ((for_darwin ? !darwin_wants : elapsed_ms >= mic_secs * 1000ull) || stopping || broken ||
		    __atomic_load_n(&voice_claimed, __ATOMIC_ACQUIRE)) {
			break;
		}
		/*
		 * Nothing with samples in it for 1.5 s: no read has come back, or the reads are refused or come
		 * back empty, or the DSP has stopped answering them. Asking again would go on for good, saying nothing.
		 */
		if (elapsed_ms - heard_ms > 1500) {
			if (reads_done == 0) {
				say("mic: NO READ HAS COME BACK in 1.5 s\n");
			} else {
				say("mic: NOTHING HEARD in 1.5 s (%u reads came back, %u errors): STOPPED\n", reads_done, read_errors);
			}
			heard_nothing = true;
			break;
		}
		if (!(read_ready & (1u << next))) {
			sleep_ms(2);
			continue;
		}
		OSBitAndAtomic(~(1u << next), &read_ready);
		{
			int16_t *samples = (int16_t *)(mic_memory + 4096 * next);
			uint32_t got = read_sizes[next] / (2 * nch);
			int16_t stereo[2 * 240];

			darwin_cache_invalidate((uintptr_t)samples, (uintptr_t)samples + MIC_PERIOD_BYTES(nch));
			got = got > MIC_PERIOD_FRAMES ? MIC_PERIOD_FRAMES : got;
			empty += got == 0;
			if (got > 0) {
				heard_ms = elapsed_ms;
			}
			for (uint32_t i = 0; i < got; i++) {
				for (unsigned c = 0; c < nch; c++) {
					int32_t v = samples[i * nch + c];
					uint32_t a = (uint32_t)(v < 0 ? -v : v);

					sum[c] += v;
					squares[c] += (uint64_t)((int64_t)v * v);
					peak[c] = a > peak[c] ? a : peak[c];
				}
			}
			frames += got;
			if (for_darwin) {
				ring_put(samples, got);
			}
			if (darwin_audio_recording_mic()) {
				for (uint32_t i = 0; i < got; i += 240) {
					uint32_t n = got - i < 240 ? got - i : 240;

					if (nch == 2) {
						darwin_audio_record_fed((int16_t *)&samples[2 * i], n);
					} else {
						for (uint32_t j = 0; j < n; j++) {
							stereo[2 * j] = stereo[2 * j + 1] = samples[i + j];
						}
						darwin_audio_record_fed(stereo, n);
					}
				}
			}
		}
		periods++;
		if (!mic_read(next)) {
			/* (that period would never come back, and this would wait on it for good, saying nothing) */
			say("mic: period %u could not be asked for again: STOPPED\n", next);
			broken = true;
			break;
		}
		next = (next + 1) % MIC_PERIODS;
		if (frames >= MIC_RATE) {
			seconds++;
			if (!for_darwin || seconds <= 3 || seconds % 30 == 0) {
				for (unsigned c = 0; c < nch; c++) {
					uint64_t mean_square = squares[c] / frames;
					uint32_t rms = 0;
					int db10 = -999;

					while ((uint64_t)(rms + 1) * (rms + 1) <= mean_square) {
						rms++;
					}
					if (rms > 0) {
						uint32_t r = rms;
						int tenths = 0;

						while (r < 16384) {
							r *= 2;
							tenths -= 60;   /* 6.02 dB a halving, near enough */
						}
						db10 = tenths - (int)((32768 - r) * 60 / 16384);
					}
					say("mic: second %u%s%s%s: %u frames (%u periods, %u empty), level %d.%d dBFS (rms %u), peak %u, mean %lld; "
					    "reads %u, errors %u%s%s\n", seconds, nch == 2 ? " ch" : "", nch == 2 ? (c == 0 ? "0" : "1") : "",
					    nch == 2 ? (c == 0 ? " (ADC1/AMIC1)" : " (ADC2/AMIC3)") : "", frames, periods, empty, db10 / 10,
					    db10 < 0 ? -db10 % 10 : db10 % 10, rms, peak[c], sum[c] / (int64_t)frames, reads_done, read_errors,
					    unmuted ? "" : " (muted)", settled ? "" : " (settling)");
				}
			}
			frames = periods = empty = 0;
			for (unsigned c = 0; c < 2; c++) {
				peak[c] = 0;
				sum[c] = 0;
				squares[c] = 0;
			}
		}
	}
	if (tapping) {
		/* (a recording that ended while the motor ran: it is not run again in the next) */
		darwin_haptic_pretend(0);
		tap = 2;
	}
	return !heard_nothing && !broken;
}

static void
undo(void)
{
	dsp_off();
	dec1_off();
	va_mic_off();
	master_off();
	tx_clocks_off();
	pins_restore();
	reset_restore();
	clocks_off();
}

/*
 * Everything up to the stream's run, in a recording's order; false if any of it fails. (Not all of it
 * sets `broken': a vote refused, a link that does not come up, a codec that does not show up do not.)
 */
static bool
path_up(void)
{
	if (!clocks_on()) {
		say("mic: the clocks were not all given: the blocks are not touched\n");
		return false;
	}
	if (!reset_release() || !pins_on() || !tx_clocks_on() || !master_on()) {
		return false;
	}
	sleep_ms(5);    /* ("5 ms for SoundWire's auto-enumeration", wcd938x_bind()) */
	if ((codec_device = codec_wait()) == 0) {
		return false;
	}
	swr_write(0xf, SWRS_SCP_INT_STATUS_MASK_1, 0x04, 0xf);  /* (swrm_runtime_resume(): broadcast) */
	sleep_ms(10);
	if (!quiet) {
		codec_look();
	}
	if (level < 3) {
		return true;
	}
	/* the stream and path, the port's format and start, the codec's widgets */
	if (!(bolero_look() && codec_init() &&
	    (__atomic_load_n(&voice_claimed, __ATOMIC_ACQUIRE) || dsp_path_on()) && dsp_port_on())) {
		return false;
	}
	if (adc1_used() && !dec_on(1)) {
		return false;
	}
	if (adc2_used() && !dec_on(adc_sel == 3 ? 3 : 2)) {
		return false;
	}
	if (!adc_on || !adc_on_all()) {
		return false;
	}
	return datapath_on();
}

/*
 * mic=4: the path up whenever Darwin opens /dev/hakios-mic, down when it closes it; after three
 * recordings that broke off, no more until the run ends. After one that broke off, the next waits
 * until Darwin has closed the device and opened it again, and RETRY_MS at least: its audio server
 * may well open it again at once.
 */
#define RETRY_MS                1000

static void
for_darwin(void)
{
	int major = cdevsw_add(-1, &mic_cdevsw);
	unsigned recordings = 0, failures = 0;

	ring = kalloc_data(RING_FRAMES * 2 * sizeof(int16_t), Z_WAITOK | Z_ZERO);
	if (ring == NULL || major < 0 ||
	    devfs_make_node(makedev(major, 0), DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0666, "hakios-mic") == NULL) {
		say("mic: /dev/hakios-mic cannot be made\n");
		return;
	}
	say("mic: THE MICROPHONE IS DARWIN'S (/dev/hakios-mic) from here on, until the run ends: it listens only while Darwin records\n");
	while (!stopping) {
		uint64_t began, ns;
		bool failed, closed;

		if (!darwin_wants || __atomic_load_n(&voice_claimed, __ATOMIC_ACQUIRE)) {
			sleep_ms(20);
			continue;
		}
		lck_mtx_lock(&mic_lock);
		if (stopping) {
			lck_mtx_unlock(&mic_lock);
			break;
		}
		if (__atomic_load_n(&voice_claimed, __ATOMIC_ACQUIRE)) {
			lck_mtx_unlock(&mic_lock);
			continue;
		}
		recordings++;
		quiet = true;            /* (the first recording's register-by-register log is too much for the console) */
		ring_primed = false;
		ring_skipped = ring_dry = 0;
		ring_read = __atomic_load_n(&ring_written, __ATOMIC_ACQUIRE);
		began = mach_absolute_time();
		say("mic: Darwin records (%u): the path up%s\n", recordings, quiet ? " (the lines that say all went well are not said again)" :
		    "");
		failed = !path_up() || !listen(true) || broken;
		absolutetime_to_nanoseconds(mach_absolute_time() - began, &ns);
		say("mic: Darwin's recording %u %s after %llu.%llu s; last: %s; %llu frames skipped as too late, %llu reads found too little\n",
		    recordings, failed ? "BROKE OFF" : "ended", ns / NSEC_PER_SEC, ns % NSEC_PER_SEC / (NSEC_PER_SEC / 10), last_write,
		    ring_skipped, ring_dry);
		undo();
		lck_mtx_unlock(&mic_lock);
		if (dsp_held) {
			break;          /* (said where the DSP did not answer) */
		}
		if (failed) {
			broken = false;
			if (++failures >= 3) {
				say("mic: three recordings broke off: the microphone stays off until the run ends\n");
				break;
			}
			closed = false;
			for (unsigned waited = 0; (!closed || waited < RETRY_MS) && !stopping; waited += 20) {
				closed = closed || !darwin_wants;
				sleep_ms(20);
			}
		}
	}
}

static void
mic_thread(__unused void *parameter, __unused wait_result_t result)
{
	say("mic: level %u: %s\n", level, level == 1 ? "a look, after the LPASS's votes and clocks; nothing written to the codec" :
	    level == 2 ? "the codec brought up to answer on SoundWire, nothing of it set; then all undone" :
	    level == 3 ? "the main microphone, as Android records from it, listened to; then all undone" :
	    "the main microphone for Darwin (/dev/hakios-mic), up while Darwin records");
	if (level == 4) {
		for_darwin();
	} else {
		lck_mtx_lock(&mic_lock);
		if (stopping) {
			/* (the run ended before this began: nothing is brought up after darwin_mic_dsp_down() has undone it) */
			say("mic: the run has ended: nothing brought up\n");
		} else if (level == 1) {
			if (clocks_on()) {
				sleep_ms(10);
				look();
			} else {
				say("mic: the clocks were not all given: the blocks are not touched\n");
			}
		} else {
			bool done = path_up() && (level < 3 || listen(false));

			say("mic: %s; last: %s\n", !done || broken ? "STOPPED" : level >= 3 ? "listened" : "done", last_write);
		}
		undo();
		lck_mtx_unlock(&mic_lock);
	}
	running = false;
	say("mic: done\n");
	thread_terminate(current_thread());
}

/* The sound_rx test needs the codec's TX SoundWire control device before Darwin records.
 * Bring up just the TX bus/codec control path and leave it for the test; give it back afterwards. */
bool
darwin_mic_control_up(void)
{
	bool ok = false;

	if (!running) {
		return false;
	}
	lck_mtx_lock(&mic_lock);
	if (codec_device != 0) {
		ok = true;
	} else if (!stopping) {
		quiet = true;
		broken = false;
		ok = clocks_on() && reset_release() && pins_on() && tx_clocks_on() && master_on();
		if (ok) {
			sleep_ms(5);
			codec_device = codec_wait();
			ok = codec_device != 0;
			if (ok) {
				swr_write(0xf, SWRS_SCP_INT_STATUS_MASK_1, 0x04, 0xf);
				sleep_ms(10);
				ok = codec_init();
			}
			if (!ok) {
				undo();
			}
		} else {
			undo();
		}
	}
	lck_mtx_unlock(&mic_lock);
	return ok;
}

void
darwin_mic_control_down(void)
{
	if (!running) {
		return;
	}
	lck_mtx_lock(&mic_lock);
	undo();
	codec_device = 0;
	lck_mtx_unlock(&mic_lock);
}

/* ---- receiver: WCD937x RX macro, RX SoundWire and the EAR output -------------------------------------- */

/*
 * The earpiece is on the WCD937x's EAR output, fed by RX1/RDAC3 over the RX SoundWire bus
 * (RX_CDC_DMA_RX_0, AFE port 0xb030).  The vendor tree leaves the earpiece route in
 * mixer_paths_overlay_static.xml's "handset": RX_MACRO RX0 <= AIF1_PB, RX INT0 <= RX0,
 * RX INT0 DEM MUX = CLSH_DSM_OUT, RDAC3_MUX = RX1, EAR_RDAC on, RX_EAR mode on, EAR PA G_6_DB.
 * The RX macro/SoundWire master live 0x20000 past their TX siblings on SM7150.
 */
static uint8_t rx_codec_device;
static bool rx_up, rx_master_taken, rx_pins_taken, rx_clocks_taken;
static uint32_t rx_found_cfg[3], rx_found_dir[3];
#define RX_MACRO_PHYS(r) ((r)->lpass.tx_macro + 0x20000u)
#define RX_SWR_PHYS(r)   ((r)->lpass.tx_swr + 0x20000u)
#define RX_CODEC_ID      0x0000000001170224ull
#define RX_SWR_PIN_COUNT 3
static const uint8_t rx_swr_pins[RX_SWR_PIN_COUNT] = { 3, 4, 5 };

static uint32_t
rx_swr_rd(uint32_t offset)
{
	if (rx_swr.base == 0) {
		rx_swr.base = ml_io_map(rx_swr.phys, rx_swr.size);
	}
	return rd(rx_swr.base + offset);
}

static bool
rx_swr_write(uint8_t device, uint16_t reg, uint8_t value, uint8_t id)
{
	uint32_t command = reg | (uint32_t)id << 16 | (uint32_t)device << 20 | (uint32_t)value << 24;

	for (int i = 0; i < 20 && ((rx_swr_rd(SWRM_CMD_FIFO_STATUS) >> 8) & 0x1f) >= 16; i++) {
		spin_us(500);
	}
	snprintf(last_write, sizeof(last_write), "RX SoundWire: device %u register %#x <- %#x", device, reg, value);
	wr(rx_swr.base + SWRM_CMD_FIFO_WR_CMD, command);
	spin_us(155);
	return true;
}

static uint8_t rx_read_id;

static bool
rx_swr_read(uint8_t device, uint16_t reg, uint8_t *value)
{
	uint32_t answer = 0;

	rx_read_id = rx_read_id < 14 ? rx_read_id + 1 : 0;
	wr(rx_swr.base + SWRM_CMD_FIFO_RD_CMD, reg | (uint32_t)rx_read_id << 16 | (uint32_t)device << 20 | 1u << 24);
	spin_us(255);
	for (int tries = 0; tries < 4; tries++) {
		for (int i = 0; i < 20 && ((rx_swr_rd(SWRM_CMD_FIFO_STATUS) >> 16) & 0x1f) == 0; i++) {
			spin_us(500);
		}
		answer = rx_swr_rd(SWRM_CMD_FIFO_RD_FIFO);
		if (((answer >> 8) & 0xf) == rx_read_id) {
			*value = (uint8_t)answer;
			return true;
		}
		spin_us(505);
	}
	say("mic: RX SoundWire: device %u register %#x: no answer (fifo %#x, last %#x)\n", device, reg,
	    rx_swr_rd(SWRM_CMD_FIFO_STATUS), answer);
	return false;
}

#define WCD_ANA_RX_SUPPLIES             0x3008
#define WCD_FLYBACK_EN                  0x30a4
#define WCD_FLYBACK_VNEG_CTRL_1         0x30a5
#define WCD_FLYBACK_VNEG_CTRL_4         0x30a8
#define WCD_FLYBACK_VNEGDAC_CTRL_2      0x30af
#define WCD_ANA_HPH                     0x3009
#define WCD_ANA_EAR                     0x300a
#define WCD_ANA_EAR_COMPANDER_CTL       0x300b
#define WCD_CLASSH_MODE_2               0x3098
#define WCD_CLASSH_MODE_3               0x3099
#define WCD_RX_BIAS_HPH_LOWPOWER        0x30bf
#define WCD_HPH_PA_CTL1                 0x30d1
#define WCD_HPH_NEW_INT_PA_MISC2        0x3138
#define WCD_HPH_PA_CTL1                 0x30d1
#define WCD_RX_BIAS_HPH_LOWPOWER        0x30bf
#define WCD_RX_BIAS_FLYB_BUFF           0x30c7
#define WCD_HPH_NEW_INT_PA_MISC2        0x3138
#define WCD_DIGITAL_CDC_ANA_CLK_CTL     0x3408
#define WCD_DIGITAL_CDC_DIG_CLK_CTL     0x3409
#define WCD_DIGITAL_CDC_RX0_CTL         0x340d
#define WCD_DIGITAL_CDC_RX1_CTL         0x340e
#define WCD_DIGITAL_CDC_RX2_CTL         0x340f
#define WCD_DIGITAL_CDC_COMP_CTL_0      0x3414
#define WCD_DIGITAL_CDC_HPH_GAIN_CTL    0x344e
#define WCD_DIGITAL_CDC_EAR_PATH_CTL    0x3450
#define WCD_DIGITAL_PDM_WD_CTL0         0x3465

/*
 * The WCD937x's control registers live on its TX SoundWire device (the one the microphone's
 * bus enumerated as codec_device): the RX device on the other SoundWire bus only carries the
 * downlink data ports. Writing 0x3408 through the RX device left it at 0xfc (bit 0 never set).
 */
static bool
rx_codec_put(uint16_t reg, uint8_t value, uint8_t check)
{
	uint8_t back = 0;

	if (broken || codec_device == 0) {
		return false;
	}
	swr_write(codec_device, reg, value, 1);
	if (check == 0) {
		return true;
	}
	if (!swr_read(codec_device, reg, &back) || (back & check) != (value & check)) {
		say("mic: RX codec %#x <- %#x reads %#x: STOPPING HERE\n", reg, value, back);
		broken = true;
		return false;
	}
	return true;
}

static bool
rx_codec_bits(uint16_t reg, uint8_t mask, uint8_t value)
{
	uint8_t now = 0;

	if (broken || codec_device == 0 || !swr_read(codec_device, reg, &now)) {
		broken = true;
		return false;
	}
	return (now & mask) == (value & mask) || rx_codec_put(reg, (uint8_t)((now & ~mask) | (value & mask)), mask);
}

static bool
rx_master_on(void)
{
	uint32_t ssp = SWR_BUS_HZ * 2 / (SWR_ROWS * SWR_COLUMNS * SWR_FRAME_SYNC_HZ), cfg;
	bool linked = false;

	rx_master_taken = true;
	if (!put(&rx_swr, "COMP_SW_RESET", SWRM_COMP_SW_RESET, 1, 0) ||
	    !put(&rx_swr, "COMP_SW_RESET", SWRM_COMP_SW_RESET, 1, 0) ||
	    !put(&rx_swr, "MCP_BUS_CTRL", SWRM_MCP_BUS_CTRL, 1, 0)) {
		return false;
	}
	cfg = (rx_swr_rd(SWRM_MCP_CFG) & ~0x3e0000u) | 0x1fu << 17;
	if (!put(&rx_swr, "MCP_FRAME_CTRL_BANK0: 50 rows, 2 columns", SWRM_MCP_FRAME_CTRL_BANK0,
	    1u << 3 | 0u | (ssp - 1) << 16, 0xffffffff) ||
	    !put(&rx_swr, "ENUMERATOR_CFG: auto", SWRM_ENUMERATOR_CFG, 1, 1) ||
	    !put(&rx_swr, "MCP_CFG: 31 pings", SWRM_MCP_CFG, cfg, 0x3e0000) ||
	    !put(&rx_swr, "CMD_FIFO_CFG: 3 retries", SWRM_CMD_FIFO_CFG, 3, 0xff) ||
	    !put(&rx_swr, "MCP_BUS_CTRL", SWRM_MCP_BUS_CTRL, 2, 0) ||
	    !put(&rx_swr, "COMP_CFG: interrupts as pulses", SWRM_COMP_CFG, 2, 0) ||
	    !put(&rx_swr, "INTERRUPT_CLEAR", SWRM_INTERRUPT_CLEAR, 0xffffffff, 0) ||
	    !put(&rx_swr, "INTERRUPT_EN", SWRM_INTERRUPT_EN, SWRM_INTERRUPT_STATUS_MASK, 0) ||
	    !put(&rx_swr, "CPU1_INTERRUPT_EN", SWRM_CPU1_INTERRUPT_EN, SWRM_INTERRUPT_STATUS_MASK, 0) ||
	    !put(&rx_swr, "COMP_CFG: on", SWRM_COMP_CFG, 3, 0)) {
		return false;
	}
	for (int i = 0; i < 100 && !linked; i++) {
		linked = rx_swr_rd(SWRM_COMP_STATUS) & 1;
		if (!linked) {
			spin_us(510);
		}
	}
	say("mic: the RX SoundWire link %s (COMP_STATUS %#x)\n", linked ? "IS UP" : "DID NOT COME UP",
	    rx_swr_rd(SWRM_COMP_STATUS));
	if (!linked) {
		return false;
	}
	return put(&rx_swr, "CMD_FIFO_CFG: | 0x80000000", SWRM_CMD_FIFO_CFG, rx_swr_rd(SWRM_CMD_FIFO_CFG) | 0x80000000u, 0);
}

static void
rx_master_off(void)
{
	if (!rx_master_taken) {
		return;
	}
	broken = false;
	(void)put(&rx_swr, "COMP_CFG: off", SWRM_COMP_CFG, 0, 0);
	(void)put(&rx_swr, "INTERRUPT_EN: none", SWRM_INTERRUPT_EN, 0, 0);
	(void)put(&rx_swr, "CPU1_INTERRUPT_EN: none", SWRM_CPU1_INTERRUPT_EN, 0, 0);
	(void)put(&rx_swr, "COMP_SW_RESET", SWRM_COMP_SW_RESET, 1, 0);
	rx_master_taken = false;
}

static uint8_t
rx_codec_wait(void)
{
	for (int waited = 0; waited < 200; waited++) {
		for (uint8_t d = 1; d <= 11; d++) {
			uint64_t id = (uint64_t)rx_swr_rd(SWRM_ENUMERATOR_SLAVE_DEV_ID_2(d)) << 32 |
			    rx_swr_rd(SWRM_ENUMERATOR_SLAVE_DEV_ID_1(d));
			uint32_t status = (rx_swr_rd(SWRM_MCP_SLV_STATUS) >> (2 * d)) & 3;

			if ((id & 0xffffffffull) == (RX_CODEC_ID & 0xffffffffull) && (status == 1 || status == 2)) {
				say("mic: the codec's RX device is device %u on the bus (ID %#llx, status %u) after %d ms\n", d,
				    id & 0xffffffffffffull, status, waited);
				return d;
			}
		}
		sleep_ms(1);
	}
	say("mic: the codec's RX device did not show up; slave status %#x\n", rx_swr_rd(SWRM_MCP_SLV_STATUS));
	return 0;
}

static struct block rx_mux = { "the RX clock mux", 0x62c25000, 0x1000 };
static uint32_t rx_found_mux;
static bool rx_mux_taken;

static bool
rx_macro_clocks_on(void)
{
	if (rx_clocks_taken) {
		return true;
	}
	if (!afe_clock_hz("the RX macro's core clock (0x30e) at 22.5792 MHz, on", CLOCK_RX_CORE, 22579200, true)) {
		return false;
	}
	if (!afe_clock_hz("the RX macro's NPL clock (0x30f) at 22.5792 MHz, on", CLOCK_RX_NPL, 22579200, true)) {
		return false;
	}
	rx_clocks_taken = true;
	/* vendor rx_macro_mclk_ctrl()/UMI: select the RX core clock for the RX macro */
	if (rx_mux.base == 0) {
		rx_mux.base = ml_io_map(rx_mux.phys, rx_mux.size);
	}
	rx_found_mux = rd(rx_mux.base + 0x20);
	rx_mux_taken = true;
	if (!put(&rx_mux, "RX mux select 0", 0x20, 0, 1)) {
		return false;
	}
	/* lpass-rx-macro: mclk enable, fs counter, SWR clock/reset, then the port's soundwire clock */
	return put_bits(&rx_macro, "RX CLK MCLK_CONTROL: MCLK+MCLK2 on", 0x100, 0x3, 0x3) &&
	       put_bits(&rx_macro, "RX CLK FS_CNT_CONTROL: clear", 0x104, 0x2, 0x0) &&
	       put_bits(&rx_macro, "RX CLK FS_CNT_CONTROL: enable", 0x104, 0x1, 0x1) &&
	       put_bits(&rx_macro, "RX CLK SWR_CONTROL: reset", 0x108, 0x2, 0x2) &&
	       put_bits(&rx_macro, "RX CLK SWR_CONTROL: clock", 0x108, 0x1, 0x1) &&
	       put_bits(&rx_macro, "RX CLK SWR_CONTROL: reset release", 0x108, 0x2, 0x0);
}

static void
rx_macro_clocks_off(void)
{
	if (!rx_clocks_taken) {
		return;
	}
	broken = false;
	(void)put_bits(&rx_macro, "RX CLK SWR_CONTROL: clock off", 0x108, 0x1, 0x0);
	(void)put_bits(&rx_macro, "RX CLK FS_CNT_CONTROL: off", 0x104, 0x1, 0x0);
	(void)put_bits(&rx_macro, "RX CLK MCLK_CONTROL: off", 0x100, 0x3, 0x0);
	if (rx_mux_taken) {
		(void)put(&rx_mux, "RX mux, as found", 0x20, rx_found_mux, 0x1);
		rx_mux_taken = false;
	}
	(void)afe_clock_hz("the RX macro's NPL clock, off", CLOCK_RX_NPL, 22579200, false);
	(void)afe_clock_hz("the RX macro's core clock, off", CLOCK_RX_CORE, 22579200, false);
	rx_clocks_taken = false;
}

static bool
rx_pins_on(void)
{
	if (rx_pins_taken) {
		return true;
	}
	for (unsigned i = 0; i < RX_SWR_PIN_COUNT; i++) {
		rx_found_cfg[i] = rd(lpi.base + 0x1000 * rx_swr_pins[i]);
		rx_found_dir[i] = rd(lpi.base + 0x1000 * rx_swr_pins[i] + 4);
		if (!put(&lpi, i == 0 ? "the SoundWire RX clock's pin" : "a SoundWire RX data pin",
		    0x1000 * rx_swr_pins[i], (rx_found_cfg[i] & ~0x3ffu) | 0x2u | 2u << 2 | 3u << 6, 0x3ff) ||
		    !put(&lpi, "its direction: in", 0x1000 * rx_swr_pins[i] + 4, 0, 2)) {
			return false;
		}
	}
	rx_pins_taken = true;
	return true;
}

static void
rx_pins_off(void)
{
	if (!rx_pins_taken) {
		return;
	}
	broken = false;
	for (unsigned i = 0; i < RX_SWR_PIN_COUNT; i++) {
		(void)put(&lpi, "RX SoundWire pin, as it was found", 0x1000 * rx_swr_pins[i], rx_found_cfg[i], 0x3ff);
		(void)put(&lpi, "RX SoundWire direction, as it was found", 0x1000 * rx_swr_pins[i] + 4, rx_found_dir[i], 2);
	}
	rx_pins_taken = false;
}

static bool
rx_swr_port(uint8_t bank)
{
	/* WCD937x handset uses SoundWire HPH_L (slave port 0 -> master port 1)
	 * and, in class-H modes, CLSH (slave port 1 -> master port 2).  Frame
	 * parameters are vendor rx_frame_params[0] and rx_frame_params[1]. */
	rx_swr_write(0xf, SWRS_SCP_HOST_CLK_DIV2_CTL_BANK(bank), 0x01, 1);
	return
	    /* HPH_L: si=3, offsets 0/0, word_length=1, lane=1 */
	    rx_swr_write(rx_codec_device, SWRS_DP_CHANNEL_ENABLE_BANK(0, bank), 0x01, 1) &&
	    rx_swr_write(rx_codec_device, SWRS_DP_SAMPLE_CONTROL_1_BANK(0, bank), 3, 1) &&
	    rx_swr_write(rx_codec_device, SWRS_DP_OFFSET_CONTROL_1_BANK(0, bank), 0, 1) &&
	    rx_swr_write(rx_codec_device, SWRS_DP_OFFSET_CONTROL_2_BANK(0, bank), 0, 1) &&
	    rx_swr_write(rx_codec_device, SWRS_DP_BLOCK_CONTROL_1(0), 1, 1) &&
	    rx_swr_write(rx_codec_device, SWRS_DP_LANE_CONTROL_BANK(0, bank), 1, 1) &&
	    put(&rx_swr, "DP_PORT_CTRL (RX HPH_L port 1)", SWRM_DP_PORT_CTRL_BANK(1, bank),
	        0x01u << 24 | 0u << 16 | 0u << 8 | 3u, 0xffffffff) &&
	    put(&rx_swr, "DP_PORT_CTRL_2 (RX port 1, lane 1)", SWRM_DP_PORT_CTRL_2_BANK(1, bank), 1, 0xff) &&
	    put(&rx_swr, "DP_BLOCK_CTRL_1 (RX port 1, word length 1)", SWRM_DP_BLOCK_CTRL_1(1), 1, 0xff) &&
	    put(&rx_swr, "DP_PORT_HCTRL (RX port 1)", SWRM_DP_PORT_HCTRL_BANK(1, bank), 0xf0, 0) &&
	    /* CLSH: si=31, offsets 0/0, hstart=3, hstop=6, word_length=7, blk_pack_mode=0, lane=0 */
	    rx_swr_write(rx_codec_device, SWRS_DP_CHANNEL_ENABLE_BANK(1, bank), 0x01, 1) &&
	    rx_swr_write(rx_codec_device, SWRS_DP_SAMPLE_CONTROL_1_BANK(1, bank), 31, 1) &&
	    rx_swr_write(rx_codec_device, SWRS_DP_OFFSET_CONTROL_1_BANK(1, bank), 0, 1) &&
	    rx_swr_write(rx_codec_device, SWRS_DP_OFFSET_CONTROL_2_BANK(1, bank), 0, 1) &&
	    rx_swr_write(rx_codec_device, SWRS_DP_HCONTROL_BANK(1, bank), 0x36, 1) &&
	    rx_swr_write(rx_codec_device, SWRS_DP_BLOCK_CONTROL_1(1), 7, 1) &&
	    rx_swr_write(rx_codec_device, SWRS_DP_BLOCK_CONTROL_3_BANK(1, bank), 0, 1) &&
	    rx_swr_write(rx_codec_device, SWRS_DP_LANE_CONTROL_BANK(1, bank), 0, 1) &&
	    put(&rx_swr, "DP_PORT_CTRL (RX CLSH port 2)", SWRM_DP_PORT_CTRL_BANK(2, bank),
	        0x01u << 24 | 0u << 16 | 0u << 8 | 31u, 0xffffffff) &&
	    put(&rx_swr, "DP_PORT_CTRL_2 (RX port 2, lane 0)", SWRM_DP_PORT_CTRL_2_BANK(2, bank), 0, 0xff) &&
	    put(&rx_swr, "DP_BLOCK_CTRL_1 (RX port 2, word length 7)", SWRM_DP_BLOCK_CTRL_1(2), 7, 0xff) &&
	    put(&rx_swr, "DP_PORT_HCTRL (RX port 2, hstop 6 hstart 3)", SWRM_DP_PORT_HCTRL_BANK(2, bank), 0x63, 0) &&
	    put(&rx_swr, "DP_BLOCK_CTRL_3 (RX port 2, pack mode 0)", SWRM_DP_BLOCK_CTRL_3_BANK(2, bank), 0, 0xff);
}

/*
 * The RX SoundWire master starts in its enumeration shape (50 rows, 2 columns, as the TX
 * master does).  The audio frame is 50 rows x 16 columns, ssp period 6 at 9.6 MHz; switch to
 * it the way TX's datapath_on() does, then configure the HPH data port (master port 1,
 * codec HPH port 1) in the bank in use.
 */
static bool
rx_datapath_on(void)
{
	uint8_t bank = (rx_swr_rd(SWRM_MCP_STATUS) & 1) ? 0 : 1;
	uint32_t frame;
	bool matched = false;

	if (!rx_swr_port(bank)) {
		return false;
	}
	frame = (rx_swr_rd(SWRM_MCP_FRAME_CTRL_BANK(bank)) & ~0xff07ffu) | 1u << 3 | 7u;
	if (!put(&rx_swr, "MCP_FRAME_CTRL (the bank to come): 50 x 16", SWRM_MCP_FRAME_CTRL_BANK(bank), frame, 0xff07ff)) {
		return false;
	}
	/* broadcast enable_bank_switch(): the codec and the master move to bank `bank` */
	rx_swr_write(0xf, SWRS_SCP_FRAME_CTRL_BANK(bank), 1u << 3 | 7u, 0xf);
	sleep_ms(10);
	for (int tries = 0; tries < 20; tries++) {
		if ((rx_swr_rd(SWRM_MCP_STATUS) & 1) == bank) {
			matched = true;
			break;
		}
		sleep_ms(5);
	}
	say("mic: RX banks switched: master MCP_STATUS %#x (bank %u, %s)\n", rx_swr_rd(SWRM_MCP_STATUS), bank,
	    matched ? "ok" : "FAILED");
	return matched && rx_swr_port(bank ? 0 : 1);
}

static bool
rx_afe_on(void)
{
	struct {
		uint32_t version, rate;
		uint16_t bits, format, channels, mask;
	} __attribute__((packed)) config = { 1, 48000, 16, 0, 1, 1 };
	uint8_t packet[16 + sizeof(struct afe_param) + 64];
	int rx_stereo = 0;
	PE_parse_boot_argn("sound_rx", &rx_stereo, sizeof(rx_stereo));
	if (rx_stereo == 2) {
		config.channels = 2;
		config.mask = 3;
	}
	struct afe_param *p = (struct afe_param *)(packet + 16);
	uint16_t start[2] = { 0xb030, 0 };

	bzero(packet, sizeof(packet));
	*(uint16_t *)packet = 0xb030;
	*(uint16_t *)(packet + 2) = (uint16_t)(sizeof(*p) + sizeof(config));
	p->module = AFE_MODULE_AUDIO_DEV_INTERFACE;
	p->param = AFE_PARAM_ID_CODEC_DMA_CONFIG;
	p->size = sizeof(config);
	memcpy(packet + 16 + sizeof(*p), &config, sizeof(config));
	if (!command("the RX port 0xb030 (RX_CDC_DMA_RX_0), 16 bits at 48 kHz, one channel", APR_SVC_AFE,
	    AFE_PORT_CMD_SET_PARAM_V2, packet, 16 + (uint32_t)sizeof(*p) + sizeof(config), 0, NULL)) {
		return false;
	}
	if (!command("the port 0xb030, started", APR_SVC_AFE, AFE_PORT_CMD_DEVICE_START, start, sizeof(start), 0, NULL)) {
		return false;
	}
	return true;
}

static bool
rx_macro_ear_path_on(void)
{
	/* Vendor WCD937x handset LOHIFI route: RX_MACRO RX0 MUX=AIF1_PB,
	 * RX INT0_1 MIX1 INP0=RX0, RX INT0 DEM MUX=CLSH_DSM_OUT, EAR select,
	 * Clash-H CLS_H_LOHIFI; 48 kHz. */
	if (!put_bits(&rx_macro, "RX INT0_1 MIX1 INP0: RX0", 0x180, 0xff, 0x05) ||
	    !put_bits(&rx_macro, "RX INT0_1 MIX1 INP2: zero", 0x184, 0xff, 0x00) ||
	    /* DEM mux CLSH (bit 0), EAR select (bit 1); preserve default 0x64; no sidetone (bit 4). */
	    !put_bits(&rx_macro, "RX RX0 path CFG1: CLSH_DSM + EAR select", 0x408, 0x03, 0x03) ||
	    /* CLSH enable (bit 6) + look-ahead DLY_ZN (bit 3). */
	    !put_bits(&rx_macro, "RX RX0 path CFG0: CLSH enable + DLY_ZN", 0x404, 0x48, 0x48) ||
	    !put_bits(&rx_macro, "RX RX0 path CFG2: HPF", 0x40c, 0x03, 0x03) ||
	    !put_bits(&rx_macro, "RX RX0 path CFG3: DC coefficient", 0x410, 0x03, 0x02) ||
	    !put_bits(&rx_macro, "RX RX0 path SEC7: DSM output delay", 0x434, 0x07, 0x02) ||
	    !put_bits(&rx_macro, "RX CLSH crc clock", 0x200, 0x01, 0x01) ||
	    !put_bits(&rx_macro, "RX CLSH K1 LSB", 0x220, 0xff, 0xc0) ||
	    !put_bits(&rx_macro, "RX CLSH K1 MSB", 0x21c, 0x0f, 0x00) ||
	    !put_bits(&rx_macro, "RX CLSH decay rate", 0x208, 0x07, 0x00) ||
	    !put_bits(&rx_macro, "RX CLSH HPHL V_PA", 0x20c, 0x3f, 0x39) ||
	    !put_bits(&rx_macro, "RX RX0 DSM control: clock on", 0x440, 0x01, 0x01) ||
	    /* 48 kHz, clock on, muted until EAR PA is up (vendor sets 0x34, then unmute event) */
	    !put_bits(&rx_macro, "RX RX0 path CTL: 48 kHz, clock on, muted", 0x400, 0x3f, 0x34) &&
	    !put(&rx_macro, "RX RX0 digital volume: 0 dB", 0x414, 0x00, 0x00)) {
		return false;
	}
	return true;
}

/* WCD937x cdc-vdd-buck = PM6150 L15A (RPMh VRM "ldoa15", 1.8 V): the vendor DAPM VDD_BUCK supply,
 * enabled on demand for the headphone/EAR Class-H output path (wcd937x_codec_enable_vdd_buck()).
 * The boot chain leaves it off; without it the codec's digital side answers but the EAR analog
 * output cannot run. */
static uint32_t rx_vdd_buck_addr;
static bool rx_vdd_buck_voted, rx_vdd_buck_looked;
static vm_offset_t rx_rpmh_rsc;

static bool
rx_vdd_buck_on(void)
{
	const struct cmd_db_header *db;
	uint32_t addresses[3], values[3], at = 1800;
	const char *problem;
	bool done;

	if (rx_vdd_buck_voted) {
		return true;
	}
	if (!rx_vdd_buck_looked) {
		rx_vdd_buck_looked = true;
		if (darwin_board()->rpmh.cmd_db == 0 || darwin_board()->rpmh.cmd_db_size == 0) {
			say("mic: L15A: the board has no rpmh cmd_db address/size\n");
			return false;
		}
		db = (const struct cmd_db_header *)ml_io_map_unmappable(darwin_board()->rpmh.cmd_db,
		    darwin_board()->rpmh.cmd_db_size, VM_WIMG_WCOMB);
		rx_vdd_buck_addr = darwin_cmd_db_address(db, darwin_board()->rpmh.cmd_db_size, "ldoa15");
		if (rx_vdd_buck_addr == 0 || ((rx_vdd_buck_addr >> 16) & 7) != CMD_DB_VRM) {
			say("mic: L15A: RPMh has no VRM resource ldoa15 (%#x)\n", rx_vdd_buck_addr);
			return false;
		}
	}
	if (rx_rpmh_rsc == 0) {
		if (darwin_board()->rpmh.rsc == 0 || darwin_board()->rpmh.tcs_offset == 0) {
			say("mic: L15A: the board has no rpmh rsc/tcs_offset\n");
			return false;
		}
		rx_rpmh_rsc = ml_io_map(darwin_board()->rpmh.rsc, 0x10000);
		if (rx_rpmh_rsc == 0) {
			return false;
		}
	}
	addresses[0] = rx_vdd_buck_addr + 0x0; values[0] = at;
	addresses[1] = rx_vdd_buck_addr + 0x8; values[1] = 7;      /* VRM_MODE: HPM */
	addresses[2] = rx_vdd_buck_addr + 0x4; values[2] = 1;      /* VRM_ENABLE */
	problem = darwin_rpmh_send_shared(rx_rpmh_rsc, darwin_board()->rpmh.tcs_offset, addresses, values, 3, false);
	done = problem == NULL;
	rx_vdd_buck_voted = done || (problem != NULL && strcmp(problem, RPMH_SAYS_NO_ANSWER) == 0);
	say("mic: L15A (ldoa15, WCD937x cdc-vdd-buck) at %#x: 1800 mV, mode HPM: %s\n", rx_vdd_buck_addr,
	    done ? "RPMh done" : problem);
	sleep_us(200);
	return done;
}

static bool
rx_codec_ear_on(void)
{
	/* Vendor regmap defaults for the EAR bias block (some resets leave these at 0). */
	if (!rx_codec_bits(0x30b8, 0xff, 0xa0) || !rx_codec_bits(0x30b9, 0xff, 0xaa)) {
		return false;
	}
	/* Vendor WCD937x wcd937x_codec_ear_dac_event()/wcd937x_codec_enable_ear_pa()
	 * with hph_mode = CLS_H_LOHIFI. */
	if (!rx_codec_bits(WCD_DIGITAL_CDC_DIG_CLK_CTL, 0x08, 0x08) ||
	    !rx_codec_bits(WCD_DIGITAL_CDC_ANA_CLK_CTL, 0x01, 0x01) ||
	    !rx_codec_bits(WCD_ANA_RX_SUPPLIES, 0x01, 0x01) ||
	    !rx_codec_bits(WCD_DIGITAL_CDC_RX0_CTL, 0x40, 0x00) ||
	    !rx_codec_bits(WCD_DIGITAL_CDC_RX1_CTL, 0x40, 0x00) ||
	    !rx_codec_bits(WCD_DIGITAL_CDC_RX2_CTL, 0x40, 0x00) ||
	    !rx_codec_bits(WCD_DIGITAL_CDC_ANA_CLK_CTL, 0x02, 0x02) ||
	    !rx_codec_bits(WCD_DIGITAL_CDC_HPH_GAIN_CTL, 0x04, 0x04) ||
	    !rx_codec_bits(WCD_DIGITAL_CDC_DIG_CLK_CTL, 0x01, 0x01) ||
	    !rx_codec_bits(WCD937X_HPH_NEW_INT_RDAC_HD2_CTL_L, 0x0f, 0x06) ||
	    !rx_codec_bits(WCD_DIGITAL_CDC_COMP_CTL_0, 0x02, 0x02)) {
		return false;
	}
	sleep_ms(5);
	if (!rx_codec_bits(WCD_FLYBACK_EN, 0x04, 0x00)) {
		return false;
	}
	/* wcd_clsh_state_ear(), mode CLS_H_LOHIFI */
	if (!rx_codec_bits(WCD_ANA_RX_SUPPLIES, 0x02, 0x00) ||
	    !rx_codec_bits(WCD_ANA_RX_SUPPLIES, 0x04, 0x04) ||
	    !rx_codec_bits(WCD_FLYBACK_VNEG_CTRL_4, 0xf0, 0x80) ||
	    !rx_codec_bits(WCD_FLYBACK_VNEGDAC_CTRL_2, 0xe0, 0xa0)) {
		return false;
	}
	spin_us(100);
	if (!rx_codec_bits(WCD_CLASSH_MODE_3, 0x02, 0x02) ||
	    !rx_codec_bits(WCD_CLASSH_MODE_2, 0xff, 0x1c) ||
	    !rx_codec_bits(WCD_HPH_NEW_INT_PA_MISC2, 0x20, 0x20) ||
	    !rx_codec_bits(WCD_RX_BIAS_HPH_LOWPOWER, 0xf0, 0xc0) ||
	    !rx_codec_bits(WCD_HPH_PA_CTL1, 0x0e, 0x02)) {
		return false;
	}
	if (!rx_codec_bits(WCD_FLYBACK_VNEG_CTRL_1, 0xe0, 0xe0) ||
	    !rx_codec_bits(WCD_ANA_RX_SUPPLIES, 0x40, 0x40)) {
		return false;
	}
	spin_us(100);
	if (!rx_codec_bits(WCD_FLYBACK_VNEGDAC_CTRL_2, 0xe0, 0xe0)) {
		return false;
	}
	spin_us(500);
	if (!rx_codec_bits(WCD_RX_BIAS_FLYB_BUFF, 0x0f, 0x0a) ||
	    !rx_codec_bits(WCD_RX_BIAS_FLYB_BUFF, 0xf0, 0xa0)) {
		return false;
	}
	spin_us(100);
	if (!rx_codec_bits(WCD_ANA_RX_SUPPLIES, 0x08, 0x08) ||
	    !rx_codec_bits(WCD_ANA_RX_SUPPLIES, 0x80, 0x80)) {
		return false;
	}
	spin_us(500);
	if (!rx_codec_bits(WCD_CLASSH_MODE_3, 0x02, 0x00) ||
	    !rx_codec_bits(WCD_CLASSH_MODE_2, 0xff, 0x3a)) {
		return false;
	}
	spin_us(500);
	if (!rx_codec_bits(WCD_ANA_HPH, 0x0c, 0x04)) {
		return false;
	}
	/* EAR PA PRE_PMU: watchdog HPHL, compander bypass, EAR PGA enable (ANA_EAR bit7). */
	if (!rx_codec_bits(WCD_DIGITAL_PDM_WD_CTL0, 0x07, 0x03) ||
	    !rx_codec_bits(WCD_ANA_EAR_COMPANDER_CTL, 0x80, 0x80) ||
	    !rx_codec_bits(WCD_ANA_EAR, 0x80, 0x80)) {
		return false;
	}
	sleep_ms(6);
	/* EAR PA POST_PMU: BOLERO_MACRO_EVT_RX_MUTE clears PATH_CTL bit 4 */
	if (!put_bits(&rx_macro, "RX RX0 mute off", 0x400, 0x10, 0x00)) {
		return false;
	}
	{
		static const uint16_t regs[] = {
			0x3008, 0x3009, 0x300a, 0x300b, 0x30a4, 0x30a8, 0x30af, 0x30c7,
			0x30b8, 0x30b9, 0x3000, 0x30b6, 0x3098, 0x3099, 0x3138, 0x30bf,
			0x30d1, 0x3132, 0x3133, 0x3134, 0x3137, 0x3145, 0x3146, 0x3147,
			0x3408, 0x3409, 0x340d, 0x340e, 0x340f, 0x3414, 0x344e,
			0x3450, 0x3451, 0x3452, 0x3465, 0x347f, 0x3480, 0x3481, 0x3483,
			0x3484, 0x3495, 0x3496, 0x349e,
		};
		char line[200];
		unsigned at = 0;
		for (unsigned i = 0; i < sizeof(regs) / sizeof(regs[0]); i++) {
			uint8_t v = 0;
			if (!swr_read(codec_device, regs[i], &v)) {
				v = 0xff;
			}
			at += (unsigned)snprintf(line + at, sizeof(line) - at, " %04x=%02x", regs[i], v);
			if (at > 110 || i + 1 == sizeof(regs) / sizeof(regs[0])) {
				say("mic: RX codec state:%s\n", line);
				at = 0;
				line[0] = 0;
			}
		}
	}
	return true;
}

bool
darwin_mic_ready(void)
{
	return codec_device != 0;
}

int
umi_voice_rx_take(void)
{
	int error = 0;

	if (!WCD937X || rx_up) {
		return rx_up ? 0 : ENXIO;
	}
	/* The RX test can be started before the microphone's path (and so this wiring and
	 * the codec's TX SoundWire control device) has been set up: bring the wiring in first. */
	blocks_from_board();
	lck_mtx_lock(&mic_lock);
	broken = false;
	quiet = true;
	if (rx_macro.base == 0) {
		rx_macro.base = ml_io_map(rx_macro.phys, rx_macro.size);
	}
	if (rx_swr.base == 0) {
		rx_swr.base = ml_io_map(rx_swr.phys, rx_swr.size);
	}
	if (lpi.base == 0) {
		lpi.base = ml_io_map(lpi.phys, lpi.size);
	}
	if (!rx_macro_clocks_on() || !rx_pins_on() || rx_swr_rd(0x000) == 0xffffffffu) {
		error = EIO;
		goto failed;
	}
	if (!rx_master_on()) {
		error = EIO;
		goto failed;
	}
	sleep_ms(5);
	if ((rx_codec_device = rx_codec_wait()) == 0) {
		error = ENODEV;
		goto failed;
	}
	rx_swr_write(0xf, SWRS_SCP_INT_STATUS_MASK_1, 0x04, 0xf);
	sleep_ms(10);
	if (!rx_datapath_on()) {
		error = EIO;
		goto failed;
	}
	if (!rx_vdd_buck_on() || !rx_macro_ear_path_on() || !rx_codec_ear_on()) {
		error = EIO;
		goto failed;
	}
	if (!rx_afe_on()) {
		error = EIO;
		goto failed;
	}
	{
		uint8_t v = 0;
		const struct { uint16_t reg; const char *name; } regs[] = {
			{ WCD_ANA_RX_SUPPLIES, "ANA_RX_SUPPLIES" }, { WCD_ANA_EAR, "ANA_EAR" },
			{ WCD_ANA_EAR_COMPANDER_CTL, "ANA_EAR_COMPANDER" }, { WCD_CLASSH_MODE_2, "CLSH_MODE2" },
			{ WCD_CLASSH_MODE_3, "CLSH_MODE3" }, { WCD_DIGITAL_CDC_RX0_CTL, "CDC_RX0_CTL" },
			{ WCD_DIGITAL_CDC_ANA_CLK_CTL, "CDC_ANA_CLK" }, { WCD_DIGITAL_CDC_DIG_CLK_CTL, "CDC_DIG_CLK" },
			{ WCD_DIGITAL_CDC_EAR_PATH_CTL, "EAR_PATH_CTL" }, { WCD_DIGITAL_CDC_HPH_GAIN_CTL, "HPH_GAIN" },
			{ 0x30e9, "EAR_EAR_EN_REG" }, { 0x30ea, "EAR_EAR_PA_CON" }, { 0x30eb, "EAR_EAR_SP_CON" },
			{ 0x30ec, "EAR_EAR_DAC_CON" }, { 0x30ed, "EAR_EAR_CNP_FSM_CON" }, { 0x30ee, "EAR_TEST_CTL" },
			{ 0x31b7, "EAR_INT_CHOPPER" }, { 0x31b8, "EAR_INT_CNP_VCM1" }, { 0x31b9, "EAR_INT_CNP_VCM2" },
			{ 0x31ba, "EAR_INT_DYNAMIC_BIAS" }, { 0x30ef, "EAR_STATUS_1" }, { 0x30f0, "EAR_STATUS_2" },
			{ 0x30c9, "HPH_L_STATUS" }, { 0x30e2, "HPH_SURGE_EN" },
			{ WCD_ANA_HPH, "ANA_HPH" }, { WCD_RX_BIAS_HPH_LOWPOWER, "HPH_LOWPOWER" },
			{ WCD_HPH_PA_CTL1, "HPH_PA_CTL1" }, { WCD_HPH_NEW_INT_PA_MISC2, "HPH_PA_MISC2" },
			{ WCD_FLYBACK_VNEG_CTRL_1, "FLYBACK_VNEG1" }, { WCD_FLYBACK_VNEG_CTRL_4, "FLYBACK_VNEG4" },
			{ WCD_FLYBACK_VNEGDAC_CTRL_2, "FLYBACK_VNEGDAC2" },
		};
		for (unsigned i = 0; i < sizeof(regs) / sizeof(regs[0]); i++) {
			v = 0;
			if (swr_read(codec_device, regs[i].reg, &v)) {
				say("mic: RX reg %#x %s = %#x\n", regs[i].reg, regs[i].name, v);
			}
		}
		say("mic: RX macro regs: PATH_CTL %#x CFG0 %#x CFG1 %#x CFG2 %#x CFG3 %#x CLSH_CRC %#x CLSH_MODE %#x\n",
		    rd(rx_macro.base + 0x400), rd(rx_macro.base + 0x404), rd(rx_macro.base + 0x408),
		    rd(rx_macro.base + 0x40c), rd(rx_macro.base + 0x410), rd(rx_macro.base + 0x200),
		    rd(rx_macro.base + 0x20c));
	}
	rx_up = true;
	say("voice-audio: receiver path up: RX macro -> RX_CDC_DMA_RX_0 -> WCD937x EAR\n");
	lck_mtx_unlock(&mic_lock);
	return 0;
failed:
	/* give back anything that was brought up before the failure (the RX clocks, pins and bus) */
	{
		uint16_t stop[2] = { 0xb030, 0 };

		(void)command("the port 0xb030, stopped", APR_SVC_AFE, AFE_PORT_CMD_DEVICE_STOP, stop, sizeof(stop), 0, NULL);
	}
	rx_master_off();
	rx_macro_clocks_off();
	rx_pins_off();
	say("voice-audio: receiver path FAILED: %s\n", last_write);
	lck_mtx_unlock(&mic_lock);
	return error;
}

int
umi_voice_rx_set_volume(uint32_t percent)
{
	int db, error = 0;
	uint8_t raw;

	if (!WCD937X || !rx_up) {
		return ENXIO;
	}
	if (percent > 100) {
		percent = 100;
	}
	/* The RX0 digital volume is a signed dB byte: 0 = 0 dB, 0xac = -84 dB. 48 dB across Darwin's 0..100 %. */
	db = percent == 0 ? -84 : -(int)((100 - percent) * 48 / 100);
	raw = (uint8_t)(int8_t)db;
	lck_mtx_lock(&mic_lock);
	broken = false;
	quiet = true;
	if (!put_bits(&rx_macro, "RX RX0 digital volume", 0x414, 0xff, raw) ||
	    !put_bits(&rx_macro, "RX RX0 mix digital volume", 0x420, 0xff, raw)) {
		error = EIO;
	}
	lck_mtx_unlock(&mic_lock);
	say("voice-audio: RX0 digital volume %d dB (0x%02x, percent %u) rc=%d\n", db, raw, percent, error);
	return error;
}

int
umi_voice_rx_release(void)
{
	if (!rx_up) {
		return 0;
	}
	lck_mtx_lock(&mic_lock);
	broken = false;
	{
		uint16_t stop[2] = { 0xb030, 0 };
		(void)command("the port 0xb030, stopped", APR_SVC_AFE, AFE_PORT_CMD_DEVICE_STOP, stop, sizeof(stop), 0, NULL);
	}
	{
		uint8_t v = 0;
		if (swr_read(codec_device, 0x346e, &v)) say("mic: codec intr status0 %#x\n", v);
		if (swr_read(codec_device, 0x346f, &v)) say("mic: codec intr status1 %#x\n", v);
		if (swr_read(codec_device, 0x3470, &v)) say("mic: codec intr status2 %#x\n", v);
		if (swr_read(codec_device, 0x3465, &v)) say("mic: codec PDM_WD_CTL0 %#x\n", v);
		if (swr_read(codec_device, 0x340e, &v)) say("mic: codec RX1_CTL %#x\n", v);
		if (swr_read(codec_device, 0x3450, &v)) say("mic: codec EAR_PATH_CTL %#x\n", v);
	}
	(void)rx_codec_bits(WCD_ANA_EAR, 0x80, 0x00);
	(void)rx_codec_bits(WCD_DIGITAL_PDM_WD_CTL0, 0x07, 0x00);
	(void)rx_codec_bits(WCD_DIGITAL_CDC_EAR_PATH_CTL, 0x00, 0x00);
	rx_master_off();
	rx_macro_clocks_off();
	rx_pins_off();
	rx_up = false;
	say("voice-audio: receiver path off\n");
	lck_mtx_unlock(&mic_lock);
	return 0;
}

int
umi_voice_rx_available(void)
{
	/* The WCD937x EAR path is opt-in (voice_rx=1) while it is still silent; by default
	 * the call receiver stays on the TFA9874 speaker path (UVA_RX_PORT 0x1000). */
	int enable = 0;

	PE_parse_boot_argn("voice_rx", &enable, sizeof(enable));
	return enable && WCD937X ? 1 : 0;
}

/* ---- the call's microphone (umi_voice_route.h) ---------------------------------------------------------- */
int
umi_voice_mic_take(void)
{
	int error = 0;

	if (!running || level != 4) {
		return ENXIO;
	}
	__atomic_store_n(&voice_claimed, true, __ATOMIC_RELEASE);
	lck_mtx_lock(&mic_lock);
	broken = false;
	quiet = true;
	if (!path_up()) {
		error = EIO;
	} else {
		sleep_ms(200);
		if (!dec1_unmute()) {
			error = EIO;
		} else {
			sleep_ms(100);
			if (!dec1_settled()) {
				error = EIO;
			}
		}
	}
	say("mic: the call's microphone (port 0xb037, no stream of ours): %s; last: %s\n",
	    error ? "FAILED" : "up", last_write);
	lck_mtx_unlock(&mic_lock);
	return error;
}

int
umi_voice_mic_release(void)
{
	if (!__atomic_load_n(&voice_claimed, __ATOMIC_ACQUIRE)) {
		return 0;
	}
	lck_mtx_lock(&mic_lock);
	undo();
	broken = false;
	say("mic: the call's microphone, given back\n");
	lck_mtx_unlock(&mic_lock);
	__atomic_store_n(&voice_claimed, false, __ATOMIC_RELEASE);
	return 0;
}

void
darwin_mic_dsp_up(void)
{
	thread_t thread;

	if (!PE_parse_boot_argn("mic", &level, sizeof(level)) || level == 0) {
		return;
	}
	if (!darwin_board_has(DARWIN_HAS_MIC_WCD938X) && !darwin_board_has(DARWIN_HAS_MIC_WCD937X)) {
		/* the codec, its pins and its SoundWire wiring below are one phone's */
		say("mic: disabled: this board's board.dts lists no \"mic-wcd938x\" or \"mic-wcd937x\"\n");
		level = 0;
		return;
	}
	if (darwin_board()->pins.tlmm == 0 || darwin_board()->lpass.tx_macro == 0) {
		say("mic: disabled: the SoC file does not say where the pins and the audio subsystem's blocks are (pins { }, lpass { })\n");
		level = 0;
		return;
	}
	if (!darwin_board()->mic.wired) {
		say("mic: disabled: the board file does not say which pin the codec's reset is on (mic { })\n");
		level = 0;
		return;
	}
	blocks_from_board();
	level = level > 4 ? 4 : level;
	PE_parse_boot_argn("mic_secs", &mic_secs, sizeof(mic_secs));
	PE_parse_boot_argn("mic_input", &smic_input, sizeof(smic_input));
	PE_parse_boot_argn("mic_adc", &adc_on, sizeof(adc_on));
	PE_parse_boot_argn("mic_adcsel", &adc_sel, sizeof(adc_sel));
	PE_parse_boot_argn("mic_gain", &mic_gain, sizeof(mic_gain));
	adc_sel = adc_sel > 3 ? 0 : adc_sel;
	ring_channels = mic_channels_now();
	PE_parse_boot_argn("mic_main", &main_timing, sizeof(main_timing));
	PE_parse_boot_argn("mic_test", &test_bits, sizeof(test_bits));
	PE_parse_boot_argn("mic_tap", &tap, sizeof(tap));
	mic_secs = mic_secs < 1 ? 1 : mic_secs > 600 ? 600 : mic_secs;
	running = true;
	if (kernel_thread_start(mic_thread, NULL, &thread) != KERN_SUCCESS) {
		running = false;
		return;
	}
	thread_deallocate(thread);
}

void
darwin_mic_dsp_down(void)
{
	stopping = true;
	if (running) {
		lck_mtx_lock(&mic_lock);
		undo();
		lck_mtx_unlock(&mic_lock);
	}
}
