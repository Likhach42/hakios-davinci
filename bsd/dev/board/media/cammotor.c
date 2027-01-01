/*
 * The pop-up front camera's stepper motor (TI DRV8846, "ti,drv8846") and its RGB light ring on the
 * Xiaomi Mi 9T (davinci, SM7150). Nothing here is done from hardirq: every entry point sleeps and
 * serializes on one mutex, and callers call from a kernel thread.
 *
 * Sources checked in Xiaomi's downstream tree (branch davinci-p-oss, commit c2180054 of
 * /root/work/xiaomi-kernel-davinci; drivers read from its git HEAD):
 *
 *   arch/arm64/boot/dts/qcom/davinci-sdmmagpie.dtsi (Front motor, &pm6150l_pwm, &pm6150l_lpg, lpg2/lpg3)
 *   arch/arm64/boot/dts/qcom/davinci-sdmmagpie-pinctrl.dtsi (motor_gpio_default, motor_gpio_fault, pwm_out_gpio10)
 *   arch/arm64/boot/dts/qcom/pm6150l.dtsi (node tree, USIDs, LPG/PWM/tri-led/gpio bases and channel ids)
 *   drivers/misc/drv8846.c, include/uapi/misc/drv8846.h (the motor's driver)
 *   drivers/pwm/pwm-qti-lpg.c (LPG/PWM registers, clock-divider search, duty value, enable/sync sequence)
 *   drivers/leds/leds-qti-tri-led.c (tri-led enable bits and direct PWM "PWM_OUTPUT_FIXED" brightness)
 *   drivers/pinctrl/qcom/pinctrl-spmi-gpio.c, include/dt-bindings/pinctrl/qcom,pmic-gpio.h (PMIC GPIO mux)
 *
 * Where each block is on SPMI (NOT all on one USID -- PM6150L spans USID 4 and USID 5 in pm6150l.dtsi):
 *   qcom,pm6150l@4 (USID 4): pm6150l_gpios at reg <0xc000 0xc00> ("qcom,spmi-gpio"). GPIO 7 is disallowed
 *       ("qcom,gpios-disallowed = <7>"), GPIO n has its registers at 0xc000 + (n-1)*0x100 (and the
 *       interrupt list names periph 0xc9 "pm6150l_gpio10"). PMIC GPIO 10 ("MOTOR_STEP_CLK" in mainline
 *       sm7150-xiaomi-davinci.dtsi's pm6150l_gpios gpio-line-names) is USID 4, peripheral 0xc9 -> id 0x4c9.
 *       pwm_out_gpio10_default sits inside &pm6150l_gpios (pins = "gpio10", function = "func1",
 *       bias-disable, power-source = <1>, output-low, qcom,drive-strength = <3>, drive-push-pull).
 *       "func1" is PMIC_GPIO_FUNC_INDEX_FUNC1 = 2 in pmic_gpio_functions[] ("normal"=0, "paired"=1,
 *       "func1"=2), NOT a SoC TLMM function: SoC TLMM GPIO 10 is never touched here.
 *   qcom,pm6150l@5 (USID 5): the three blocks below are children of qcom,pm6150l@5 (verified by brace
 *       nesting of pm6150l.dtsi; flash_led@d300 on USID 5 is board.dts's flash = <0x5d3>):
 *     - pm6150l_pwm ("qcom,pwm-lpg"): reg = <0xbc00 0x200>, 2 channels. pwm-qti-lpg.c's
 *       qpnp_lpg_parse_dt() gives channel i reg_base = base + i * REG_SIZE_PER_LPG (0x100), and
 *       pwm_dev_to_qpnp_lpg() indexes lpgs[pwm->hwpwm]. STEP's pwms = <&pm6150l_pwm 1 1000000> asks for
 *       hwpwm 1 -> reg_base 0xbc00 + 0x100 = 0xbd00 -> USID 5, periph 0xbd -> id 0x5bd (byte offsets
 *       0x40..0x47 inside that peripheral, so SPMI addresses 0xbd40..0xbd47).
 *     - pm6150l_lpg ("qcom,pwm-lpg"): reg = <0xb100 0x300>, <0xb000 0x100> (LUT at 0xb000 is not used:
 *       direct PWM mode drives PWM_VALUE registers). Channels are 0x100 apart: channel index 0 = LPG1
 *       0xb100 (id 0x5b1), index 1 = LPG2 0xb200 (id 0x5b2), index 2 = LPG3 0xb300 (id 0x5b3). From
 *       pm6150l_rgb_led's children: red has pwms index 0 / led-sources <0> -> LPG1 (0xb1), green index 1
 *       / led-sources <1> -> LPG2 (0xb2), blue index 2 / led-sources <2> -> LPG3 (0xb3).
 *     - pm6150l_rgb_led ("qcom,tri-led"): reg = <0xd000 0x100> -> USID 5, periph 0xd0 -> id 0x5d0.
 *
 * DRV8846 facts from drivers/misc/drv8846.c and drv8846.h:
 *   - UP = 1, DOWN = 0 (drv8846.h). Direction pin: UP -> gpio_dir = 0 (LOW), DOWN -> gpio_dir = 1 (HIGH)
 *     (drv8846.c lines 199 and 266). Header comment on DELTAMS ("Move back add delta ms to guarantee go
 *     home success"): going DOWN (0) is retracting / going home, i.e. open() raises with dir=UP (DIR=0)
 *     and close() retracts with dir=DOWN (DIR=1).
 *   - step-mode = 2 (motor,step-mode = <2>): gpio_mode0 = (step_mode & 0x01) = 0 (LOW), gpio_mode1 =
 *     (step_mode & 0x02) = 2, which gpio_direction_output() drives HIGH (drv8846.c lines 390, 397).
 *     So M0 (TLMM GPIO 91) = 0, M1 (TLMM GPIO 66) = 1. (Mainline gpio-line-names agree with dtsi:
 *     GPIO 43 MOTOR_FAULT, GPIO 55 MOTOR_DIR, GPIO 66 MOTOR_M1, GPIO 88 MOTOR_SLEEP, GPIO 90 MOTOR_EN,
 *     GPIO 91 MOTOR_M0.)
 *   - Timing (hrtimer state machine in pwm_hrtimer_handler, lines 140-186, started by drv8846_move):
 *       SPEEDUP:   period = rampup-pwm-period-ns   = 625000 ns (DTS), duty = period >> 1 (312500 ns),
 *                  for rampup-duration-ms          = 50 ms. DIR and SLEEP=1 are set first.
 *       FULLSTEAM: period = high-pwm-period-ns     = 52083 ns (DTS), duty = 52083 >> 1 = 26041 ns,
 *                  for high-duration-ms            = 720 ms from DTS (700 default), PLUS DELTAMS = 5 ms
 *                  when direction == DOWN (so DOWN = 725 ms, UP = 720 ms).
 *       SLOWDOWN:  period = rampdown-pwm-period-ns = 625000 ns, duty = period >> 1, for 50 ms.
 *       STILL:     duty_ns = 0 -> __drv8846_config_pwm applies enabled=false and sets gpio_sleep = 0
 *                  (lines 119-126). Up total PWM = 50+720+50 = 820 ms; down = 50+725+50 = 825 ms.
 *     The downstream driver holds each of the three periods for its whole phase (it does not step the
 *     frequency inside a phase); here each phase is timed in bounded 10 ms slices solely to re-check
 *     FAULT between slices, summing to exactly the driver's durations. pwm_apply_state() with
 *     output_type = PWM_OUTPUT_FIXED and output_pattern = NULL uses PWM_VALUE (src_sel = PWM_VALUE = 1),
 *     never LUT.
 *   - pwren (TLMM GPIO 90, MOTOR_EN) and sleep (TLMM GPIO 88): drv8846_gpio_config() (lines 385-419)
 *     requests M0, M1, DIR, SLEEP, PWREN and sets SLEEP=0, DIR=0, PWREN=1 at probe; suspend() sets
 *     PWREN=0 (line 644), resume() PWREN=1 (line 651). During moves SLEEP is pulsed high at start and
 *     low at end; PWREN stays 1 in between (so motor coil current is off whenever SLEEP=0, independent
 *     of PWREN). At boot here we reset PWREN (EN) = 0, SLEEP = 0 and PWM off so a module left mid-travel
 *     cannot be stepped or hold current at kernel start (both H-bridge outputs Hi-Z and motor supply
 *     disabled). Each move runs: EN high -> 5 ms settle -> M0/M1/DIR -> SLEEP high -> 2 ms settle ->
 *     STEP phases -> STEP PWM off -> SLEEP low -> 1 ms -> EN low (idle completely de-energized).
 *   - fault GPIO 43: "motor,gpio-fault" pinctrl motor_gpio_fault is pins = "gpio43", function = "gpio",
 *     bias-pull-up, drive-strength = <2> (davinci-sdmmagpie-pinctrl.dtsi lines 249-260). drv8846.c never
 *     requests it. DRV8846 nFAULT is open-drain active-low with pull-up: normal reads high, fault pulls
 *     low. It is configured here as an input with pull-up and read before and during every phase;
 *     low stops the move immediately (PWM off, SLEEP low, EN low) and returns -1. The cammotor_fault
 *     boot-arg (0 disables fault polling) allows disabling the check if bring-up shows otherwise.
 *   - TLMM tiles (SM7150 has three): GPIO 55 (DIR) is WEST (pinctrl-sdmmagpie.c PINGROUP(55, WEST,...)),
 *     GPIOs 43, 66, 88, 90, 91 are NORTH. Registers are tile base + 0x1000*pin, using board->pins.tlmm,
 *     tlmm_south, tlmm_west (soc.dtsi: north 0x3900000, south 0x3d00000, west 0x3500000).
 *
 * LPG/PWM registers (offsets inside the channel peripheral, pwm-qti-lpg.c lines 31-93), channel base
 * 0x100 stride (REG_SIZE_PER_LPG 0x100), plain regmap writes without SEC_ACCESS unlock:
 *   0x05 REG_LPG_PERPH_SUBTYPE: 0x0b = SUBTYPE_PWM chooses 6/9-bit size mask/shift 0x04/bit 2; anything
 *       else (e.g. LPG 0x02) uses mask 0x10, shift 4. Clock select bits [1:0] (mask 0x03).
 *   0x40 REG_LPG_PATTERN_CONFIG: untouched (ramp generator bit in 0x46 is kept 0 in PWM_VALUE mode).
 *   0x41 REG_LPG_PWM_SIZE_CLK: masked write mask = (sub==0x0b ? 0x04 : 0x10) | 0x03, value =
 *       (size_idx << (sub==0x0b ? 2 : 4)) | clk_idx_reg, where pwm_size 6 -> size_idx 0, 9 -> 1; clock
 *       table {1024, 32768, 19200000} Hz has index i, and pwm_clk_idx written to bits [1:0] is i + 1
 *       (pwm-qti-lpg.c line 371: "pwm_clk_idx is 1 bit lower than the register value"), so 19.2 MHz -> 3.
 *   0x42 REG_LPG_PWM_FREQ_PREDIV_CLK: mask 0x67 (bits [6:5] prediv + bits [2:0] exponent), value =
 *       (prediv_idx << 5) | clk_exp; prediv table {1, 3, 5, 6} -> prediv_idx 0,1,2,3; exponent 0..7.
 *   0x43 REG_LPG_PWM_TYPE_CONFIG: bit 5 (0x20) LPG_PWM_EN_GLITCH_REMOVAL_MASK -- set on enable, cleared
 *       on disable (qpnp_lpg_pwm_enable/disable).
 *   0x44 REG_LPG_PWM_VALUE_LSB (0x44), 0x45 REG_LPG_PWM_VALUE_MSB (bit 0 only, mask 0x01):
 *       pwm_value = min((duty_ns << pwm_size) / period_ns, 2^pwm_size - 1), LSB written full byte,
 *       MSB masked to bit 0 (qpnp_lpg_set_pwm_config).
 *   0x47 REG_LPG_PWM_SYNC: written 0x01 (LPG_PWM_VALUE_SYNC) after PWM_VALUE changes and before enable.
 *       A strobe, not a state register: written without read-back comparison.
 *   0x46 REG_LPG_ENABLE_CONTROL: mask 0x86 = LPG_EN_LPG_OUT_BIT (0x80) | LPG_PWM_SRC_SELECT_MASK (0x04)
 *       | LPG_EN_RAMP_GEN_MASK (0x02). In direct PWM mode src_sel = PWM_VALUE = 1 (enum lpg_src:
 *       LUT_PATTERN = 0, PWM_VALUE = 1), ramp gen = 0: enabled value = 0x84, disabled = 0x04.
 *
 * Clock/divider math (formula as in __qpnp_lpg_calc_pwm_period lines 645-723):
 *   period_ns = (2^pwm_size) * (2^clk_exp) * prediv * 1e9 / clk_freq_hz
 *   The driver searches pwm_size in {6, 9}, clk_freq_hz in {1024, 32768, 19200000} (from 19.2 MHz down to
 *   1024 Hz) and prediv in {1, 3, 5, 6} for the smallest | (period_ns >> pwm_size) - clk_period_ns |, where
 *   clk_period_ns = prediv * 2^exp * floor(1e9 / clk_freq_hz) (integer division: 52 ns for 19.2 MHz),
 *   comparing sizes by min_clk_delta_ns << pwm_size (min_clk_delta_ns is shared across n in the driver
 *   and kept so here too), then upgrades 6-bit to 9-bit reducing clk_exp by 3 while period is unchanged.
 *   Exact results (computed by the identical algorithm and verified by a host C test):
 *     625000 ns (ramp, 1600 Hz asked): size 9, prediv 3 (idx 1), exp 3, clk 19.2 MHz (sel 3):
 *         0x41 = 0x07 (PWM sub 0x0b) or 0x13 (LPG sub), 0x42 = 0x23, pwm_value = 256 -> 0x44=0x00 0x45=0x01.
 *         Real hardware period = 512 * 3 * 8 / 19.2 MHz = 640000 ns (1562.5 Hz) -- what Android emits.
 *     52083 ns (high, 19200 Hz asked): size 9, prediv 1 (idx 0), exp 1, clk 19.2 MHz (sel 3):
 *         0x41 = 0x07 or 0x13, 0x42 = 0x01, pwm_value = (26041 << 9)/52083 = 255 -> 0x44=0xff 0x45=0x00.
 *         Real hardware period = 512 * 1 * 2 / 19.2 MHz = 53333.3 ns (18750 Hz, 18.75 kHz) -- what
 *         Android's own driver produces on this chip.
 *     1000000 ns (RGB LED period from pwms): size 9, prediv 5 (idx 2), exp 3, clk 19.2 MHz:
 *         0x41 = 0x13 (LPG sub; 0x07 if 0x0b), 0x42 = 0x43. Real period 1066666.7 ns (937.5 Hz).
 *
 * RGB ring direct PWM (no LUT, no breathing, LED2H0L12 PBS block is subtype 0x03 only and untouched):
 *   leds-qti-tri-led.c __tri_led_config_pwm() uses PWM_OUTPUT_FIXED when not breathing (src_sel =
 *   PWM_VALUE) and duty_ns = period_ns * brightness / 255. __tri_led_set() enables TRILED_REG_EN_CTL
 *   (0x46 at periph 0xd0, id 0x5d0) with TRILED_EN_CTL_MASK = GENMASK(7,5) (0xe0) and bit
 *   (7 - led->id) = (7 - led-sources): red (led-sources 0) -> 0x80, green (1) -> 0x40, blue (2) -> 0x20
 *   (leds-qti-tri-led.c lines 165-219). So LPG1 (0x5b1) pairs with tri-led bit 0x80 (red), LPG2 (0x5b2)
 *   with 0x40 (green), LPG3 (0x5b3) with 0x20 (blue). duty_ns is scaled by cammotor_led_max percent
 *   (default 20%, hard clamp 1..50%, never 100%) of 0xRRGGBB channel brightness so a full channel byte
 *   lights at at most 20% duty by default (leds-qti-tri-led.c has no current limit of its own here).
 *
 * SPMI discipline and failure handling: like board/torch.c, transfers go one at a time under
 *   darwin_spmi_lock()/darwin_spmi_unlock() taken ONLY around a single transfer (never across sleep_ms),
 *   dropped transfers retried up to 3 times. Every peripheral's arbiter channel is found for its exact
 *   id (USID<<8 | periph) and must be owned by our EE (`ours') to write; its write channel is mapped with
 *   darwin_spmi_map_write() and the channel's table entry is re-checked to still hold the same id before
 *   every write. A single write gate accepts ONLY the exact registers listed above of the exact six
 *   peripherals (LPG/PWM 0x41..0x47 on 0x5bd/0x5b1/0x5b2/0x5b3, tri-led 0x46 on 0x5d0, PMIC GPIO 10
 *   0x40..0x46 on 0x4c9) -- nothing else of PM6150L, no regulators, no flash 0x5d3, no LUT. Every normal
 *   write is read back and compared on its mask (except sync 0x47). Any failed write or readback forces
 *   motor power off (TLMM EN low and SLEEP low immediately over MMIO, STEP PWM 0x46 output-enable cleared
 *   best-effort over SPMI without pre-read, never recursing) and latches broken for the run: further
 *   motor moves return -1 and non-zero LED requests are refused. Fault (GPIO 43 low) is not an SPMI error:
 *   it stops and de-energizes the motor and fails that move, without latching broken.
 *
 * Boot-args (all read once at init, defaults as stated; one sentence per entry for tools/bootargs.py):
 *   cammotor=N                 Level of the driver: 0 fully off, 1 default ready without boot motion, 2 also one delayed self-test.
 *   cammotor=0                 Driver fully off: no pin or PMIC register is touched and open() returns -1.
 *   cammotor=1                 Default level: initialized and ready with safe idle EN=0, SLEEP=0, STEP PWM off and no motion at boot.
 *   cammotor_led_max=P         Maximum duty percent per RGB channel at brightness byte 255 (default 20, clamped to 1..50).
 *   cammotor_up_ms=MS          High-speed phase duration for UP in ms (default 720, clamped to 50..1100, DOWN adds 5 ms of DELTAMS).
 *   cammotor_ramp_ms=MS        Rampup and rampdown duration in ms (default 50, clamped to 5..100, keeping whole PWM cycle under 1305 ms).
 *   cammotor_step_mode=M       Microstep mode bits M0/M1 as in drv8846 (default 2, clamped to 0..3, which sets M0=0 and M1=1).
 *   cammotor_hi_period_ns=NS   High-phase requested STEP PWM period in ns (default 52083, clamped to 10000..2000000).
 *   cammotor_ramp_period_ns=NS Ramp phase requested STEP PWM period in ns (default 625000, clamped to 10000..2000000).
 *   cammotor_fault=0|1         Fault polling on GPIO 43 (default 1 for active-low nFAULT with pull-up, 0 disables fault polling).
 *
 * /dev/darwin-cammotor (text commands, one per write, newline optional):
 *   up\n / open\n       darwin_cammotor_open()  (raise popup, refcounted; <0 error -> EPERM/EIO)
 *   down\n / close\n    darwin_cammotor_close() (lower/retract popup, refcounted, idempotent)
 *   led RRGGBB\n        LED color hex (0x prefix optional; 0 or led 000000 turns ring off)
 *   rgb R G B\n         RGB as three decimal bytes 0..255 (0x hex accepted), e.g. "rgb 255 0 0"
 *   off\n               LED off (same as led 0; motor untouched)
 *   stop\n              immediate motor emergency stop (PWM off, SLEEP=0, EN=0), refcount reset to 0
 * Reading (once per open, like /dev/darwin-torch) prints one status line with mode, refs, raised,
 * broken, step_ready, fault pin level, pin levels, LED state and PWM channel state.
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <machine/machine_routines.h>
#include <miscfs/devfs/devfs.h>
#include <pexpert/pexpert.h>
#include <sys/conf.h>
#include <sys/errno.h>
#include <sys/board/input.h>
#include <sys/board/cammotor.h>
#include <sys/systm.h>
#include <sys/uio.h>

#include "kernel.h"
#include "board.h"
#include "log.h"

#define CM_DOWN_EXTRA_MS        5u          /* DELTAMS in include/uapi/misc/drv8846.h */
#define CM_PWR_SETTLE_MS        5u          /* EN (pwren) high before SLEEP high */
#define CM_SLEEP_SETTLE_MS      2u          /* SLEEP high before first STEP edge */
#define CM_OFF_SETTLE_MS        1u          /* SLEEP low before EN (pwren) low */
#define CM_PHASE_SLICE_MS       10u         /* fault polled between slices; sum of slices = phase ms */
#define CM_MAX_SLICES           160         /* bounds slice count independently of duration value */
#define CM_LED_PERIOD_NS        1000000u    /* pwms = <&pm6150l_lpg 0 1000000> */
#define CM_MAX_REFS             64u
#define CM_SELFTEST_DELAY_S     18          /* inside the requested 15..20 s */

/* TLMM GPIOs (davinci-sdmmagpie.dtsi ti,drv8846@0; cross-checked with mainline gpio-line-names) */
#define CM_PIN_M0               91u         /* motor,gpio-mode0; step-mode bit 0 */
#define CM_PIN_M1               66u         /* motor,gpio-mode1; step-mode bit 1 */
#define CM_PIN_SLEEP            88u         /* motor,gpio-sleep: 1 active, 0 sleep (outputs Hi-Z) */
#define CM_PIN_DIR              55u         /* motor,gpio-dir: UP -> 0, DOWN -> 1 (drv8846.c line 199) */
#define CM_PIN_EN               90u         /* motor,gpio-pwren (MOTOR_EN): 1 supply on, 0 off */
#define CM_PIN_FAULT            43u         /* motor,gpio-fault pinctrl pin 43: nFAULT, active low */

/* LPG / PWM peripheral registers (drivers/pwm/pwm-qti-lpg.c) */
#define LPG_REG_TYPE            0x04
#define LPG_REG_SUBTYPE         0x05
#define LPG_REG_SIZE_CLK        0x41
#define LPG_REG_PREDIV_CLK      0x42
#define LPG_REG_TYPE_CFG        0x43
#define LPG_REG_PWM_LSB         0x44
#define LPG_REG_PWM_MSB         0x45
#define LPG_REG_ENABLE          0x46
#define LPG_REG_SYNC            0x47

#define LPG_SUBTYPE_PWM         0x0b
#define LPG_GLITCH_REM_BIT      0x20
#define LPG_ENABLE_MASK         0x86        /* LPG_EN_LPG_OUT (0x80) | PWM_SRC_SELECT (0x04) | RAMP_GEN (0x02) */
#define LPG_ENABLE_ON           0x84        /* out enable 1, PWM_VALUE src 1, ramp gen 0 */
#define LPG_ENABLE_OFF          0x04        /* out enable 0, PWM_VALUE src 1, ramp gen 0 */
#define LPG_SYNC_VALUE          0x01

/* tri-led registers (drivers/leds/leds-qti-tri-led.c) */
#define TRI_REG_TYPE            0x04
#define TRI_REG_SUBTYPE         0x05
#define TRI_REG_EN              0x46
#define TRI_EN_MASK             0xe0        /* GENMASK(7, 5) */
#define TRI_BIT_RED             0x80        /* 1 << (7 - led_sources 0) */
#define TRI_BIT_GREEN           0x40        /* 1 << (7 - led_sources 1) */
#define TRI_BIT_BLUE            0x20        /* 1 << (7 - led_sources 2) */
#define TRI_TYPE_EXPECT         0x19

/* PMIC GPIO registers (drivers/pinctrl/qcom/pinctrl-spmi-gpio.c); PMIC GPIO 10 at 0xc900 (periph 0xc9) */
#define PG_REG_TYPE             0x04
#define PG_REG_SUBTYPE          0x05
#define PG_REG_RT_STS           0x10        /* bit 0: pin level */
#define PG_REG_MODE_CTL         0x40
#define PG_REG_DIG_VIN          0x41
#define PG_REG_DIG_PULL         0x42
#define PG_REG_DIG_IN           0x43
#define PG_REG_OUT_SRC          0x44        /* LV/MV only: [7] out invert, [3:0] function */
#define PG_REG_DIG_OUT          0x45        /* [5:4] buffer type (0 CMOS), [1:0] drive strength */
#define PG_REG_EN               0x46        /* bit 7 master enable */

#define PG_TYPE_GPIO            0x10
#define PG_FUNC1                2u          /* PMIC_GPIO_FUNC_INDEX_FUNC1 ("normal"=0, "paired"=1, "func1"=2) */
#define PG_MODE_DIG_OUT         1u          /* PMIC_GPIO_MODE_DIGITAL_OUTPUT */
#define PG_PULL_DISABLE         5u          /* PMIC_GPIO_PULL_DISABLE (bias-disable) */

#define CM_SPI_TRIES            3           /* transfers asked again on SPMI_SAYS_DROPPED, as in torch.c */

/* SPMI peripheral slots. The first four are LPG/PWM channels (CM_P_STEP..CM_P_BLUE share the LPG code). */
enum {
	CM_P_STEP = 0,
	CM_P_RED = 1,
	CM_P_GREEN = 2,
	CM_P_BLUE = 3,
	CM_P_TRI = 4,
	CM_P_PG10 = 5,
	CM_NP = 6
};

struct cm_periph {
	const char *name;
	uint16_t id;                /* USID << 8 | peripheral byte address, matching SPMI_ID_OF() */
	int channel;                /* arbiter channel index, -1 if not found */
	bool found, ours;           /* found; ours = written by our SPMI EE (only then writable) */
	vm_offset_t write;          /* mapped write channel registers */
	uint8_t type, subtype;
	bool id_regs_ok;            /* type/subtype read cleanly */
};

static struct cm_periph cm_p[CM_NP] = {
	[CM_P_STEP] =  { .name = "STEP PWM ch1 (0xbd00)",      .id = 0x5bd, .channel = -1 },
	[CM_P_RED] =   { .name = "RGB red LPG1 (0xb100)",      .id = 0x5b1, .channel = -1 },
	[CM_P_GREEN] = { .name = "RGB green LPG2 (0xb200)",    .id = 0x5b2, .channel = -1 },
	[CM_P_BLUE] =  { .name = "RGB blue LPG3 (0xb300)",     .id = 0x5b3, .channel = -1 },
	[CM_P_TRI] =   { .name = "tri-led module (0xd000)",    .id = 0x5d0, .channel = -1 },
	[CM_P_PG10] =  { .name = "PMIC GPIO 10 STEP mux",      .id = 0x4c9, .channel = -1 },
};

static struct darwin_spmi cm_arb;
static vm_offset_t cm_tlmm_map[3];          /* [0] north (pins.tlmm), [1] south, [2] west */

#include "mmio.h"
#define DARWIN_TLMM     cm_tlmm_map[0]
#include "tlmm.h"
#include "spmi.h"
#include "time.h"

LCK_GRP_DECLARE(cm_lock_group, "darwin-cammotor");
static LCK_MTX_DECLARE(cm_mutex, &cm_lock_group);

static uint32_t cm_level = 1;               /* boot-arg cammotor (default 1) */
static uint32_t cm_led_max_pct = 20;        /* cammotor_led_max, percent of full duty at byte 255 */
static uint32_t cm_high_ms = 720;           /* cammotor_up_ms */
static uint32_t cm_ramp_ms = 50;            /* cammotor_ramp_ms */
static uint32_t cm_step_mode = 2;           /* cammotor_step_mode */
static uint32_t cm_hi_period_ns = 52083;    /* cammotor_hi_period_ns */
static uint32_t cm_ramp_period_ns = 625000; /* cammotor_ramp_period_ns */
static bool cm_fault_check = true;          /* cammotor_fault (default 1) */

static bool cm_setup_tried, cm_ready, cm_broken, cm_tlmm_ok, cm_step_ready, pg10_ready;
static bool cm_raised;
static uint32_t cm_refs;
static uint32_t cm_led_shown;               /* last rgb set (0 when off) */

/* Direct-PWM bookkeeping per LPG/PWM slot (index 0..3), so redundant writes are skipped and disable is known. */
static bool lpg_valid[4], lpg_on[4];
static uint64_t lpg_period[4];
static uint16_t lpg_pval[4];
static uint8_t lpg_size_bits[4];

static bool cm_setup_locked(void);
static void cm_selftest_thread(void *parameter, wait_result_t result);
static int cm_dev_open(dev_t dev, int flags, int type, struct proc *p);
static int cm_dev_read(dev_t dev, struct uio *uio, int ioflag);
static int cm_dev_write(dev_t dev, struct uio *uio, int ioflag);

static const struct cdevsw cm_cdevsw = {
	.d_open = cm_dev_open, .d_close = cm_dev_open, .d_read = cm_dev_read, .d_write = cm_dev_write,
	.d_ioctl = eno_ioctl, .d_stop = eno_stop, .d_reset = eno_reset, .d_select = eno_select,
	.d_mmap = eno_mmap, .d_strategy = eno_strat, .d_type = 0
};

DARWIN_DEFINE_SAY(ml_get_interrupts_enabled())

static uint64_t
cm_now_ms(void)
{
	uint64_t ns;

	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns / NSEC_PER_MSEC;
}

/* ---- TLMM through the pin's own tile ----------------------------------------------------------------- */

/* Same tile table as camera.c (Linux pinctrl-sm7150.c enum { NORTH = 0, SOUTH = 1, WEST = 2 }). */
static const uint8_t cm_pin_tile[120] = {
	1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
	1, 1, 1, 1, 1, 0, 1, 2, 0, 0, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0,
	2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
	0, 0, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 0, 0, 0, 0, 0, 0, 0, 0, 1, 2,
	2, 2, 2, 2, 2, 0, 0, 0, 2, 0, 0, 2, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 2,
};

static vm_offset_t
cm_tlmm_reg(unsigned pin, unsigned offset)
{
	unsigned tile = pin < 120 ? cm_pin_tile[pin] : 0;
	vm_offset_t base = cm_tlmm_map[tile];

	if (base == 0) {
		base = cm_tlmm_map[0];
	}
	return base + 0x1000UL * pin + offset;
}

static void
cm_pin_output(unsigned pin, bool high, unsigned pull)
{
	wr(cm_tlmm_reg(pin, 4), high ? 2 : 0);      /* level first, then OE, so the pin never glitches */
	wr(cm_tlmm_reg(pin, 0), pull | CFG_FUNCTION(0) | CFG_DRIVE_MA(2) | CFG_OUTPUT);
}

static void
cm_pin_input(unsigned pin, unsigned pull)
{
	wr(cm_tlmm_reg(pin, 4), 0);                 /* output latch low; CFG_OUTPUT stays 0 */
	wr(cm_tlmm_reg(pin, 0), pull | CFG_FUNCTION(0) | CFG_DRIVE_MA(2));
}

static bool
cm_pin_in(unsigned pin)
{
	return (rd(cm_tlmm_reg(pin, 4)) & 1) != 0;
}

static bool
cm_pin_out_level(unsigned pin)
{
	return (rd(cm_tlmm_reg(pin, 4)) & 2) != 0;
}

static bool
cm_fault_active(void)
{
	if (!cm_fault_check || !cm_tlmm_ok) {
		return false;
	}
	return !cm_pin_in(CM_PIN_FAULT);            /* nFAULT open-drain active low under pull-up */
}

static void
cm_log_pins(const char *tag)
{
	uint32_t c_en = rd(cm_tlmm_reg(CM_PIN_EN, 0)), c_sl = rd(cm_tlmm_reg(CM_PIN_SLEEP, 0));
	uint32_t c_di = rd(cm_tlmm_reg(CM_PIN_DIR, 0)), c_m0 = rd(cm_tlmm_reg(CM_PIN_M0, 0));
	uint32_t c_m1 = rd(cm_tlmm_reg(CM_PIN_M1, 0)), c_fa = rd(cm_tlmm_reg(CM_PIN_FAULT, 0));

	say("cammotor: pins %s: EN(90) cfg=%#x out=%u in=%u; SLEEP(88) cfg=%#x out=%u; DIR(55) cfg=%#x out=%u; "
	    "M0(91) cfg=%#x out=%u; M1(66) cfg=%#x out=%u; FAULT(43) cfg=%#x in=%u\n",
	    tag, c_en, cm_pin_out_level(CM_PIN_EN), cm_pin_in(CM_PIN_EN), c_sl, cm_pin_out_level(CM_PIN_SLEEP),
	    c_di, cm_pin_out_level(CM_PIN_DIR), c_m0, cm_pin_out_level(CM_PIN_M0), c_m1, cm_pin_out_level(CM_PIN_M1),
	    c_fa, cm_pin_in(CM_PIN_FAULT));
}

/* ---- SPMI raw transfers (bus locked per transfer only; never held across a delay) --------------------- */

static const char *
cm_spmi_read(const struct cm_periph *p, uint8_t reg, uint8_t *bytes, uint32_t count)
{
	const char *problem = "no channel";

	if (!p->found) {
		return problem;
	}
	for (int tries = 0; tries < CM_SPI_TRIES; tries++) {
		darwin_spmi_lock();
		problem = darwin_spmi_read(darwin_spmi_observer(&cm_arb, (uint32_t)p->channel), reg, bytes, count);
		darwin_spmi_unlock();
		if (problem == NULL || strcmp(problem, SPMI_SAYS_DROPPED) != 0) {
			break;
		}
	}
	return problem;
}

/* Raw write, with no read-back; does not look at cm_broken, so the emergency-off path can use it. */
static const char *
cm_spmi_write_raw(const struct cm_periph *p, uint8_t reg, uint8_t value)
{
	const char *problem = "not ours";

	if (!p->found || !p->ours || p->write == 0) {
		return problem;
	}
	problem = "channel changed hands";
	if (SPMI_ID_OF(darwin_spmi_channel_map(&cm_arb, (uint32_t)p->channel)) != p->id) {
		return problem;
	}
	problem = NULL;
	for (int tries = 0; tries < CM_SPI_TRIES; tries++) {
		darwin_spmi_lock();
		problem = darwin_spmi_write(p->write, reg, value);
		darwin_spmi_unlock();
		if (problem == NULL || strcmp(problem, SPMI_SAYS_DROPPED) != 0) {
			break;
		}
	}
	return problem;
}

/* White list of every writable register of every peripheral this driver may write. */
static bool
cm_writable_reg(int slot, uint8_t reg)
{
	if (slot < 0 || slot >= CM_NP) {
		return false;
	}
	if (slot <= CM_P_BLUE) {
		/* LPG/PWM channel registers only; LUT (0xb0xx), pattern config 0x40 and 0xd0 are never written */
		return reg >= LPG_REG_SIZE_CLK && reg <= LPG_REG_SYNC;
	}
	if (slot == CM_P_TRI) {
		return reg == TRI_REG_EN;
	}
	/* CM_P_PG10: PMIC GPIO 10's own 0x40..0x46 block only */
	return reg >= PG_REG_MODE_CTL && reg <= PG_REG_EN;
}

/* Motor off that never fails and never recurses: MMIO pin cut first, then best-effort SPMI STEP PWM off. */
static void
cm_emergency_off(void)
{
	if (cm_tlmm_ok) {
		cm_pin_output(CM_PIN_SLEEP, false, PULL_UP);
		cm_pin_output(CM_PIN_EN, false, PULL_UP);
		cm_pin_output(CM_PIN_DIR, false, PULL_UP);
	}
	lpg_on[CM_P_STEP] = false;
	(void)cm_spmi_write_raw(&cm_p[CM_P_STEP], LPG_REG_ENABLE, LPG_ENABLE_OFF);
}

static void
cm_fail(const char *why)
{
	if (!cm_broken) {
		say("cammotor: FAILURE (%s): motor forced off (SLEEP=0, EN=0, STEP PWM off) and driver latched broken for this run\n",
		    why);
	}
	cm_broken = true;
	cm_raised = false;
	cm_refs = 0;
	cm_emergency_off();
}

/* One masked write with read-back verification on the mask. The only way normal config changes. */
static bool
cm_put_bits(int slot, uint8_t reg, uint8_t mask, uint8_t value)
{
	struct cm_periph *p;
	uint8_t cur = 0, back = 0, next;
	const char *problem;
	char why[128];

	if (slot < 0 || slot >= CM_NP || !cm_writable_reg(slot, reg) || reg == LPG_REG_SYNC) {
		say("cammotor: internal refusal: write to slot %d reg %#x outside the whitelist\n", slot, reg);
		cm_fail("write to a register outside the white list");
		return false;
	}
	if (cm_broken) {
		return false;
	}
	p = &cm_p[slot];
	if (!p->found || !p->ours || p->write == 0) {
		say("cammotor: %s is not present/writable by us (found %u, ours %u): refusing write\n",
		    p->name, p->found, p->ours);
		cm_fail("peripheral missing or channel owned by another system");
		return false;
	}
	if ((problem = cm_spmi_read(p, reg, &cur, 1)) != NULL) {
		say("cammotor: %s read %#x before write: %s\n", p->name, reg, problem);
		cm_fail("SPMI read failed");
		return false;
	}
	if ((cur & mask) == (value & mask)) {
		return true;
	}
	next = (uint8_t)((cur & ~mask) | (value & mask));
	if ((problem = cm_spmi_write_raw(p, reg, next)) != NULL) {
		say("cammotor: %s reg %#x <- %#x (mask %#x): %s\n", p->name, reg, next, mask, problem);
		cm_fail("SPMI write failed");
		return false;
	}
	if ((problem = cm_spmi_read(p, reg, &back, 1)) != NULL || (back & mask) != (value & mask)) {
		snprintf(why, sizeof(why), "%s reg %#x wrote %#x, read %#x (%s)", p->name, reg, value, back,
		    problem ? problem : "mismatch");
		cm_fail(why);
		return false;
	}
	return true;
}

/* PWM_SYNC (0x47) is a strobe: write 1 and check transfer status, not read-back contents. */
static bool
cm_lpg_sync(int slot)
{
	const char *problem;

	if (slot < 0 || slot > CM_P_BLUE || cm_broken || !cm_writable_reg(slot, LPG_REG_SYNC)) {
		return false;
	}
	if ((problem = cm_spmi_write_raw(&cm_p[slot], LPG_REG_SYNC, LPG_SYNC_VALUE)) != NULL) {
		say("cammotor: %s PWM_SYNC write: %s\n", cm_p[slot].name, problem);
		cm_fail("LPG PWM_SYNC write failed");
		return false;
	}
	return true;
}

/* ---- LPG clock/divider and duty math: exact port of pwm-qti-lpg.c's calc functions -------------------- */

struct cm_lpg_div {
	uint8_t pwm_size;           /* 6 or 9 */
	uint8_t clk_exp;            /* 0..7 */
	uint8_t prediv_idx;         /* index into {1, 3, 5, 6} */
	uint8_t clk_idx_reg;        /* index into {1024, 32768, 19200000} + 1 (register bits [1:0]) */
	uint8_t size_idx;           /* 0 for 6-bit, 1 for 9-bit */
};

static bool
cm_lpg_calc_period(uint64_t period_ns, struct cm_lpg_div *out)
{
	static const int pwm_size[2] = { 6, 9 };
	static const uint32_t clk_freq_hz[3] = { 1024, 32768, 19200000 };
	static const uint32_t clk_prediv[4] = { 1, 3, 5, 6 };
	struct {
		uint32_t clk;
		int prediv_i, exp, size;
		uint64_t best_period_ns;
	} cand[2] = { { 0 } }, best = { 0 };
	uint64_t min_clk_delta_ns = ~0ull, min_pwm_period_delta = ~0ull;

	if (period_ns == 0 || out == NULL) {
		return false;
	}
	/* Exact loop order and shared min_clk_delta_ns of __qpnp_lpg_calc_pwm_period (pwm-qti-lpg.c:645-723). */
	for (int n = 0; n < 2; n++) {
		uint64_t pwm_clk_period_ns = period_ns >> pwm_size[n];

		for (int i = 2; i >= 0; i--) {
			for (int j = 0; j < 4; j++) {
				for (int m = 0; m < 8; m++) {
					uint64_t tmp1 = (uint64_t)(1u << m) * clk_prediv[j];
					uint64_t tmp2 = 1000000000ULL / clk_freq_hz[i];   /* do_div: integer */
					uint64_t clk_period_ns = tmp1 * tmp2;
					uint64_t delta = pwm_clk_period_ns > clk_period_ns ?
						pwm_clk_period_ns - clk_period_ns : clk_period_ns - pwm_clk_period_ns;

					if (delta < min_clk_delta_ns) {
						min_clk_delta_ns = delta;
						cand[n].clk = clk_freq_hz[i];
						cand[n].prediv_i = j;
						cand[n].exp = m;
						cand[n].size = pwm_size[n];
						cand[n].best_period_ns = clk_period_ns;
					}
				}
			}
		}
		cand[n].best_period_ns *= (uint64_t)(1u << pwm_size[n]);
		{
			uint64_t pwm_period_delta = min_clk_delta_ns << pwm_size[n];

			if (pwm_period_delta < min_pwm_period_delta) {
				min_pwm_period_delta = pwm_period_delta;
				best = cand[n];
			}
		}
	}
	/* Larger PWM size gives finer duty resolution at the same period (driver lines 706-717). */
	for (int n = 1; n > 0; n--) {
		int step;

		if (best.size >= pwm_size[n]) {
			break;
		}
		step = pwm_size[n] - best.size;
		if (best.exp >= step) {
			best.size = pwm_size[n];
			best.exp -= step;
		}
	}
	out->pwm_size = (uint8_t)best.size;
	out->size_idx = out->pwm_size == 9 ? 1 : 0;
	out->clk_exp = (uint8_t)best.exp;
	out->prediv_idx = (uint8_t)best.prediv_i;
	out->clk_idx_reg = 0;
	for (int i = 0; i < 3; i++) {
		if (clk_freq_hz[i] == best.clk) {
			out->clk_idx_reg = (uint8_t)(i + 1);      /* driver line 371: reg value = index + 1 */
		}
	}
	return out->clk_idx_reg != 0;
}

static uint16_t
cm_lpg_pwm_value(uint64_t period_ns, uint64_t duty_ns, uint8_t size_bits)
{
	uint64_t v, max_v;

	if (period_ns == 0) {
		return 0;
	}
	if (duty_ns > period_ns) {
		duty_ns = period_ns;
	}
	max_v = (1u << size_bits) - 1;
	v = (duty_ns << size_bits) / period_ns;
	return v > max_v ? (uint16_t)max_v : (uint16_t)v;
}

/*
 * Direct PWM (src_sel = PWM_VALUE, PWM_OUTPUT_FIXED) on slot 0..3. When enabling, sets clock/period,
 * PWM_VALUE, PWM_SYNC, glitch removal on and LPG_ENABLE on in pwm-qti-lpg.c's order; when disabling,
 * clears LPG_EN_LPG_OUT (then glitch removal), leaving PWM_VALUE source selected as the driver does.
 */
static bool
cm_lpg_apply(int s, uint64_t period_ns, uint64_t duty_ns, bool enable, bool force)
{
	struct cm_lpg_div div;
	uint16_t pval;
	bool sub_pwm, period_changed;
	uint8_t size_mask, size_shift, size_val, prediv_val;

	if (s < 0 || s > CM_P_BLUE || cm_broken) {
		return false;
	}
	if (!enable || duty_ns == 0) {
		if (lpg_on[s] || force) {
			if (!cm_put_bits(s, LPG_REG_ENABLE, (uint8_t)(s == CM_P_STEP ? 0x80 : LPG_ENABLE_MASK), (uint8_t)(s == CM_P_STEP ? 0 : LPG_ENABLE_OFF)) ||
			    !cm_put_bits(s, LPG_REG_TYPE_CFG, LPG_GLITCH_REM_BIT, 0)) {
				return false;
			}
		}
		lpg_on[s] = false;
		lpg_pval[s] = 0;
		return true;
	}

	if (!cm_lpg_calc_period(period_ns, &div)) {
		cm_fail("no LPG divider for requested period");
		return false;
	}
	pval = cm_lpg_pwm_value(period_ns, duty_ns, div.pwm_size);
	if (pval == 0) {
		pval = 1;                   /* a non-zero color never rounds all the way to dark */
	}
	period_changed = !lpg_valid[s] || lpg_period[s] != period_ns;
	sub_pwm = cm_p[s].subtype == LPG_SUBTYPE_PWM;
	size_mask = sub_pwm ? (0x04 | 0x03) : (0x10 | 0x03);
	size_shift = sub_pwm ? 2 : 4;
	size_val = (uint8_t)((div.size_idx << size_shift) | div.clk_idx_reg);
	prediv_val = (uint8_t)((div.prediv_idx << 5) | div.clk_exp);

	if (period_changed) {
		if (!cm_put_bits(s, LPG_REG_SIZE_CLK, size_mask, size_val) ||
		    !cm_put_bits(s, LPG_REG_PREDIV_CLK, 0x67, prediv_val)) {
			return false;
		}
		lpg_period[s] = period_ns;
		lpg_size_bits[s] = div.pwm_size;
	}
	if (period_changed || lpg_pval[s] != pval || !lpg_on[s]) {
		if (!cm_put_bits(s, LPG_REG_PWM_LSB, 0xff, (uint8_t)(pval & 0xff)) ||
		    !cm_put_bits(s, LPG_REG_PWM_MSB, 0x01, (uint8_t)((pval >> 8) & 1)) ||
		    !cm_lpg_sync(s)) {
			return false;
		}
	}
	if (!lpg_on[s]) {
		/* qpnp_lpg_pwm_enable: sync, glitch-removal on, then LPG_EN_LPG_OUT with PWM_VALUE source */
		if (!cm_lpg_sync(s) ||
		    !cm_put_bits(s, LPG_REG_TYPE_CFG, LPG_GLITCH_REM_BIT, LPG_GLITCH_REM_BIT) ||
		    !cm_put_bits(s, LPG_REG_ENABLE, (uint8_t)(s == CM_P_STEP ? 0x80 : LPG_ENABLE_MASK), (uint8_t)(s == CM_P_STEP ? 0x80 : LPG_ENABLE_ON))) {
			return false;
		}
	}
	lpg_valid[s] = true;
	lpg_pval[s] = pval;
	lpg_on[s] = true;
	return true;
}

/* ---- PMIC GPIO 10 ("MOTOR_STEP_CLK"): mux to func1 as pwm_out_gpio10_default does ----------------------- */

static bool
cm_pg10_setup(void)
{
	struct cm_periph *p = &cm_p[CM_P_PG10];
	uint8_t subtype = 0, type = 0, orig[7], m = 0, e = 0, lvl = 0;
	const char *problem;
	bool lv_mv;

	pg10_ready = false;
	if (!p->found || !p->ours || p->write == 0) {
		say("cammotor: PMIC GPIO 10 (%#x) not usable (found %u, ours %u)\n", p->id, p->found, p->ours);
		return false;
	}
	problem = cm_spmi_read(p, PG_REG_TYPE, &type, 1);
	if (problem == NULL) {
		problem = cm_spmi_read(p, PG_REG_SUBTYPE, &subtype, 1);
	}
	if (problem != NULL || type != PG_TYPE_GPIO) {
		say("cammotor: PMIC GPIO 10 type/subtype read failed or wrong type: type %#x subtype %#x (%s)\n",
		    type, subtype, problem ? problem : "not a GPIO peripheral");
		return false;
	}
	lv_mv = subtype >= 0x10 && subtype <= 0x15;     /* camera.c / pinctrl-spmi-gpio.c LV/MV range */
	for (unsigned i = 0; i < 7; i++) {
		if (cm_spmi_read(p, (uint8_t)(PG_REG_MODE_CTL + i), &orig[i], 1) != NULL) {
			say("cammotor: PMIC GPIO 10 register %#x could not be read for logging\n", PG_REG_MODE_CTL + i);
			return false;
		}
	}
	say("cammotor: PMIC GPIO 10 subtype %#x (%s), before func1: mode=%#x vin=%#x pull=%#x din=%#x src=%#x out=%#x en=%#x\n",
	    subtype, lv_mv ? "LV/MV" : "8ch/4ch", orig[0], orig[1], orig[2], orig[3], orig[4], orig[5], orig[6]);

	/* pinctrl-spmi-gpio.c config_set + set_mux for: func1 (index 2), power-source 1, bias-disable (pull 5),
	 * drive-push-pull (type 0), qcom,drive-strength 3 (strength index 3 = HIGH), output-low. Config first,
	 * then mode/function and master enable last so the pin never switches mux mid-configuration. */
	if (!cm_put_bits(CM_P_PG10, PG_REG_DIG_VIN, 0x07, 0x01) ||
	    !cm_put_bits(CM_P_PG10, PG_REG_DIG_PULL, 0x07, PG_PULL_DISABLE) ||
	    !cm_put_bits(CM_P_PG10, PG_REG_DIG_OUT, 0x33, 0x03) ||
	    !cm_put_bits(CM_P_PG10, PG_REG_DIG_IN, 0x0f, 0x00)) {
		return false;
	}
	if (lv_mv) {
		if (!cm_put_bits(CM_P_PG10, PG_REG_OUT_SRC, 0x8f, (uint8_t)PG_FUNC1) ||
		    !cm_put_bits(CM_P_PG10, PG_REG_MODE_CTL, 0x03, PG_MODE_DIG_OUT)) {
			return false;
		}
	} else if (!cm_put_bits(CM_P_PG10, PG_REG_MODE_CTL, 0x3f,
	    (uint8_t)((PG_MODE_DIG_OUT << 4) | (PG_FUNC1 << 1)))) {
		/* non-LV: (dir << 4) | (function << 1) | out_value = (1 << 4) | (2 << 1) | 0 = 0x14 */
		return false;
	}
	if (!cm_put_bits(CM_P_PG10, PG_REG_EN, 0x80, 0x80)) {
		return false;
	}
	pg10_ready = true;
	if (cm_spmi_read(p, PG_REG_MODE_CTL, &m, 1) != NULL) {
		m = 0xff;
	}
	if (cm_spmi_read(p, PG_REG_EN, &e, 1) != NULL) {
		e = 0xff;
	}
	if (cm_spmi_read(p, PG_REG_RT_STS, &lvl, 1) != NULL) {
		lvl = 0xff;
	}
	say("cammotor: PMIC GPIO 10 muxed to func1 for STEP (mode reg %#x, en reg %#x, pin input bit %u)\n",
	    m, e, lvl == 0xff ? 0xffu : (unsigned)(lvl & 1));
	return true;
}

/* ---- RGB ring -------------------------------------------------------------------------------------------- */

/* rgb is 0xRRGGBB; channel byte v drives duty = period * (v / 255) * (cm_led_max_pct / 100). */
static bool
cm_led_set_locked(uint32_t rgb)
{
	uint32_t r, g, b;
	uint8_t vals[3], tri = 0;

	rgb &= 0xffffff;
	r = (rgb >> 16) & 0xff;
	g = (rgb >> 8) & 0xff;
	b = rgb & 0xff;
	vals[0] = (uint8_t)r;
	vals[1] = (uint8_t)g;
	vals[2] = (uint8_t)b;

	if (cm_level == 0 || cm_broken) {
		return false;
	}
	for (int k = 0; k < 3; k++) {
		int slot = CM_P_RED + k;                /* CM_P_RED=1 (red LPG1), +1 green LPG2, +2 blue LPG3 */
		uint32_t v = vals[k];
		uint64_t duty_ns = v == 0 ? 0 :
			((uint64_t)CM_LED_PERIOD_NS * (uint64_t)v * (uint64_t)cm_led_max_pct) / (255ull * 100ull);

		if (!cm_lpg_apply(slot, CM_LED_PERIOD_NS, duty_ns, v != 0, false)) {
			return false;                   /* cm_fail already turned motor power off and logged */
		}
		if (v != 0) {
			tri |= (uint8_t)(TRI_BIT_RED >> k);  /* k=0 red 0x80, k=1 green 0x40, k=2 blue 0x20 */
		}
	}
	if (!cm_put_bits(CM_P_TRI, TRI_REG_EN, TRI_EN_MASK, tri)) {
		return false;
	}
	cm_led_shown = rgb;
	return true;
}

/* ---- the motor move (DRV8846 profile) -------------------------------------------------------------------- */

static bool
cm_fault_or_broken(const char *where)
{
	if (cm_broken) {
		return true;
	}
	if (cm_fault_active()) {
		say("cammotor: nFAULT asserted (GPIO 43 low) %s: stopping PWM, SLEEP=0, EN=0 immediately\n", where);
		cm_emergency_off();
		cm_raised = false;
		return true;
	}
	return false;
}

/* One phase of constant period/duty for duration_ms, slept in slices of <= CM_PHASE_SLICE_MS with fault checks. */
static bool
cm_phase_locked(uint64_t period_ns, uint32_t duration_ms, const char *name)
{
	uint32_t slices = (duration_ms + CM_PHASE_SLICE_MS - 1) / CM_PHASE_SLICE_MS;

	if (slices > CM_MAX_SLICES) {
		slices = CM_MAX_SLICES;
	}
	if (!cm_lpg_apply(CM_P_STEP, period_ns, period_ns >> 1, true, false)) {
		return false;
	}
	/* Bounded by BOTH the slice count and the summed duration (left decreases by step_ms every pass). */
	for (uint32_t i = 0, left = duration_ms; i < slices && left > 0; i++) {
		uint32_t step_ms = left < CM_PHASE_SLICE_MS ? left : CM_PHASE_SLICE_MS;

		if (cm_fault_or_broken(name)) {
			return false;
		}
		sleep_ms(step_ms);
		left -= step_ms;
	}
	return !cm_fault_or_broken(name);
}

/* Caller holds cm_mutex. Full up/down cycle; never a partial one. */
static bool
cm_move_locked(bool up)
{
	uint64_t t0 = cm_now_ms();
	uint32_t high_dur = up ? cm_high_ms : cm_high_ms + CM_DOWN_EXTRA_MS;
	bool ok;

	if (!cm_step_ready || cm_broken) {
		say("cammotor: move %s refused: step_ready=%u broken=%u\n", up ? "UP (open)" : "DOWN (close)",
		    cm_step_ready, cm_broken);
		return false;
	}
	if (cm_fault_active()) {
		say("cammotor: refusing to start %s: nFAULT (GPIO 43) already low\n", up ? "open" : "close");
		cm_emergency_off();
		return false;
	}
	say("cammotor: %s begin (dir GPIO 55 = %u, step-mode %u: M0=%u M1=%u; ramp %u ms @ %u ns, high %u ms @ %u ns, ramp %u ms)\n",
	    up ? "open (raise, UP)" : "close (retract, DOWN)", up ? 0u : 1u, cm_step_mode,
	    cm_step_mode & 1u, (cm_step_mode >> 1) & 1u, cm_ramp_ms, cm_ramp_period_ns, high_dur, cm_hi_period_ns,
	    cm_ramp_ms);

	/* Power sequence: PWREN/EN high -> settle -> M0/M1/DIR -> SLEEP high -> settle -> STEP pulses. */
	cm_pin_output(CM_PIN_EN, true, PULL_UP);
	sleep_ms(CM_PWR_SETTLE_MS);
	cm_pin_output(CM_PIN_M0, (cm_step_mode & 0x01) != 0, PULL_UP);
	cm_pin_output(CM_PIN_M1, (cm_step_mode & 0x02) != 0, PULL_UP);
	cm_pin_output(CM_PIN_DIR, up ? false : true, PULL_UP);  /* drv8846.c: (dir == UP) ? 0 : 1 */
	cm_pin_output(CM_PIN_SLEEP, true, PULL_UP);
	sleep_ms(CM_SLEEP_SETTLE_MS);

	if (cm_fault_or_broken("after power-on before rampup")) {
		return false;
	}
	ok = cm_phase_locked(cm_ramp_period_ns, cm_ramp_ms, "during rampup") &&
	    cm_phase_locked(cm_hi_period_ns, high_dur, "during high-speed phase") &&
	    cm_phase_locked(cm_ramp_period_ns, cm_ramp_ms, "during rampdown");

	if (!ok) {
		cm_emergency_off();             /* safe on SPMI failure too (MMIO pins cut immediately) */
		cm_raised = false;
		say("cammotor: %s ABORTED after %llu ms; motor outputs off\n", up ? "open" : "close",
		    (unsigned long long)(cm_now_ms() - t0));
		return false;
	}

	/* Driver order at end of move: PWM disabled first, then SLEEP driven low; here also EN low (idle off). */
	if (!cm_lpg_apply(CM_P_STEP, cm_ramp_period_ns, 0, false, false)) {
		cm_emergency_off();
		cm_raised = false;
		return false;
	}
	cm_pin_output(CM_PIN_SLEEP, false, PULL_UP);
	sleep_ms(CM_OFF_SETTLE_MS);
	cm_pin_output(CM_PIN_EN, false, PULL_UP);
	cm_raised = up;
	say("cammotor: %s done in %llu ms (STEP PWM off, SLEEP=0, EN=0)\n", up ? "open (raise)" : "close (retract)",
	    (unsigned long long)(cm_now_ms() - t0));
	return true;
}

/* ---- public API (names and signatures fixed: camera.c calls them weak) --------------------------------- */

int
darwin_cammotor_open(void)
{
	lck_mtx_lock(&cm_mutex);
	if (cm_level == 0 || cm_broken) {
		lck_mtx_unlock(&cm_mutex);
		return -1;
	}
	if (!cm_ready) {
		(void)cm_setup_locked();
	}
	if (!cm_step_ready || cm_broken) {
		lck_mtx_unlock(&cm_mutex);
		return -1;
	}
	if (cm_refs == 0) {
		if (!cm_move_locked(true)) {
			cm_refs = 0;
			lck_mtx_unlock(&cm_mutex);
			return -1;
		}
		cm_refs = 1;
	} else if (cm_refs < CM_MAX_REFS) {
		cm_refs++;
	} else {
		lck_mtx_unlock(&cm_mutex);
		return -1;
	}
	lck_mtx_unlock(&cm_mutex);
	return 0;
}

int
darwin_cammotor_close(void)
{
	bool ok = false;

	lck_mtx_lock(&cm_mutex);
	if (cm_level == 0 || !cm_ready || cm_refs == 0) {
		lck_mtx_unlock(&cm_mutex);
		return 0;                   /* idempotent: nothing held by us */
	}
	if (cm_refs > 1) {
		cm_refs--;
		lck_mtx_unlock(&cm_mutex);
		return 0;
	}
	if (!cm_broken && cm_step_ready) {
		ok = cm_move_locked(false);
	}
	cm_refs = 0;
	cm_raised = false;
	lck_mtx_unlock(&cm_mutex);
	return ok ? 0 : -1;
}

void
darwin_cammotor_led(uint32_t rgb)
{
	rgb &= 0xffffff;
	lck_mtx_lock(&cm_mutex);
	if (cm_level == 0 || !cm_ready) {
		lck_mtx_unlock(&cm_mutex);
		return;
	}
	if (cm_broken) {
		if (rgb == 0 && cm_p[CM_P_TRI].found && cm_p[CM_P_TRI].ours) {
			/* best effort to put the ring out even after a failure */
			(void)cm_spmi_write_raw(&cm_p[CM_P_TRI], TRI_REG_EN, 0);
		}
		lck_mtx_unlock(&cm_mutex);
		return;
	}
	if (!cm_led_set_locked(rgb)) {
		(void)cm_spmi_write_raw(&cm_p[CM_P_TRI], TRI_REG_EN, 0);
		cm_led_shown = 0;
	}
	lck_mtx_unlock(&cm_mutex);
}

/* ---- /dev/darwin-cammotor -------------------------------------------------------------------------------- */

static bool
cm_parse_num(const char **pp, bool hex_default, uint32_t max, uint32_t *out)
{
	const char *p = *pp;
	uint32_t base, v = 0;
	int digits = 0;

	while (*p == ' ' || *p == '\t') {
		p++;
	}
	base = hex_default ? 16u : 10u;
	if (p[0] == '0' && (p[1] == 'x' || p[1] == 'X')) {
		base = 16;
		p += 2;
	}
	for (;;) {
		uint32_t d;

		if (*p >= '0' && *p <= '9') {
			d = (uint32_t)(*p - '0');
		} else if (base == 16 && *p >= 'a' && *p <= 'f') {
			d = (uint32_t)(*p - 'a') + 10u;
		} else if (base == 16 && *p >= 'A' && *p <= 'F') {
			d = (uint32_t)(*p - 'A') + 10u;
		} else {
			break;
		}
		if (d >= base || v > (max - d) / base) {
			return false;
		}
		v = v * base + d;
		digits++;
		p++;
	}
	if (digits == 0) {
		return false;
	}
	while (*p == ' ' || *p == '\t') {
		p++;
	}
	*pp = p;
	*out = v;
	return true;
}

static bool
cm_end_of_cmd(const char *p)
{
	return *p == 0;
}

static int
cm_dev_open(__unused dev_t dev, __unused int flags, __unused int type, __unused struct proc *p)
{
	return 0;
}

static int
cm_dev_read(__unused dev_t dev, struct uio *uio, __unused int ioflag)
{
	char line[360];
	int n;

	if (uio_offset(uio) != 0) {
		return 0;                   /* status once per open, like /dev/darwin-torch */
	}
	lck_mtx_lock(&cm_mutex);
	n = snprintf(line, sizeof(line),
	    "cammotor: mode=%u ready=%u step_ready=%u refs=%u raised=%u broken=%u fault_active=%u "
	    "en=%u sleep=%u dir=%u m0=%u m1=%u led=0x%06x led_max=%u%% step_pwm_on=%u\n",
	    cm_level, cm_ready, cm_step_ready, cm_refs, cm_raised, cm_broken, cm_fault_active(),
	    cm_tlmm_ok ? (unsigned)cm_pin_out_level(CM_PIN_EN) : 0xffu,
	    cm_tlmm_ok ? (unsigned)cm_pin_out_level(CM_PIN_SLEEP) : 0xffu,
	    cm_tlmm_ok ? (unsigned)cm_pin_out_level(CM_PIN_DIR) : 0xffu,
	    cm_tlmm_ok ? (unsigned)cm_pin_out_level(CM_PIN_M0) : 0xffu,
	    cm_tlmm_ok ? (unsigned)cm_pin_out_level(CM_PIN_M1) : 0xffu,
	    cm_led_shown, cm_led_max_pct, lpg_on[CM_P_STEP]);
	lck_mtx_unlock(&cm_mutex);
	if (n < 0) {
		return 0;
	}
	if ((size_t)n >= sizeof(line)) {
		n = (int)sizeof(line) - 1;
	}
	{
		size_t want = (size_t)n, resid = (size_t)uio_resid(uio);
		size_t take = want < resid ? want : resid;

		if (take == 0) {
			return 0;
		}
		return uiomove(line, (int)take, uio);
	}
}

static int
cm_dev_write(__unused dev_t dev, struct uio *uio, __unused int ioflag)
{
	char buf[129], *s;
	size_t got = 0, len;
	const char *p;
	uint32_t v, r, g, b;

	while (uio_resid(uio) > 0 && got < sizeof(buf) - 1) {
		size_t room = sizeof(buf) - 1 - got, resid = (size_t)uio_resid(uio);
		int chunk = (int)(room < resid ? room : resid), err;

		if (chunk <= 0) {
			break;
		}
		err = uiomove(buf + got, chunk, uio);
		if (err != 0) {
			return err;
		}
		got += (size_t)chunk;
	}
	buf[got] = 0;
	s = buf;
	while (*s == ' ' || *s == '\t') {
		s++;
	}
	len = strlen(s);
	while (len > 0 && (s[len - 1] == '\n' || s[len - 1] == '\r' || s[len - 1] == ' ' || s[len - 1] == '\t')) {
		s[--len] = 0;
	}

	if (strcmp(s, "up") == 0 || strcmp(s, "open") == 0) {
		if (darwin_cammotor_open() == 0) {
			return 0;
		}
		return cm_level == 0 ? EPERM : EIO;
	}
	if (strcmp(s, "down") == 0 || strcmp(s, "close") == 0) {
		return darwin_cammotor_close() == 0 ? 0 : EIO;
	}
	if (strcmp(s, "off") == 0) {
		if (cm_level == 0) {
			return EPERM;
		}
		darwin_cammotor_led(0);
		return 0;
	}
	if (strcmp(s, "stop") == 0) {
		lck_mtx_lock(&cm_mutex);
		cm_emergency_off();
		cm_refs = 0;
		cm_raised = false;
		lck_mtx_unlock(&cm_mutex);
		say("cammotor: /dev stop: motor outputs forced off and refcount cleared\n");
		return 0;
	}
	if (strncmp(s, "led", 3) == 0 && (s[3] == ' ' || s[3] == '\t')) {
		p = s + 3;
		if (!cm_parse_num(&p, true, 0xffffff, &v) || !cm_end_of_cmd(p)) {
			return EINVAL;
		}
		if (cm_level == 0) {
			return EPERM;
		}
		darwin_cammotor_led(v);
		return cm_broken && v != 0 ? EIO : 0;
	}
	if (strncmp(s, "rgb", 3) == 0 && (s[3] == ' ' || s[3] == '\t')) {
		p = s + 3;
		if (!cm_parse_num(&p, false, 255, &r) || !cm_parse_num(&p, false, 255, &g) ||
		    !cm_parse_num(&p, false, 255, &b) || !cm_end_of_cmd(p)) {
			return EINVAL;
		}
		if (cm_level == 0) {
			return EPERM;
		}
		darwin_cammotor_led((r << 16) | (g << 8) | b);
		return cm_broken && (r | g | b) != 0 ? EIO : 0;
	}
	return EINVAL;
}

static void
cm_register_dev(void)
{
	int maj = cdevsw_add(-1, &cm_cdevsw);

	if (maj < 0 || devfs_make_node(makedev(maj, 0), DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0666, "darwin-cammotor") == NULL) {
		say("cammotor: cannot create /dev/darwin-cammotor\n");
		return;
	}
	say("cammotor: /dev/darwin-cammotor ready (up, down, led RRGGBB, rgb R G B, off, stop; read for status)\n");
}

/* ---- init and delayed self-test -------------------------------------------------------------------------- */

static bool
cm_setup_locked(void)
{
	const struct darwin_board *b = darwin_board();

	if (cm_setup_tried) {
		return cm_ready;
	}
	cm_setup_tried = true;

	cm_tlmm_map[0] = b->pins.tlmm != 0 ? ml_io_map(b->pins.tlmm, TLMM_SIZE) : 0;
	cm_tlmm_map[1] = b->pins.tlmm_south != 0 ? ml_io_map(b->pins.tlmm_south, TLMM_SIZE) : 0;
	cm_tlmm_map[2] = b->pins.tlmm_west != 0 ? ml_io_map(b->pins.tlmm_west, TLMM_SIZE) : 0;
	cm_tlmm_ok = cm_tlmm_map[0] != 0 && cm_tlmm_map[2] != 0;      /* our pins are in NORTH and WEST */
	if (!cm_tlmm_ok) {
		say("cammotor: TLMM north/west could not be mapped: nothing touched\n");
		return false;
	}

	/* Safe pin state first, with TLMM MMIO alone: even if SPMI later fails the motor cannot step. */
	cm_log_pins("before safe reset");
	cm_pin_input(CM_PIN_FAULT, PULL_UP);
	cm_pin_output(CM_PIN_EN, false, PULL_UP);       /* PWREN (EN) off */
	cm_pin_output(CM_PIN_SLEEP, false, PULL_UP);    /* SLEEP low: H-bridge Hi-Z */
	cm_pin_output(CM_PIN_DIR, false, PULL_UP);
	cm_pin_output(CM_PIN_M0, (cm_step_mode & 0x01) != 0, PULL_UP);
	cm_pin_output(CM_PIN_M1, (cm_step_mode & 0x02) != 0, PULL_UP);
	cm_log_pins("after safe reset (EN=0, SLEEP=0)");

	if (!darwin_spmi_map(&cm_arb)) {
		say("cammotor: PMIC arbiter version %#x could not be mapped (5/7/8 expected): LED and STEP PWM off; "
		    "TLMM pins held at EN=0, SLEEP=0\n", cm_arb.version);
		cm_emergency_off();
		return false;
	}

	for (int i = 0; i < CM_NP; i++) {
		struct cm_periph *p = &cm_p[i];
		bool ours = false;
		int ch = darwin_spmi_find(&cm_arb, p->id, &ours);

		p->found = ch >= 0;
		p->channel = ch;
		p->ours = p->found && ours;
		p->write = p->ours ? darwin_spmi_map_write(&cm_arb, (uint32_t)ch) : 0;
		if (p->found) {
			uint32_t owner = darwin_spmi_channel_owner(&cm_arb, (uint32_t)ch);
			uint8_t t = 0, st = 0;

			p->id_regs_ok = cm_spmi_read(p, LPG_REG_TYPE, &t, 1) == NULL &&
			    cm_spmi_read(p, LPG_REG_SUBTYPE, &st, 1) == NULL;
			p->type = t;
			p->subtype = st;
			say("cammotor: %s id %#x on arbiter channel %d (table %#x, owner EE %u, ours %u, write mapped %u): "
			    "type %#x subtype %#x%s\n", p->name, p->id, ch,
			    darwin_spmi_channel_map(&cm_arb, (uint32_t)ch), owner, p->ours, p->write != 0,
			    t, st, p->id_regs_ok ? "" : " (type/subtype read FAILED)");
			if (p->ours && p->write == 0) {
				say("cammotor: %s write channel could not be mapped: will not write it\n", p->name);
			}
		} else {
			say("cammotor: NO arbiter channel for %s (id %#x)\n", p->name, p->id);
		}
	}

	/* Turn STEP PWM off in the PMIC and read it back, then mux PMIC GPIO 10 to func1. */
	if (cm_p[CM_P_STEP].found && cm_p[CM_P_STEP].ours && cm_p[CM_P_STEP].write != 0) {
		(void)cm_lpg_apply(CM_P_STEP, cm_ramp_period_ns, 0, false, true);
	}
	if (!cm_broken) {
		(void)cm_pg10_setup();
	}

	cm_step_ready = !cm_broken && pg10_ready && cm_p[CM_P_STEP].found && cm_p[CM_P_STEP].ours &&
	    cm_p[CM_P_STEP].write != 0;
	cm_ready = true;
	say("cammotor: init done (mode %u, step_ready %u, broken %u, led_max %u%%, fault check %u reading %u); "
	    "idle with EN=0, SLEEP=0, STEP PWM off -- motor will not move until asked\n",
	    cm_level, cm_step_ready, cm_broken, cm_led_max_pct, cm_fault_check, cm_pin_in(CM_PIN_FAULT));
	return true;
}

void
darwin_cammotor_init(void)
{
	const struct darwin_board *b = darwin_board();
	uint32_t v;
	thread_t thread;

	cm_level = 1;
	(void)PE_parse_boot_argn("cammotor", &cm_level, (int)sizeof(cm_level));
	if (cm_level > 2) {
		cm_level = 2;
	}
	if (cm_level == 0) {
		say("cammotor: disabled by cammotor=0: no pins and no PMIC registers touched\n");
		return;
	}

	v = cm_led_max_pct;
	if (PE_parse_boot_argn("cammotor_led_max", &v, (int)sizeof(v))) {
		cm_led_max_pct = v < 1 ? 1 : v > 50 ? 50 : v;
	}
	v = cm_high_ms;
	if (PE_parse_boot_argn("cammotor_up_ms", &v, (int)sizeof(v))) {
		cm_high_ms = v < 50 ? 50 : v > 1100 ? 1100 : v;
	}
	v = cm_ramp_ms;
	if (PE_parse_boot_argn("cammotor_ramp_ms", &v, (int)sizeof(v))) {
		cm_ramp_ms = v < 5 ? 5 : v > 100 ? 100 : v;
	}
	v = cm_step_mode;
	if (PE_parse_boot_argn("cammotor_step_mode", &v, (int)sizeof(v))) {
		cm_step_mode = v & 3u;
	}
	v = cm_hi_period_ns;
	if (PE_parse_boot_argn("cammotor_hi_period_ns", &v, (int)sizeof(v))) {
		cm_hi_period_ns = v < 10000 ? 10000 : v > 2000000 ? 2000000 : v;
	}
	v = cm_ramp_period_ns;
	if (PE_parse_boot_argn("cammotor_ramp_period_ns", &v, (int)sizeof(v))) {
		cm_ramp_period_ns = v < 10000 ? 10000 : v > 2000000 ? 2000000 : v;
	}
	v = 1;
	if (PE_parse_boot_argn("cammotor_fault", &v, (int)sizeof(v))) {
		cm_fault_check = v != 0;
	}

	if (b == NULL || b->soc == NULL || strcmp(b->soc, "sm7150") != 0) {
		say("cammotor: disabled: not an SM7150 board (soc = %s)\n", b && b->soc ? b->soc : "?");
		cm_level = 0;
		return;
	}
	if (b->pins.tlmm == 0 || b->spmi.core == 0 || b->spmi.channels == 0) {
		say("cammotor: disabled: SoC file has no TLMM or SPMI write channels\n");
		cm_level = 0;
		return;
	}

	lck_mtx_lock(&cm_mutex);
	(void)cm_setup_locked();
	lck_mtx_unlock(&cm_mutex);

	cm_register_dev();
	if (cm_level == 2) {
		if (kernel_thread_start(cm_selftest_thread, NULL, &thread) == KERN_SUCCESS) {
			thread_deallocate(thread);
		} else {
			say("cammotor: could not start the self-test thread\n");
		}
	}
}

static void
cm_selftest_thread(__unused void *parameter, __unused wait_result_t result)
{
	bool can_run;
	int rc;

	/* Let the kernel finish coming up (~15..20 s requested). Bounded 18 one-second sleeps. */
	for (int i = 0; i < CM_SELFTEST_DELAY_S; i++) {
		sleep_ms(1000);
	}
	lck_mtx_lock(&cm_mutex);
	can_run = cm_level == 2 && cm_step_ready && !cm_broken && cm_refs == 0;
	lck_mtx_unlock(&cm_mutex);
	if (!can_run) {
		say("cammotor: self-test skipped (refs != 0, broken or step not ready); no motor motion\n");
		thread_terminate(current_thread());
		return;
	}

	say("cammotor: self-test start: full open with red LED -> green -> blue -> off -> full close (no retries)\n");
	darwin_cammotor_led(0xff0000);                  /* red */
	rc = darwin_cammotor_open();                    /* full raise (0x5bd PWM, 820 ms + settle) */
	say("cammotor: self-test: open returned %d\n", rc);
	if (rc != 0) {
		say("cammotor: self-test aborted after open failure: LED off, no further motor motion\n");
		darwin_cammotor_led(0);
		thread_terminate(current_thread());
		return;
	}
	sleep_ms(1000);                                 /* pause 1 s on red */
	darwin_cammotor_led(0x00ff00);                  /* green */
	sleep_ms(500);
	darwin_cammotor_led(0x0000ff);                  /* blue */
	sleep_ms(500);
	darwin_cammotor_led(0);                         /* ring off */
	rc = darwin_cammotor_close();                   /* full retract (DIR high, 50+725+50 ms + settle) */
	say("cammotor: self-test: close returned %d; self-test %s\n", rc, rc == 0 ? "done" : "RETRACT FAILED");

	thread_terminate(current_thread());
}
