/*
 * MiniIOMobileFramebuffer: a stand-in for Apple's display driver family, as seen by
 * IOMobileFramebuffer.framework (and through it by CoreAnimation's window server).
 *
 * The display is the framebuffer the boot loader left us (the one the kernel's text console
 * draws on). There is no hardware behind it that we drive: a "swap" copies the pixels of the
 * surfaces of its layers into that memory, and "vsync" is a timer.
 *
 * The protocol (selectors and the layout of the swap request) was worked out from the
 * user-space side of Darwin 16.5. Everything not implemented is logged once.
 */

#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOKitKeys.h>
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSArray.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSString.h>
#include <libkern/c++/OSSymbol.h>
#include <libkern/c++/OSCollectionIterator.h>
#include <kern/thread_call.h>
#include <kern/thread.h>
#include <kern/clock.h>
#include <pexpert/pexpert.h>
#include <sys/systm.h>
#include <sys/proc.h>

extern "C" {
#include <console/video_console.h>
#include "../../bsd/dev/board/board.h"   /* (the board's table: flipping's pipe, control path and reservation) */
extern struct vc_info vinfo;            /* the boot framebuffer, as the text console knows it */
}

#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOKernelReporters.h>

#include "MiniIOSurface.h"
#include "fb_ubwc.h"

extern "C" void hakios_tl(const char * format, ...) __printflike(1, 2);
extern "C" uint64_t kvtophys(vm_offset_t va);
extern "C" vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern "C" void loader_log_line(const char *line);
/* hakios: once user space owns the console the kernel's IOLog reaches no log we can read: say it in the loader's */
#define IOLog(...) hakios_tl(__VA_ARGS__)


/* IOConnectCallMethod selectors of the framebuffer user client (Darwin 16.5) */
enum {
	kFBMethodGetLayerDefaultSurface = 3,
	kFBMethodSwapBegin              = 4,
	kFBMethodSwapEnd                = 5,
	kFBMethodSwapWait               = 6,
	kFBMethodGetID                  = 7,
	kFBMethodGetDisplaySize         = 8,
	kFBMethodRequestPowerChange     = 12,
	kFBMethodSwapSignal             = 20,
	kFBMethodGetDigitalOutState     = 25,
	kFBMethodGetDotPitch            = 28,
	kFBMethodGetDisplayArea         = 29,
	kFBMethodSwapCancel             = 52,
	kFBMethodGetColorRemapMode      = 57,
	kFBMethodNotifications          = 72,
	kFBMethodChangeFrameInfo        = 73,
	kFBMethodSupportedFrameInfo     = 74,
	kFBMethodGetCurrentAbsoluteTime = 77,
	kFBMethodGetBlock               = 79,
	kFBMethodSwapCancelAll          = 81,
	kFBMethodGetProtectionOptions   = 82,
};

/* The swap request (IOMobileFramebufferSwapEnd): 0x46c bytes, of which we read these. */
#define SWAP_SIZE               0x46c
#define SWAP_ID                 0x50
#define SWAP_SURFACE(layer)     (0x54 + 4 * (layer))    /* surface number, 0 = none */
#define SWAP_SOURCE(layer)      (0x64 + 16 * (layer))   /* x, y, width, height in the surface */
#define SWAP_ENABLED(layer)     (0xa4 + 4 * (layer))
#define SWAP_DEST(layer)        (0xc4 + 16 * (layer))   /* x, y, width, height on the display */
#define SWAP_LAYERS_SET         0x104                   /* bit per layer given in this swap */
#define SWAP_LAYERS_CLEARED     0x108
#define SWAP26_SIZE             0x588                   /* Darwin 26's request ... */
#define SWAP26_SHIFT            0x48                    /* ... with these fields that much further on */
#define SWAP_LAYERS             4

#define kFBNotifyVSync          5
#define kFBNotifyTypes          8
#define kFBRefreshHz            60                      /* matches the 60 Hz hardware scanout left by DisplayDxe; overridable via fb_hz */

#define FRAME_TIMES             64                      /* milliseconds told apart between two frames */
#define FRAME_PAUSE             90                      /* from so many on, nothing was moving: not a slow frame */
#define SWAP_GPU_MS             500                     /* a frame the GPU has not drawn by then is shown as it is */
#define SWAP_NEW_MS             33                      /* ... and one not yet given to the GPU at all is waited for this long (show()) */
#define SHOWN_SLOTS             8                       /* the surfaces whose last shown submission is kept (fShown) */
#define SWAP_HELD_MS            700                     /* a swap that cannot be taken by then is not shown at all */

#define FOURCC(a, b, c, d) ((uint32_t)(a) << 24 | (uint32_t)(b) << 16 | (uint32_t)(c) << 8 | (uint32_t)(d))

static uint64_t gFBLogged[2];           /* selectors already reported */
static uint8_t  gFBCalls[128];          /* how many calls of each selector were traced */

/*
 * The display user space is told about. The system carries the identity of an iPhone (the loader's
 * identity.h, from the IPSW's device tree), and Darwin knows what screen that phone has: with any other
 * size MobileGestalt reports an unknown screen class and the user interface has no layout for it.
 * So the display is always the iPhone's -- the loader puts its pixels in /chosen/display-size and its
 * scale in /chosen/display-scale -- and a swap scales the picture to the panel that is really there
 * (in QEMU the loader makes the panel exactly this size and nothing is scaled). Without the loader's
 * word it is the iPhone X's. Boot-args fbwidth= and fbheight= change the size reported (0: the panel's).
 */
#define kFBDefaultWidth         1125
#define kFBDefaultHeight        2436
#define kFBDotsPerInch          458             /* the iPhone X's: other widths are given in proportion */
#define kFBNotGiven             0xffffffffu

static TUNABLE(uint32_t, gFBWidth, "fbwidth", kFBNotGiven);
static TUNABLE(uint32_t, gFBHeight, "fbheight", kFBNotGiven);
/*
 * Boot-arg fbscale=N: the same points drawn at N pixels a point instead of the iPhone's own scale (fbscale=2 on
 * an iPhone X's 375 x 812 points). Everything that is drawn is drawn by the processor, and this is that many
 * fewer pixels to draw; the picture is then enlarged to the panel and is that much less sharp.
 */
#define kFBDefaultScale         3
static TUNABLE(uint32_t, gFBScale, "fbscale", 0);
/* Boot-arg fbtrace=N: log the first N calls of every selector (default 3). */
static TUNABLE(uint32_t, gFBTrace, "fbtrace", 3);

/*
 * A recording of the screen, for a machine one cannot look at while it runs (the phone is
 * reached only through the boot loader, before and after the kernel).
 * Boot-args rec_secs=N [rec_start=S] [rec_mb=M]: from S seconds after the first frame, for N
 * seconds, every frame that is shown is also kept -- one pixel of every REC_STEP in each
 * direction, three bytes a pixel -- in a piece of memory of M megabytes (default 480, which
 * is 520 frames) that is left in place when the kernel returns to the loader. The loader
 * hands it to the host ("bench recording"), where tools/recording.py makes a video of it.
 *
 *   struct rec_header, then per frame: struct rec_frame, width * height pixels (R, G, B)
 *
 * Boot-arg rec_ring=1: when the memory is full the recording does not stop but goes on over its
 * oldest frames, so that what it holds at the end is the last of the run: for something that
 * happens once in a long session, the run is ended right after it (five fingers) and the frames
 * before it are there. The header ("RWREC003") says where the oldest frame is (frames are all
 * the same size, one after the other) and when the recording began, in the kernel's time, for the
 * frames to be matched with what the window server's per-frame lines (glframes=1,
 * userland/src/eagl.c) say. rec_step=N (2 to 8, default 3) keeps one pixel of every N instead of 3:
 * N = 4 holds 1.8 times as many frames, 6 four times. The memory is taken from the system's for the
 * whole run: 640 MB of it under a long session of applications had Darwin killing processes for
 * memory, SpringBoard and the window server among them (two respring in one run); 256 did not.
 */
static TUNABLE(uint32_t, gRecSeconds, "rec_secs", 0);
static TUNABLE(uint32_t, gRecStart, "rec_start", 0);
static TUNABLE(uint32_t, gRecMegabytes, "rec_mb", 480);
static TUNABLE(uint32_t, gRecRing, "rec_ring", 0);
static TUNABLE(uint32_t, gRecStep, "rec_step", 3);
static TUNABLE(uint32_t, gDiff, "fb_diff", 0);
/*
 * Boot-arg fb_filter=0: the picture is scaled to the panel nearest neighbour, as it once was. The
 * iPhone's 1125 x 2436 on this panel's 1080 x 2400 is 45 columns and 36 rows fewer: nearest
 * neighbour leaves out every 25th column and every 67th row, and where one of them goes through a
 * letter or a slanting line, that is a step in it or a stroke a pixel thinner -- text and lines a
 * little crooked, here and there and never in the same places twice. By default every pixel of the
 * panel is worked out from the four of the picture around where it falls (bilinear).
 */
static TUNABLE(uint32_t, gFilter, "fb_filter", 1);
static TUNABLE(uint32_t, gRefreshHz, "fb_hz", kFBRefreshHz);
static TUNABLE(uint32_t, gOnTheBeat, "fb_beat", 0);
/*
 * Boot-arg fb_double=1: the frame is scaled into a copy in ordinary memory first and copied to the
 * panel's memory afterwards. Without a tearing-effect signal or a page flip that hides no tear, and on
 * the phone (30 October, rc.jobs.latency-bench, tools/smoothness.py) it cost the window server: the
 * presenter took 5.4 ms a frame instead of 3.1 (median) and twice as many of the window server's own
 * frames took over 16.7 ms, the copy's memory traffic beside the GPU's. Off by default.
 */
static TUNABLE(uint32_t, gDoubleBuffer, "fb_double", 0);
/*
 * Boot-arg fb_threads=N (1 to 8): so many processors scale a frame onto the panel together (see
 * drawRows()). Three by default: a frame is in the panel's memory 3 ms after its turn instead of 9
 * to 10 (the phone, 15 October; fb_threads=1 is how it was).
 */
static TUNABLE(uint32_t, gThreads, "fb_threads", 4);
/*
 * Boot-arg fb_yuv=1: a swap layer of two planes ('420f', '420v': a video's frames, the camera's preview) is drawn as
 * well, under the others, and the four-byte layers drawn after it in that swap are laid over it by their alpha
 * (premultiplied, as CoreAnimation renders them). iOS hands a video to the display as a layer of its own and leaves a
 * transparent hole for it in the layer of everything else; without, the hole is a black one (Camera.app's preview).
 * On by default (fb_yuv=0: such a layer is left out, as before); a swap without one is drawn as before either way.
 */
static TUNABLE(uint32_t, gYUV, "fb_yuv", 1);
/*
 * Boot-arg fb_small=0: the drawers anywhere, as before. By default, on a phone with slower cores
 * (three Cortex-A55 beside four A78 on a Snapdragon 780G), the presenter and its helpers are bound to those, one
 * each, and there are no more of them than there are such cores. Kernel threads run above every
 * thread of the user interface: drawing a frame on four of the fast cores at once took them from
 * SpringBoard, the window server and the application for 5 to 9 ms of every frame, and during a
 * launch interrupted by the home gesture all seven cores were busy (the phone, 30 October). The
 * scaling streams through memory and keeps up on the small cores.
 * That was with the frame written behind the panel's readout, band by band, which paced the copy whichever core
 * did it. Shown by address (flipping) the copy is as fast as its cores: 10-13 ms a frame on the A55s, 2-4 on the
 * A78s, and with the Edge scheduler keeping the interface on the A78s the frames came faster with the copy there --
 * the home screen's pages 63 a second against 55, Settings' list 89 against 73, Notification Center 83 against 62
 * (the display driver's fps lines, 25 November). So 0 by default now; fb_small=1 binds them to the A55s again.
 */
static TUNABLE(uint32_t, gSmallCores, "fb_small", 0);
extern "C" unsigned hakios_slow_cores(void);           /* osfmk/arm64/psci_smp.c */
extern "C" int hakios_bind_slow_core(unsigned n);

static void
bindDrawer(unsigned index, const char * who)
{
	int cpu;

	if (!gSmallCores || hakios_slow_cores() < 2) {
		return;
	}
	cpu = hakios_bind_slow_core(index);
	if (cpu >= 0) {
		IOLog("MiniIOMobileFramebuffer: %s on cpu %d, a slower core\n", who, cpu);
	} else {
		IOLog("MiniIOMobileFramebuffer: %s anywhere: no slower core up for it\n", who);
	}
}
#define SWAP_QUEUE              2                       /* frames that may wait for the panel at most (fb_queue) */
static TUNABLE(uint32_t, gQueue, "fb_queue", 2);
static inline unsigned
swapQueue(void)
{
	return gQueue >= 1 && gQueue <= SWAP_QUEUE ? gQueue : 1;
}
/*
 * Boot-arg touch_lat=1: a line for every swap handed over ("tl: s ID at US") and for every frame
 * put on the panel ("tl: v ID ready US shown US done US": the GPU done with it, its beat come, the
 * pixels in the panel's memory), in microseconds of mach_absolute_time, for measuring how long a
 * touch takes to show (tools/latency.py; the touch's own lines: bsd/dev/board/input.c).
 */
static TUNABLE(uint32_t, gTouchLat, "touch_lat", 0);
/* boot-arg fb_fps (1, the default): a line a second while something moves, the frames shown in it ("fps:") */
static TUNABLE(uint32_t, gFps, "fb_fps", 1);
/*
 * Flipping (boot-arg fb_flip, 1 by default where the board names the pipe the firmware scans its framebuffer out through,
 * soc: [display] scanout_pipe, ctl0; board: [screen] flip_region). Written into the one buffer the panel is read from,
 * each frame had to wait for the readout band by band -- some 9 ms of every frame's 16 in this driver, the window
 * server's frames held behind it (logs/195040-run.log: 15.8 ms a frame here, 4 of them waiting for the GPU). Instead
 * the frame is drawn into a buffer the panel is not reading, as fast as it can be written, and shown by its address:
 * the pipe's SRC0_ADDR, which takes at the next refresh once the control path's flush has the pipe's bit (Linux's
 * dpu_hw_sspp / dpu_hw_ctl). FLIP_BUFFERS of them in the firmware's reservation (Android's cont_splash_region,
 * outside the loader's window for this kernel): the one on the panel, the one flushed and not yet taken, and the one
 * drawn into.
 */
extern "C" {
int hakios_surface_drawn_event;
int hakios_scanout_event;
int hakios_scanout_waiters;
uint64_t hakios_scanout_changed_at;
}
#define SCANOUT_WAKE() do { \
	hakios_scanout_changed_at = mach_absolute_time(); \
	__atomic_thread_fence(__ATOMIC_SEQ_CST); \
	if (__atomic_load_n(&hakios_scanout_waiters, __ATOMIC_RELAXED) != 0) { \
		thread_wakeup((event_t) &hakios_scanout_event); \
	} \
} while (0)
/* boot-arg fb_evwait (default 1): the stale-surface wait in show() sleeps on the GPU submit path's wake */
static TUNABLE(uint32_t, gFbEvWait, "fb_evwait", 1);
static TUNABLE(uint32_t, gFlip, "fb_flip", 1);
#define FLIP_BUFFERS            3
#define FLIP_NONE               (~0u)
#define SSPP_SRC0_ADDR          0x14
#define CTL_FLUSH               0x18
#define INTF_INTR_STATUS        0x1c4                   /* (DPU 7's interface interrupts, dpu_hw_interrupts.c: bit 0 an underrun) */
/* the pipe's fetch and its scaler (dpu_hw_sspp.c, dpu_hw_util.c: QSEED3, whose layout QSEED3LITE keeps; the device tree's
 * qcom,sde-sspp-qseed-off 0xa00, version 0x3000 as the pipe answers) */
#define SSPP_SRC_SIZE           0x00
#define SSPP_SRC_XY             0x08
#define SSPP_SRC_YSTRIDE0       0x24
#define SSPP_SW_PIX_EXT         0x100                   /* C0, C1C2, C3 at 0x10 apart: LR, TB, REQ_PIXELS */
#define QSEED                   0xa00
#define QSEED_OP_MODE           (QSEED + 0x04)
#define QSEED_PHASE_STEP_Y_H    (QSEED + 0x10)
#define QSEED_PHASE_STEP_Y_V    (QSEED + 0x14)
#define QSEED_PHASE_STEP_UV_H   (QSEED + 0x18)
#define QSEED_PHASE_STEP_UV_V   (QSEED + 0x1c)
#define QSEED_PRELOAD           (QSEED + 0x20)
#define QSEED_SRC_SIZE_Y_RGB_A  (QSEED + 0x40)
#define QSEED_SRC_SIZE_UV       (QSEED + 0x44)
#define QSEED_DST_SIZE          (QSEED + 0x48)
#define QSEED_PHASE_INIT_Y_H    (QSEED + 0x90)          /* ... Y_V, UV_H, UV_V after it */
/* display fetch QoS for the linear real-time update pipe (sdmmagpie's values; boot-arg fb_qos=0 turns it off) */
#define SSPP_DANGER_LUT         0x060
#define SSPP_SAFE_LUT           0x064
#define SSPP_QOS_CTRL           0x06c
#define SSPP_CREQ_LUT_0         0x074
#define SSPP_CREQ_LUT_1         0x078
#define SSPP_CDP_CNTL           0x134
#define QOS_CREQ_LINEAR_LO      0x22223357u
#define QOS_CREQ_LINEAR_HI      0x00112222u
#define QOS_DANGER_LINEAR       0x0000000fu
#define QOS_SAFE_LINEAR         0x0000fff8u
#define QOS_CTRL_DANGER_SAFE_EN 1u
#define QOS_CDP_ENABLE          (1u << 0)
#define QOS_CDP_PRELOAD_64      (1u << 3)
#define DPU_VBIF_OFF            0xb0000u
#define DPU_VBIF_LEN            0x2008u
#define DPU_TOP_OFF             0x1000u
#define VBIF_RP_REMAP_000       0x550u
#define VBIF_LVL_REMAP_000      0x590u
#define TOP_CLK_FORCE_VIG0      0x2acu
/* fb_video_pipe: the video's plane (NV12) on VIG1 under the UI's surface on VIG0, one flush (iokit/fb_video.h arithmetic). */
#define DPU_VIG1                0x7000u
#define DPU_LM0                 0x45000u
#define TOP_CLK_FORCE_VIG1      0x2b4u
#define DPU_FLUSH_VIDEO_BITS    (0x00020043u)   /* VIG0/VIG1 (bits 0,1), LM0 (6), CTL (17) */
#define CTL_LAYER_LM0           0x000u
#define CTL_LAYER_VIDEO         ((1u << 24) | 4u << 3 | 5u)
#define LM_STAGE2               0x050u
#define LM_STAGE3               0x068u
#define LM_BLEND_VIDEO_OP       0x100u
#define LM_BLEND_UI_OP          0x600u
#define LM_CONST_ALPHA_OPAQUE   0x00ff0000u
#define SRC_FORMAT_NV12         0x0192923fu
#define SRC_UNPACK_NV12         0x00000201u
#define SRC_OP_PE_OVERRIDE      0x80000000u
#define SCALER_OP_NV12          0x83035001u
#define SCALER_OP_RGB_ALPHA     0xa0034401u
#define CSC10_OP_YUV            0x3u
#define CSC_OP                  0x1a00u
#define CSC_MATRIX_FIRST        0x1a04u
#define SSPP_SRC1_ADDR          0x018u
#define SSPP_SRC_YSTRIDE1       0x028u
#define SSPP_SRC_FORMAT         0x030u
#define SSPP_SRC_UNPACK         0x034u
#define SSPP_SRC_OP_MODE        0x038u
#define SSPP_OUT_SIZE           0x00cu
#define SSPP_OUT_XY             0x010u
#define FB_VIDEO_RING           3u
#define FB_VIDEO_MAX_W          1920u
#define FB_VIDEO_MAX_H          1088u
#define FB_VIDEO_MAX_SIDE       1920u
#define FB_VIDEO_UV_ALIGN       64u
#define FB_VIDEO_UPSCALE_MAX    20u
#define FB_VIDEO_DOWNSCALE_MAX  4u
#define FB_VIDEO_PHASE_SHIFT    21
struct fb_video_plan {
	uint32_t luma, chroma, src_w, src_h, dst_x, dst_y, dst_w, dst_h, step[4];
};
static TUNABLE(uint32_t, gVideoPipe, "fb_video_pipe", 0);
static const uint32_t video_regs[] = { 0x000, 0x008, 0x00c, 0x010, 0x014, 0x018, 0x024, 0x028, 0x030, 0x034, 0x038,
	0x100, 0x104, 0x108, 0x110, 0x114, 0x118, 0x120, 0x124, 0x128,
	0xa04, 0xa10, 0xa14, 0xa18, 0xa1c, 0xa20, 0xa40, 0xa44, 0xa48, 0xa90, 0xa94, 0xa98, 0xa9c,
	CSC_OP, 0x1a04, 0x1a08, 0x1a0c, 0x1a10, 0x1a14, 0x1a18, 0x1a1c, 0x1a20, 0x1a24, 0x1a28, 0x1a2c, 0x1a30, 0x1a34, 0x1a38,
	0x1a3c, 0x1a40, 0x1a44 };
#define VIDEO_WORDS (sizeof(video_regs) / sizeof(video_regs[0]))
static const uint32_t csc10_601l[17] = {
	0x00000254, 0x02540331, 0x1e601f37, 0x04090254, 0x00000000,
	0x004003ac, 0x004003c0, 0x004003c0, 0x000003ff, 0x000003ff,
	0x000003ff, 0x0000ffc0, 0x0000fe00, 0x0000fe00, 0x00000000,
	0x00000000, 0x00000000,
};
static volatile uint32_t * gVig1Regs, * gLm0Regs, * gVidTopRegs, * gVidCtlRegs;
static bool gVideoOpened, gVideoOn, gVideoSlotsFailed;
static bool videoSlotsMake(void);
static uint32_t gVideoSaved[VIDEO_WORDS], gVideoLm[4], gVideoCtl;
static MiniIOSurfaceLowBuffer gVideoSlot[FB_VIDEO_RING];
static unsigned gVideoNext;
static uint32_t gVideoShown, gVideoFlushBits, gFlushCheckMask = 1;
static inline uint32_t fb_video_uv_offset(uint32_t w, uint32_t h) { return (w * h + FB_VIDEO_UV_ALIGN - 1) / FB_VIDEO_UV_ALIGN * FB_VIDEO_UV_ALIGN; }
static inline bool fb_video_fits(uint32_t w, uint32_t h)
{
	uint32_t maxb = FB_VIDEO_MAX_W * FB_VIDEO_MAX_H + FB_VIDEO_MAX_W * FB_VIDEO_MAX_H / 2;
	uint32_t uv = fb_video_uv_offset(w, h);

	return w >= 2 && h >= 2 && !(w & 1) && !(h & 1) && w <= FB_VIDEO_MAX_SIDE && h <= FB_VIDEO_MAX_SIDE &&
	    uv + w * (h / 2) <= maxb;
}
static const uint8_t qos_rt_remap[8] = { 3, 3, 4, 4, 5, 5, 6, 6 };
static TUNABLE(uint32_t, gFbQos, "fb_qos", 1);
/*
 * Boot-arg fb_scanout (1 by default, with flipping): a frame that is the window server's one surface over the whole
 * display, made in one piece for it (MiniIOSurfaceSetScanout), is not copied at all -- the pipe fetches the surface
 * itself and its scaler stretches it to the panel, as Android's display driver shows its frames. The copy took the
 * presenter 2-4 ms of a frame on the A78s (its helpers on several of them at once, above the interface's threads) and
 * kept the kernel at a second of processor time in two; the phone ran at 85 C, its cores held at 1.2-1.5 GHz.
 */
static TUNABLE(uint32_t, gScanout, "fb_scanout", 1);
/*
 * Boot-arg fb_ubwc=0 turns it off (default 1; needs fb_scanout, the display fetches the surface): the window server's
 * surface of the display's size is made compressed (MiniIOSurface.cpp, fb_ubwc.h): its pixels in UBWC, the flag plane
 * after them, the display reads both (fb_ubwc_plan below; UBWC_STATIC 0x10 and the GPU's rb_nc_mode_cntl as UBWC 2.0).
 */
static TUNABLE(uint32_t, gUbwc, "fb_ubwc", 1);
static TUNABLE(uint32_t, gUbwcSwizzle, "fb_ubwc_swizzle", FB_UBWC_SWIZZLE);
static struct {
	bool on;                        /* the compressed writes are on the pipe: the next linear frame puts the saved ones back */
	bool saved;                     /* regs hold the firmware's values */
	uint32_t regs[FB_UBWC_SAVED];
	uint32_t format, opmode;        /* the firmware's SRC_FORMAT and SRC_OP_MODE, for fb_ubwc_plan */
} gUbwcPipe;
/*
 * UBWC_STATIC (0x144 from the MDP's base): the setting of the whole decoder. sm7150's is a version 3 decoder
 * (0x58 reads 0x30000001) which for UBWC 2.0 data takes the vendor driver's value 0x10 (no swizzle, bank bit 1 at
 * bit 4 as the device tree says); the firmware leaves 0x1430, a UBWC 3.0 layout.
 */
#define SM7150_UBWC_STATIC      0x10u
static volatile uint32_t * gMdpBaseRegs;        /* the MDP's first page: UBWC decoder version and UBWC_STATIC */
static unsigned gUbwcLogged;

/* The display's registers for a compressed surface, saved before the first one and put back for a linear one. */
static void
ubwcPipeRestore(volatile uint32_t * pipe)
{
	if (!gUbwcPipe.on) {
		return;
	}
	for (unsigned i = 0; i < FB_UBWC_SAVED; i++) {
		pipe[fb_ubwc_saved_regs[i] / 4] = gUbwcPipe.regs[i];
	}
	pipe[SSPP_SRC_FORMAT / 4] = gUbwcPipe.format;
	__builtin_arm_dsb(0xf);
	gUbwcPipe.on = false;
}

static void
ubwcPipeShow(volatile uint32_t * pipe, const struct fb_ubwc_layout * l, uint32_t base)
{
	struct fb_ubwc_write w[FB_UBWC_WRITES];
	unsigned n;

	if (!gUbwcPipe.saved) {
		for (unsigned i = 0; i < FB_UBWC_SAVED; i++) {
			gUbwcPipe.regs[i] = pipe[fb_ubwc_saved_regs[i] / 4];
		}
		gUbwcPipe.format = pipe[SSPP_SRC_FORMAT / 4];
		gUbwcPipe.opmode = pipe[FB_UBWC_OP_MODE / 4];
		gUbwcPipe.saved = true;
	}
	n = fb_ubwc_plan(l, base, gUbwcPipe.format, gUbwcPipe.opmode, true, gUbwcSwizzle, w);
	gUbwcPipe.on = true;
	for (unsigned i = 0; i < n; i++) {
		pipe[w[i].off / 4] = w[i].val;
	}
	if (gMdpBaseRegs != NULL) {
		uint32_t was = gMdpBaseRegs[0x144 / 4];

		if (was != SM7150_UBWC_STATIC) {
			gMdpBaseRegs[0x144 / 4] = SM7150_UBWC_STATIC;
		}
		if (gUbwcLogged == 0) {
			IOLog("MiniIOMobileFramebuffer: fb_ubwc: decoder version %#x, UBWC_STATIC was %#x now %#x, swizzle %u\n",
			    gMdpBaseRegs[0x58 / 4], was, gMdpBaseRegs[0x144 / 4], gUbwcSwizzle);
		}
	}
	pipe[0x138 / 4] = 1u << 31;      /* (SSPP_UBWC_ERROR_STATUS: cleared as sde does on each format) */
	if (gUbwcLogged++ < 4) {
		IOLog("MiniIOMobileFramebuffer: fb_ubwc: frame %u: static ctrl %#x fetch %#x unpack %#x opmode %#x, UBWC error %#x\n",
		    gUbwcLogged, pipe[FB_UBWC_STATIC_CTRL / 4], pipe[FB_UBWC_FETCH_CONFIG / 4], pipe[FB_UBWC_SRC_UNPACK / 4],
		    pipe[FB_UBWC_OP_MODE / 4], pipe[0x138 / 4]);
	}
	__builtin_arm_dsb(0xf);
}
#define INTF_INTR_CLEAR         0x1c8
extern "C" void loader_screen_shown(uint64_t phys);
extern "C" void loader_screen_shown_frame(uint64_t phys, uint32_t width, uint32_t height, uint32_t stride);
extern "C" void hakios_mmio_watch(const char * name, uint32_t phys);
extern "C" void hakios_cpufreq_hint(void);   /* board/adreno.c: "THE BUS HUNG" */
#define CTL_INTF_FLUSH          0x110
#define CTL_FLUSH_INTF          (1u << 31)              /* (dpu_hw_ctl.c: INTF_IDX, with CTL_INTF_FLUSH's bit for the interface) */
class IOMobileFramebuffer;
static IOMobileFramebuffer * gFlipping;         /* the one that flips, for hakios_display_quiesce() */
static volatile bool gDisplayDark;              /* the panel is asleep: no flushes, frames accepted */

static inline uint64_t
micros(uint64_t absolute)
{
	uint64_t ns;

	absolutetime_to_nanoseconds(absolute, &ns);
	return ns / 1000;
}

static inline uint32_t
refreshHz(void)
{
	return gRefreshHz >= 1 && gRefreshHz <= 240 ? gRefreshHz : kFBRefreshHz;
}
static inline uint32_t
recStep(void)
{
	return gRecStep >= 2 && gRecStep <= 8 ? gRecStep : 3;
}
#define REC_STEP        recStep()

/*
 * The panel's own refresh (boot-arg fb_scan, on by default; bsd/dev/board/adreno.c says where it is
 * read from). A command-mode panel: at each of its refreshes the display controller
 * reads this framebuffer out to it, top to bottom, in about half a refresh, and leaves it alone the
 * rest. Redwood's is a video one, read out all the time but its blanking (8.23 of 8.34 ms): a band then
 * has a refresh's time between its two readouts, the next band a line later. Without this its frames
 * were written whenever they came, and with frames coming faster than 60 a second the panel showed
 * bands of the frame before. Two things follow from knowing when:
 *   - the refresh told to the window server (the "vsync" of the user client below) is the panel's,
 *     not a timer of ours that drifts against it: a frame now and then shown twice and the next not
 *     at all is what such a drift looks like;
 *   - every band of rows of a frame is written only between the readout of it before (already
 *     read, the band may change) and the next (it must be done by then), all bands for the same
 *     next readout, the frame's target: that readout shows all of the new frame, none of it torn.
 * The model: a readout began at `start` (the counter said `frame`), they come every `period`, and a
 * line takes `line_ticks` to read out. It is kept up to date from the counters (scanObserve()).
 */
extern "C" bool hakios_display_scan_start(void);
extern "C" bool hakios_display_scan(uint32_t * frame, uint32_t * line);
extern "C" bool hakios_display_scan_video(void);
static TUNABLE(uint32_t, gScan, "fb_scan", 1);
/* fb_scan_lead=US: the first lead from a frame's start to its target, 1000 to 8000 microseconds (default 2000) */
static TUNABLE(uint32_t, gScanLeadUs, "fb_scan_lead", 2000);

struct panel_scan {
	bool            ok;
	uint32_t        lines;          /* lines a readout */
	uint64_t        line_ticks;     /* absolute time a line */
	uint64_t        period;         /* absolute time from one readout to the next */
	uint64_t        start;          /* when the latest readout seen began */
	uint32_t        frame;          /* ... and the frame counter during it */
	uint64_t        ref_start;      /* the first readout seen, for the period */
	uint32_t        ref_frame;
};
static struct panel_scan gPanel;
#define SCAN_MARGIN_US  250             /* kept between a band's writing and the readout of it */

static inline uint64_t usToAbs(uint64_t us);

/*
 * The panel's refresh as an interrupt (boot-arg fb_te_vsync=1; opt-in): SM7150 SDE 5.x's INTF tear check raises
 * RD_PTR once a refresh; each interrupt's time becomes the model's start and the smoothed distance its period, so
 * that the vsync told to the window server and the presenter's targets follow the panel. Timer fallback after
 * 100 ms without an interrupt.
 */
extern "C" bool hakios_display_te_start(void (*callback)(uint64_t at));
extern "C" bool hakios_display_te_alive(void);
extern "C" void hakios_display_te_info(uint64_t *irqs, uint64_t *spurious, uint32_t *status, uint32_t *enable, uint32_t *line, uint32_t *tear);
static TUNABLE(uint32_t, gTeVsync, "fb_te_vsync", 0);
#define TE_SILENT_US    100000
struct te_state {
	bool            started, fed, silent;
	volatile uint64_t irqAt;
	uint64_t        startedAt, seenAt, t0, n0;
	uint64_t        count, coalesced, period;
	uint32_t        good;
	uint64_t        pMin, pMax, pSum, pN;
	uint64_t        logAt, logCount;
};
static te_state gTe;
static thread_call_t gTeCall, gTeTickCall;

static void
teIrq(uint64_t at)
{
	gTe.irqAt = at;
	if (gTeCall != NULL) {
		thread_call_enter(gTeCall);
	}
}

static void teLog(uint64_t now);

static void
teWatch(void)
{
	uint64_t now = mach_absolute_time(), last = gTe.irqAt;

	if (!gTe.started) {
		return;
	}
	teLog(now);
	if (!hakios_display_te_alive() || now - (last != 0 ? last : gTe.startedAt) > usToAbs(TE_SILENT_US)) {
		if (gTe.fed && gPanel.ok) {
			gPanel.ok = false;
		}
		gTe.good = 0;
		if (!gTe.silent) {
			gTe.silent = true;
			IOLog("MiniIOMobileFramebuffer: vsync: no TE interrupt for %u ms (%llu so far%s): the timer carries the vsync\n",
			    TE_SILENT_US / 1000, gTe.count, hakios_display_te_alive() ? "" : ", the interrupt was given up");
		}
	}
}

static void
teLog(uint64_t now)
{
	uint64_t nominal, ns, irqs, spur;
	uint32_t status, enable, line, tear;
	int64_t drift;

	if (gTe.logAt == 0) {
		gTe.logAt = now;
		return;
	}
	if (now - gTe.logAt < usToAbs(5000000)) {
		return;
	}
	nanoseconds_to_absolutetime(NSEC_PER_SEC / refreshHz(), &nominal);
	drift = (int64_t) (gTe.seenAt - gTe.t0) - (int64_t) (gTe.n0 * nominal);
	absolutetime_to_nanoseconds(drift < 0 ? (uint64_t) -drift : (uint64_t) drift, &ns);
	hakios_display_te_info(&irqs, &spur, &status, &enable, &line, &tear);
	IOLog("MiniIOMobileFramebuffer: vsync: %llu TE interrupts (%llu in 5 s, %llu coalesced), period %llu us, "
	    "timer drift corrected: a free-running %u Hz timer would be %s%llu us off the panel since %llu refreshes, "
	    "%llu timer fallbacks; irq handler %llu runs %llu not ours, mdp status %#x enable %#x, pp0 line counter %u tear check %u\n",
	    gTe.count, gTe.count - gTe.logCount, gTe.coalesced, micros(gTe.pN ? gTe.pSum / gTe.pN : 0), refreshHz(),
	    drift < 0 ? "-" : "", ns / 1000, gTe.n0, gTe.silent ? 1 : 0, irqs, spur, status, enable, line, tear);
	gTe.logAt = now;
	gTe.logCount = gTe.count;
	gTe.pMin = gTe.pMax = gTe.pSum = gTe.pN = 0;
}

static void
teTick(thread_call_param_t unused0, thread_call_param_t unused1)
{
	uint64_t at;

	(void) unused0;
	(void) unused1;
	teWatch();
	clock_interval_to_deadline(250, NSEC_PER_MSEC, &at);
	thread_call_enter_delayed(gTeTickCall, at);
}

static void
teThread(thread_call_param_t unused0, thread_call_param_t unused1)
{
	uint64_t at = gTe.irqAt, now = mach_absolute_time(), nominal, p;
	uint64_t k = 1;

	(void) unused0;
	(void) unused1;
	if (at == 0 || at == gTe.seenAt) {
		return;
	}
	nanoseconds_to_absolutetime(NSEC_PER_SEC / refreshHz(), &nominal);
	p = gTe.period != 0 ? gTe.period : nominal;
	if (gTe.seenAt != 0) {
		uint64_t dt = at - gTe.seenAt, diff;

		k = (dt + p / 2) / p;
		diff = dt > k * p ? dt - k * p : k * p - dt;
		if (k >= 1 && k < 16 && diff < p / 5) {
			if (k > 1) {
				gTe.coalesced += k - 1;
			} else {
				uint64_t gain = gTe.good < 16 ? 4 : 32;

				gTe.period = gTe.period != 0 ? (dt > gTe.period ? gTe.period + (dt - gTe.period) / gain :
				    gTe.period - (gTe.period - dt) / gain) : dt;
				gTe.good++;
				gTe.pMin = gTe.pMin == 0 || dt < gTe.pMin ? dt : gTe.pMin;
				gTe.pMax = dt > gTe.pMax ? dt : gTe.pMax;
				gTe.pSum += dt;
				gTe.pN++;
			}
		} else {
			gTe.good = 0;
			gTe.t0 = 0;
		}
	}
	if (gTe.t0 == 0) {
		gTe.t0 = at;
		gTe.n0 = 0;
	} else {
		gTe.n0 += k;
	}
	gTe.seenAt = at;
	gTe.count++;
	if (gTe.fed && gTe.period != 0) {
		gPanel.line_ticks = gTe.period * 52 / 100 / (gPanel.lines != 0 ? gPanel.lines : 1);
		gPanel.period = gTe.period;
		gPanel.start = at;
		gPanel.frame = (uint32_t) gTe.count;
		if (gTe.good >= 8 && gPanel.lines != 0) {
			if (gTe.silent) {
				IOLog("MiniIOMobileFramebuffer: vsync: TE interrupts are back\n");
			}
			gTe.silent = false;
			gPanel.ok = true;
		}
	}
	teLog(now);
}


static inline uint64_t
usToAbs(uint64_t us)
{
	uint64_t t;

	nanoseconds_to_absolutetime(us * NSEC_PER_USEC, &t);
	return t;
}

/* Read the counters once; while a readout is going on, it says exactly when it began. */
static void
scanObserve(void)
{
	uint32_t frame, line;
	uint64_t now;

	teWatch();
	if (gTe.fed) {
		return;
	}
	if (!gPanel.ok || !hakios_display_scan(&frame, &line)) {
		gPanel.ok = false;
		return;
	}
	now = mach_absolute_time();
	if (line < 8 || line > gPanel.lines) {
		return;                         /* between two readouts (the counter stands at 1) */
	}
	gPanel.start = now - (uint64_t) line * gPanel.line_ticks;
	gPanel.frame = frame;
	if (frame - gPanel.ref_frame >= 240) {   /* four seconds and more: the period, to a part in 10^5 */
		gPanel.period = (gPanel.start - gPanel.ref_start) / (frame - gPanel.ref_frame);
	}
}

/* The first readout to begin at `after` or later. */
static uint64_t
scanNextStart(uint64_t after)
{
	uint64_t start = gPanel.start, period = gPanel.period;

	if (after <= start) {
		return start;
	}
	return start + (after - start + period - 1) / period * period;
}

/*
 * Before rows [y0, y1) are written for the readout that begins at `target`: wait until the readout
 * before it has read them. Says false if it is too late for them to be in time (the readout of
 * them in `target` begun or about to): written then, the frame is torn there.
 */
static bool
scanWaitRows(int32_t y0, int32_t y1, uint64_t target)
{
	uint64_t open, now = mach_absolute_time(), margin = usToAbs(SCAN_MARGIN_US);

	if (target == 0 || y1 <= y0) {
		return true;
	}
	open = target - gPanel.period + (uint64_t) y1 * gPanel.line_ticks + margin;
	if (now < open && open - now < gPanel.period) {
		clock_delay_until(open);
		now = mach_absolute_time();
	}
	return now + margin < target + (uint64_t) y0 * gPanel.line_ticks;
}

/* ... and after: were they written in time? */
static inline bool
scanInTime(int32_t y0, uint64_t target)
{
	return target == 0 || mach_absolute_time() <= target + (uint64_t) y0 * gPanel.line_ticks;
}

struct rec_header {
	char     magic[8];              /* "RWREC003" */
	uint32_t width, height;
	uint32_t frames;
	uint32_t oldest;                /* the place of the oldest frame (rec_ring; 0 until the memory has once been full) */
	uint64_t began;                 /* when the first frame was recorded, in nanoseconds of the kernel's time */
};
struct rec_frame {
	uint64_t nanoseconds;           /* since the first frame of the recording */
};

extern "C" uint64_t loader_recording[3];        /* { physical address, bytes, kernel address }: osfmk/arm64/loader_return.c */

/*
 * The panel's light made in software (bsd/dev/board/backlight.c, backend soft: a machine whose panel's
 * light cannot be set, QEMU among them): the frame is drawn into a copy in memory (as with fb_double)
 * and darkened on its way to the panel, so that a new level can be shown at once from that copy, also
 * when no new frame comes.
 */
extern "C" bool hakios_backlight_soft(void);
extern "C" uint32_t hakios_backlight_dim(void);
extern "C" void hakios_backlight_set_redraw(void (*redraw)(void));
extern "C" bool hakios_night_shift(uint16_t *r, uint16_t *g, uint16_t *b);

static inline uint32_t
dimPixel(uint32_t pixel, uint32_t dim)
{
	uint32_t rb = ((pixel & 0x00ff00ffu) * dim >> 8) & 0x00ff00ffu;
	uint32_t ga = (((pixel >> 8) & 0x00ff00ffu) * dim) & 0xff00ff00u;

	return rb | ga;
}

/* Rows from the copy in memory to the panel: as they are, or darkened (aligned 32-bit stores only). */
static void
toPanel(uint8_t * to, const uint8_t * from, size_t bytes)
{
	uint32_t dim = hakios_backlight_dim();

	if (dim >= 256) {
		memcpy(to, from, bytes);
		return;
	}
	volatile uint32_t * out = (volatile uint32_t *) to;
	const uint32_t * in = (const uint32_t *) from;

	for (size_t i = 0, n = bytes / 4; i < n; i++) {
		out[i] = dimPixel(in[i], dim);
	}
}

static uint32_t
swapWord(const uint8_t * swap, unsigned offset)
{
	uint32_t value;

	memcpy(&value, swap + offset, sizeof(value));
	return value;
}

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */


static inline uint32_t fb_rd(volatile uint32_t *b, uint32_t off) { return b[off / 4]; }
static inline void fb_wr(volatile uint32_t *b, uint32_t off, uint32_t v) { b[off / 4] = v; }
extern "C" void fb_loader_log(const char *line) { loader_log_line(line); }

static void
fb_display_probe(uint8_t *base, uint32_t width, uint32_t height, uint32_t row_bytes)
{
	uint32_t v = 0, i;
	char line[200];

	if (!PE_parse_boot_argn("fbprobe", &v, sizeof(v)) || !v) {
		return;
	}
	volatile uint32_t *gcc = (volatile uint32_t *) ml_io_map(0x00100000, 0x10000);
	volatile uint32_t *dispcc = (volatile uint32_t *) ml_io_map(0x0af00000, 0x4000);
	volatile uint32_t *mdp = (volatile uint32_t *) ml_io_map(0x0ae01000, 0x90000);
	volatile uint32_t *dsi = (volatile uint32_t *) ml_io_map(0x0ae94000, 0x1000);
	if (gcc == NULL || dispcc == NULL || mdp == NULL || dsi == NULL) {
		loader_log_line("fbprobe: map failed\n");
		return;
	}
	snprintf(line, sizeof(line), "fbprobe: gcc disp_ahb=%#x dispcc gdsc=%#x ahb=%#x mdp_clk=%#x pclk0=%#x\n",
	    fb_rd(gcc, 0xb00c), fb_rd(dispcc, 0x3000), fb_rd(dispcc, 0x2080), fb_rd(dispcc, 0x2000), fb_rd(dispcc, 0x2004));
	loader_log_line(line);
	if (!(fb_rd(gcc, 0xb00c) & 1)) {
		fb_wr(gcc, 0xb00c, fb_rd(gcc, 0xb00c) | 1);
		delay_for_interval(10000, NSEC_PER_USEC);
	}
	if (fb_rd(dispcc, 0x2080) & 0x80000000u) {
		fb_wr(dispcc, 0x2080, fb_rd(dispcc, 0x2080) | 1);
		delay_for_interval(10000, NSEC_PER_USEC);
	}
	snprintf(line, sizeof(line), "fbprobe: after clocks gcc=%#x dispcc_gdsc=%#x ahb=%#x\n",
	    fb_rd(gcc, 0xb00c), fb_rd(dispcc, 0x3000), fb_rd(dispcc, 0x2080));
	loader_log_line(line);

	/* force all 5 SSPP clocks on and read their state */
	static const uint32_t ctl_off[5] = { 0x2ac, 0x2b4, 0x2ac, 0x2b4, 0x2bc };
	static const uint32_t ctl_bit[5] = { 0, 0, 8, 8, 8 };
	static const uint32_t sspp_base[5] = { 0x04000, 0x06000, 0x24000, 0x26000, 0x28000 };
	static const char *const sspp_name[5] = { "vig0", "vig1", "dma0", "dma1", "dma2" };
	for (i = 0; i < 5; i++) {
		uint32_t was = fb_rd(mdp, ctl_off[i]);
		if (!(was & (1u << ctl_bit[i]))) {
			fb_wr(mdp, ctl_off[i], was | (1u << ctl_bit[i]));
			delay_for_interval(50, NSEC_PER_USEC);
		}
		volatile uint32_t *s = mdp + sspp_base[i] / 4;
		snprintf(line, sizeof(line), "fbprobe: %s clkctl=%#x size=%#x xy=%#x outsz=%#x src0=%#x src1=%#x stride=%#x fmt=%#x fetch=%#x multi=%#x\n",
		    sspp_name[i], fb_rd(mdp, ctl_off[i]), fb_rd(s, 0x00), fb_rd(s, 0x08), fb_rd(s, 0x0c), fb_rd(s, 0x14), fb_rd(s, 0x18),
		    fb_rd(s, 0x24), fb_rd(s, 0x30), fb_rd(s, 0x48), fb_rd(s, 0x170));
		loader_log_line(line);
		if (!(was & (1u << ctl_bit[i]))) {
			fb_wr(mdp, ctl_off[i], was);
		}
	}
	/* CTL blocks: catalog ctl0 at mdp base + 0x1000 = abs 0xae02000 */
	for (i = 0; i < 6; i++) {
		volatile uint32_t *c = mdp + 0x1000 / 4 + i * 0x200 / 4;
		uint32_t la = fb_rd(c, 0x00), top = fb_rd(c, 0x14), flush = fb_rd(c, 0x18), start = fb_rd(c, 0x1c);
		uint32_t ia = fb_rd(c, 0xf4), da = fb_rd(c, 0xe8), pa = fb_rd(c, 0xfc), pipe = fb_rd(c, 0x12c), layer = fb_rd(c, 0x130),
		    im = fb_rd(c, 0x134);
		if (la || top || flush || start || ia || da || pa || pipe || layer || im) {
			snprintf(line, sizeof(line), "fbprobe: ctl%u l0=%#x top=%#x flush=%#x start=%#x intf_act=%#x dsc_act=%#x fetch_act=%#x pipe_act=%#x layer_act=%#x intf_master=%#x\n",
			    i, la, top, flush, start, ia, da, pa, pipe, layer, im);
			loader_log_line(line);
		}
	}
	/* INTF1 = catalog intf_1 at 0xae6b800 (qcom,sde-intf-off[1] 0x6b800 + mdp base) */
	volatile uint32_t *it = mdp + 0x6a800 / 4;
	snprintf(line, sizeof(line), "fbprobe: intf1 te=%#x cfg=%#x hsync=%#x vsync=%#x vstart=%#x vend=%#x hctl=%#x cmdtrig=%#x fmt=%#x cnten=%#x status=%#x mux=%#x\n",
	    fb_rd(it, 0x000), fb_rd(it, 0x004), fb_rd(it, 0x008), fb_rd(it, 0x00c), fb_rd(it, 0x01c), fb_rd(it, 0x024), fb_rd(it, 0x03c),
	    fb_rd(it, 0x084), fb_rd(it, 0x090), fb_rd(it, 0x0a8), fb_rd(it, 0x26c), fb_rd(it, 0x25c));
	loader_log_line(line);
	snprintf(line, sizeof(line), "fbprobe: intf1 avr ctl=%#x mode=%#x trig=%#x vtot=%#x tear sel=%#x chk=%#x sync=%#x h=%#x wr=%#x init=%#x int=%#x thr=%#x pos=%#x rd=%#x wrp=%#x out=%#x line=%#x auto=%#x\n",
	    fb_rd(it, 0x270), fb_rd(it, 0x274), fb_rd(it, 0x278), fb_rd(it, 0x27c), fb_rd(it, 0x280), fb_rd(it, 0x284), fb_rd(it, 0x288),
	    fb_rd(it, 0x28c), fb_rd(it, 0x290), fb_rd(it, 0x294), fb_rd(it, 0x298), fb_rd(it, 0x29c), fb_rd(it, 0x2a0), fb_rd(it, 0x2a4),
	    fb_rd(it, 0x2a8), fb_rd(it, 0x2ac), fb_rd(it, 0x2b0), fb_rd(it, 0x2b4));
	loader_log_line(line);
	uint32_t f0 = fb_rd(it, 0x0ac), l0 = fb_rd(it, 0x0b0);
	delay_for_interval(100000, NSEC_PER_USEC);
	uint32_t f1 = fb_rd(it, 0x0ac), l1 = fb_rd(it, 0x0b0);
	snprintf(line, sizeof(line), "fbprobe: intf1 counters frame %u->%u line %u->%u\n", f0, f1, l0, l1);
	loader_log_line(line);
	/* DSI0 */
	snprintf(line, sizeof(line), "fbprobe: dsi0 ver=%#x ctrl=%#x status=%#x dma=%#x int=%#x\n", fb_rd(dsi, 0x000), fb_rd(dsi, 0x004),
	    fb_rd(dsi, 0x008), fb_rd(dsi, 0x03c), fb_rd(dsi, 0x110));
	loader_log_line(line);
	if (v == 2) {
		for (uint32_t y = 0; y < height; y++) {
			volatile uint64_t *row = (volatile uint64_t *)(base + (size_t) y * row_bytes);
			for (uint32_t x = 0; x < width / 2; x++) {
				row[x] = 0xff00ff00ff00ff00ULL;   /* BGRA green, opaque */
			}
		}
		__asm__ volatile("dsb sy" ::: "memory");
		loader_log_line("fbprobe: filled screen green\n");
	}
	/* CTL0 deeper if it is active */
	volatile uint32_t *c0 = mdp + 0x1000 / 4;
	snprintf(line, sizeof(line), "fbprobe: ctl0 ext l1=%#x l2=%#x l3=%#x ext0=%#x ext1=%#x ext2=%#x ext3=%#x intf_flush=%#x periph=%#x dsc_flush=%#x\n",
	    fb_rd(c0, 0x04), fb_rd(c0, 0x08), fb_rd(c0, 0x0c), fb_rd(c0, 0x40), fb_rd(c0, 0x44), fb_rd(c0, 0x48), fb_rd(c0, 0x4c),
	    fb_rd(c0, 0x110), fb_rd(c0, 0x128), fb_rd(c0, 0x104));
	loader_log_line(line);
}

struct RowJob;

class IOMobileFramebuffer : public IOService
{
	OSDeclareDefaultStructors(IOMobileFramebuffer);

public:
	IOLock *        fLock;
	IOLock *        fFlipLock;
	bool            fFlipQuiescing;
	uint8_t *       fBase;                  /* the boot framebuffer: the panel */
	uint8_t *       fBackBuffer;            /* RAM backbuffer for tear-free double buffering */
	IOBufferMemoryDescriptor * fBackBufferDescriptor;
	/*
	 * A frame of more than one layer is put together here, in RAM, and copied to the panel once (copyBackBuffer()):
	 * a layer over another reads what is under it, and read from the panel's memory -- device memory -- the frame of
	 * Maps' map under the window server's took 100-115 ms. Made the first time such a frame comes; fBackBuffer is this
	 * for that frame alone (fComposing), unless there is a back buffer anyway (fb_double, the soft backlight).
	 */
	uint8_t *       fComposeBuffer;
	IOBufferMemoryDescriptor * fComposeDescriptor;
	bool            fComposing;
	uint32_t        fPanelWidth, fPanelHeight, fRowBytes;
	uint32_t        fWidth, fHeight;        /* the display as user space sees it */
	MiniIOSurface * fDefaultSurface;
	uint32_t        fSwapID;
	uint32_t        fSwapsShown;
	uint32_t        fLayersShown;           /* which layers the last swap had a surface in */
	bool            fGraphics;              /* the text console has been told to stop */
	/*
	 * A frame goes to the panel when the GPU is done with it: a thread of ours waits for that
	 * and copies it there, and whoever made the frame is back at the next one meanwhile. One
	 * frame waits at a time: the swap after it is held, in SwapEnd, until this one is being
	 * copied to the panel. Whoever draws is so at most two frames ahead of the panel, and
	 * needs a third surface to be that: CoreAnimation makes itself a new one for every frame.
	 * By default two frames may wait (boot-arg fb_queue=1: one, as before): CoreAnimation draws on a
	 * clock of its own, and a SwapEnd held past its next tick makes that tick late, the clock going
	 * on from there (rc.jobs.fps: 28% of the frames over 16.7 ms with two, 33% with one).
	 */
	IOLock *        fSwapLock;              /* around the next five */
	uint8_t         fSwap[SWAP_QUEUE][SWAP_SIZE];   /* the swaps on their way to the panel (fb_queue), from fSwapFirst on */
	MiniIOSurface * fSwapSurfaces[SWAP_QUEUE][SWAP_LAYERS]; /* ... their surfaces, held from SwapEnd on: their maker may let go of them */
	uint32_t        fSwapFresh[SWAP_QUEUE];         /* ... and the layers each one gave anew (its own SWAP_LAYERS_SET) */
	/*
	 * The layers as they stand. A swap gives the layers it sets and takes away those it clears; the others stay as the
	 * swap before left them -- the window server hands an app's Metal layer (Maps: VectorKit's drawable) to the display
	 * as layer 0 under its own frame, layer 1, then swaps layer 1 alone while the app's picture stands still. Each swap
	 * queued here is made whole from this: every layer's surface and rectangles, SWAP_LAYERS_SET all of them.
	 */
	uint8_t         fLayers[SWAP_SIZE];
	uint32_t        fShowFresh;                     /* show(): the layers the swap being shown gave anew */
	unsigned        fSwapFirst, fSwapsWaiting;
	/*
	 * ... and not whenever the GPU happens to be done, but on a beat of the refresh rate
	 * (boot-arg fb_beat=0: at once): frames then follow each other at an even pace whatever
	 * each took to draw, as long as there is one for every beat. The beat is this driver's own.
	 * (CoreAnimation does not go by the refresh notifications of this driver -- it never asks
	 * for them -- but by a clock of its own at the rate it reads here; and where the panel's
	 * scan is nobody can read: the display block's register clock is off.) It starts with a
	 * frame that comes later than a beat and a half after the one before -- the first after a
	 * pause, or every one of a renderer that does not keep up, the software one: such a frame
	 * is shown at once, a beat would only make it later still -- and gives way by an eighth of
	 * what a frame is early or late, so that frames are ready some six milliseconds before
	 * their beat: neither a slow one nor a quick one then lands on the wrong side of it.
	 */
	uint64_t        fBeat;                  /* the beat the last frame was shown on */
	uint64_t        fReady;                 /* when the last frame was ready to be shown */
	uint32_t        fStatOnBeat;            /* frames that waited for a refresh, and for how long together */
	uint64_t        fStatBeatWait;
	uint32_t        fStatSurfaces[8];       /* the first different surfaces the bottom layer was given */
	uint32_t        fStatHeld, fStatLost;   /* swaps that waited for the one before; that gave up waiting */
	uint64_t        fSwapTime;              /* when the last swap was handed over */
	uint32_t        fStatSwapsLate;         /* swaps that came more than a refresh and a quarter after the one before (and no pause) */
	/*
	 * The same three for IOReport (MiniIOReport.cpp), as a phone's display driver has them: a channel group
	 * "Display", subgroup "Swaps", in the Field category (counts worth keeping in the device's analytics). These are
	 * never set back to zero; the ones above are, at every line of statistics.
	 */
	IOSimpleReporter * fReporter;
	uint64_t        fReportLate, fReportLost;
	uint64_t        fStatWaiting;           /* how long frames waited for the GPU here */
	struct {
		uint32_t sid, drawn;
	}               fShown[SHOWN_SLOTS];    /* show(): the GPU submission each surface was last shown after */
	unsigned        fShownNext;
	uint32_t        fStatStale, fStatStaleShown; /* swaps of a surface not drawn again since shown; still not after SWAP_NEW_MS */
	/* how the display is doing: frames and time spent drawing them here since fStatSince */
	uint32_t        fStatFrames;
	uint64_t        fStatSince, fStatDrawing;
	/* ... and how evenly: the time from each frame to the next, counted by the millisecond (the last count: longer) */
	uint64_t        fLastFrame;
	uint32_t        fFrameTimes[FRAME_TIMES + 1], fFramePauses, fFrameLongest;
	/* ... and second by second ("fps:" lines, fb_fps=1, the default): the frames shown in it, the time they moved
	 * (the frame-to-frame times under FRAME_PAUSE), the longest of those, how many were over 20 ms (a refresh
	 * missed at 60 a second) and over 34 (two missed) */
	uint64_t        fSecStart, fSecMoving;
	uint32_t        fSecFrames, fSecMovingFrames, fSecLongest, fSecLate, fSecLate2;
	/* flipping (gFlip): the buffers, the pipe's and the control path's registers, which buffer is on the panel and which
	 * is flushed and not yet taken; how many flips, how many of them flushed over one not yet taken */
	uint8_t *       fFlipVirt[FLIP_BUFFERS];
	uint64_t        fFlipPhys[FLIP_BUFFERS];
	size_t          fFlipBytes;
	unsigned        fFlipCount, fFront, fPending;
	volatile uint32_t * fPipeRegs;
	volatile uint32_t * fCtlRegs;
	volatile uint32_t * fIntfRegs;
	uint32_t        fPipePhys, fCtlPhys, fIntfPhys, fIntfIndex;
	MiniIOSurfaceLowBuffer fFlipLow[FLIP_BUFFERS];
	uint32_t        fFlipBit;
	uint32_t        fStatFlips, fStatFlipsOver, fStatUnderruns, fFlipChecks, fStatFlushPending;
	/* scanout (gScanout): the window server's surface on the panel, or flushed and not yet taken (each held, and its
	 * shownReading up, so that no GPU work draws into it while the controller may fetch it); the pipe as the firmware left it,
	 * and whether it is set for a scaled surface now (of what size and stride) */
	MiniIOSurface * fFrontSurface;
	MiniIOSurface * fPendingSurface;
	uint32_t        fPipeSaved[13];
	bool            fPipeScaled, fScanoutOK;
	uint32_t        fScaledW, fScaledH, fScaledStride;
	uint32_t        fStatScanned, fStatFlushLate;
	volatile uint32_t * fDsppRegs;          /* DSPP0: its PCC, the hardware colour matrix (Night Shift) */
	volatile uint32_t * fVbifRegs;          /* DPU VBIF: display fetch QoS remap */
	volatile uint32_t * fTopRegs;           /* DPU top block: the pipe's clock force for VBIF writes */
	uint32_t        fQosW, fQosH, fQosFormat;
	bool            fQosDone;
	bool            fNightOn, fPccFlush;    /* what is in the PCC now, and a flush owed for it */
	uint16_t        fNightR, fNightG, fNightB;
	/* boot-arg fb_diff=1: which pixels of the panel each frame changed (it costs: the panel's memory is slow to read) */
	bool            fDiff;
	uint64_t        fDiffPixels;
	uint32_t        fDiffLeft, fDiffTop, fDiffRight, fDiffBottom;
	/* the screen recording, if one was asked for */
	bool            fOver;                  /* fb_yuv: the layer drawn now goes over what is there, by its alpha */
	uint32_t *      fColumn;                /* drawLayer(): source column for every panel column */
	uint16_t *      fColumnWeight;          /* ... with fb_filter: how much of the column after it, of 256 */
	uint32_t *      fBlendRow;              /* ... and a row of the picture blended from two (fBlendRowSize pixels) */
	uint32_t        fBlendRowSize;
	uint8_t *       fRecBase;
	IOBufferMemoryDescriptor * fRecMemory;  /* (whose bytes those are: kept for as long as the kernel runs, the loader reads them after) */
	uint64_t        fRecSize, fRecUsed;
	uint64_t        fFirstFrame, fRecFirst; /* when the first frame was shown, and the first recorded */
	bool            fRecDone;
	bool            fRecWrapped;            /* (rec_ring) the memory has been full once: frames go over the oldest */

	virtual bool start(IOService * provider) APPLE_KEXT_OVERRIDE;
	void publishModes(void);
	MiniIOSurface * defaultSurface(void);
	void present(const uint8_t * swap);
	void show(const uint8_t * swap, MiniIOSurface ** surfaces);
	void presenter(void);
	static void presenterMain(void * self, wait_result_t result);
	void reportFrameTimes(void);
	void drawLayer(MiniIOSurface * s, const int32_t * src, const int32_t * dst);
	bool drawYUV(MiniIOSurface * s, const int32_t * src, const int32_t * dst);
	void drawRows(const struct RowJob * job, int32_t y0, int32_t y1, uint32_t * blendRow);
	void drawShare(const struct RowJob * job, unsigned share, uint32_t * blendRow);
	static void helperMain(void * self, wait_result_t result);
	void copyBackBuffer(void);
	void setNightShift(bool on, uint16_t r, uint16_t g, uint16_t b);
	void redrawForLight(void);
	static void lightChanged(void);
	static void lightCall(thread_call_param_t self, thread_call_param_t unused);
	thread_call_t   fLightCall;             /* (backend soft) the copy shown again at a new light */
	/* the scaling shared out (fb_threads): fThreads drawers, the presenter and fThreads - 1 helpers */
	unsigned        fThreads;
	IOLock *        fHelperLock;
	const struct RowJob * fHelperJob;
	uint64_t        fHelperGeneration;
	unsigned        fHelpersBusy, fHelpersStarted;
	uint32_t *      fHelperBlend[7];
	/* the panel's readout this frame is written for (0: no model, write at once), and how far ahead */
	uint64_t        fScanTarget, fScanLastTarget;
	uint64_t        fScanLead;
	volatile uint32_t fScanLate;            /* bands of the frame written too late for their readout */
	uint32_t        fScanCleanFrames, fStatScanLate, fStatScanFrames;
	void scanCalibrate(void);
	void record(MiniIOSurface * s);
	void flipStart(void);
	unsigned flipBack(void);
	bool pollFlipSettle(void);
	void flipSettle(void);
	void flipShow(unsigned buffer);
	void flipShowSurface(MiniIOSurface * s, uint64_t address);
	void pipeWrite(uint32_t offset, uint32_t value, const char * name);
	void pipeScaled(MiniIOSurface * s);
	void pipeUnscaled(void);
	void scanoutQos(uint32_t width, uint32_t height, uint32_t format);
	MiniIOSurface * scanoutOf(const uint8_t * swap, MiniIOSurface ** surfaces, uint64_t * address);
	MiniIOSurface * videoScanout(const uint8_t * swap, MiniIOSurface ** surfaces, uint64_t * address);
	void videoRestore(void);
public:
	void flipQuiesce(void);
	void flipDark(bool dark);
	virtual IOReturn configureReport(IOReportChannelList * channels, IOReportConfigureAction action, void * result,
	    void * destination) APPLE_KEXT_OVERRIDE;
	virtual IOReturn updateReport(IOReportChannelList * channels, IOReportUpdateAction action, void * result,
	    void * destination) APPLE_KEXT_OVERRIDE;
private:
	void startReporting(void);
};

OSDefineMetaClassAndStructors(IOMobileFramebuffer, IOService);

#define kReportSwapsShown       IOREPORT_MAKEID('S', 'w', 'a', 'p', 's', ' ', ' ', ' ')
#define kReportSwapsLate        IOREPORT_MAKEID('S', 'w', 'a', 'p', 'L', 'a', 't', 'e')
#define kReportSwapsLost        IOREPORT_MAKEID('S', 'w', 'a', 'p', 'L', 'o', 's', 't')

void
IOMobileFramebuffer::startReporting(void)
{
	fReporter = IOSimpleReporter::with(this, kIOReportCategoryField, kIOReportUnitEvents);
	if (fReporter == NULL) {
		return;
	}
	fReporter->addChannel(kReportSwapsShown, "Swaps shown");
	fReporter->addChannel(kReportSwapsLate, "Swaps late");
	fReporter->addChannel(kReportSwapsLost, "Swaps given up");
	if (IOReportLegend::addReporterLegend(this, fReporter, "Display", "Swaps") != kIOReturnSuccess) {
		OSSafeReleaseNULL(fReporter);
	}
}

IOReturn
IOMobileFramebuffer::configureReport(IOReportChannelList * channels, IOReportConfigureAction action, void * result,
    void * destination)
{
	IOReturn ret = IOService::configureReport(channels, action, result, destination);

	if (fReporter != NULL) {
		(void) fReporter->configureReport(channels, action, result, destination);
	}
	return ret;
}

IOReturn
IOMobileFramebuffer::updateReport(IOReportChannelList * channels, IOReportUpdateAction action, void * result,
    void * destination)
{
	IOReturn ret = IOService::updateReport(channels, action, result, destination);

	if (fReporter != NULL) {
		fReporter->setValue(kReportSwapsShown, (int64_t) fSwapsShown);
		fReporter->setValue(kReportSwapsLate, (int64_t) fReportLate);
		fReporter->setValue(kReportSwapsLost, (int64_t) fReportLost);
		(void) fReporter->updateReport(channels, action, result, destination);
	}
	return ret;
}

static IOMobileFramebuffer * gLightFramebuffer;      /* (backend soft) whom a new light is shown by */

static void
setNumber(OSDictionary * dict, const char * key, uint64_t value)
{
	OSNumber * n = OSNumber::withNumber(value, 32);

	if (n != NULL) {
		dict->setObject(key, n);
		n->release();
	}
}

/*
 * The modes of the display, the way CoreAnimation reads them (the properties TimingElements
 * and ColorElements; without a mode it draws nothing). One timing, the panel's size at
 * 60 Hz (boot-arg fb_hz=N: at N), with one colour mode, 8-bit RGB. The identifiers are what "the current mode"
 * (block 0x40) answers with.
 */
#define kFBTimingID     1
#define kFBColorID      1

void
IOMobileFramebuffer::publishModes(void)
{
	/*
	 * Darwin 26 takes the modes the way a real phone's display driver lays them out (an M1's AppleCLCD2,
	 * read with ioreg, is the model here): besides the attributes, each element carries its binary
	 * description (ElementData), and the timing says it is the preferred one. With only the attributes
	 * Darwin 16.5 was content; Darwin 26 found no preferred mode ("preferred mode (0 x 0)", current mode
	 * 16383 x 16383) and never drew. The porches are made up, the pixel clock follows from them.
	 */
	const uint32_t hz = refreshHz();
	const uint32_t hSync = 32, hBack = 42, hFront = 8, vSync = 8, vBack = 42, vFront = 32;
	const uint32_t hTotal = fWidth + hSync + hBack + hFront, vTotal = fHeight + vSync + vBack + vFront;
	const uint64_t pixelClock = (uint64_t) hTotal * vTotal * hz;
	const uint32_t lineRate = (uint32_t) (((pixelClock << 16) / hTotal) / 1000);     /* kHz, 16.16 */
	const uint32_t frameRate = hz << 16;                                            /* Hz, 16.16 */
	uint32_t timingData[20] = {
		0, hTotal, fWidth, hSync, hBack, hFront, lineRate, 1, 0,
		vTotal, fHeight, vSync, vBack, vFront, frameRate, 1, 0,
		(uint32_t) pixelClock, 13, 0,
	};
	uint8_t colorData[32] = { 8 };
	OSDictionary * timing = OSDictionary::withCapacity(24);
	OSDictionary * horizontal = OSDictionary::withCapacity(9);
	OSDictionary * vertical = OSDictionary::withCapacity(9);
	OSDictionary * color = OSDictionary::withCapacity(12);
	OSDictionary * refresh = OSDictionary::withCapacity(6);
	OSDictionary * attributes = OSDictionary::withCapacity(1);
	OSDictionary * product = OSDictionary::withCapacity(1);
	OSArray * timings = OSArray::withCapacity(1);
	OSArray * colors = OSArray::withCapacity(1);
	OSArray * none = OSArray::withCapacity(1);
	OSData * data;
	uint64_t frameTicks;

	if (timing == NULL || horizontal == NULL || vertical == NULL || color == NULL || refresh == NULL ||
	    attributes == NULL || product == NULL || timings == NULL || colors == NULL || none == NULL) {
		goto out;                       /* (what was made is let go again) */
	}
	colorData[12] = 16;                                     /* colorimetry */
	setNumber(color, "ID", kFBColorID);
	setNumber(color, "ElementType", 1);
	setNumber(color, "StandardType", 0);
	setNumber(color, "PixelEncoding", 0);                   /* RGB 4:4:4 */
	setNumber(color, "Depth", 8);
	setNumber(color, "Colorimetry", 16);
	setNumber(color, "EOTF", 0);
	setNumber(color, "DynamicRange", 0);
	setNumber(color, "SupportsDSC", 0);
	setNumber(color, "Score", 240999);
	color->setObject("IsVirtual", kOSBooleanFalse);
	if ((data = OSData::withBytes(colorData, sizeof(colorData))) != NULL) {
		color->setObject("ElementData", data);
		data->release();
	}
	colors->setObject(color);

	setNumber(horizontal, "Active", fWidth);
	setNumber(horizontal, "Total", hTotal);
	setNumber(horizontal, "SyncWidth", hSync);
	setNumber(horizontal, "BackPorch", hBack);
	setNumber(horizontal, "FrontPorch", hFront);
	setNumber(horizontal, "SyncPolarity", 1);
	setNumber(horizontal, "PixelRepetition", 0);
	setNumber(horizontal, "SyncRate", lineRate);
	setNumber(horizontal, "PreciseSyncRate", lineRate);
	setNumber(vertical, "Active", fHeight);
	setNumber(vertical, "Total", vTotal);
	setNumber(vertical, "SyncWidth", vSync);
	setNumber(vertical, "BackPorch", vBack);
	setNumber(vertical, "FrontPorch", vFront);
	setNumber(vertical, "SyncPolarity", 1);
	setNumber(vertical, "PixelRepetition", 0);
	setNumber(vertical, "SyncRate", frameRate);
	setNumber(vertical, "PreciseSyncRate", frameRate);
	setNumber(timing, "ID", kFBTimingID);
	setNumber(timing, "ElementType", 0);
	setNumber(timing, "StandardType", 0);
	setNumber(timing, "TimingType", 3);
	setNumber(timing, "ScanInformation", 0);
	setNumber(timing, "Score", 16346);
	setNumber(timing, "AspectRatio", 13);
	setNumber(timing, "PreciseAspectRatio", (uint64_t) fWidth * 65536 / fHeight);
	setNumber(timing, "ValidPixelEncodings", 1);
	setNumber(timing, "MinimumVariableRefreshRate", 0);
	setNumber(timing, "MaximumVariableRefreshRate", 0);
	timing->setObject("IsPreferred", kOSBooleanTrue);
	timing->setObject("IsVirtual", kOSBooleanFalse);
	timing->setObject("IsOverscanned", kOSBooleanFalse);
	timing->setObject("IsInterlaced", kOSBooleanFalse);
	timing->setObject("IsSplit", kOSBooleanFalse);
	timing->setObject("IsPromoted", kOSBooleanFalse);
	timing->setObject("HorizontalAttributes", horizontal);
	timing->setObject("VerticalAttributes", vertical);
	timing->setObject("ColorModes", colors);
	timing->setObject("DiscreteMediaRefreshRates", none);
	timing->setObject("UnsafeColorElementIDs", none);
	timing->setObject("DSCRequiredColorElementIDs", none);
	if ((data = OSData::withBytes(timingData, sizeof(timingData))) != NULL) {
		timing->setObject("ElementData", data);
		data->release();
	}
	timings->setObject(timing);

	setProperty("TimingElements", timings);
	setProperty("ColorElements", colors);
	setProperty("DPTimingModeId", kFBTimingID, 32);
	setProperty("DisplayWidth", fWidth, 32);
	setProperty("DisplayHeight", fHeight, 32);
	setProperty("PixelClock", pixelClock, 64);
	attributes->setObject("ProductAttributes", product);
	setProperty("DisplayAttributes", attributes);
	nanoseconds_to_absolutetime(NSEC_PER_SEC / hz, &frameTicks);
	setNumber(refresh, "displayMinRefreshInterval", (1ULL << 32) / hz);
	setNumber(refresh, "displayMaxRefreshInterval", (1ULL << 32) / hz);
	setNumber(refresh, "displayMinRefreshIntervalMachTime", frameTicks);
	setNumber(refresh, "displayMaxRefreshIntervalMachTime", frameTicks);
	setNumber(refresh, "displayRefreshStep", 0);
	setNumber(refresh, "displayRefreshStepMachTime", 0);
	setProperty("IOMFBDisplayRefresh", refresh);
out:
	OSSafeReleaseNULL(timings);
	OSSafeReleaseNULL(colors);
	OSSafeReleaseNULL(none);
	OSSafeReleaseNULL(timing);
	OSSafeReleaseNULL(horizontal);
	OSSafeReleaseNULL(vertical);
	OSSafeReleaseNULL(color);
	OSSafeReleaseNULL(refresh);
	OSSafeReleaseNULL(attributes);
	OSSafeReleaseNULL(product);
}

bool
IOMobileFramebuffer::start(IOService * provider)
{
	thread_t thread;

	if (!IOService::start(provider)) {
		return false;
	}
	if (vinfo.v_baseaddr == 0 || vinfo.v_width == 0 || vinfo.v_height == 0 || vinfo.v_depth != 32) {
		IOLog("MiniIOMobileFramebuffer: no usable boot framebuffer (%ux%u, depth %u)\n", vinfo.v_width, vinfo.v_height,
		    vinfo.v_depth);
		return false;
	}
	fLock = IOLockAlloc();
	fFlipLock = IOLockAlloc();
	fSwapLock = IOLockAlloc();
	bzero(fLayers, sizeof(fLayers));        /* no layer yet */
	if (kernel_thread_start(&IOMobileFramebuffer::presenterMain, this, &thread) != KERN_SUCCESS) {
		IOLog("MiniIOMobileFramebuffer: no thread to put frames on the panel with\n");
		return false;
	}
	thread_set_thread_name(thread, "frames to the panel");
	thread_deallocate(thread);
	fThreads = gThreads >= 1 && gThreads <= 8 ? gThreads : 1;
	if (gSmallCores && hakios_slow_cores() >= 2 && fThreads > hakios_slow_cores()) {
		fThreads = hakios_slow_cores();
	}
	fHelperLock = IOLockAlloc();
	for (unsigned i = 0; i + 1 < fThreads; i++) {
		if (kernel_thread_start(&IOMobileFramebuffer::helperMain, this, &thread) != KERN_SUCCESS) {
			fThreads = i + 1;
			break;
		}
		thread_set_thread_name(thread, "frames to the panel: a helper");
		thread_deallocate(thread);
	}
	fBase = (uint8_t *) vinfo.v_baseaddr;
	fPanelWidth = vinfo.v_width;
	fPanelHeight = vinfo.v_height;
	fRowBytes = vinfo.v_rowbytes;
	fb_display_probe(fBase, fPanelWidth, fPanelHeight, fRowBytes);
	uint32_t width = kFBDefaultWidth, height = kFBDefaultHeight, ownScale = kFBDefaultScale;
	{
		IORegistryEntry * chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane);
		OSData * size = chosen ? OSDynamicCast(OSData, chosen->getProperty("display-size")) : NULL;
		OSData * scale = chosen ? OSDynamicCast(OSData, chosen->getProperty("display-scale")) : NULL;

		if (size != NULL && size->getLength() == 2 * sizeof(uint32_t)) {
			const uint32_t * pixels = (const uint32_t *) size->getBytesNoCopy();
			width = pixels[0];
			height = pixels[1];
		}
		if (scale != NULL && scale->getLength() == sizeof(uint32_t) && *(const uint32_t *) scale->getBytesNoCopy() != 0) {
			ownScale = *(const uint32_t *) scale->getBytesNoCopy();
		}
		OSSafeReleaseNULL(chosen);
	}
	if (gFBWidth != kFBNotGiven) {
		width = gFBWidth;
	}
	if (gFBHeight != kFBNotGiven) {
		height = gFBHeight;
	}
	fWidth = width ? width : fPanelWidth;
	fHeight = height ? height : fPanelHeight;
	if (gFBScale != 0 && gFBScale != ownScale) {
		static const char * const places[][2] = { { "/chosen", "display-scale" }, { "/product", "artwork-scale-factor" } };
		uint32_t scale = gFBScale;

		fWidth = fWidth / ownScale * scale;
		fHeight = fHeight / ownScale * scale;
		/* what the loader's device tree says about the scale is where MobileGestalt has it from */
		for (unsigned i = 0; i < sizeof(places) / sizeof(places[0]); i++) {
			IORegistryEntry * node = IORegistryEntry::fromPath(places[i][0], gIODTPlane);

			if (node != NULL) {
				node->setProperty(places[i][1], &scale, sizeof(scale));
				node->release();
			}
		}
	}
	fColumn = IONewZero(uint32_t, fPanelWidth);
	fColumnWeight = IONewZero(uint16_t, fPanelWidth);
	fDiff = gDiff != 0;
	fDiffLeft = fDiffTop = ~0u;
	printf("MiniIOMobileFramebuffer: display %ux%u on a panel of %ux%u (%u bytes per row)\n", fWidth, fHeight,
	    fPanelWidth, fPanelHeight, fRowBytes);
	flipStart();
	if (fFlipCount != 0) {
		gFlipping = this;
	}
	/* (the frame: rows of 4 bytes a pixel, padded to 64 bytes as IOSurface pads them, and a little to spare) */
	fScanLead = usToAbs(gScanLeadUs >= 1000 && gScanLeadUs <= 8000 ? gScanLeadUs : 2000);
	if (gScan) {
		scanCalibrate();
	}
	if (gTeVsync == 1 && !gTe.started) {
		gTeCall = thread_call_allocate(teThread, NULL);
		gTeTickCall = thread_call_allocate(teTick, NULL);
		gPanel.lines = fPanelHeight;
		gTe.fed = !gPanel.ok;
		gTe.startedAt = mach_absolute_time();
		gTe.started = gTeCall != NULL && hakios_display_te_start(teIrq);
		if (gTe.started && gTeTickCall != NULL) {
			thread_call_enter(gTeTickCall);
		}
		if (!gTe.started) {
			gTe.fed = false;
			IOLog("MiniIOMobileFramebuffer: fb_te_vsync=1: no TE interrupt on this board: the timer carries the vsync\n");
		} else {
			IOLog("MiniIOMobileFramebuffer: fb_te_vsync=1: the vsync follows the panel's TE interrupt (timer after %u ms without)\n",
			    TE_SILENT_US / 1000);
		}
	}
	if (gDoubleBuffer || hakios_backlight_soft()) {
		vm_size_t backBufferSize = (vm_size_t) fPanelHeight * fRowBytes;
		IOBufferMemoryDescriptor * memory = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task,
		    kIODirectionInOut, backBufferSize, 64);
		if (memory != NULL) {
			fBackBufferDescriptor = memory;
			fBackBuffer = (uint8_t *) memory->getBytesNoCopy();
			bzero(fBackBuffer, backBufferSize);
			IOLog("MiniIOMobileFramebuffer: backbuffer allocated (%u KB) for double buffering\n",
			    (unsigned) (backBufferSize >> 10));
		} else {
			IOLog("MiniIOMobileFramebuffer: backbuffer allocation failed, using direct framebuffer\n");
			fBackBuffer = NULL;
			fBackBufferDescriptor = NULL;
		}
	} else {
		fBackBuffer = NULL;
		fBackBufferDescriptor = NULL;
	}
	if (fBackBuffer != NULL && hakios_backlight_soft()) {
		fLightCall = thread_call_allocate(&IOMobileFramebuffer::lightCall, this);
		gLightFramebuffer = this;
		hakios_backlight_set_redraw(&IOMobileFramebuffer::lightChanged);
		IOLog("MiniIOMobileFramebuffer: the panel's light is made here (hw.backlight, backend soft)\n");
	}

	if (gRecSeconds != 0) {
		/* one piece of physical memory: the loader will send it over USB as it lies */
		IOBufferMemoryDescriptor * memory = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task,
		    kIODirectionInOut | kIOMemoryPhysicallyContiguous, (mach_vm_size_t) gRecMegabytes << 20, ~0ULL);

		if (memory != NULL) {
			struct rec_header * header = (struct rec_header *) memory->getBytesNoCopy();

			fRecMemory = memory;
			fRecBase = (uint8_t *) header;
			fRecSize = (uint64_t) gRecMegabytes << 20;
			fRecUsed = sizeof(*header);
			bzero(header, sizeof(*header));
			memcpy(header->magic, "RWREC003", 8);
			header->width = fWidth / REC_STEP;
			header->height = fHeight / REC_STEP;
			loader_recording[0] = memory->getPhysicalSegment(0, NULL);
			loader_recording[1] = fRecUsed;
			loader_recording[2] = (uint64_t) (uintptr_t) fRecBase;
			IOLog("MiniIOMobileFramebuffer: recording %u s of the screen at %ux%u from second %u, into %u MB at %#llx%s\n",
			    gRecSeconds, header->width, header->height, gRecStart, gRecMegabytes, loader_recording[0],
			    gRecRing ? ", the last of it kept (rec_ring)" : "");
		} else {
			IOLog("MiniIOMobileFramebuffer: no memory for a recording of %u MB\n", gRecMegabytes);
		}
	}

	setProperty(kIOUserClientClassKey, "IOMobileFramebufferUserClient");
	/* for who draws with the GPU (userland/src/eagl.c): a frame need not be waited for before it is handed over */
	setProperty("HakiosWaitsForGPU", kOSBooleanTrue);
	publishModes();
	setName("disp0");
	startReporting();
	registerService();
	return true;
}

/* Keep a small copy of the frame that is about to be shown (the surface is the whole screen). */

/* physical memory outside the kernel's (registers, the firmware's reservation) mapped for good, its address or NULL */
static void *
mapPhysical(uint64_t phys, uint64_t length, IOOptionBits cache)
{
	IOMemoryDescriptor * md = IOMemoryDescriptor::withAddressRange(phys, length, kIODirectionInOut | kIOMemoryMapperNone, NULL);
	IOMemoryMap * map = md != NULL ? md->createMappingInTask(kernel_task, 0, kIOMapAnywhere | cache) : NULL;

	OSSafeReleaseNULL(md);
	return map != NULL ? (void *) map->getVirtualAddress() : NULL;     /* (the map is kept: never released) */
}

/*
 * Flipping's buffers and registers (gFlip), once the panel's geometry is known. Off -- frames written into the one buffer
 * as before -- unless the board names the pipe, the control path and the reservation, and the pipe is seen fetching the
 * firmware's framebuffer (so that what is written there is what this driver takes it for).
 */
void
IOMobileFramebuffer::flipStart(void)
{
	const struct hakios_board * board = hakios_board();
	size_t frame;
	unsigned count;

	fFront = 0;
	fPending = FLIP_NONE;
	fNightOn = false;
	fPccFlush = false;
	fNightR = fNightG = fNightB = 256;
	if (!gFlip || board == NULL || board->display.scanout_pipe == 0 || board->display.ctl0 == 0 || board->display.flip_region == 0 ||
	    vinfo.v_physaddr == 0) {
		return;
	}
	/* the display block's registers have a clock only once it is turned on (the firmware takes it away: a read of the
	 * pipe without it was an SError, 205615-run.log): the panel scan's own start turns it on, as display_probe does */
	if (!hakios_display_scan_start()) {
		IOLog("MiniIOMobileFramebuffer: flipping: the display block's registers have no clock: off\n");
		return;
	}
	frame = ((size_t) fPanelHeight * fRowBytes + 0xfffff) & ~(size_t) 0xfffff;
	count = (unsigned) (board->display.flip_region / frame);
	count = count > FLIP_BUFFERS ? FLIP_BUFFERS : count;
	if (count < 2) {
		IOLog("MiniIOMobileFramebuffer: flipping: the reservation of %#x bytes holds %u frames of %zu: off\n", board->display.flip_region,
		    count, frame);
		return;
	}
	fPipeRegs = (volatile uint32_t *) mapPhysical(board->display.scanout_pipe, 0x1000, kIOMapInhibitCache);
	fCtlRegs = (volatile uint32_t *) mapPhysical(board->display.ctl0, 0x1000, kIOMapInhibitCache);
	fPipePhys = board->display.scanout_pipe;
	fCtlPhys = board->display.ctl0;
	fIntfPhys = board->display.intf;
	/* (the scanning pipe is VIG0 at the MDP's 0x5000; DSPP0, its colour correction after the mixer, at 0x55000) */
	fDsppRegs = (volatile uint32_t *) mapPhysical(fPipePhys + 0x50000, 0x1800, kIOMapInhibitCache);
	if (fDsppRegs == NULL) {
		IOLog("MiniIOMobileFramebuffer: the DSPP's registers not mapped: no Night Shift in the hardware\n");
	}
	{
		const uint32_t mdp = fPipePhys & ~0xfffffu;
		gMdpBaseRegs = (volatile uint32_t *) mapPhysical(mdp, 0x1000, kIOMapInhibitCache);
		fVbifRegs = (volatile uint32_t *) mapPhysical(mdp + DPU_VBIF_OFF, DPU_VBIF_LEN, kIOMapInhibitCache);
		fTopRegs = (volatile uint32_t *) mapPhysical(mdp + DPU_TOP_OFF, 0x500, kIOMapInhibitCache);
		if (fVbifRegs == NULL || fTopRegs == NULL) {
			IOLog("MiniIOMobileFramebuffer: the VBIF/top registers not mapped: no display fetch QoS\n");
		}
		gVig1Regs = (volatile uint32_t *) mapPhysical(mdp + DPU_VIG1, 0x1000, kIOMapInhibitCache);
		gLm0Regs = (volatile uint32_t *) mapPhysical(mdp + DPU_LM0, 0x1000, kIOMapInhibitCache);
		gVidTopRegs = fTopRegs;
		gVidCtlRegs = fCtlRegs;
	}
	/*
	 * The interface's number in CTL_INTF_FLUSH: INTF_0 is bit 0 of that register (vendor
	 * sde_hw_ctl.c: intf_flush_tbl[], indexed by the interface's id = INTF_0 + i from
	 * qcom,sde-intf-off). On sm7150 (DPU 6) those are 0x6b000 0x6b800 0x6c000 0x6c800, so
	 * intf1 at 0xae6b800 is index 1 -> CTL_INTF_FLUSH bit 1. On DPU 7 the blocks are 0x1000
	 * apart from 0x34000.
	 */
	{
		const uint32_t at = board->display.intf & 0xfffff;

		if (at >= 0x34000 && at < 0x40000) {
			fIntfIndex = (at - 0x34000) >> 12;
		} else if (at >= 0x6b000 && at < 0x70000) {
			fIntfIndex = (at - 0x6b000) / 0x800;
		} else {
			fIntfIndex = 1;
		}
	}
	if (fPipeRegs == NULL || fCtlRegs == NULL) {
		IOLog("MiniIOMobileFramebuffer: flipping: the pipe's or the control path's registers not mapped: off\n");
		return;
	}
	{
		hakios_mmio_watch("the scanout pipe's SRC0_ADDR", fPipePhys + SSPP_SRC0_ADDR);
		const uint32_t fetched = fPipeRegs[SSPP_SRC0_ADDR / 4];
		hakios_mmio_watch(NULL, 0);

		if (fetched != (uint32_t) vinfo.v_physaddr) {
			IOLog("MiniIOMobileFramebuffer: flipping: the pipe at %#x fetches %#x, not the framebuffer at %#llx: off\n",
			    board->display.scanout_pipe, fetched, (unsigned long long) vinfo.v_physaddr);
			return;
		}
	}
	fIntfRegs = board->display.intf != 0 ? (volatile uint32_t *) mapPhysical(board->display.intf, 0x1000, kIOMapInhibitCache) : NULL;
	fFlipPhys[0] = vinfo.v_physaddr;
	fFlipVirt[0] = fBase;
	/*
	 * The window server's frames first (scanout): the kernel's memory below 4 GB in one piece is some 25 MB by now, at the top
	 * of it -- the two buffers below took 21 MB of it, and then no piece of 5.8 MB was left for a frame of the window server's
	 * (scan3's run). Those frames are shown as they are; the buffers are for the frames drawn here, and with none of them a
	 * frame drawn here goes into the firmware's buffer: while one of the window server's is on the panel, at once, or else
	 * behind the panel's readout, as before flipping.
	 */
	MiniIOSurfaceSetCompressed(gUbwc != 0 && gScanout != 0);     /* (fb_ubwc: the screen's surfaces made compressed from now on) */
	unsigned scanSlots = gScanout ? MiniIOSurfaceSetScanout(fWidth, fHeight) : 0;

	if (gVideoPipe && scanSlots != 0) {
		(void) videoSlotsMake();     /* (at start: low memory in pieces this large may not be left later) */
	}
	/*
	 * (The rest of the firmware's reservation is not this kernel's: the first write into its second frame was an SError,
	 * 205354-run.log -- the hypervisor maps the framebuffer alone. The other buffers are this kernel's memory, in one piece
	 * each and below 4 GB, for the pipe's 32-bit address; whether the display controller may fetch from it is seen at the
	 * first flips: an underrun at the interface, and flipping is undone, the firmware's buffer shown again.)
	 */
	for (unsigned i = 1; i < count; i++) {
		MiniIOSurfaceLowBuffer * low = &fFlipLow[i];

		if (!MiniIOSurfaceLowAllocate(frame, low) || low->virt == NULL || low->phys == 0 ||
		    low->phys + frame > 0x100000000ULL) {
			IOLog("MiniIOMobileFramebuffer: flipping: no %zu KB from the low pool below 4 GB for buffer %u (%#llx)%s\n", frame >> 10, i,
			    (unsigned long long) low->phys, scanSlots != 0 ? ": the window server's frames shown as they are, and the firmware's "
			    "buffer" : ": off");
			MiniIOSurfaceLowRelease(low);
			fFlipVirt[i] = NULL;
			fFlipPhys[i] = 0;
			if (scanSlots == 0) {
				return;
			}
			count = i;
			break;
		}
		fFlipPhys[i] = low->phys;
		fFlipVirt[i] = low->virt;
		/* (what the panel shows now, in every buffer: what a frame does not cover stays the same whichever is shown;
		 * aligned 8-byte loads and stores alone, as the panel's memory under the hypervisor wants them) */
		for (uint32_t y = 0; y < fPanelHeight; y++) {
			const volatile uint64_t * from = (const volatile uint64_t *) (fBase + (size_t) y * fRowBytes);
			volatile uint64_t * to = (volatile uint64_t *) (fFlipVirt[i] + (size_t) y * fRowBytes);

			for (uint32_t x = 0; x < fPanelWidth / 2; x++) {
				to[x] = from[x];
			}
		}
	}
	fFlipBytes = frame;
	fFlipBit = board->display.scanout_flush_bit;
	fFlipCount = count;
	fFront = 0;
	fPending = FLIP_NONE;
	/* the pipe's registers scanout changes, as the firmware left them (the pipe's own, which answer while it fetches; of
	 * its scaler only the switch, the one register of it that answers while it is off) */
	{
		static const uint32_t at[13] = { SSPP_SRC_SIZE, SSPP_SRC_XY, SSPP_SRC_YSTRIDE0, 0x100, 0x104, 0x108, 0x110, 0x114, 0x118,
						 0x120, 0x124, 0x128, QSEED_OP_MODE };

		for (unsigned i = 0; i < 13; i++) {
			hakios_mmio_watch("the scanout pipe (saved)", fPipePhys + at[i]);
			fPipeSaved[i] = fPipeRegs[at[i] / 4];
			hakios_mmio_watch(NULL, 0);
		}
		IOLog("MiniIOMobileFramebuffer: flipping: the pipe as the firmware left it: size %#x xy %#x stride %u, pixel extension %#x %#x "
		    "%#x, scaler %#x\n", fPipeSaved[0], fPipeSaved[1], fPipeSaved[2], fPipeSaved[3], fPipeSaved[4], fPipeSaved[5], fPipeSaved[12]);
	}
	fScanoutOK = scanSlots != 0;
	IOLog("MiniIOMobileFramebuffer: flipping: %u frames of %zu KB at %#llx %#llx %#llx, shown through the pipe at %#x (its flush bit "
	    "%u in the control path at %#x)\n", count, frame >> 10, (unsigned long long) fFlipPhys[0], (unsigned long long) fFlipPhys[1],
	    (unsigned long long) (count > 2 ? fFlipPhys[2] : 0), board->display.scanout_pipe, fFlipBit, board->display.ctl0);
	if (fIntfRegs != NULL) {
		IOLog("MiniIOMobileFramebuffer: flipping: the interface's interrupt status %#x before the first flip\n", fIntfRegs[INTF_INTR_STATUS / 4]);
		fIntfRegs[INTF_INTR_CLEAR / 4] = 1;
	}
}

/* a register of the scanout pipe written, watched for a bus that does not answer (board/adreno.c) */
void
IOMobileFramebuffer::pipeWrite(uint32_t offset, uint32_t value, const char * name)
{
	hakios_mmio_watch(name, fPipePhys + offset);
	fPipeRegs[offset / 4] = value;
	hakios_mmio_watch(NULL, 0);
}

/*
 * The pipe set to fetch S, the window server's surface (its own size and stride), and to stretch it to the panel with its
 * scaler: what Linux's dpu_plane writes for an RGB plane scaled up (_dpu_plane_setup_scaler3, dpu_hw_setup_scaler3) --
 * bilinear, the phase steps the source's size over the panel's in 21 fractional bits, the default preload, the pixel
 * extension asking for the whole source -- the scaler's switch last, as there. The registers are double-buffered: they
 * take with the address at the flush's refresh.
 */
void
IOMobileFramebuffer::pipeScaled(MiniIOSurface * s)
{
	const uint32_t w = s->info.width, h = s->info.height, stride = s->info.bytesPerRow;
	const uint32_t stepX = (uint32_t) (((uint64_t) 1 << 21) * w / fPanelWidth), stepY = (uint32_t) (((uint64_t) 1 << 21) * h / fPanelHeight);
	/* enable, Y/RGB filter bilinear (3 << 16), blend (bit 31), not a DX format (bit 14), alpha on (bit 10) filtered bilinear (1 << 29) */
	const uint32_t op = 1u | 3u << 16 | 1u << 31 | 1u << 14 | 1u << 10 | 1u << 29;

	if (fPipeScaled && w == fScaledW && h == fScaledH && stride == fScaledStride) {
		return;
	}
	for (uint32_t i = 0; i < 4; i++) {
		pipeWrite(QSEED_PHASE_INIT_Y_H + 4 * i, 0, "qseed phase init");
	}
	pipeWrite(QSEED_PHASE_STEP_Y_H, stepX, "qseed phase step y h");
	pipeWrite(QSEED_PHASE_STEP_Y_V, stepY, "qseed phase step y v");
	pipeWrite(QSEED_PHASE_STEP_UV_H, stepX, "qseed phase step uv h");
	pipeWrite(QSEED_PHASE_STEP_UV_V, stepY, "qseed phase step uv v");
	pipeWrite(QSEED_PRELOAD, 4u | 3u << 8 | 4u << 16 | 3u << 24, "qseed preload");
	pipeWrite(QSEED_SRC_SIZE_Y_RGB_A, w | h << 16, "qseed source size");
	pipeWrite(QSEED_SRC_SIZE_UV, w | h << 16, "qseed source size uv");
	pipeWrite(QSEED_DST_SIZE, fPanelWidth | fPanelHeight << 16, "qseed destination size");
	for (uint32_t c = 0; c < 3; c++) {
		pipeWrite(SSPP_SW_PIX_EXT + 0x10 * c, 0, "pixel extension lr");
		pipeWrite(SSPP_SW_PIX_EXT + 0x10 * c + 4, 0, "pixel extension tb");
		pipeWrite(SSPP_SW_PIX_EXT + 0x10 * c + 8, h << 16 | w, "pixel extension request");
	}
	pipeWrite(SSPP_SRC_SIZE, h << 16 | w, "source size");
	pipeWrite(SSPP_SRC_XY, 0, "source xy");
	pipeWrite(SSPP_SRC_YSTRIDE0, stride, "source stride");
	pipeWrite(QSEED_OP_MODE, op, "qseed op mode");
	fPipeScaled = true;
	fScaledW = w;
	fScaledH = h;
	fScaledStride = stride;
	if (fStatScanned == 0) {
		IOLog("MiniIOMobileFramebuffer: scanout: the window server's %ux%u surfaces (stride %u) stretched to the panel by the pipe's "
		    "scaler, phase steps %#x %#x\n", w, h, stride, stepX, stepY);
	}
}

/* ...and back as the firmware left it, for a frame of this driver's own buffers: the panel's size, unscaled */
void
IOMobileFramebuffer::pipeUnscaled(void)
{
	if (gUbwcPipe.on) {
		ubwcPipeRestore(fPipeRegs);
	}
	if (!fPipeScaled) {
		return;
	}
	pipeWrite(SSPP_SRC_SIZE, fPipeSaved[0], "source size");
	pipeWrite(SSPP_SRC_XY, fPipeSaved[1], "source xy");
	pipeWrite(SSPP_SRC_YSTRIDE0, fPipeSaved[2], "source stride");
	for (uint32_t i = 0; i < 9; i++) {
		pipeWrite(SSPP_SW_PIX_EXT + 0x10 * (i / 3) + 4 * (i % 3), fPipeSaved[3 + i], "pixel extension");
	}
	pipeWrite(QSEED_OP_MODE, fPipeSaved[12], "qseed op mode");
	fPipeScaled = false;
}

/*
 * Display fetch QoS: what Qualcomm programs for a linear real-time plane (sdmmagpie-sde.dtsi's qos-lut-linear,
 * danger/safe LUTs, cdp-setting and vbif-qos-rt-remap, and sde_hw_sspp.c's SSPP_DANGER/SAFE_LUT, QOS_CTRL,
 * CREQ_LUT_0/1, CDP_CNTL; sde_vbif_set_qos_remap's VBIF RP/LVL remap with the pipe's clock forced on around it).
 * The boot loader leaves the splash's values in these registers; the pipe fetches a different (scaled and
 * zero-copy) surface now. fb_qos=0 leaves the registers as the boot loader left them.
 */
void
IOMobileFramebuffer::scanoutQos(uint32_t width, uint32_t height, uint32_t format)
{
	static const uint32_t regs[6] = { SSPP_CREQ_LUT_0, SSPP_CREQ_LUT_1, SSPP_DANGER_LUT, SSPP_SAFE_LUT, SSPP_QOS_CTRL, SSPP_CDP_CNTL };
	uint32_t before[6], after[6], force;
	const uint32_t shift = 0;               /* VIG0's xin is 0 */

	if (gFbQos == 0 || fVbifRegs == NULL || fTopRegs == NULL) {
		return;
	}
	if (fQosDone && width == fQosW && height == fQosH && format == fQosFormat) {
		return;
	}
	fQosW = width; fQosH = height; fQosFormat = format; fQosDone = true;
	for (unsigned i = 0; i < 6; i++) {
		before[i] = fPipeRegs[regs[i] / 4];
	}
	pipeWrite(SSPP_CREQ_LUT_0, QOS_CREQ_LINEAR_LO, "sspp creq lut 0");
	pipeWrite(SSPP_CREQ_LUT_1, QOS_CREQ_LINEAR_HI, "sspp creq lut 1");
	pipeWrite(SSPP_DANGER_LUT, QOS_DANGER_LINEAR, "sspp danger lut");
	pipeWrite(SSPP_SAFE_LUT, QOS_SAFE_LINEAR, "sspp safe lut");
	pipeWrite(SSPP_QOS_CTRL, QOS_CTRL_DANGER_SAFE_EN, "sspp qos ctrl");
	pipeWrite(SSPP_CDP_CNTL, QOS_CDP_ENABLE | QOS_CDP_PRELOAD_64, "sspp cdp cntl");
	force = fTopRegs[TOP_CLK_FORCE_VIG0 / 4];
	fTopRegs[TOP_CLK_FORCE_VIG0 / 4] = force | 1u;
	__builtin_arm_dsb(0xf);
	for (uint32_t level = 0; level < 8; level++) {
		const uint32_t at = (level * 8 + 0) / 4;
		const uint32_t mask = 0x7u << shift;
		uint32_t v;

		v = (fVbifRegs[(VBIF_RP_REMAP_000 + at * 4) / 4] & ~mask) | ((uint32_t)qos_rt_remap[level] << shift);
		fVbifRegs[(VBIF_RP_REMAP_000 + at * 4) / 4] = v;
		v = (fVbifRegs[(VBIF_LVL_REMAP_000 + at * 4) / 4] & ~mask) | ((uint32_t)qos_rt_remap[level] << shift);
		fVbifRegs[(VBIF_LVL_REMAP_000 + at * 4) / 4] = v;
	}
	__builtin_arm_dsb(0xf);
	if (!(force & 1u)) {
		fTopRegs[TOP_CLK_FORCE_VIG0 / 4] = force;
	}
	for (unsigned i = 0; i < 6; i++) {
		after[i] = fPipeRegs[regs[i] / 4];
	}
	IOLog("MiniIOMobileFramebuffer: scanout qos for %ux%u format %#x: creq %08x%08x -> %08x%08x danger %#x -> %#x safe %#x -> %#x ctrl %#x -> %#x cdp %#x -> %#x\n",
	    width, height, format, before[1], before[0], after[1], after[0], before[2], after[2], before[3], after[3],
	    before[4], after[4], before[5], after[5]);
}

/*
 * The frame flushed last taken by the panel: waited for until the flush's bit clears (the hardware clears it as the new
 * address takes, at a refresh), then what was on the panel before it leaves it -- a surface of the window server's let
 * go (its shownReading down: the GPU may draw into it again). One flip is outstanding at most, so the next frame can go
 * into any buffer but the one on the panel. With the lock held.
 */
bool
IOMobileFramebuffer::pollFlipSettle(void)
{
	MiniIOSurface * drop = NULL;

	if (fFlipQuiescing || fFlipLock == NULL || !fGraphics || fFlipCount == 0 || fCtlRegs == NULL) {
		return false;
	}
	IOLockLock(fFlipLock);
	if (fPending != FLIP_NONE || fPendingSurface != NULL) {
		hakios_mmio_watch("ctl0 CTL_FLUSH (pollFlipSettle)", fCtlPhys + CTL_FLUSH);
		const bool taken = gDisplayDark || (fCtlRegs[CTL_FLUSH / 4] & gFlushCheckMask) == 0;
		hakios_mmio_watch(NULL, 0);
		if (taken) {
			if (fFrontSurface != NULL) {
				OSDecrementAtomic((volatile SInt32 *) &fFrontSurface->shownReading);
				SCANOUT_WAKE();
				drop = fFrontSurface;
			}
			fFront = fPending;
			fFrontSurface = fPendingSurface;
			fPending = FLIP_NONE;
			fPendingSurface = NULL;
		}
	}
	IOLockUnlock(fFlipLock);
	if (drop != NULL) {
		MiniIOSurfaceDrop(drop);
		return true;
	}
	return false;
}

void
IOMobileFramebuffer::flipSettle(void)
{
	bool pending = false;

	if (!fFlipQuiescing && fFlipLock != NULL) {
		IOLockLock(fFlipLock);
		pending = fPending != FLIP_NONE || fPendingSurface != NULL;
		IOLockUnlock(fFlipLock);
	} else {
		pending = fPending != FLIP_NONE || fPendingSurface != NULL;
	}
	if (pending) {
		bool taken = gDisplayDark;

		for (uint32_t waited = 0; waited < 250 && !taken; waited++) {          /* (25 ms: three refreshes) */
			hakios_mmio_watch("ctl0 CTL_FLUSH (flipSettle)", fCtlPhys + CTL_FLUSH);
			taken = (fCtlRegs[CTL_FLUSH / 4] & gFlushCheckMask) == 0;
			hakios_mmio_watch(NULL, 0);
			if (!taken) {
				delay_for_interval(100, NSEC_PER_USEC);
			}
		}
		fStatFlushLate += !taken && !gDisplayDark;
		MiniIOSurface * drop = NULL;
		if (!fFlipQuiescing && fFlipLock != NULL) {
			IOLockLock(fFlipLock);
		}
		if (fPending != FLIP_NONE || fPendingSurface != NULL) {
			if (fFrontSurface != NULL) {
				OSDecrementAtomic((volatile SInt32 *) &fFrontSurface->shownReading);
				SCANOUT_WAKE();
				drop = fFrontSurface;
			}
			fFront = fPending;
			fFrontSurface = fPendingSurface;
			fPending = FLIP_NONE;
			fPendingSurface = NULL;
		}
		if (!fFlipQuiescing && fFlipLock != NULL) {
			IOLockUnlock(fFlipLock);
		}
		if (drop != NULL) {
			MiniIOSurfaceDrop(drop);
		}
	}
	/* the interface starved since the last look (its underrun): counted, and in the first frames after the first flips the
	 * sign that the controller cannot fetch this kernel's memory -- flipping undone */
	if (gDisplayDark) {
		return;
	}
	hakios_mmio_watch("intf INTR_STATUS (flipSettle)", fIntfPhys + INTF_INTR_STATUS);
	const uint32_t intr = fIntfRegs != NULL ? fIntfRegs[INTF_INTR_STATUS / 4] : 0;
	hakios_mmio_watch(NULL, 0);
	if (fIntfRegs != NULL && (intr & 1) != 0) {
		fIntfRegs[INTF_INTR_CLEAR / 4] = 1;
		fStatUnderruns++;
		if (fFlipChecks < 30) {
			IOLog("MiniIOMobileFramebuffer: flipping: AN UNDERRUN after %u flips (%s on the panel): undone, the firmware's buffer shown "
			    "again\n", fFlipChecks, fFrontSurface != NULL ? "the window server's surface" : "a buffer of this driver's");
			pipeUnscaled();
			fPipeRegs[SSPP_SRC0_ADDR / 4] = (uint32_t) fFlipPhys[0];
			fCtlRegs[CTL_INTF_FLUSH / 4] = 1u << fIntfIndex;
			fCtlRegs[CTL_FLUSH / 4] = (1u << fFlipBit) | CTL_FLUSH_INTF | (fPccFlush ? 1u << 13 : 0);
			fPccFlush = false;
			fBase = fFlipVirt[0];
			fFlipCount = 0;
			loader_screen_shown(0);
			return;
		}
	}
	fFlipChecks++;
}

/* The buffer the next frame is drawn into: not the one on the panel (flipSettle first). With the lock held. */
unsigned
IOMobileFramebuffer::flipBack(void)
{
	for (unsigned i = 1; i <= fFlipCount; i++) {
		const unsigned b = (fFront == FLIP_NONE ? 0 : fFront + i) % fFlipCount;

		if (b != fFront) {
			return b;
		}
	}
	return 0;
}

/* the new address into the pipe and its flush: the pipe's bit and the interface's (a video interface takes the flush at
 * its frame start: dpu_encoder_phys_vid flushes its interface with every frame, CTL_INTF_FLUSH first, then CTL_FLUSH) */
static inline void
flushAddress(volatile uint32_t * pipe, volatile uint32_t * ctl, uint32_t pipePhys, uint32_t ctlPhys, uint64_t address, uint32_t bit,
    uint32_t intf, uint32_t extra)
{
	__builtin_arm_dsb(0xf); /* (the frame in memory before the pipe is told to fetch it) */
	hakios_mmio_watch("the scanout pipe's SRC0_ADDR", pipePhys + SSPP_SRC0_ADDR);
	pipe[SSPP_SRC0_ADDR / 4] = (uint32_t) address;
	hakios_mmio_watch("ctl0 CTL_INTF_FLUSH", ctlPhys + CTL_INTF_FLUSH);
	ctl[CTL_INTF_FLUSH / 4] = 1u << intf;
	uint32_t vbits = gVideoFlushBits;

	gVideoFlushBits = 0;
	gFlushCheckMask = (1u << bit) | (vbits & DPU_FLUSH_VIDEO_BITS);
	hakios_mmio_watch("ctl0 CTL_FLUSH", ctlPhys + CTL_FLUSH);
	ctl[CTL_FLUSH / 4] = (1u << bit) | extra | CTL_FLUSH_INTF | vbits;
	__builtin_arm_dsb(0xf);
	hakios_mmio_watch(NULL, 0);
}

/* BUFFER, drawn, to the panel at the next refresh */
void
IOMobileFramebuffer::flipShow(unsigned buffer)
{
	if (buffer != 0 && buffer < FLIP_BUFFERS && !fFlipQuiescing && fFlipLow[buffer].virt != NULL && fFlipLow[buffer].bytes != 0) {
		/* (what the processor drew into the low buffer: out to memory, from every core, before the pipe fetches it) */
		MiniIOSurfaceLowCleanRange(fFlipLow[buffer].virt, fFlipLow[buffer].bytes);
	}
	pipeUnscaled();
	uint32_t extra = fPccFlush ? 1u << 13 : 0;              /* DSPP0's flush in CTL_FLUSH (DPU 5.x) */
	fPccFlush = false;
	if (!gDisplayDark) {
		flushAddress(fPipeRegs, fCtlRegs, fPipePhys, fCtlPhys, fFlipPhys[buffer], fFlipBit, fIntfIndex, extra);
	}
	if (!fFlipQuiescing && fFlipLock != NULL) {
		IOLockLock(fFlipLock);
	}
	fPending = buffer;
	fPendingSurface = NULL;
	if (!fFlipQuiescing && fFlipLock != NULL) {
		IOLockUnlock(fFlipLock);
	}
	fStatFlips++;
	loader_screen_shown(fFlipPhys[buffer]);
}

/* the window server's surface S itself (at ADDRESS) to the panel at the next refresh, stretched by the pipe: held, and its
 * shownReading up, until another frame has taken its place on the panel (flipSettle) */
void
IOMobileFramebuffer::flipShowSurface(MiniIOSurface * s, uint64_t address)
{
	MiniIOSurface * held = MiniIOSurfaceCopy(s->sid);

	if (held == NULL) {
		return;
	}
	OSIncrementAtomic((volatile SInt32 *) &held->shownReading);
	MiniIOSurfaceScanoutClean(held);
	pipeScaled(held);
	if (held->compressed) {
		static unsigned ubwcShown;

		ubwcPipeShow(fPipeRegs, &held->ubwc, (uint32_t) address);
		if (ubwcShown++ < 4) {
			IOLog("MiniIOMobileFramebuffer: fb_ubwc: compressed frame %u at %#llx (%ux%u, pitch %u, flags +%u pitch %u)\n",
			    ubwcShown, (unsigned long long) address, held->info.width, held->info.height, held->ubwc.pitch,
			    held->ubwc.flag_offset, held->ubwc.flag_pitch);
		}
	} else {
		ubwcPipeRestore(fPipeRegs);
	}
	scanoutQos(held->info.width, held->info.height, held->info.pixelFormat);
	uint32_t extra = fPccFlush ? 1u << 13 : 0;
	fPccFlush = false;
	if (!gDisplayDark) {
		flushAddress(fPipeRegs, fCtlRegs, fPipePhys, fCtlPhys, address, fFlipBit, fIntfIndex, extra);
	}
	if (!fFlipQuiescing && fFlipLock != NULL) {
		IOLockLock(fFlipLock);
	}
	fPending = FLIP_NONE;
	fPendingSurface = held;
	if (!fFlipQuiescing && fFlipLock != NULL) {
		IOLockUnlock(fFlipLock);
	}
	fStatFlips++;
	fStatScanned++;
	/* (the loader's screenshot is of this surface then, at its own size: "oem screenshot") */
	loader_screen_shown_frame(address, s->info.width, s->info.height, s->info.bytesPerRow);
}

/*
 * Whether this swap's frame can be shown as it is: the one layer, at the bottom, a surface of the window server's made in
 * one piece for the controller (BGRA, its whole picture over the whole display), and nothing that reads the frame as
 * drawn here (a recording, fb_diff; a video's layer of two planes is one more layer). Its address, or NULL.
 */
MiniIOSurface *
IOMobileFramebuffer::scanoutOf(const uint8_t * swap, MiniIOSurface ** surfaces, uint64_t * address)
{
	MiniIOSurface * s = surfaces[0];
	int32_t src[4], dst[4];

	if (!fScanoutOK || fRecBase != NULL || fDiff || s == NULL || swapWord(swap, SWAP_SURFACE(0)) == 0) {
		return NULL;
	}
	for (unsigned layer = 1; layer < SWAP_LAYERS; layer++) {
		if (swapWord(swap, SWAP_SURFACE(layer)) != 0) {
			return NULL;
		}
	}
	if (s->info.bytesPerElement != 4 || s->info.planeCount != 0) {
		return NULL;
	}
	memcpy(src, swap + SWAP_SOURCE(0), sizeof(src));
	memcpy(dst, swap + SWAP_DEST(0), sizeof(dst));
	if (!((src[2] <= 0 || src[3] <= 0) || (src[0] == 0 && src[1] == 0 && src[2] == (int32_t) s->info.width && src[3] == (int32_t) s->info.height)) ||
	    !((dst[2] <= 0 || dst[3] <= 0) || (dst[0] == 0 && dst[1] == 0 && dst[2] == (int32_t) fWidth && dst[3] == (int32_t) fHeight))) {
		return NULL;
	}
	*address = MiniIOSurfaceScanoutAddress(s);
	return *address != 0 && (*address & 63) == 0 ? s : NULL;
}

/* ---- fb_video_pipe: a video's NV12 planes on VIG1 under the UI surface on VIG0 ---- */
static void
videoClockForce(uint32_t *saved)
{
	*saved = gVidTopRegs[TOP_CLK_FORCE_VIG1 / 4];
	gVidTopRegs[TOP_CLK_FORCE_VIG1 / 4] = *saved | 1u;
	__builtin_arm_dsb(0xf);
}

static bool
videoOpen(void)
{
	if (gVideoOpened) {
		return true;
	}
	if (!gVideoPipe || gVig1Regs == NULL || gLm0Regs == NULL || gVidTopRegs == NULL || gVidCtlRegs == NULL) {
		return false;
	}
	uint32_t layer = gVidCtlRegs[CTL_LAYER_LM0 / 4];

	if (layer & (7u << 3)) {
		IOLog("MiniIOMobileFramebuffer: fb_video_pipe: firmware has VIG1 in its mixer (ctl0 layer %#x): left alone\n", layer);
		return false;
	}
	uint32_t force;

	videoClockForce(&force);
	for (unsigned i = 0; i < VIDEO_WORDS; i++) {
		gVideoSaved[i] = gVig1Regs[video_regs[i] / 4];
	}
	gVidTopRegs[TOP_CLK_FORCE_VIG1 / 4] = force;
	__builtin_arm_dsb(0xf);
	for (unsigned i = 0; i < 4; i++) {
		gVideoLm[i] = gLm0Regs[(LM_STAGE2 + (i >= 2 ? LM_STAGE3 - LM_STAGE2 : 0) + 4 * (i & 1)) / 4];
	}
	gVideoCtl = layer;
	gVideoOpened = true;
	IOLog("MiniIOMobileFramebuffer: fb_video_pipe: video layer taken (VIG1 saved %u regs, lm0 %#x %#x %#x %#x, ctl %#x)\n",
	    (unsigned)VIDEO_WORDS, gVideoLm[0], gVideoLm[1], gVideoLm[2], gVideoLm[3], gVideoCtl);
	return true;
}

void
IOMobileFramebuffer::videoRestore(void)
{
	if (!gVideoOn) {
		return;
	}
	uint32_t force;

	videoClockForce(&force);
	for (unsigned i = 0; i < VIDEO_WORDS; i++) {
		gVig1Regs[video_regs[i] / 4] = gVideoSaved[i];
	}
	gVidTopRegs[TOP_CLK_FORCE_VIG1 / 4] = force;
	for (unsigned i = 0; i < 4; i++) {
		gLm0Regs[(LM_STAGE2 + (i >= 2 ? LM_STAGE3 - LM_STAGE2 : 0) + 4 * (i & 1)) / 4] = gVideoLm[i];
	}
	gVidCtlRegs[CTL_LAYER_LM0 / 4] = gVideoCtl;
	gVideoOn = false;
	gVideoFlushBits = DPU_FLUSH_VIDEO_BITS;
	__builtin_arm_dsb(0xf);
}

static bool
videoStage(const struct fb_video_plan * p)
{
	if (!videoOpen()) {
		return false;
	}
	uint32_t force;

	videoClockForce(&force);
	uint32_t w = p->src_w, h = p->src_h;
	volatile uint32_t * v = gVig1Regs;

	v[SSPP_SRC_SIZE / 4] = h << 16 | w;
	v[SSPP_SRC_XY / 4] = 0;
	v[SSPP_OUT_SIZE / 4] = p->dst_h << 16 | p->dst_w;
	v[SSPP_OUT_XY / 4] = p->dst_y << 16 | p->dst_x;
	v[SSPP_SRC0_ADDR / 4] = p->luma;
	v[SSPP_SRC1_ADDR / 4] = p->chroma;
	v[SSPP_SRC_YSTRIDE0 / 4] = w | w << 16;
	v[SSPP_SRC_YSTRIDE1 / 4] = 0;
	v[SSPP_SRC_FORMAT / 4] = SRC_FORMAT_NV12;
	v[SSPP_SRC_UNPACK / 4] = SRC_UNPACK_NV12;
	v[SSPP_SRC_OP_MODE / 4] = SRC_OP_PE_OVERRIDE;
	v[0x100 / 4] = v[0x104 / 4] = v[0x110 / 4] = v[0x114 / 4] = v[0x120 / 4] = v[0x124 / 4] = 0;
	v[(SSPP_SW_PIX_EXT + 8) / 4] = h << 16 | w;
	v[(SSPP_SW_PIX_EXT + 0x18) / 4] = (h / 2) << 16 | (w / 2);
	v[(SSPP_SW_PIX_EXT + 0x28) / 4] = h << 16 | w;
	v[CSC_OP / 4] = gVideoSaved[0] & 0;   /* overwritten below with saved OR YUV */
	v[CSC_OP / 4] = v[CSC_OP / 4];
	for (unsigned i = 0; i < 17; i++) {
		v[(CSC_MATRIX_FIRST + 4 * i) / 4] = csc10_601l[i];
	}
	for (unsigned i = 0; i < 4; i++) {
		v[(QSEED_PHASE_STEP_Y_H + 4 * i) / 4] = p->step[i];
	}
	v[QSEED_PRELOAD / 4] = 4u | 3u << 8 | 4u << 16 | 3u << 24;
	v[QSEED_SRC_SIZE_Y_RGB_A / 4] = h << 16 | w;
	v[QSEED_SRC_SIZE_UV / 4] = (h / 2) << 16 | (w / 2);
	v[QSEED_DST_SIZE / 4] = p->dst_h << 16 | p->dst_w;
	for (unsigned i = 0; i < 4; i++) {
		v[(QSEED_PHASE_INIT_Y_H + 4 * i) / 4] = 0;
	}
	v[QSEED_OP_MODE / 4] = SCALER_OP_NV12;
	/* keep the CSC enable while setting YUV source format */
	uint32_t csc = 0;
	for (unsigned i = 0; i < VIDEO_WORDS; i++) {
		if (video_regs[i] == CSC_OP) {
			csc = gVideoSaved[i];
		}
	}
	v[CSC_OP / 4] = csc | CSC10_OP_YUV;
	gVidTopRegs[TOP_CLK_FORCE_VIG1 / 4] = force;
	gVideoOn = true;
	gVideoFlushBits = DPU_FLUSH_VIDEO_BITS;
	__builtin_arm_dsb(0xf);
	gLm0Regs[LM_STAGE2 / 4] = LM_BLEND_VIDEO_OP;
	gLm0Regs[(LM_STAGE2 + 4) / 4] = LM_CONST_ALPHA_OPAQUE;
	gLm0Regs[LM_STAGE3 / 4] = LM_BLEND_UI_OP;
	gLm0Regs[(LM_STAGE3 + 4) / 4] = LM_CONST_ALPHA_OPAQUE;
	gVidCtlRegs[CTL_LAYER_LM0 / 4] = CTL_LAYER_VIDEO;
	__builtin_arm_dsb(0xf);
	if (gVideoShown++ < 3) {
		IOLog("MiniIOMobileFramebuffer: fb_video_pipe: frame %u: %ux%u -> %u,%u %ux%u luma %#x chroma %#x steps %#x %#x %#x %#x\n",
		    gVideoShown - 1, w, h, p->dst_x, p->dst_y, p->dst_w, p->dst_h, p->luma, p->chroma, p->step[0], p->step[1],
		    p->step[2], p->step[3]);
	}
	return true;
}

/* The three NV12 slots below 4 GB for the video plane, once, at start if the pipe is asked for (otherwise on first use). */
static bool
videoSlotsMake(void)
{
	uint32_t need;

	if (gVideoSlot[0].virt) {
		return true;
	}
	if (gVideoSlotsFailed) {
		return false;
	}
	need = fb_video_uv_offset(FB_VIDEO_MAX_W, FB_VIDEO_MAX_H) + FB_VIDEO_MAX_W * (FB_VIDEO_MAX_H / 2);
	for (unsigned i = 0; i < FB_VIDEO_RING; i++) {
		if (!MiniIOSurfaceLowAllocate(need, &gVideoSlot[i])) {
			gVideoSlotsFailed = true;
			for (unsigned j = 0; j < i; j++) {
				MiniIOSurfaceLowRelease(&gVideoSlot[j]);
			}
			return false;
		}
	}
	IOLog("MiniIOMobileFramebuffer: fb_video_pipe: %u video slots of %u KB\n", (unsigned)FB_VIDEO_RING, need >> 10);
	return true;
}

MiniIOSurface *
IOMobileFramebuffer::videoScanout(const uint8_t * swap, MiniIOSurface ** surfaces, uint64_t * address)
{
	static unsigned vidDiag, vidRej, vidUIOnly;
	MiniIOSurface * video = NULL, * ui = NULL;
	unsigned videoLayer = 0, uiLayer = 0, videos = 0, uis = 0;

	if (!gVideoPipe || !fScanoutOK || fRecBase != NULL || fDiff) {
		return NULL;
	}
	for (unsigned layer = 0; layer < SWAP_LAYERS; layer++) {
		MiniIOSurface * s = surfaces[layer];

		if (swapWord(swap, SWAP_SURFACE(layer)) == 0) {
			continue;
		}
		if (s == NULL) {
			vidUIOnly++;
			return NULL;
		}
		if (s->info.planeCount == 2) {
			video = s;
			videoLayer = layer;
			videos++;
		} else if (s->info.planeCount == 0 && s->info.bytesPerElement == 4) {
			ui = s;
			uiLayer = layer;
			uis++;
		} else {
			vidUIOnly++;
			return NULL;
		}
	}
	/* ordinary UI frames have no video plane: stay quiet (they used to burn the first-scan diagnostics at boot) */
	if (videos == 0 && uis == 1) {
		vidUIOnly++;
		return NULL;
	}
	if (vidDiag < 16) {
		vidDiag++;
		IOLog("MiniIOMobileFramebuffer: fb_video_pipe: scan %u: surfaces %u %u %u %u formats %08x %08x %08x %08x planes %u %u %u %u (ui-only %u)\n",
		    vidDiag, swapWord(swap, SWAP_SURFACE(0)), swapWord(swap, SWAP_SURFACE(1)), swapWord(swap, SWAP_SURFACE(2)),
		    swapWord(swap, SWAP_SURFACE(3)), surfaces[0] ? surfaces[0]->info.pixelFormat : 0,
		    surfaces[1] ? surfaces[1]->info.pixelFormat : 0, surfaces[2] ? surfaces[2]->info.pixelFormat : 0,
		    surfaces[3] ? surfaces[3]->info.pixelFormat : 0, surfaces[0] ? surfaces[0]->info.planeCount : 0,
		    surfaces[1] ? surfaces[1]->info.planeCount : 0, surfaces[2] ? surfaces[2]->info.planeCount : 0,
		    surfaces[3] ? surfaces[3]->info.planeCount : 0, vidUIOnly);
	}
	#define VREJECT(why) do { if (vidRej < 32) { vidRej++; IOLog("MiniIOMobileFramebuffer: fb_video_pipe: skipped: %s (videos %u uis %u surfaces %u %u %u %u)\n", why, videos, uis, swapWord(swap, SWAP_SURFACE(0)), swapWord(swap, SWAP_SURFACE(1)), swapWord(swap, SWAP_SURFACE(2)), swapWord(swap, SWAP_SURFACE(3))); } return NULL; } while (0)

	if (videos != 1 || uis != 1 || video->info.pixelFormat != FOURCC('4', '2', '0', 'v')) {
		VREJECT("not one 420v video + one BGRA UI");
	}
	const struct minisurf_plane * luma = &video->planes[0], * chroma = &video->planes[1];

	if (luma->width == 0 || luma->height == 0 || chroma->bytesPerElement != 2 || chroma->width * 2 != luma->width ||
	    chroma->height * 2 != luma->height) {
		VREJECT("planes not 4:2:0");
	}
	int32_t src[4], dst[4];
	memcpy(src, swap + SWAP_SOURCE(videoLayer), sizeof(src));
	memcpy(dst, swap + SWAP_DEST(videoLayer), sizeof(dst));
	if (dst[2] <= 0 || dst[3] <= 0) {
		dst[0] = dst[1] = 0;
		dst[2] = (int32_t) fWidth;
		dst[3] = (int32_t) fHeight;
	}
	int32_t sx = src[0], sy = src[1], sw = src[2], sh = src[3];
	if (sw <= 0 || sh <= 0) {
		sx = sy = 0;
		sw = (int32_t) luma->width;
		sh = (int32_t) luma->height;
	}
	if (sx < 0 || sy < 0 || sw < 2 || sh < 2 || (sx | sy | sw | sh) & 1 ||
	    sx + sw > (int32_t) luma->width || sy + sh > (int32_t) luma->height) {
		VREJECT("bad source rect");
	}
	/* panel destination in panel pixels */
	int64_t dx0 = (int64_t) dst[0] * fPanelWidth / fWidth, dx1 = ((int64_t) dst[0] + dst[2]) * fPanelWidth / fWidth;
	int64_t dy0 = (int64_t) dst[1] * fPanelHeight / fHeight, dy1 = ((int64_t) dst[1] + dst[3]) * fPanelHeight / fHeight;

	if (dx1 <= dx0 || dy1 <= dy0) {
		VREJECT("empty destination");
	}
	uint32_t dst_w = (uint32_t)(dx1 - dx0), dst_h = (uint32_t)(dy1 - dy0);
	if (sw > dst_w * FB_VIDEO_DOWNSCALE_MAX || sh > dst_h * FB_VIDEO_DOWNSCALE_MAX ||
	    dst_w > sw * FB_VIDEO_UPSCALE_MAX || dst_h > sh * FB_VIDEO_UPSCALE_MAX) {
		VREJECT("scale out of range");
	}
	if (!fb_video_fits(sw, sh)) {
		VREJECT("part larger than slot");
	}
	/* UI surface: one BGRA surface covering the display as the firmware's scanout */
	int32_t us[4], ud[4];
	memcpy(us, swap + SWAP_SOURCE(uiLayer), sizeof(us));
	memcpy(ud, swap + SWAP_DEST(uiLayer), sizeof(ud));
	if (!((us[2] <= 0 || us[3] <= 0) || (us[0] == 0 && us[1] == 0 && us[2] == (int32_t) ui->info.width && us[3] == (int32_t) ui->info.height)) ||
	    !((ud[2] <= 0 || ud[3] <= 0) || (ud[0] == 0 && ud[1] == 0 && ud[2] == (int32_t) fWidth && ud[3] == (int32_t) fHeight))) {
		VREJECT("UI rect not full display");
	}
	*address = MiniIOSurfaceScanoutAddress(ui);
	if (*address == 0 || (*address & 63) != 0) {
		VREJECT("UI no scanout address");
	}
	/* copy the visible part into a low slot */
	const uint8_t * base = video->pixels();
	if (base == NULL ||
	    !video->holds(luma->offset + (uint64_t)(sy + sh - 1) * luma->bytesPerRow, (uint64_t)(sx + sw)) ||
	    !video->holds(chroma->offset + (uint64_t)(sy / 2 + sh / 2 - 1) * chroma->bytesPerRow, (uint64_t)(sx + sw))) {
		VREJECT("video memory bounds");
	}
	if (!videoSlotsMake()) {
		VREJECT("no low memory for video slots");
	}
	MiniIOSurfaceLowBuffer * slot = &gVideoSlot[gVideoNext++ % FB_VIDEO_RING];
	uint32_t uv = fb_video_uv_offset(sw, sh), bytes = uv + sw * (sh / 2);

	if (bytes > slot->bytes) {
		VREJECT("slot too small");
	}
	const uint8_t * lrow = base + luma->offset + (size_t) sy * luma->bytesPerRow + sx;
	const uint8_t * crow = base + chroma->offset + (size_t)(sy / 2) * chroma->bytesPerRow + sx;
	for (uint32_t y = 0; y < sh; y++) {
		memcpy(slot->virt + (size_t) y * sw, lrow + (size_t) y * luma->bytesPerRow, sw);
	}
	for (uint32_t y = 0; y < sh / 2; y++) {
		memcpy(slot->virt + uv + (size_t) y * sw, crow + (size_t) y * chroma->bytesPerRow, sw);
	}
	MiniIOSurfaceLowCleanRange(slot->virt, bytes);
	struct fb_video_plan plan;

	bzero(&plan, sizeof(plan));
	plan.luma = (uint32_t) slot->phys;
	plan.chroma = (uint32_t)(slot->phys + uv);
	plan.src_w = sw;
	plan.src_h = sh;
	plan.dst_x = (uint32_t) dx0;
	plan.dst_y = (uint32_t) dy0;
	plan.dst_w = dst_w;
	plan.dst_h = dst_h;
	plan.step[0] = (uint32_t)(((uint64_t) sw << FB_VIDEO_PHASE_SHIFT) / dst_w);
	plan.step[1] = (uint32_t)(((uint64_t) sh << FB_VIDEO_PHASE_SHIFT) / dst_h);
	plan.step[2] = plan.step[0] / 2;
	plan.step[3] = plan.step[1] / 2;
	if (!videoStage(&plan)) {
		VREJECT("videoStage failed");
	}
	return ui;
}

/* Before the kernel gives the phone back to the loader: the frame on the panel put into the firmware's buffer, which is
 * shown again -- the loader and the UEFI draw into that one (loader_return.c) */
void
IOMobileFramebuffer::flipQuiesce(void)
{
	MiniIOSurface * surface;
	unsigned shown;

	if (fFlipCount == 0) {
		return;
	}
	fFlipQuiescing = true;
	if (gVideoOn) {
		videoRestore();
	}
	surface = fPendingSurface != NULL ? fPendingSurface : fPending == FLIP_NONE ? fFrontSurface : NULL;
	shown = fPending != FLIP_NONE ? fPending : fFront;
	if (surface != NULL) {
		/* (the window server's surface on the panel: drawn into the firmware's buffer, scaled, as a frame was before) */
		int32_t whole[4] = { 0, 0, 0, 0 };

		fBase = fFlipVirt[0];
		/*
		 * by this thread alone: the other processors are stopped by now and nothing may wait here (preemption is off) --
		 * handed out to the helpers, the rows waited on a lock, and the end of every run that the clock ended
		 * (loader_return_after, two hours) was a panic, "Attempt to take mutex with preemption disabled", and a hung phone
		 */
		fThreads = 1;
		drawLayer(surface, whole, whole);
	} else if (shown != 0 && shown != FLIP_NONE) {
		for (uint32_t y = 0; y < fPanelHeight; y++) {
			const volatile uint64_t * from = (const volatile uint64_t *) (fFlipVirt[shown] + (size_t) y * fRowBytes);
			volatile uint64_t * to = (volatile uint64_t *) (fFlipVirt[0] + (size_t) y * fRowBytes);

			for (uint32_t x = 0; x < fPanelWidth / 2; x++) {
				to[x] = from[x];
			}
		}
	}
	flipShow(0);
	fBase = fFlipVirt[0];
	fFlipCount = 0;
	loader_screen_shown(0);
}

void
IOMobileFramebuffer::flipDark(bool dark)
{
	if (dark) {
		if (!gDisplayDark) {
			gDisplayDark = true;
			IOLog("MiniIOMobileFramebuffer: display dark: flips gated (panel asleep)\n");
		}
		return;
	}
	if (!gDisplayDark) {
		return;
	}
	gDisplayDark = false;
	IOLog("MiniIOMobileFramebuffer: display lit: flips resumed, latest frame flushed\n");
	if (fFlipLock == NULL || fCtlRegs == NULL || fPipeRegs == NULL || fFlipCount == 0) {
		return;
	}
	uint64_t addr = 0;
	IOLockLock(fFlipLock);
	if (fPendingSurface != NULL) {
		addr = MiniIOSurfaceScanoutAddress(fPendingSurface);
	} else if (fPending != FLIP_NONE && fPending != 0) {
		addr = fFlipPhys[fPending];
	} else if (fFrontSurface != NULL) {
		addr = MiniIOSurfaceScanoutAddress(fFrontSurface);
	} else if (fFront != FLIP_NONE && fFront != 0) {
		addr = fFlipPhys[fFront];
	}
	IOLockUnlock(fFlipLock);
	if (addr != 0) {
		uint32_t extra = fPccFlush ? 1u << 13 : 0;

		fPccFlush = false;
		flushAddress(fPipeRegs, fCtlRegs, fPipePhys, fCtlPhys, addr, fFlipBit, fIntfIndex, extra);
	}
}

extern "C" void
hakios_display_poll_settle(void)
{
	if (gFlipping != NULL) {
		gFlipping->pollFlipSettle();
	}
}

extern "C" void
hakios_display_quiesce(void)
{
	if (gFlipping != NULL) {
		gFlipping->flipQuiesce();
	}
}

extern "C" void
hakios_display_dark(bool dark)
{
	if (gFlipping != NULL) {
		gFlipping->flipDark(dark);
	}
}

void
IOMobileFramebuffer::record(MiniIOSurface * s)
{
	struct rec_header * header = (struct rec_header *) fRecBase;
	uint64_t now = mach_absolute_time(), since_first, since_start = 0, frame_size;
	struct rec_frame * frame;
	uint8_t * to;

	if (fFirstFrame == 0) {
		fFirstFrame = now;
	}
	if (fRecBase == NULL || fRecDone || s->compressed || s->info.width < fWidth || s->info.height < fHeight) {
		return;
	}
	absolutetime_to_nanoseconds(now - fFirstFrame, &since_first);
	if (since_first < (uint64_t) gRecStart * NSEC_PER_SEC) {
		return;
	}
	if (fRecFirst == 0) {
		uint64_t began;

		fRecFirst = now;
		absolutetime_to_nanoseconds(now, &began);
		header->began = began;
		IOLog("MiniIOMobileFramebuffer: the recording begins at %llu.%03llu s of the kernel's time (mach_absolute_time)\n",
		    began / NSEC_PER_SEC, began / NSEC_PER_MSEC % 1000);
	}
	absolutetime_to_nanoseconds(now - fRecFirst, &since_start);
	frame_size = sizeof(*frame) + (uint64_t) header->width * header->height * 3;
	if (since_start > (uint64_t) gRecSeconds * NSEC_PER_SEC || (fRecUsed + frame_size > fRecSize && !gRecRing)) {
		fRecDone = true;
		IOLog("MiniIOMobileFramebuffer: recording finished: %u frames, %llu MB\n", header->frames, fRecUsed >> 20);
		return;
	}
	if (fRecUsed + frame_size > fRecSize) {
		/* (rec_ring) round again: over the oldest, which is the next one */
		fRecUsed = sizeof(*header);
		fRecWrapped = true;
	}
	frame = (struct rec_frame *) (fRecBase + fRecUsed);
	/*
	 * The surface it came from and the low bits of its last GPU submission ride in the time's top bits -- a run is far
	 * shorter than 2^40 ns -- for telling which buffer a frame that flickers was: tools/recording.py writes them to tags.txt
	 */
	frame->nanoseconds = (since_start & ((1ull << 40) - 1)) | (uint64_t) (s->sid & 0xffff) << 40 | (uint64_t) (s->drawn & 0xff) << 56;
	to = (uint8_t *) (frame + 1);
	/* (a frame of another surface than the first, smaller, or one whose rows are not in its memory: not recorded) */
	if (header->width == 0 || header->height == 0 ||
	    !s->holds((uint64_t) ((header->height - 1) * REC_STEP + 1) * s->info.bytesPerRow,
	    (uint64_t) ((header->width - 1) * REC_STEP + 2) * 4)) {
		return;
	}
	for (uint32_t y = 0; y < header->height; y++) {
		const uint32_t * from = (const uint32_t *) (s->pixels() + (size_t) (y * REC_STEP + 1) * s->info.bytesPerRow);

		for (uint32_t x = 0; x < header->width; x++) {
			uint32_t pixel = from[x * REC_STEP + 1];        /* B G R A in memory */

			*to++ = (uint8_t) (pixel >> 16);
			*to++ = (uint8_t) (pixel >> 8);
			*to++ = (uint8_t) pixel;
		}
	}
	fRecUsed += frame_size;
	if (!fRecWrapped) {
		header->frames++;
		loader_recording[1] = fRecUsed;
	} else {
		/* the memory full of frames: all of them are handed over, from the one after this */
		header->oldest = (uint32_t) ((fRecUsed - sizeof(*header)) / frame_size);
		if (header->oldest >= header->frames) {
			header->oldest = 0;
		}
		loader_recording[1] = sizeof(*header) + (uint64_t) header->frames * frame_size;
	}
}

MiniIOSurface *
IOMobileFramebuffer::defaultSurface(void)
{
	IOLockLock(fLock);
	if (fDefaultSurface == NULL) {
		fDefaultSurface = MiniIOSurfaceCreateSimple(fWidth, fHeight, FOURCC('B', 'G', 'R', 'A'));
	}
	IOLockUnlock(fLock);
	return fDefaultSurface;
}

/*
 * Two pixels mixed: `w` of 256 of the second. Two of the four channels at a time, in one word.
 */
static inline uint32_t
blend(uint32_t a, uint32_t b, uint32_t w)
{
	uint32_t rb = ((a & 0xff00ff) * (256 - w) + (b & 0xff00ff) * w) >> 8 & 0xff00ff;
	uint32_t ga = ((a >> 8 & 0xff00ff) * (256 - w) + (b >> 8 & 0xff00ff) * w) & 0xff00ff00;

	return rb | ga;
}

/* A premultiplied pixel `s` over `d` (fb_yuv). */
static inline uint32_t
over(uint32_t s, uint32_t d)
{
	uint32_t a = s >> 24, k = 255 - a;

	if (a == 255) {
		return s;
	}
	if (a == 0 && (s & 0xffffff) == 0) {
		return d;
	}
	uint32_t rb = (s & 0xff00ff) + (((d & 0xff00ff) * k + 0x800080) >> 8 & 0xff00ff);
	uint32_t ga = (s >> 8 & 0xff00ff) + (((d >> 8 & 0xff00ff) * k + 0x800080) >> 8 & 0xff00ff);

	/* (premultiplied: a channel is at most the alpha, so each sum stays within its byte) */
	return (rb & 0xff00ff) | (ga & 0xff00ff) << 8;
}

/*
 * Where the middle of the `i`th of `out` pixels falls among `in` of them, in 256ths of a pixel,
 * kept within the first and the last.
 */
static inline int64_t
sample_at(int64_t i, int64_t in, int64_t out)
{
	int64_t at = ((2 * i + 1) * in - out) * 128 / out;

	return at < 0 ? 0 : at > (in - 1) * 256 ? (in - 1) * 256 : at;
}

/*
 * The rows of one layer, from `y0` to `y1` (panel rows), as drawLayer() has worked them out:
 * scaling a whole frame takes one processor some 9 ms, so with boot-arg fb_threads=N it is shared
 * out between N of them, each with rows of its own and a row of blending of its own.
 */
struct RowJob {
	const uint8_t * pixels;
	uint32_t        stride;
	int32_t         sx, sy, sw, sh, px0, py0, px1, py1, cx0, cx1;
	int32_t         cy0, cy1;               /* the rows of [py0, py1) that are on the panel (as cx0, cx1 its columns) */
	bool            filter, unscaled, over;
	uint64_t        target;                 /* the panel's readout it is for (scanWaitRows()) */
};

void
IOMobileFramebuffer::drawRows(const RowJob * job, int32_t y0, int32_t y1, uint32_t * blendRow)
{
	const uint8_t * pixels = job->pixels;
	uint32_t stride = job->stride;
	int32_t sx = job->sx, sy = job->sy, sw = job->sw, sh = job->sh;
	int32_t px0 = job->px0, py0 = job->py0, py1 = job->py1, cx0 = job->cx0, cx1 = job->cx1;
	bool filter = job->filter;
	bool timely = scanWaitRows(y0 > 0 ? y0 : 0, y1, job->target);

	for (int32_t y = y0; y < y1; y++) {
		const uint32_t * from;
		uint32_t * to;

		if (y < 0 || (uint32_t) y >= fPanelHeight) {
			continue;
		}
		to = (uint32_t *) ((fBackBuffer ? fBackBuffer : fBase) + (size_t) y * fRowBytes);
		if (job->unscaled) {
			/* not scaled at all */
			if (job->over) {
				const uint32_t * row = (const uint32_t *) (pixels + (size_t) (sy + y - py0) * stride) + sx;

				for (int32_t x = 0; x < sw; x++) {
					to[px0 + x] = over(row[x], to[px0 + x]);
				}
				continue;
			}
			memcpy(to + px0, pixels + (size_t) (sy + y - py0) * stride + (size_t) sx * 4, (size_t) sw * 4);
			continue;
		}
		if (filter) {
			int64_t at = sample_at(y - py0, sh, py1 - py0);
			uint32_t row = (uint32_t) (at >> 8), weight = (uint32_t) (at & 255);
			const uint32_t * upper = (const uint32_t *) (pixels + (size_t) (sy + row) * stride) + sx;

			if (weight == 0 || row + 1 >= (uint32_t) sh) {
				from = upper;
			} else {
				const uint32_t * lower = (const uint32_t *) (pixels + (size_t) (sy + row + 1) * stride) + sx;
				uint32_t first = fColumn[cx0], last = fColumn[cx1 - 1] + 1 < (uint32_t) sw ? fColumn[cx1 - 1] + 1 : fColumn[cx1 - 1];

				uint32_t * __restrict mixed = blendRow;

				for (uint32_t c = first; c <= last; c++) {
					uint32_t a = upper[c], b = lower[c];

					mixed[c] = a == b ? a : blend(a, b, weight);           /* (most of a screen is the same as next to it) */
				}
				from = blendRow;
			}
		} else {
			from = (const uint32_t *) (pixels + (size_t) (sy + (int64_t) (y - py0) * sh / (py1 - py0)) * stride);
		}
		if (fDiff) {
			for (int32_t x = cx0; x < cx1; x++) {
				uint32_t value = filter ? blend(from[fColumn[x]], from[fColumn[x] + (fColumnWeight[x] != 0)], fColumnWeight[x]) :
				    from[fColumn[x]];

				if (to[x] != value) {
					fDiffPixels++;
					fDiffLeft = (uint32_t) x < fDiffLeft ? (uint32_t) x : fDiffLeft;
					fDiffRight = (uint32_t) x > fDiffRight ? (uint32_t) x : fDiffRight;
					fDiffTop = (uint32_t) y < fDiffTop ? (uint32_t) y : fDiffTop;
					fDiffBottom = (uint32_t) y > fDiffBottom ? (uint32_t) y : fDiffBottom;
				}
			}
		}
		if (filter) {
			const uint32_t * __restrict column = fColumn + cx0;
			const uint16_t * __restrict weights = fColumnWeight + cx0;
			uint32_t * __restrict out = to + cx0;

			for (uint32_t i = 0, n = (uint32_t) (cx1 - cx0); i < n; i++) {
				uint32_t c = column[i], w = weights[i], a = from[c];
				uint32_t value = w == 0 || a == from[c + 1] ? a : blend(a, from[c + 1], w);

				out[i] = job->over ? over(value, out[i]) : value;
			}
		} else if (job->over) {
			for (int32_t x = cx0; x < cx1; x++) {
				to[x] = over(from[fColumn[x]], to[x]);
			}
		} else {
			for (int32_t x = cx0; x < cx1; x++) {
				to[x] = from[fColumn[x]];
			}
		}
	}
	if (!timely || !scanInTime(y0 > 0 ? y0 : 0, job->target)) {
		__atomic_fetch_add(&fScanLate, 1, __ATOMIC_RELAXED);
	}
}

/*
 * Share `share` of fThreads of a layer's rows. Written for a readout of the panel (job->target), the
 * shares are stripes taken in turn, so that all the drawers go down the frame together, top first,
 * ahead of the readout that comes down after them: the top of the frame is done almost at once and
 * the frame needs to be begun only a little before its readout. Without, each share is one block.
 */
#define SCAN_STRIPE     16

void
IOMobileFramebuffer::drawShare(const RowJob * job, unsigned share, uint32_t * blendRow)
{
	int32_t rows = job->cy1 - job->cy0;

	if (job->target == 0) {
		drawRows(job, job->cy0 + (int32_t) ((int64_t) rows * share / fThreads),
		    job->cy0 + (int32_t) ((int64_t) rows * (share + 1) / fThreads), blendRow);
		return;
	}
	for (int32_t y = job->cy0 + (int32_t) share * SCAN_STRIPE; y < job->cy1; y += (int32_t) fThreads * SCAN_STRIPE) {
		drawRows(job, y, y + SCAN_STRIPE < job->cy1 ? y + SCAN_STRIPE : job->cy1, blendRow);
	}
}

/* A helper of the scaling (fb_threads): waits for rows to do, does them, says so. */
void
IOMobileFramebuffer::helperMain(void * self, wait_result_t result __unused)
{
	IOMobileFramebuffer * fb = (IOMobileFramebuffer *) self;
	unsigned index;
	uint64_t done = 0;
	bool bound = false;

	IOLockLock(fb->fHelperLock);
	index = fb->fHelpersStarted++;
	IOLockUnlock(fb->fHelperLock);
	for (;;) {
		const RowJob * job;
		uint32_t * blend;

		IOLockLock(fb->fHelperLock);
		while (fb->fHelperGeneration == done) {
			IOLockSleep(fb->fHelperLock, &fb->fHelperGeneration, THREAD_UNINT);
		}
		done = fb->fHelperGeneration;
		job = fb->fHelperJob;
		IOLockUnlock(fb->fHelperLock);
		if (!bound) {
			bound = true;           /* (at the first frame: every core is up by then) */
			bindDrawer(index + 1, "a helper");
		}
		if (job->pixels == NULL) {
			int32_t y0 = (int32_t) ((int64_t) fb->fPanelHeight * (index + 1) / fb->fThreads);
			int32_t y1 = (int32_t) ((int64_t) fb->fPanelHeight * (index + 2) / fb->fThreads);
			if (y1 > y0 && fb->fBackBuffer != NULL && fb->fBase != NULL) {
				bool timely = scanWaitRows(y0, y1, job->target);

				toPanel(fb->fBase + (size_t) y0 * fb->fRowBytes, fb->fBackBuffer + (size_t) y0 * fb->fRowBytes, (size_t) (y1 - y0) * fb->fRowBytes);
				if (!timely || !scanInTime(y0, job->target)) {
					__atomic_fetch_add(&fb->fScanLate, 1, __ATOMIC_RELAXED);
				}
			}
		} else {
			blend = fb->fHelperBlend[index];
			fb->drawShare(job, index + 1, blend);
		}
		IOLockLock(fb->fHelperLock);
		fb->fHelpersBusy--;
		if (fb->fHelpersBusy == 0) {
			IOLockWakeup(fb->fHelperLock, &fb->fHelpersBusy, true);
		}
		IOLockUnlock(fb->fHelperLock);
	}
}

/*
 * The model of the panel's readouts (gPanel), from its counters, watched for up to a tenth of a second:
 * two lines of one readout give the time a line takes, the beginnings of two readouts the period.
 * Anything that does not look like a command-mode panel's readout leaves the model off, and this
 * driver as it was without one.
 */
void
IOMobileFramebuffer::scanCalibrate(void)
{
	uint64_t deadline = mach_absolute_time() + usToAbs(100000), at[2] = { 0, 0 }, start = 0, now;
	uint32_t frame, line, frames[2] = { 0, 0 }, lines[2] = { 0, 0 }, firstFrame = 0;
	bool counting = false;

	if (!hakios_display_scan_start()) {
		printf("MiniIOMobileFramebuffer: panel scan: no readout counters on this board: frames written at once\n");
		return;
	}
	gPanel.lines = fPanelHeight;
	while ((now = mach_absolute_time()) < deadline) {
		if (!hakios_display_scan(&frame, &line)) {
			return;
		}
		now = mach_absolute_time();
		if (line >= 100 && line + 100 < fPanelHeight) {
			if (!counting || frame != frames[0] || line < lines[0]) {
				at[0] = now, lines[0] = line, frames[0] = frame, counting = true;    /* (a readout of its own) */
			} else if (line >= lines[0] + 400) {
				at[1] = now, lines[1] = line, frames[1] = frame;
				gPanel.line_ticks = (at[1] - at[0]) / (lines[1] - lines[0]);
				start = at[1] - (uint64_t) lines[1] * gPanel.line_ticks;
				firstFrame = frame;
				break;
			}
		}
		IODelay(40);
	}
	if (start == 0) {
		printf("MiniIOMobileFramebuffer: panel scan: no readout seen in 100 ms: frames written at once\n");
		return;
	}
	/* the beginning of a later readout, for the period */
	while ((now = mach_absolute_time()) < deadline) {
		if (!hakios_display_scan(&frame, &line)) {
			return;
		}
		now = mach_absolute_time();
		if (frame != firstFrame && line >= 100 && line + 100 < fPanelHeight) {
			uint64_t later = now - (uint64_t) line * gPanel.line_ticks, period = (later - start) / (frame - firstFrame);
			uint64_t ns;

			absolutetime_to_nanoseconds(period, &ns);
			/* (a command-mode panel's readout takes half a refresh or so; a video panel's is the refresh but its blanking) */
			if (ns < NSEC_PER_SEC / 130 || ns > NSEC_PER_SEC / 45 ||
			    gPanel.line_ticks * fPanelHeight >= (hakios_display_scan_video() ? period : period * 9 / 10)) {
				printf("MiniIOMobileFramebuffer: panel scan: implausible (%llu us a refresh, %llu us a readout): "
				    "frames written at once\n", ns / 1000, micros(gPanel.line_ticks * fPanelHeight));
				return;
			}
			gPanel.period = period;
			gPanel.start = gPanel.ref_start = later;
			gPanel.frame = gPanel.ref_frame = frame;
			gPanel.ok = true;
			printf("MiniIOMobileFramebuffer: panel scan: a refresh every %llu us, read out in %llu us (%llu ns a line): "
			    "frames go to the panel between its readouts, the window server's refresh is the panel's\n", ns / 1000,
			    micros(gPanel.line_ticks * fPanelHeight), micros(gPanel.line_ticks * 1000));
			return;
		}
		IODelay(40);
	}
	printf("MiniIOMobileFramebuffer: panel scan: no second readout in 100 ms: frames written at once\n");
}
/*
 * (backend soft) The light has changed: the frame in memory shown again, darkened as it now is, at
 * once and not only with the next frame (a still screen may not get one for minutes). Under the lock
 * show() draws under, one processor: the helpers belong to show().
 */
void
IOMobileFramebuffer::lightChanged(void)
{
	if (gLightFramebuffer != NULL && gLightFramebuffer->fLightCall != NULL) {
		thread_call_enter(gLightFramebuffer->fLightCall);
	}
}

void
IOMobileFramebuffer::lightCall(thread_call_param_t self, thread_call_param_t unused __unused)
{
	((IOMobileFramebuffer *) self)->redrawForLight();
}

void
IOMobileFramebuffer::redrawForLight(void)
{
	IOLockLock(fLock);
	if (fBackBuffer != NULL && fGraphics) {
		toPanel(fBase, fBackBuffer, (size_t) fPanelHeight * fRowBytes);
	}
	IOLockUnlock(fLock);
}

/*
 * Night Shift in the display hardware: DSPP0's picture colour correction (PCC v4, DSPP offset 0x1700 on
 * SM7150, DPU 5.2) takes a 3x3 matrix before the frame goes to the interface. Its linear coefficients are
 * Q2.16 (1.0 = 0x10000, 18 bits); the constant and quadratic ones are zero here: a diagonal matrix that
 * lowers green and blue keeps red (the white the warm tint is made of). It applies to whatever is scanned
 * out, so no frame has to be copied or touched by the processor.
 */
void
IOMobileFramebuffer::setNightShift(bool on, uint16_t r, uint16_t g, uint16_t b)
{
	const uint32_t pcc = 0x1700;

	if (fDsppRegs == NULL) {
		return;
	}
	if (on) {
		/* the constant, the other linear terms and all quadratic terms are zero */
		for (uint32_t offset = 0x4; offset <= 0x84; offset += 4) {
			fDsppRegs[(pcc + offset) / 4] = 0;
		}
		/* red out <- red in, green out <- green in, blue out <- blue in (Q2.16; the gains are in 256ths) */
		fDsppRegs[(pcc + 0x10) / 4] = (uint32_t) r << 8;
		fDsppRegs[(pcc + 0x20) / 4] = (uint32_t) g << 8;
		fDsppRegs[(pcc + 0x30) / 4] = (uint32_t) b << 8;
		fDsppRegs[pcc / 4] = 1;                 /* PCC_EN */
	} else {
		fDsppRegs[pcc / 4] = 0;                 /* PCC_DIS */
	}
	__builtin_arm_dsb(0xf);
	fNightOn = on;
	fNightR = r;
	fNightG = g;
	fNightB = b;
	fPccFlush = true;
}

void
IOMobileFramebuffer::copyBackBuffer(void)
{
	if (fBackBuffer == NULL || !fGraphics) {
		return;
	}
	if (fThreads <= 1 || fHelpersStarted + 1 < fThreads) {
		bool timely = scanWaitRows(0, (int32_t) fPanelHeight, fScanTarget);

		toPanel(fBase, fBackBuffer, (size_t) fPanelHeight * fRowBytes);
		if (!timely || !scanInTime(0, fScanTarget)) {
			__atomic_fetch_add(&fScanLate, 1, __ATOMIC_RELAXED);
		}
		return;
	}
	RowJob copyJob;
	bzero(&copyJob, sizeof(copyJob));
	copyJob.pixels = NULL;
	copyJob.target = fScanTarget;

	IOLockLock(fHelperLock);
	fHelperJob = &copyJob;
	fHelpersBusy = fThreads - 1;
	fHelperGeneration++;
	IOLockWakeup(fHelperLock, &fHelperGeneration, false);
	IOLockUnlock(fHelperLock);

	/* Thread 0 takes partition 0 */
	int32_t y0 = 0;
	int32_t y1 = (int32_t) ((int64_t) fPanelHeight / fThreads);
	bool timely = scanWaitRows(y0, y1, fScanTarget);

	toPanel(fBase, fBackBuffer, (size_t) (y1 - y0) * fRowBytes);
	if (!timely || !scanInTime(y0, fScanTarget)) {
		__atomic_fetch_add(&fScanLate, 1, __ATOMIC_RELAXED);
	}

	IOLockLock(fHelperLock);
	while (fHelpersBusy != 0) {
		IOLockSleep(fHelperLock, &fHelpersBusy, THREAD_UNINT);
	}
	IOLockUnlock(fHelperLock);
}


/* A layer whose rows would be read past its surface's memory (MiniIOSurface::holds()): said, a few times, and not drawn. */
static void
outside(MiniIOSurface * s, const char * what)
{
	static unsigned told;

	if (told++ < 8) {
		IOLog("MiniIOMobileFramebuffer: %s of surface %u (%ux%u, %u bytes a row, at %u of %u bytes) would be read past its "
		    "memory: not drawn\n", what, s->sid, s->info.width, s->info.height, s->info.bytesPerRow, s->info.offset,
		    s->info.allocSize);
	}
}

/*
 * A span of a layer's destination on the display, `at` and `length` long, as a span of the panel, [*p0, *p1). Worked out in
 * 64 bits, and a span more than 2^30 pixels off is not drawn: what is worked out from it (x - px0, px1 - px0) stays within
 * 32 bits, where a span of the client's numbers wrapped round onto the panel in 32 bits would read past the layer's rows
 * (fb_filter=0) when the panel is larger than the display (fbscale=). Whether there is a span at all.
 */
static bool
panelSpan(int32_t at, int32_t length, uint32_t display, uint32_t panel, int32_t * p0, int32_t * p1)
{
	int64_t from = (int64_t) at * panel / display, to = ((int64_t) at + length) * panel / display;

	if (to <= from || from < -(1LL << 30) || to > (1LL << 30)) {
		return false;
	}
	*p0 = (int32_t) from;
	*p1 = (int32_t) to;
	return true;
}

/*
 * fb_yuv: a rectangle of a two-plane YCbCr surface ('420f' full range, '420v' video range: luma, then interleaved
 * Cb Cr at half size each way) on the screen, by nearest neighbour, on this thread, BT.601 as CoreVideo's camera
 * buffers say. Where the layer's numbers do not make sense nothing is drawn. Whether it drew anything.
 */
bool
IOMobileFramebuffer::drawYUV(MiniIOSurface * s, const int32_t * src, const int32_t * dst)
{
	const struct minisurf_plane * luma = &s->planes[0], * chroma = &s->planes[1];
	const uint8_t * base = s->pixels();
	const bool video = s->info.pixelFormat == FOURCC('4', '2', '0', 'v');
	int32_t sx = src[0], sy = src[1], sw = src[2], sh = src[3];
	int32_t dx = dst[0], dy = dst[1], dw = dst[2], dh = dst[3];
	int32_t px0, py0, px1, py1;

	if (base == NULL || s->info.planeCount != 2 || luma->width == 0 || luma->height == 0 || chroma->width == 0 ||
	    chroma->height == 0) {
		return false;
	}
	if (sw <= 0 || sh <= 0) {
		sx = sy = 0;
		sw = (int32_t) luma->width;
		sh = (int32_t) luma->height;
	}
	if (dw <= 0 || dh <= 0) {
		dx = dy = 0;
		dw = (int32_t) fWidth;
		dh = (int32_t) fHeight;
	}
	{
		static unsigned told;

		if (told < 3) {
			told++;
			IOLog("MiniIOMobileFramebuffer: fb_yuv: surface %u '%c%c%c%c' %ux%u row %u, planes: %ux%u row %u at %u, %ux%u row %u at "
			    "%u (%u bytes an element); from %d,%d %dx%d to %d,%d %dx%d\n", s->sid, (int) (s->info.pixelFormat >> 24 & 0xff),
			    (int) (s->info.pixelFormat >> 16 & 0xff), (int) (s->info.pixelFormat >> 8 & 0xff), (int) (s->info.pixelFormat & 0xff),
			    s->info.width, s->info.height, s->info.bytesPerRow, luma->width, luma->height, luma->bytesPerRow, luma->offset,
			    chroma->width, chroma->height, chroma->bytesPerRow, chroma->offset, chroma->bytesPerElement, sx, sy, sw, sh, dx, dy,
			    dw, dh);
		}
	}
	if (sx < 0 || sy < 0 || (uint32_t) (sx + sw) > luma->width || (uint32_t) (sy + sh) > luma->height) {
		return false;
	}
	/* (the luma rows read, and the chroma rows -- half as many, the last one again past its height -- in the surface's memory) */
	{
		uint64_t chroma_row = MIN((uint32_t) (sy + sh - 1) / 2, chroma->height - 1);
		uint64_t chroma_bytes = (uint64_t) MIN((uint32_t) (sx + sw - 1) / 2, chroma->width - 1) * 2 + 2;

		if (!s->holds(luma->offset + (uint64_t) (sy + sh - 1) * luma->bytesPerRow, (uint64_t) (sx + sw)) ||
		    !s->holds(chroma->offset + chroma_row * chroma->bytesPerRow, chroma_bytes)) {
			outside(s, "a YCbCr layer");
			return false;
		}
	}
	if (!panelSpan(dx, dw, fWidth, fPanelWidth, &px0, &px1) || !panelSpan(dy, dh, fHeight, fPanelHeight, &py0, &py1)) {
		return false;
	}
	for (int32_t y = py0 > 0 ? py0 : 0; y < py1 && (uint32_t) y < fPanelHeight; y++) {
		const int32_t row = sy + (int32_t) ((int64_t) (y - py0) * sh / (py1 - py0));
		const uint8_t * yl = base + luma->offset + (size_t) row * luma->bytesPerRow;
		const uint8_t * cl = base + chroma->offset + (size_t) (row / 2 < (int32_t) chroma->height ? row / 2 :
		    (int32_t) chroma->height - 1) * chroma->bytesPerRow;
		uint32_t * to = (uint32_t *) ((fBackBuffer ? fBackBuffer : fBase) + (size_t) y * fRowBytes);

		for (int32_t x = px0 > 0 ? px0 : 0; x < px1 && (uint32_t) x < fPanelWidth; x++) {
			const int32_t column = sx + (int32_t) ((int64_t) (x - px0) * sw / (px1 - px0));
			const int32_t c2 = (column / 2 < (int32_t) chroma->width ? column / 2 : (int32_t) chroma->width - 1) * 2;
			int32_t yv = yl[column], cb = cl[c2] - 128, cr = cl[c2 + 1] - 128;
			int32_t r, g, b;

			if (video) {
				yv = (yv - 16) * 298 >> 8;
				cb = cb * 255 / 224;
				cr = cr * 255 / 224;
			}
			r = yv + (359 * cr >> 8);
			g = yv - ((88 * cb + 183 * cr) >> 8);
			b = yv + (454 * cb >> 8);
			r = r < 0 ? 0 : r > 255 ? 255 : r;
			g = g < 0 ? 0 : g > 255 ? 255 : g;
			b = b < 0 ? 0 : b > 255 ? 255 : b;
			to[x] = 0xff000000u | (uint32_t) r << 16 | (uint32_t) g << 8 | (uint32_t) b;
		}
	}
	return true;
}

/*
 * Put a rectangle of a 32-bit surface on the screen. `dst` is in display coordinates; the
 * panel may be of another size, and the layer itself may be scaled: both are done in one
 * step, bilinear (or nearest neighbour: fb_filter=0).
 */
void
IOMobileFramebuffer::drawLayer(MiniIOSurface * s, const int32_t * src, const int32_t * dst)
{
	int32_t sx = src[0], sy = src[1], sw = src[2], sh = src[3];
	int32_t dx = dst[0], dy = dst[1], dw = dst[2], dh = dst[3];
	int32_t px0, py0, px1, py1, cx0, cx1, cy0, cy1;
	bool filter = gFilter != 0;
	RowJob job;

	if (sw <= 0 || sh <= 0) {
		sx = sy = 0;
		sw = (int32_t) s->info.width;
		sh = (int32_t) s->info.height;
	}
	if (dw <= 0 || dh <= 0) {
		dx = dy = 0;
		dw = (int32_t) fWidth;
		dh = (int32_t) fHeight;
	}
	if (sx < 0 || sy < 0 || (uint32_t) (sx + sw) > s->info.width || (uint32_t) (sy + sh) > s->info.height) {
		return;
	}
	/* (the rows read are in the surface's memory: its last row's last pixel, four bytes a pixel, is) */
	if (!s->holds((uint64_t) (sy + sh - 1) * s->info.bytesPerRow, (uint64_t) (sx + sw) * 4)) {
		outside(s, "a layer");
		return;
	}
	/* the rectangle on the panel, and the part of it that is on the panel: none, nothing is drawn */
	if (!panelSpan(dx, dw, fWidth, fPanelWidth, &px0, &px1) || !panelSpan(dy, dh, fHeight, fPanelHeight, &py0, &py1)) {
		return;
	}
	/*
	 * (a layer wholly left or right of the panel has no columns, cx1 <= cx0: drawRows() would blend its rows from
	 * fColumn[cx0] to fColumn[cx1 - 1], read outside fColumn or left there by another layer -- past the surface's rows
	 * and blendRow both. One above or below the panel has no rows; of a tall one only those on the panel are gone through.)
	 */
	cx0 = px0 < 0 ? 0 : px0;
	cx1 = px1 > (int32_t) fPanelWidth ? (int32_t) fPanelWidth : px1;
	cy0 = py0 < 0 ? 0 : py0;
	cy1 = py1 > (int32_t) fPanelHeight ? (int32_t) fPanelHeight : py1;
	if (cx1 <= cx0 || cy1 <= cy0) {
		return;
	}
	/* (blending, a row of the picture mixed from two: room for it, for every one who draws rows) */
	if (filter && fBlendRowSize < (uint32_t) sw) {
		if (fBlendRow != NULL) {
			IODelete(fBlendRow, uint32_t, fBlendRowSize);
		}
		for (unsigned i = 0; i + 1 < fThreads; i++) {
			if (fHelperBlend[i] != NULL) {
				IODelete(fHelperBlend[i], uint32_t, fBlendRowSize);
			}
		}
		fBlendRowSize = (uint32_t) sw;
		fBlendRow = IONew(uint32_t, fBlendRowSize);
		for (unsigned i = 0; i + 1 < fThreads; i++) {
			fHelperBlend[i] = IONew(uint32_t, fBlendRowSize);
			if (fHelperBlend[i] == NULL && fBlendRow != NULL) {
				IODelete(fBlendRow, uint32_t, fBlendRowSize);
				fBlendRow = NULL;
			}
		}
		if (fBlendRow == NULL) {
			fBlendRowSize = 0;
		}
	}
	filter = filter && fBlendRow != NULL;
	/* which pixel of a source row each pixel of a panel row takes: worked out once, not 2.6 million times */
	for (int32_t x = cx0; x < cx1; x++) {
		if (filter) {
			int64_t at = sample_at(x - px0, sw, px1 - px0);

			fColumn[x] = (uint32_t) (at >> 8);              /* (in the blended row: from sx on) */
			fColumnWeight[x] = (uint16_t) (fColumn[x] + 1 < (uint32_t) sw ? at & 255 : 0);
		} else {
			fColumn[x] = (uint32_t) (sx + (int64_t) (x - px0) * sw / (px1 - px0));
		}
	}
	job.pixels = s->pixels();
	job.stride = s->info.bytesPerRow;
	job.sx = sx;
	job.sy = sy;
	job.sw = sw;
	job.sh = sh;
	job.px0 = px0;
	job.py0 = py0;
	job.px1 = px1;
	job.py1 = py1;
	job.cx0 = cx0;
	job.cx1 = cx1;
	job.cy0 = cy0;
	job.cy1 = cy1;
	job.filter = filter;
	job.unscaled = px1 - px0 == sw && py1 - py0 == sh && px0 >= 0 && (uint32_t) px1 <= fPanelWidth;
	job.target = fComposing ? 0 : fScanTarget;      /* (into RAM: no readout to keep pace with until the copy) */
	job.over = fOver;
	if (fThreads <= 1 || fDiff || fHelpersStarted + 1 < fThreads) {
		drawRows(&job, cy0, cy1, fBlendRow);
		return;
	}
	/* shared out: the helpers take their rows, this thread the first share, then waits for them */
	IOLockLock(fHelperLock);
	fHelperJob = &job;
	fHelpersBusy = fThreads - 1;
	fHelperGeneration++;
	IOLockWakeup(fHelperLock, &fHelperGeneration, false);
	IOLockUnlock(fHelperLock);
	drawShare(&job, 0, fBlendRow);
	IOLockLock(fHelperLock);
	while (fHelpersBusy != 0) {
		IOLockSleep(fHelperLock, &fHelpersBusy, THREAD_UNINT);
	}
	IOLockUnlock(fHelperLock);
}

/*
 * How evenly the frames of the last seconds came: how many followed the one before within the
 * time of one refresh at 120, 60, 40 and 30 a second, and the times half and 95 in 100 of them
 * stayed under. With the lock held.
 */
void
IOMobileFramebuffer::reportFrameTimes(void)
{
	static const uint32_t limits[] = { 10, 18, 26, 35, FRAME_TIMES + 1 };
	uint32_t within[sizeof(limits) / sizeof(limits[0])] = { 0 }, total = 0, sum = 0, half = 0, most = 0;

	for (uint32_t ms = 0; ms <= FRAME_TIMES; ms++) {
		for (uint32_t i = 0; i < sizeof(limits) / sizeof(limits[0]); i++) {
			if (ms < limits[i]) {
				within[i] += fFrameTimes[ms];
				break;
			}
		}
		total += fFrameTimes[ms];
	}
	for (uint32_t ms = 0; ms <= FRAME_TIMES && total != 0; ms++) {
		sum += fFrameTimes[ms];
		if (half == 0 && 2 * sum >= total) {
			half = ms + 1;
		}
		if (most == 0 && 100 * sum >= 95 * total) {
			most = ms + 1;
		}
	}
	if (total != 0) {
		IOLog("MiniIOMobileFramebuffer: from one frame to the next: %u times under 10 ms, %u under 18, %u under 26, %u under 35, "
		    "%u longer (the longest %u ms); half under %u ms, 95 in 100 under %u ms; %u pauses\n", within[0], within[1],
		    within[2], within[3], within[4], fFrameLongest, half, most, fFramePauses);
	}
	bzero(fFrameTimes, sizeof(fFrameTimes));
	fFramePauses = fFrameLongest = 0;
}

/* SwapEnd: the swap is handed to the thread that puts frames on the panel, as soon as that has no other waiting. */
void
IOMobileFramebuffer::present(const uint8_t * swap)
{
	AbsoluteTime deadline;

	uint64_t now = mach_absolute_time(), period, pause;

	/* (a frame that is late on the panel was late here already, or it was not: for telling whose it is) */
	nanoseconds_to_absolutetime(NSEC_PER_SEC / refreshHz() * 5 / 4, &period);
	nanoseconds_to_absolutetime(FRAME_PAUSE * NSEC_PER_MSEC, &pause);
	clock_interval_to_deadline(SWAP_HELD_MS, kMillisecondScale, &deadline);
	if (gTouchLat) {
		hakios_tl("tl: s %u at %llu\n", swapWord(swap, SWAP_ID), micros(now));
	}
	IOLockLock(fSwapLock);
	fStatSwapsLate += fSwapTime != 0 && now - fSwapTime > period && now - fSwapTime < pause;
	fReportLate += fSwapTime != 0 && now - fSwapTime > period && now - fSwapTime < pause;
	fSwapTime = now;
	fStatHeld += fSwapsWaiting >= swapQueue();
	while (fSwapsWaiting >= swapQueue()) {
		if (IOLockSleepDeadline(fSwapLock, &fSwapsWaiting, deadline, THREAD_UNINT) == THREAD_TIMED_OUT &&
		    fSwapsWaiting >= swapQueue()) {
			fStatLost++;                    /* (the GPU has stopped answering: the frame before is waiting for it) */
			fReportLost++;
			IOLockUnlock(fSwapLock);
			return;
		}
	}
	unsigned slot = (fSwapFirst + fSwapsWaiting) % SWAP_QUEUE;
	uint32_t set = swapWord(swap, SWAP_LAYERS_SET), cleared = swapWord(swap, SWAP_LAYERS_CLEARED);

	/* the layers as this swap leaves them (fLayers), and the swap queued as all of them */
	for (unsigned layer = 0; layer < SWAP_LAYERS; layer++) {
		static const struct { uint32_t at, size; } words[] = {
			{ SWAP_SURFACE(0), 4 }, { SWAP_SOURCE(0), 16 }, { SWAP_ENABLED(0), 4 }, { SWAP_DEST(0), 16 },
		};
		static const uint32_t stride[] = { 4, 16, 4, 16 };

		for (unsigned w = 0; w < sizeof(words) / sizeof(words[0]); w++) {
			uint32_t at = words[w].at + stride[w] * layer;

			if (cleared & (1u << layer)) {
				bzero(fLayers + at, words[w].size);
			} else if (set & (1u << layer)) {
				memcpy(fLayers + at, swap + at, words[w].size);
			}
		}
	}
	memcpy(fSwap[slot], swap, SWAP_SIZE);
	for (unsigned layer = 0; layer < SWAP_LAYERS; layer++) {
		memcpy(fSwap[slot] + SWAP_SURFACE(layer), fLayers + SWAP_SURFACE(layer), 4);
		memcpy(fSwap[slot] + SWAP_SOURCE(layer), fLayers + SWAP_SOURCE(layer), 16);
		memcpy(fSwap[slot] + SWAP_ENABLED(layer), fLayers + SWAP_ENABLED(layer), 4);
		memcpy(fSwap[slot] + SWAP_DEST(layer), fLayers + SWAP_DEST(layer), 16);
	}
	{
		uint32_t all = (1u << SWAP_LAYERS) - 1;

		memcpy(fSwap[slot] + SWAP_LAYERS_SET, &all, 4);
	}
	fSwapFresh[slot] = set & ~cleared;
	for (unsigned layer = 0; layer < SWAP_LAYERS; layer++) {
		uint32_t sid = swapWord(fSwap[slot], SWAP_SURFACE(layer));

		fSwapSurfaces[slot][layer] = sid != 0 ? MiniIOSurfaceCopy(sid) : NULL;
	}
	fSwapsWaiting++;
	IOLockWakeup(fSwapLock, fSwap, true);
	IOLockUnlock(fSwapLock);
}

void
IOMobileFramebuffer::presenterMain(void * self, wait_result_t result __unused)
{
	((IOMobileFramebuffer *) self)->presenter();
}

void
IOMobileFramebuffer::presenter(void)
{
	static uint8_t swap[SWAP_SIZE];         /* (one thread) */
	MiniIOSurface * surfaces[SWAP_LAYERS];
	bool bound = false;

	for (;;) {
		IOLockLock(fSwapLock);
		while (fSwapsWaiting == 0) {
			IOLockSleep(fSwapLock, fSwap, THREAD_UNINT);
		}
		memcpy(swap, fSwap[fSwapFirst], SWAP_SIZE);
		memcpy(surfaces, fSwapSurfaces[fSwapFirst], sizeof(surfaces));
		fShowFresh = fSwapFresh[fSwapFirst];
		IOLockUnlock(fSwapLock);
		if (!bound) {
			bound = true;           /* (at the first frame: every core is up by then) */
			bindDrawer(0, "the presenter");
		}
		show(swap, surfaces);
		for (unsigned layer = 0; layer < SWAP_LAYERS; layer++) {
			if (surfaces[layer] != NULL) {
				MiniIOSurfaceDrop(surfaces[layer]);
			}
		}
		MiniIOSurfaceClearKept();               /* (the next frame is some milliseconds away) */
	}
}

/* A swap's surfaces onto the panel, once the GPU is done with them. */
void
IOMobileFramebuffer::show(const uint8_t * swap, MiniIOSurface ** surfaces)
{
	uint16_t night_r = 256, night_g = 256, night_b = 256;
	bool night = hakios_night_shift(&night_r, &night_g, &night_b);

	if (fDsppRegs != NULL && (night != fNightOn || (night && (night_r != fNightR || night_g != fNightG || night_b != fNightB)))) {
		setNightShift(night, night_r, night_g, night_b);
	}
	hakios_cpufreq_hint();                  /* (a frame: the interface moves -- board/cpufreq.c GOV_HINT_MS) */
	uint32_t set = swapWord(swap, SWAP_LAYERS_SET);
	uint64_t began = mach_absolute_time(), nanos, ready, shown, composed, drawn;
	uint32_t layers = 0;
	MiniIOSurface * recorded = NULL;
	bool report;

	/*
	 * A swap can come before the GPU work that draws its surface has reached the kernel (the render server swaps once its
	 * command buffer is scheduled, and the runtime or Turnip may hand it over later): the surface's last submission is then the one
	 * of its frame two or three swaps ago, long done, and that old picture went on the panel -- the flicker of everything that moves
	 * (still frames are the same picture). A surface whose last submission has not changed since it was last shown is waited for, up
	 * to SWAP_NEW_MS, to be named by a newer one; then for the GPU, as before.
	 */
	for (unsigned layer = 0; layer < SWAP_LAYERS; layer++) {
		MiniIOSurface * s = surfaces[layer];
		unsigned slot;

		/* (a layer this swap did not give anew is the picture that stands: nothing newer is coming for it) */
		if (s == NULL || !(fShowFresh & (1u << layer))) {
			continue;
		}
		for (slot = 0; slot < SHOWN_SLOTS && fShown[slot].sid != s->sid; slot++) {
		}
		if (slot < SHOWN_SLOTS && fShown[slot].drawn == s->drawn && s->drawn != 0) {
			if (gFbEvWait != 0) {
				uint64_t limit;
				nanoseconds_to_absolutetime((uint64_t) SWAP_NEW_MS * NSEC_PER_MSEC, &limit);
				limit += mach_absolute_time();
				while (*(volatile uint32_t *) &s->drawn == fShown[slot].drawn) {
					assert_wait_deadline((event_t) &hakios_surface_drawn_event, THREAD_UNINT, limit);
					if (*(volatile uint32_t *) &s->drawn != fShown[slot].drawn) {
						clear_wait(current_thread(), THREAD_AWAKENED);
						break;
					}
					if (thread_block(THREAD_CONTINUE_NULL) == THREAD_TIMED_OUT) {
						break;
					}
				}
			} else {
				uint64_t waitedUs = 0;
				while (s->drawn == fShown[slot].drawn && waitedUs < SWAP_NEW_MS * 1000) {
					delay_for_interval(200, NSEC_PER_USEC);
					waitedUs += 200;
				}
			}
			fStatStale++;
			if (s->drawn == fShown[slot].drawn) {
				fStatStaleShown++;
			}
		}
		if (slot == SHOWN_SLOTS) {
			slot = fShownNext++ % SHOWN_SLOTS;
			fShown[slot].sid = s->sid;
		}
		fShown[slot].drawn = s->drawn;
	}
	if (fFlipCount != 0 && fGraphics) {
		pollFlipSettle();
	}
	for (unsigned layer = 0; layer < SWAP_LAYERS; layer++) {
		if (surfaces[layer] != NULL && !MiniIOSurfaceDrawn(surfaces[layer], SWAP_GPU_MS)) {
			static unsigned unfinishedReports;

			if (unfinishedReports < 4) {
				unfinishedReports++;
				/* (printf, as the swap lines below: a serial console shows them) */
				printf("MiniIOMobileFramebuffer: swap %u: the GPU is not done with surface %u after %u ms; dropped, the "
				    "frame on the panel stays\n", swapWord(swap, SWAP_ID), swapWord(swap, SWAP_SURFACE(layer)), SWAP_GPU_MS);
			}
			fStatWaiting += mach_absolute_time() - began;
			/* nothing of it is read: only its queue slot is given back (the presenter drops its surfaces) */
			IOLockLock(fSwapLock);
			fSwapFirst = (fSwapFirst + 1) % SWAP_QUEUE;
			fSwapsWaiting--;
			fStatLost++;
			fReportLost++;
			IOLockWakeup(fSwapLock, &fSwapsWaiting, true);
			IOLockUnlock(fSwapLock);
			return;
		}
	}
	fStatWaiting += mach_absolute_time() - began;
	began = ready = mach_absolute_time();
	if (gOnTheBeat) {
		uint64_t period, aim, next;

		nanoseconds_to_absolutetime(NSEC_PER_SEC / refreshHz(), &period);
		aim = period * 3 / 8;
		next = fReady;
		fReady = began;
		if (fBeat == 0 || began - next > period * 3 / 2) {
			fBeat = began;
		} else {
			for (next = fBeat + period; next < began; next += period) {
			}
			if (next - began > aim) {
				next -= (next - began - aim) / 8;
			} else {
				next += (aim - (next - began)) / 8;
			}
			clock_delay_until(next);
			fBeat = next;
			fStatOnBeat++;
			fStatBeatWait += mach_absolute_time() - began;
			began = mach_absolute_time();
		}
	}
	shown = began;
	/*
	 * The panel's readout this frame is for: the first that begins a lead after now. The lead grows
	 * by half a millisecond after a frame with a stripe written too late for it, and shrinks by a
	 * tenth of one after 60 frames in a row in time (a video panel: after 10): as little delay as
	 * there is room for. (A video panel's next readout begins as this one ends; a lead grown to 4.9 ms
	 * by 4 late frames in 1591 had every other frame miss the readout after it: the home screen's pages
	 * at 56 frames a second, logs/103400-run.log.)
	 */
	fScanTarget = 0;
	fScanLate = 0;
	/* (with flipping, a frame drawn here goes into a buffer the panel is not reading -- but for the firmware's buffer alone,
	 * no other made, and that one on the panel: then, as without flipping, behind the readout) */
	uint64_t unusedAddress;
	const bool intoShown = fFlipCount == 1 && fFrontSurface == NULL && fPendingSurface == NULL &&
	    (fPending == FLIP_NONE || fPending == 0) && scanoutOf(swap, surfaces, &unusedAddress) == NULL;
	if (gPanel.ok && fGraphics && (fFlipCount == 0 || intoShown)) {
		scanObserve();
		if (gPanel.ok) {
			uint64_t target = scanNextStart(began + fScanLead);

			/*
			 * Never the readout the frame before is for: that one would never be seen, written over
			 * before its readout. The one after it, then -- its stripes wait for that readout to
			 * pass, and the window server, its swap held meanwhile, keeps to the panel's pace.
			 */
			if (fScanLastTarget != 0 && target < fScanLastTarget + gPanel.period / 2) {
				target = fScanLastTarget + gPanel.period;
			}
			fScanTarget = fScanLastTarget = target;
		}
	}
	IOLockLock(fLock);
	if (gFps && (fSecStart == 0 || began - fSecStart >= usToAbs(1000000))) {
		/* a second over: said when anything moved in it (a still screen draws nothing, which is no frame rate) */
		if (fSecMovingFrames >= 2) {
			uint64_t moving_us = micros(fSecMoving), start_ms;

			absolutetime_to_nanoseconds(fSecStart, &start_ms);
			start_ms /= NSEC_PER_MSEC;
			IOLog("fps: %llu.%03llu: %u frames, %u.%u a second while moving (%u in %llu ms), longest %u ms, %u over 20 ms, %u over 34\n",
			    start_ms / 1000, start_ms % 1000, fSecFrames, moving_us ? (uint32_t) (fSecMovingFrames * 1000000ull / moving_us) : 0,
			    moving_us ? (uint32_t) (fSecMovingFrames * 10000000ull / moving_us % 10) : 0, fSecMovingFrames, moving_us / 1000,
			    fSecLongest, fSecLate, fSecLate2);
		}
		fSecStart = began;
		fSecMoving = 0;
		fSecFrames = fSecMovingFrames = fSecLongest = fSecLate = fSecLate2 = 0;
	}
	fSecFrames++;
	if (fLastFrame != 0) {
		absolutetime_to_nanoseconds(began - fLastFrame, &nanos);
		nanos /= NSEC_PER_MSEC;
		if (nanos >= FRAME_PAUSE) {
			fFramePauses++;
		} else {
			fFrameTimes[nanos < FRAME_TIMES ? nanos : FRAME_TIMES]++;
			fFrameLongest = nanos > fFrameLongest ? (uint32_t) nanos : fFrameLongest;
			fSecMoving += began - fLastFrame;
			fSecMovingFrames++;
			fSecLongest = nanos > fSecLongest ? (uint32_t) nanos : fSecLongest;
			fSecLate += nanos > 20;
			fSecLate2 += nanos > 34;
		}
	}
	fLastFrame = began;
	report = fSwapsShown < 8;
	if (report) {
		printf("MiniIOMobileFramebuffer: swap %u (#%u): surfaces %u %u %u %u, layers set 0x%x cleared 0x%x\n",
		    swapWord(swap, SWAP_ID), fSwapsShown, swapWord(swap, SWAP_SURFACE(0)), swapWord(swap, SWAP_SURFACE(1)),
		    swapWord(swap, SWAP_SURFACE(2)), swapWord(swap, SWAP_SURFACE(3)), set, swapWord(swap, SWAP_LAYERS_CLEARED));
	}
	fOver = false;
	/* flipping: the frame goes into a buffer the panel is not reading (flipBack), whole and at once -- or, the window server's
	 * one surface over the display, is not drawn here at all: the pipe shows the surface itself (scanoutOf) */
	unsigned flipTo = FLIP_NONE;
	MiniIOSurface * scanned = NULL;
	uint64_t scannedAt = 0;
	if (fFlipCount != 0 && (fGraphics || (surfaces[0] != NULL && surfaces[0]->compressed))) {
		flipSettle();
		if (fFlipCount != 0) {
			if (gVideoPipe) {
				scanned = videoScanout(swap, surfaces, &scannedAt);
			}
			if (scanned == NULL) {
				if (gVideoPipe && gVideoOn) {
					videoRestore();
				}
				scanned = scanoutOf(swap, surfaces, &scannedAt);
			}
			if (scanned == NULL) {
				flipTo = flipBack();
				fBase = fFlipVirt[flipTo];
			}
		}
	}
	/*
	 * A compressed surface's rows are UBWC, not pixels: a frame the display does not take is dropped as a frame
	 * whose GPU work is not done is (queue slot given back, the panel keeps its picture), never copied.
	 */
	if (scanned == NULL) {
		bool compressedSwap = false;

		for (unsigned layer = 0; layer < SWAP_LAYERS; layer++) {
			if (surfaces[layer] != NULL && surfaces[layer]->compressed) {
				compressedSwap = true;
			}
		}
		if (compressedSwap) {
			static unsigned droppedLogged;

			if (droppedLogged++ < 4) {
				IOLog("MiniIOMobileFramebuffer: fb_ubwc: swap %u is dropped: a compressed surface is not copied (scan-out did not take it)\n",
				    swapWord(swap, SWAP_ID));
			}
			fComposing = false;
			IOLockLock(fSwapLock);
			fSwapFirst = (fSwapFirst + 1) % SWAP_QUEUE;
			fSwapsWaiting--;
			fStatLost++;
			fReportLost++;
			IOLockWakeup(fSwapLock, &fSwapsWaiting, true);
			IOLockUnlock(fSwapLock);
			IOLockUnlock(fLock);
			return;
		}
	}
	/* more than one layer of pixels: the frame is put together in RAM first (fComposeBuffer) */
	fComposing = false;
	if (scanned != NULL) {
		layers = 1;
		if (!fGraphics) {
			/* (the first frame shown as it is: the kernel's text console must stop drawing over it) */
			fGraphics = true;
			PE_initialize_console(NULL, kPEGraphicsMode);
			PE_initialize_console(NULL, kPEReleaseScreen);
		}
	} else {
	if (fBackBuffer == NULL) {
		unsigned drawn = 0;
		bool whole = false;

		for (unsigned layer = 0; layer < SWAP_LAYERS; layer++) {
			MiniIOSurface * s = surfaces[layer];
			int32_t dst[4];

			if (s == NULL || swapWord(swap, SWAP_SURFACE(layer)) == 0) {
				continue;
			}
			drawn++;
			memcpy(dst, swap + SWAP_DEST(layer), sizeof(dst));
			whole = whole || (dst[0] <= 0 && dst[1] <= 0 && dst[2] >= (int32_t) fWidth && dst[3] >= (int32_t) fHeight) ||
			    (dst[2] <= 0 || dst[3] <= 0);
		}
		if (drawn > 1 && fComposeBuffer == NULL) {
			IOBufferMemoryDescriptor * memory = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, kIODirectionInOut,
			    (vm_size_t) fPanelHeight * fRowBytes, 64);

			if (memory != NULL) {
				fComposeDescriptor = memory;
				fComposeBuffer = (uint8_t *) memory->getBytesNoCopy();
				bzero(fComposeBuffer, (size_t) fPanelHeight * fRowBytes);
				IOLog("MiniIOMobileFramebuffer: frames of more than one layer are put together in RAM (%u KB)\n",
				    (unsigned) (((size_t) fPanelHeight * fRowBytes) >> 10));
			}
		}
		if (drawn > 1 && fComposeBuffer != NULL) {
			fComposing = true;
			fBackBuffer = fComposeBuffer;
			if (!whole) {
				/* (no layer covers the screen: what none covers is black, not the frame before) */
				bzero(fComposeBuffer, (size_t) fPanelHeight * fRowBytes);
			}
		}
	}
	/* fb_yuv: the video layers first, under the rest (see gYUV) */
	for (unsigned layer = 0; gYUV != 0 && layer < SWAP_LAYERS; layer++) {
		MiniIOSurface * s = surfaces[layer];
		int32_t src[4], dst[4];

		if (s == NULL || s->info.planeCount != 2) {
			continue;
		}
		memcpy(src, swap + SWAP_SOURCE(layer), sizeof(src));
		memcpy(dst, swap + SWAP_DEST(layer), sizeof(dst));
		OSIncrementAtomic((volatile SInt32 *) &s->shownReading);
		if (drawYUV(s, src, dst)) {
			fOver = true;
		}
		OSDecrementAtomic((volatile SInt32 *) &s->shownReading);
		SCANOUT_WAKE();
	}
	for (unsigned layer = 0; layer < SWAP_LAYERS; layer++) {
		uint32_t sid = swapWord(swap, SWAP_SURFACE(layer));
		int32_t src[4], dst[4];
		MiniIOSurface * s;

		layers |= sid != 0 ? 1u << layer : 0;
		/* the frames' surfaces: is it a few, in turn? */
		for (unsigned i = 0; layer == 0 && sid != 0 && i < 8; i++) {
			if (fStatSurfaces[i] == 0 || fStatSurfaces[i] == sid) {
				fStatSurfaces[i] = sid;
				break;
			}
		}
		if (sid == 0) {
			/* the bottom layer taken away: nothing is shown, the screen is black */
			if (layer == 0 && (set & 1) && fGraphics && !fOver) {        /* (fb_yuv: not over the video drawn) */
				/*
				 * Plain aligned stores, not bzero: the panel's memory is device memory under the phone's
				 * hypervisor, and bzero's DC ZVA and unaligned stores fault there ("Unaligned kernel data
				 * abort" in IOMobileFramebuffer::show, the first time SpringBoard dropped the bottom layer).
				 */
				for (uint32_t y = 0; y < fPanelHeight; y++) {
					if (fBackBuffer != NULL) {
						bzero(fBackBuffer + (size_t) y * fRowBytes, (size_t) fPanelWidth * 4);
					} else {
						volatile uint64_t *row = (volatile uint64_t *) (fBase + (size_t) y * fRowBytes);
						for (uint32_t x = 0; x < fPanelWidth / 2; x++) {
							row[x] = 0;
						}
					}
				}
			}
			continue;
		}
		memcpy(src, swap + SWAP_SOURCE(layer), sizeof(src));
		memcpy(dst, swap + SWAP_DEST(layer), sizeof(dst));
		s = surfaces[layer];
		if (report) {
			printf("MiniIOMobileFramebuffer: swap %u layer %u: surface %u%s (%ux%u '%c%c%c%c') "
			    "from %d,%d %dx%d to %d,%d %dx%d, layers set 0x%x\n", swapWord(swap, SWAP_ID), layer, sid,
			    s ? "" : " MISSING", s ? s->info.width : 0, s ? s->info.height : 0,
			    s ? (int) (s->info.pixelFormat >> 24 & 0xff) : '?', s ? (int) (s->info.pixelFormat >> 16 & 0xff) : '?',
			    s ? (int) (s->info.pixelFormat >> 8 & 0xff) : '?', s ? (int) (s->info.pixelFormat & 0xff) : '?',
			    src[0], src[1], src[2], src[3], dst[0], dst[1], dst[2], dst[3], set);
		}
		if (s == NULL) {
			continue;
		}
		if (s->info.bytesPerElement == 4 && s->info.planeCount == 0 && fOver) {
			/* fb_yuv: how much of this layer lets the video through, row by row, for the first swaps with one */
			static unsigned profiled;

			if (profiled < 3 && s->info.height != 0 &&
			    s->holds((uint64_t) (s->info.height - 1) * s->info.bytesPerRow, (uint64_t) s->info.width * 4)) {
				char line[512];
				size_t n = 0;
				const uint8_t * px = s->pixels();

				profiled++;
				for (uint32_t y = 0; px != NULL && y < s->info.height && n + 16 < sizeof(line); y += s->info.height >= 24 ? s->info.height / 24 : 1) {
					const uint32_t * row = (const uint32_t *) (px + (size_t) y * s->info.bytesPerRow);
					uint32_t clear = 0, solid = 0;

					for (uint32_t x = 0; x < s->info.width; x += 8) {
						uint32_t a = row[x] >> 24;
						clear += a == 0;
						solid += a == 255;
					}
					n += (size_t) snprintf(line + n, sizeof(line) - n, " %u:%u/%u", y, clear, solid);
				}
				IOLog("MiniIOMobileFramebuffer: fb_yuv: layer %u over the video (%ux%u), row: clear/opaque of every 8th pixel:%s\n",
				    layer, s->info.width, s->info.height, line);
			}
		}
		if (s->info.bytesPerElement == 4 && s->info.planeCount == 0) {
			if (!fGraphics) {
				/* the first picture: the kernel's text console must stop drawing over it */
				fGraphics = true;
				PE_initialize_console(NULL, kPEGraphicsMode);
				PE_initialize_console(NULL, kPEReleaseScreen);
			}
			OSIncrementAtomic((volatile SInt32 *) &s->shownReading);
			drawLayer(s, src, dst);
			OSDecrementAtomic((volatile SInt32 *) &s->shownReading);
			SCANOUT_WAKE();
			/*
			 * Every layer above goes over this one by its alpha (premultiplied), as the display's planes do: the window
			 * server leaves a hole in its frame where the layer below shows through. Copied as it was, the frame put
			 * black where Maps' map was.
			 */
			fOver = true;
			if (layer == 0) {
				recorded = s;   /* (recorded once the frame is in the panel's memory: see below) */
			}
		}
	}
	}       /* (scanned == NULL) */
	composed = mach_absolute_time();
	if (scanned == NULL) {
		copyBackBuffer();
	}
	__builtin_arm_dsb(0xf);
	{
		static unsigned fbDbgSaid;
		uint32_t dbgOn = 0;

		if (fbDbgSaid < 12 && PE_parse_boot_argn("fb_dbg", &dbgOn, sizeof(dbgOn)) && dbgOn != 0) {
			char line[360];
			MiniIOSurface * s0 = surfaces[0];
			uint32_t sp0 = 0, spm = 0, bp0 = 0, bpm = 0;
			uint64_t sp = 0;
			int sw = 0, sh = 0, sbpe = 0, spl = 0;

			if (s0 != NULL && s0->pixels() != NULL) {
				sw = (int) s0->info.width;
				sh = (int) s0->info.height;
				sbpe = (int) s0->info.bytesPerElement;
				spl = (int) s0->info.planeCount;
				sp = (uint64_t) (uintptr_t) s0->pixels();
				memcpy(&sp0, s0->pixels(), 4);
				if (s0->holds((uint64_t) (sh / 2) * s0->info.bytesPerRow + (uint64_t) (sw / 2) * 4, 4)) {
					memcpy(&spm, s0->pixels() + (size_t) (sh / 2) * s0->info.bytesPerRow + (size_t) (sw / 2) * 4, 4);
				}
			}
			memcpy(&bp0, fBase, 4);
			memcpy(&bpm, fBase + (size_t) (fPanelHeight / 2) * fRowBytes + (size_t) (fPanelWidth / 2) * 4, 4);
			snprintf(line, sizeof(line), "fbdbg: #%u sid=%u surface=%dx%d bpe=%d planes=%d sp=%#llx sp0=%08x spm=%08x base=%#llx phys=%#llx row=%u back=%d gfx=%d layers=%x bp0=%08x bpm=%08x\n",
			    fSwapsShown, s0 != NULL ? s0->sid : 0, sw, sh, sbpe, spl, (unsigned long long) sp, sp0, spm,
			    (unsigned long long) (uintptr_t) fBase, (unsigned long long) kvtophys((vm_offset_t) (uintptr_t) fBase), fRowBytes,
			    fBackBuffer != NULL, fGraphics ? 1 : 0, layers, bp0, bpm);
			loader_log_line(line);
			fbDbgSaid++;
		}
	}
	if (fComposing) {
		fBackBuffer = NULL;
		fComposing = false;
	}
	if (scanned != NULL) {
		flipShowSurface(scanned, scannedAt);
	} else if (flipTo != FLIP_NONE) {
		flipShow(flipTo);
	}
	if (fScanTarget != 0) {
		uint64_t up = usToAbs(500), down = usToAbs(100), floor = usToAbs(1000), ceiling = usToAbs(8000);

		fStatScanFrames++;
		if (fScanLate != 0) {
			fStatScanLate++;
			fScanCleanFrames = 0;
			fScanLead = fScanLead + up < ceiling ? fScanLead + up : ceiling;
		} else if (++fScanCleanFrames >= (hakios_display_scan_video() ? 10u : 60u)) {
			fScanCleanFrames = 0;
			fScanLead = fScanLead > floor + down ? fScanLead - down : floor;
		}
		scanObserve();
	}
	/*
	 * Only now is the frame in the panel's memory: the swap after it may be handed over. Given back any
	 * earlier, the window server would draw a frame more ahead of the panel than fb_queue says.
	 */
	IOLockLock(fSwapLock);
	fSwapFirst = (fSwapFirst + 1) % SWAP_QUEUE;
	fSwapsWaiting--;
	IOLockWakeup(fSwapLock, &fSwapsWaiting, true);
	IOLockUnlock(fSwapLock);
	drawn = mach_absolute_time();
	if (recorded != NULL) {
		record(recorded);
	}
	fSwapsShown++;
	if (gTouchLat) {
		hakios_tl("tl: v %u ready %llu shown %llu done %llu composed %llu target %llu late %u lead %llu\n",
		    swapWord(swap, SWAP_ID), micros(ready), micros(shown), micros(drawn), micros(composed),
		    fScanTarget != 0 ? micros(fScanTarget) : 0, fScanLate, micros(fScanLead));
	}
	if (layers != fLayersShown) {
		printf("MiniIOMobileFramebuffer: swap #%u: surfaces in layers 0x%x now (0x%x before): %u %u %u %u\n", fSwapsShown, layers,
		    fLayersShown, swapWord(swap, SWAP_SURFACE(0)), swapWord(swap, SWAP_SURFACE(1)), swapWord(swap, SWAP_SURFACE(2)),
		    swapWord(swap, SWAP_SURFACE(3)));
		fLayersShown = layers;
	}

	/* every five seconds in which something was drawn: how many frames, and what each cost here */
	fStatFrames++;
	fStatDrawing += mach_absolute_time() - began;
	if (fStatSince == 0) {
		fStatSince = began;
	}
	absolutetime_to_nanoseconds(mach_absolute_time() - fStatSince, &nanos);
	if (nanos >= 5 * NSEC_PER_SEC) {
		uint64_t drawing, waiting, beat;
		unsigned different;

		absolutetime_to_nanoseconds(fStatDrawing, &drawing);
		absolutetime_to_nanoseconds(fStatWaiting, &waiting);
		absolutetime_to_nanoseconds(fStatBeatWait, &beat);
		IOLog("MiniIOMobileFramebuffer: %u frames in %llu ms (%llu a second), %llu us each in the driver, after %llu us "
		    "waiting for the GPU and, %u of them, %llu us for the next refresh; %u swaps waited for the frame before, "
		    "%u gave up; %u swaps came a refresh late themselves\n", fStatFrames, nanos / NSEC_PER_MSEC,
		    fStatFrames * NSEC_PER_SEC / nanos, drawing / fStatFrames / NSEC_PER_USEC,
		    waiting / fStatFrames / NSEC_PER_USEC, fStatOnBeat, fStatOnBeat ? beat / fStatOnBeat / NSEC_PER_USEC : 0,
		    fStatHeld, fStatLost, fStatSwapsLate);
		IOLog("MiniIOMobileFramebuffer: %u swaps came before the GPU work of their surface, %u of them shown without it\n",
		    fStatStale, fStatStaleShown);
		if (fFlipCount != 0) {
			IOLog("MiniIOMobileFramebuffer: flipping: %u frames shown by address, %u of them the window server's surfaces as they are "
			    "(scanout); %u flushes not taken in 25 ms; %u underruns\n", fStatFlips, fStatScanned, fStatFlushLate, fStatUnderruns);
			fStatFlips = fStatFlipsOver = fStatUnderruns = fStatScanned = fStatFlushLate = 0;
		}
		if (surfaces[0] != NULL) {
			IOLog("MiniIOMobileFramebuffer: the last swap's surface %u: its last GPU submission %u (0: none ever named it)\n",
			    surfaces[0]->sid, surfaces[0]->drawn);
		}
		fStatSwapsLate = fStatStale = fStatStaleShown = 0;
		/*
		 * The last swap as it came, every five seconds rather than for the first eight: the
		 * first ones are lost from a long run's log, and with CoreAnimation's GPU renderer the
		 * panel stayed on the loader's picture through hundreds of swaps that each cost 0 us
		 * here -- swaps with no surface in them, or with one not found. The words of the header
		 * that are not zero, offset:value, for what the window server put where.
		 */
		{
			char words[400];
			unsigned at = 0;

			for (unsigned off = 0; off < 0x110 && at < sizeof(words) - 24; off += 4) {
				uint32_t w = swapWord(swap, off);

				if (w != 0) {
					at += (unsigned) snprintf(words + at, sizeof(words) - at, " %x:%x", off, w);
				}
			}
			words[at] = '\0';
			IOLog("MiniIOMobileFramebuffer: the last swap: surfaces %u %u %u %u (found %d %d %d %d); words%s\n",
			    swapWord(swap, SWAP_SURFACE(0)), swapWord(swap, SWAP_SURFACE(1)), swapWord(swap, SWAP_SURFACE(2)),
			    swapWord(swap, SWAP_SURFACE(3)), surfaces[0] != NULL, surfaces[1] != NULL, surfaces[2] != NULL,
			    surfaces[3] != NULL, words);
		}
		for (different = 0; different < 8 && fStatSurfaces[different] != 0; different++) {
		}
		if (different == 8 && fStatFrames > 8) {
			uint32_t made, freed, again;
			uint64_t making, freeing;

			/* (CoreAnimation has made itself a new surface for every frame: see "the frames' surfaces" above) */
			MiniIOSurfaceCost(&made, &making, &freed, &freeing, &again);
			IOLog("MiniIOMobileFramebuffer: the frames came in surfaces %u, %u, %u, %u, %u and on, none twice; in that time "
			    "%u surfaces of all kinds were made, in %llu us each (%u of them of memory kept from one before), and %u "
			    "freed, in %llu us each\n", fStatSurfaces[0], fStatSurfaces[1], fStatSurfaces[2], fStatSurfaces[3],
			    fStatSurfaces[4], made, making, again, freed, freeing);
		}
		bzero(fStatSurfaces, sizeof(fStatSurfaces));
		fStatHeld = fStatLost = fStatOnBeat = 0;
		fStatWaiting = fStatBeatWait = 0;
		reportFrameTimes();
		if (fDiff) {
			IOLog("MiniIOMobileFramebuffer: %llu pixels of the panel changed a frame, all within %u,%u to %u,%u\n",
			    fDiffPixels / fStatFrames, fDiffLeft, fDiffTop, fDiffRight, fDiffBottom);
			fDiffPixels = 0;
			fDiffLeft = fDiffTop = ~0u;
			fDiffRight = fDiffBottom = 0;
		}
		fStatFrames = 0;
		fStatDrawing = 0;
		fStatSince = 0;
	}
	IOLockUnlock(fLock);
}

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */

class IOMobileFramebufferUserClient : public IOUserClient
{
	OSDeclareDefaultStructors(IOMobileFramebufferUserClient);

	task_t                  fTask;
	IOMobileFramebuffer *   fOwner;
	IOLock *                fLock;
	mach_port_t             fPorts[kFBNotifyTypes];
	mach_vm_address_t       fCallbacks[kFBNotifyTypes];
	io_user_reference_t     fRefcons[kFBNotifyTypes];
	thread_call_t           fVSyncCall;
	uint64_t                fVSyncCount;
	uint64_t                fVSyncTime;             /* when the refresh being waited for is due */
	bool                    fVSyncRunning;
	bool                    fClosed;

	static void vsyncFired(thread_call_param_t self, thread_call_param_t unused);
	void vsync(void);
	void armVSync(void);

public:
	virtual bool initWithTask(task_t owningTask, void * securityID, UInt32 type, OSDictionary * properties) APPLE_KEXT_OVERRIDE;
	virtual bool start(IOService * provider) APPLE_KEXT_OVERRIDE;
	virtual IOReturn clientClose(void) APPLE_KEXT_OVERRIDE;
	virtual void free(void) APPLE_KEXT_OVERRIDE;
	virtual IOReturn registerNotificationPort(mach_port_t port, UInt32 type, io_user_reference_t refCon) APPLE_KEXT_OVERRIDE;
	virtual IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments * args,
	    IOExternalMethodDispatch * dispatch, OSObject * target, void * reference) APPLE_KEXT_OVERRIDE;
private:
	IOReturn method(uint32_t selector, IOExternalMethodArguments * args);
};

OSDefineMetaClassAndStructors(IOMobileFramebufferUserClient, IOUserClient);

bool
IOMobileFramebufferUserClient::initWithTask(task_t owningTask, void * securityID, UInt32 type, OSDictionary * properties)
{
	if (!IOUserClient::initWithTask(owningTask, securityID, type, properties)) {
		return false;
	}
	/*
	 * (held, not only named: the send rights it makes go into this task's space. A program that hands its connection to
	 * another and exits is gone before the connection is, and the other's calls must not find a task that has been freed)
	 */
	fTask = owningTask;
	task_reference(fTask);
	{
		char procname[32] = "?";
		proc_selfname(procname, sizeof(procname));
		IOLog("MiniIOMobileFramebuffer: opened by %s[%d], type %u\n", procname, proc_selfpid(), (unsigned) type);
	}
	return true;
}

bool
IOMobileFramebufferUserClient::start(IOService * provider)
{
	fOwner = OSDynamicCast(IOMobileFramebuffer, provider);
	if (fOwner == NULL || !IOUserClient::start(provider)) {
		return false;
	}
	fLock = IOLockAlloc();
	fVSyncCall = thread_call_allocate(&IOMobileFramebufferUserClient::vsyncFired, this);
	return fLock != NULL && fVSyncCall != NULL;
}

IOReturn
IOMobileFramebufferUserClient::clientClose(void)
{
	if (fLock != NULL) {
		IOLockLock(fLock);
		fClosed = true;
		IOLockUnlock(fLock);
	}
	if (fVSyncCall != NULL) {
		thread_call_cancel_wait(fVSyncCall);
	}
	if (!isInactive()) {
		terminate();
	}
	return kIOReturnSuccess;
}

void
IOMobileFramebufferUserClient::free(void)
{
	if (fVSyncCall != NULL) {
		thread_call_cancel_wait(fVSyncCall);
		thread_call_free(fVSyncCall);
		fVSyncCall = NULL;
	}
	for (unsigned i = 0; i < kFBNotifyTypes; i++) {
		if (fPorts[i] != NULL) {
			releaseNotificationPort(fPorts[i]);
			fPorts[i] = NULL;
		}
	}
	if (fLock != NULL) {
		IOLockFree(fLock);
		fLock = NULL;
	}
	if (fTask != NULL) {
		task_deallocate(fTask);
		fTask = NULL;
	}
	IOUserClient::free();
}

IOReturn
IOMobileFramebufferUserClient::registerNotificationPort(mach_port_t port, UInt32 type, io_user_reference_t refCon)
{
	mach_port_t old;

	IOLog("MiniIOMobileFramebuffer: notification port for type %u\n", (unsigned) type);
	if (type >= kFBNotifyTypes) {
		return kIOReturnBadArgument;
	}
	IOLockLock(fLock);
	old = fPorts[type];
	fPorts[type] = port;
	if (type == kFBNotifyVSync && port != NULL && fCallbacks[type] != 0 && !fVSyncRunning && !fClosed) {
		/* (the refreshes asked for before there was a port to send them to stopped at the first: started again) */
		fVSyncRunning = true;
		armVSync();
	}
	IOLockUnlock(fLock);
	if (old != NULL) {
		releaseNotificationPort(old);
	}
	return kIOReturnSuccess;
}

void
IOMobileFramebufferUserClient::vsyncFired(thread_call_param_t self, thread_call_param_t unused)
{
	((IOMobileFramebufferUserClient *) self)->vsync();
}

/* With the lock held. */
void
IOMobileFramebufferUserClient::armVSync(void)
{
	uint64_t period, now = mach_absolute_time();

	/* one refresh after the last, not after whenever we got round to this: the rate does not drift */
	if (gPanel.ok) {
		/*
		 * The panel's own refresh: the next of its readouts to begin, at least half a refresh after
		 * the one told last (none twice, and none left out for a timer that ran late)
		 */
		scanObserve();
		period = gPanel.period;
		if (gPanel.ok) {
			uint64_t next = scanNextStart(now + usToAbs(500));

			if (fVSyncTime != 0 && next < fVSyncTime + period / 2) {
				next += period;
			}
			fVSyncTime = next;
			thread_call_enter_delayed(fVSyncCall, fVSyncTime);
			return;
		}
	}
	nanoseconds_to_absolutetime(NSEC_PER_SEC / refreshHz(), &period);
	fVSyncTime += period;
	if (fVSyncTime <= now || fVSyncTime > now + 2 * period) {
		fVSyncTime = now + period;
	}
	thread_call_enter_delayed(fVSyncCall, fVSyncTime);
}

/*
 * One refresh: tell the client, which gets three 64-bit numbers as six 32-bit halves --
 * the time of this refresh, the same again (the time it was presented), and a counter.
 */
void
IOMobileFramebufferUserClient::vsync(void)
{
	OSAsyncReference64 ref;
	io_user_reference_t args[6];
	uint64_t now;
	bool send = false;

	IOLockLock(fLock);
	now = fVSyncTime;
	if (fClosed || fCallbacks[kFBNotifyVSync] == 0 || fPorts[kFBNotifyVSync] == NULL) {
		fVSyncRunning = false;
	} else {
		fVSyncCount++;
		setAsyncReference64(ref, fPorts[kFBNotifyVSync], fCallbacks[kFBNotifyVSync], fRefcons[kFBNotifyVSync], fTask);
		args[0] = (uint32_t) now;
		args[1] = now >> 32;
		args[2] = (uint32_t) now;
		args[3] = now >> 32;
		args[4] = (uint32_t) fVSyncCount;
		args[5] = fVSyncCount >> 32;
		send = true;
		armVSync();
		/*
		 * sent with the lock held: registerNotificationPort() swaps the port under it and lets the old one go after, and
		 * a send after the lock was let go could be to a port freed meanwhile. (The send drops rather than waits: it does
		 * not hold the lock for long.)
		 */
		sendAsyncResult64WithOptions(ref, kIOReturnSuccess, args, 6, kIOUserNotifyOptionCanDrop);
	}
	IOLockUnlock(fLock);
	if (send) {
		uint64_t late;

		absolutetime_to_nanoseconds(mach_absolute_time() - now, &late);
		if (gTouchLat && late > NSEC_PER_MSEC) {
			/* tl: y COUNT due DUE late US: a refresh told to the window server over a millisecond late */
			hakios_tl("tl: y %llu due %llu late %llu\n", fVSyncCount, micros(now), late / NSEC_PER_USEC);
		}
	} else if (gTouchLat) {
		hakios_tl("tl: Y off at %llu\n", micros(mach_absolute_time()));
	}
}

/*
 * A call made asynchronously hands over a send right to its wake port, which is the driver's once the call succeeds
 * (MIG takes it back only on an error). None of these calls keeps it -- the answers go to the notification ports -- so it
 * is given back here, or every such call would leave a port behind for good.
 */
IOReturn
IOMobileFramebufferUserClient::externalMethod(uint32_t selector, IOExternalMethodArguments * args,
    IOExternalMethodDispatch * dispatch, OSObject * target, void * reference)
{
	IOReturn result;

	/*
	 * (closed: its program is gone, or let go of it. Whoever else has the connection still -- it was handed on -- is not
	 * served in its place: the answers would be made in the space of the task that opened it)
	 */
	IOLockLock(fLock);
	result = fClosed ? kIOReturnNotOpen : kIOReturnSuccess;
	IOLockUnlock(fLock);
	if (result == kIOReturnSuccess) {
		result = method(selector, args);
	}

	(void) dispatch;
	(void) target;
	(void) reference;
	if (result == kIOReturnSuccess && args->asyncWakePort != MACH_PORT_NULL) {
		releaseAsyncReference64(args->asyncReference);
	}
	return result;
}

IOReturn
IOMobileFramebufferUserClient::method(uint32_t selector, IOExternalMethodArguments * args)
{
	const uint64_t * in = args->scalarInput;
	uint64_t * out = args->scalarOutput;
	MiniIOSurface * s;

	if (selector < 128 && gFBCalls[selector] < gFBTrace) {
		char procname[32] = "?";

		gFBCalls[selector]++;
		proc_selfname(procname, sizeof(procname));
		/* printf and not IOLog: both reach the kernel's log, which the loader brings back from the
		 * phone, and only printf reaches a serial console -- QEMU's, where these lines are how one
		 * sees whether the window server swaps at all */
		printf("MiniIOMobileFramebuffer: %s[%d] selector %u (scalars %u in [0x%llx 0x%llx 0x%llx 0x%llx], %u out; "
		    "structure %u in, %u out)\n", procname, proc_selfpid(), selector, args->scalarInputCount,
		    args->scalarInputCount > 0 ? in[0] : 0, args->scalarInputCount > 1 ? in[1] : 0,
		    args->scalarInputCount > 2 ? in[2] : 0, args->scalarInputCount > 3 ? in[3] : 0, args->scalarOutputCount,
		    args->structureInputSize, args->structureOutputSize);
	}

	switch (selector) {
	case kFBMethodGetDisplaySize:                   /* out: width, height */
		if (args->scalarOutputCount < 2) {
			return kIOReturnBadArgument;
		}
		out[0] = fOwner->fWidth;
		out[1] = fOwner->fHeight;
		args->scalarOutputCount = 2;
		return kIOReturnSuccess;

	case kFBMethodGetID:
		if (args->scalarOutputCount < 1) {
			return kIOReturnBadArgument;
		}
		out[0] = 1;
		args->scalarOutputCount = 1;
		return kIOReturnSuccess;

	case kFBMethodGetDotPitch:                      /* out: pixels per inch */
		if (args->scalarOutputCount < 1) {
			return kIOReturnBadArgument;
		}
		out[0] = kFBDotsPerInch * fOwner->fWidth / kFBDefaultWidth;
		args->scalarOutputCount = 1;
		return kIOReturnSuccess;

	case kFBMethodGetLayerDefaultSurface:           /* in: size wanted (or 0, 0); out: a send right for the surface */
		if (args->scalarOutputCount < 1) {
			return kIOReturnBadArgument;
		}
		s = fOwner->defaultSurface();
		if (s == NULL) {
			return kIOReturnNoMemory;
		}
		out[0] = MiniIOSurfaceMakeSendRight(fTask, s);
		args->scalarOutputCount = 1;
		return out[0] != 0 ? kIOReturnSuccess : kIOReturnNoMemory;

	case kFBMethodSwapBegin:                        /* out: the number of the new swap */
		if (args->scalarOutputCount < 1) {
			return kIOReturnBadArgument;
		}
		out[0] = OSIncrementAtomic(&fOwner->fSwapID) + 1;
		args->scalarOutputCount = 1;
		return kIOReturnSuccess;

	case kFBMethodSwapEnd:
		if (args->structureInput == NULL || args->structureInputSize < SWAP_SIZE) {
			IOLog("MiniIOMobileFramebuffer: swap request of %u bytes, expected %u\n", args->structureInputSize, SWAP_SIZE);
			return kIOReturnBadArgument;
		}
		if (args->structureInputSize >= SWAP26_SIZE) {
			/*
			 * Darwin 26's request (0x588 bytes) is Darwin 16.5's with 0x48 bytes more ahead of the swap's own
			 * fields: the ID, the layers' surfaces, source rectangles, flags, destination rectangles and the
			 * masks of the layers set and cleared all sit 0x48 further on (kern_SwapBegin/SwapSetLayer in
			 * IOMobileFramebuffer.framework). Seen from there it is the old one.
			 */
			uint8_t old[SWAP_SIZE];

			memcpy(old, (const uint8_t *) args->structureInput + SWAP26_SHIFT, SWAP_SIZE);
			fOwner->present(old);
			return kIOReturnSuccess;
		}
		fOwner->present((const uint8_t *) args->structureInput);
		return kIOReturnSuccess;

	case kFBMethodSwapWait:                         /* a swap is on the screen as soon as it is made */
		if (gTouchLat) {
			hakios_tl("tl: w %llu %#llx %#llx at %llu\n", args->scalarInputCount > 0 ? in[0] : 0,
			    args->scalarInputCount > 1 ? in[1] : 0, args->scalarInputCount > 2 ? in[2] : 0, micros(mach_absolute_time()));
		}
		return kIOReturnSuccess;
	case kFBMethodSwapSignal:
	case kFBMethodSwapCancel:
	case kFBMethodSwapCancelAll:
	case kFBMethodRequestPowerChange:
	case kFBMethodChangeFrameInfo:
		return kIOReturnSuccess;

	case kFBMethodNotifications:                    /* in: callback (0 = off), its argument, type, 0 */
		if (args->scalarInputCount < 3 || in[2] >= kFBNotifyTypes) {
			return kIOReturnBadArgument;
		}
		IOLockLock(fLock);
		fCallbacks[in[2]] = in[0];
		fRefcons[in[2]] = in[1];
		if (in[2] == kFBNotifyVSync && gTouchLat) {
			hakios_tl("tl: Y %s at %llu\n", in[0] != 0 ? (fVSyncRunning ? "on-running" : "on") : "asked-off",
			    micros(mach_absolute_time()));
		}
		if (in[2] == kFBNotifyVSync && in[0] != 0 && !fVSyncRunning && !fClosed) {
			fVSyncRunning = true;
			armVSync();
		}
		IOLockUnlock(fLock);
		return kIOReturnSuccess;

	case kFBMethodSupportedFrameInfo:               /* in: type; out: how many, and their tags: none */
		if (args->scalarOutputCount >= 1) {
			out[0] = 0;
			args->scalarOutputCount = 1;
		}
		if (args->structureOutput != NULL) {
			bzero(args->structureOutput, args->structureOutputSize);
		}
		return kIOReturnSuccess;

	case kFBMethodGetBlock:                         /* in: which block; out: its bytes */
		if (args->structureOutput == NULL) {
			return kIOReturnBadArgument;
		}
		bzero(args->structureOutput, args->structureOutputSize);
		if (args->scalarInputCount >= 1 && in[0] == 0x40 && args->structureOutputSize >= 12) {
			/* the current mode: its colour and timing identifiers */
			uint32_t ids[2] = { kFBColorID, kFBTimingID };

			memcpy((uint8_t *) args->structureOutput + 4, ids, sizeof(ids));
		}
		return kIOReturnSuccess;

	case kFBMethodGetCurrentAbsoluteTime:
		if (args->scalarOutputCount < 1) {
			return kIOReturnBadArgument;
		}
		out[0] = mach_absolute_time();
		args->scalarOutputCount = 1;
		return kIOReturnSuccess;

	default:
		break;
	}

	if (selector < 128 && !(gFBLogged[selector / 64] & (1ULL << (selector % 64)))) {
		gFBLogged[selector / 64] |= 1ULL << (selector % 64);
		IOLog("MiniIOMobileFramebuffer: selector %u not implemented (scalars %u in [0x%llx 0x%llx 0x%llx], %u out; "
		    "structure %u in, %u out)\n", selector, args->scalarInputCount, args->scalarInputCount > 0 ? in[0] : 0,
		    args->scalarInputCount > 1 ? in[1] : 0, args->scalarInputCount > 2 ? in[2] : 0, args->scalarOutputCount,
		    args->structureInputSize, args->structureOutputSize);
	}
	/* a request that only sets something is accepted; one that wants an answer gets zeros */
	if (args->scalarOutputCount != 0) {
		bzero(out, args->scalarOutputCount * sizeof(out[0]));
	}
	if (args->structureOutput != NULL && args->structureOutputSize != 0) {
		bzero(args->structureOutput, args->structureOutputSize);
	}
	return kIOReturnSuccess;
}

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */

/*
 * IOMobileFramebuffer.framework counts the displays it should wait for by looking for
 * children of /arm-io in the device tree whose device_type is "display-subsystem".
 */
static void
publishDisplayNode(void)
{
	IORegistryEntry * armio = IORegistryEntry::fromPath("/arm-io", gIODTPlane);
	IORegistryEntry * node;
	OSDictionary * props;
	OSData * data;

	if (armio == NULL) {
		IOLog("MiniIOMobileFramebuffer: no /arm-io in the device tree\n");
		return;
	}
	node = OSTypeAlloc(IORegistryEntry);
	props = OSDictionary::withCapacity(4);
	if (node != NULL && props != NULL) {
		data = OSData::withBytes("display-subsystem", sizeof("display-subsystem"));
		props->setObject("device_type", data);
		OSSafeReleaseNULL(data);
		data = OSData::withBytes("hakios,framebuffer", sizeof("hakios,framebuffer"));
		props->setObject("compatible", data);
		OSSafeReleaseNULL(data);
		data = OSData::withBytes("disp0", sizeof("disp0"));
		props->setObject("name", data);
		OSSafeReleaseNULL(data);
		if (node->init(props)) {
			node->setName("disp0");
			node->attachToParent(armio, gIODTPlane);
		}
	}
	OSSafeReleaseNULL(props);
	OSSafeReleaseNULL(node);
	armio->release();
}

/*
 * The graphics accelerator. There is none, but CoreAnimation waits half a minute for a
 * service of this class to appear before it looks for a GPU at all (once per process). An
 * accelerator without the properties that name its Metal and OpenGL ES drivers is passed
 * over by both, which leaves CoreAnimation with its software renderer, as before.
 *
 * With boot-arg metal=1 the service names our Metal plug-in from the start: MetalPluginName
 * "HakiosMetal", MetalPluginClassName "HakiosMetalDevice" (components/metal/plugin/plugin/HakiosMetalCA.m, installed as
 * /System/Library/Extensions/HakiosMetal.bundle), and a program that asks Metal for a device gets
 * ours -- CoreAnimation in backboardd among them, which then draws the screen with the GPU. A user
 * process may also remove the two, or put them back as they were (setProperties below): removing
 * them is the way back to the software renderer without a reboot. Without metal=1 (the default)
 * nothing changes: CoreAnimation keeps its software renderer, as in the RAM-only release. See
 * Documentation/metal-glass.md.
 */

/* Metal's step 2 reads exactly these two, in this order, off this service (docs/metal.md 1). */
#define kAcceleratorPluginNameKey      "MetalPluginName"
#define kAcceleratorPluginClassNameKey "MetalPluginClassName"
/* ... and the only values they take here: Arcturus Engine's plug-in (components/metal/plugin).
 * Keep kAcceleratorPluginName as "HakiosMetal" so existing flashed system volumes (/System/Library/Extensions/HakiosMetal.bundle)
 * resolve via /hakios/lib/HakiosMetal.bundle -> ArcturusEngine.bundle and instantiate ArcturusDevice. */
#define kAcceleratorPluginName         "HakiosMetal"
#define kAcceleratorPluginClassName    "ArcturusDevice"

static bool gAcceleratorTakesProperties;        /* boot-arg metal=1 */

class IOAcceleratorES : public IOService
{
	OSDeclareDefaultStructors(IOAcceleratorES);

public:
	virtual IOReturn setProperties(OSObject * properties) APPLE_KEXT_OVERRIDE;
};

OSDefineMetaClassAndStructors(IOAcceleratorES, IOService);

/*
 * Switch Metal's own device discovery on, from user space: IORegistryEntrySetCFProperties() with
 * MetalPluginName and MetalPluginClassName. Metal reads the first (getMetalPluginClassForService,
 * 0x181a39ba4), builds "/System/Library/Extensions/" + it + ".bundle", opens that with NSBundle
 * and takes the class the second names; with the first missing it returns nil before it even
 * reads the second, and that single `cbz` is where the chain breaks on this port today.
 *
 * This method is the only thing that was in the way. IORegistryEntry::setProperties is
 * "return kIOReturnUnsupported" (IORegistryEntry.cpp) and IOService does not override it; the
 * MAC check in front of the call has no policy to ask, because this kernel registers no iokit
 * hook (bsd/kern/kern_minimac.c); and this service carries no property whitelist.
 *
 * Why it is gated on a boot-arg, which is a measured risk and not caution in general
 * (docs/metal.md 10.14): the conditions Metal puts on a device object are asserts, not soft
 * refusals (10.2-10.3). A process that asks Metal and is handed a half-made device does not
 * degrade to another renderer -- it aborts ("Assertion failed: ([self
 * conformsToProtocol:@protocol(MTLDeviceSPI)])", "failed assertion _limits.maxColorAttachments
 * > 0"), and an aborting daemon is restarted by launchd, which is a loop. Published instead at
 * registerService() time, the properties would exist before launchd, backboardd and SpringBoard
 * are born, so each of the three would take the Metal road on its first call, with nobody left
 * to read the log. Behind a boot-arg, a machine that has them is a machine booted on purpose to
 * have them, and the first such boot is meant to be RC=rc.darwin, where launchd is never born.
 *
 * An empty string removes a property rather than setting it. That is the way out of the loop
 * above without a reboot: the properties live only in the registry, so processes started after
 * they are gone go back to the software road.
 *
 * Everything else is refused, and refused whole, before anything is set: every process on the
 * machine can reach this method and the only thing it exists for is this one switch. That goes for
 * the values too: each property is either our plug-in's own name (kAcceleratorPluginName,
 * kAcceleratorPluginClassName) or empty. Metal makes a path of the first, so any other string
 * -- "../../../tmp/x", say -- would have every process that asks Metal for a device afterwards
 * load a bundle of the sender's choosing; compared whole with our name, no "/" or ".." gets by.
 */
IOReturn
IOAcceleratorES::setProperties(OSObject * properties)
{
	OSDictionary * dict = OSDynamicCast(OSDictionary, properties);
	OSCollectionIterator * keys;
	OSObject * next;
	char who[32] = "?";

	if (!gAcceleratorTakesProperties) {
		static unsigned said;

		if (said++ < 4) {
			proc_selfname(who, sizeof(who));
			IOLog("IOAcceleratorES: %s asks to set properties on it; boot-arg arcturus=1 was not given\n", who);
		}
		return kIOReturnUnsupported;
	}
	if (dict == NULL || dict->getCount() == 0) {
		return kIOReturnBadArgument;
	}
	keys = OSCollectionIterator::withCollection(dict);
	if (keys == NULL) {
		return kIOReturnNoMemory;
	}
	proc_selfname(who, sizeof(who));
	while ((next = keys->getNextObject()) != NULL) {
		const OSSymbol * key = OSDynamicCast(OSSymbol, next);

		if (key == NULL || (!key->isEqualTo(kAcceleratorPluginNameKey) &&
		    !key->isEqualTo(kAcceleratorPluginClassNameKey))) {
			IOLog("IOAcceleratorES: refusing what %s sent: only " kAcceleratorPluginNameKey " and "
			    kAcceleratorPluginClassNameKey " are taken here\n", who);
			keys->release();
			return kIOReturnUnsupported;
		}
		OSString * value = OSDynamicCast(OSString, dict->getObject(key));

		if (value == NULL) {
			IOLog("IOAcceleratorES: refusing \"%s\" from %s: ArcturusEngine reads it as a CFString\n",
			    key->getCStringNoCopy(), who);
			keys->release();
			return kIOReturnBadArgument;
		}
		if (value->getLength() != 0 && !value->isEqualTo(key->isEqualTo(kAcceleratorPluginNameKey) ?
		    kAcceleratorPluginName : kAcceleratorPluginClassName)) {
			IOLog("IOAcceleratorES: refusing %s from %s: it is \"%s\" or nothing\n", key->getCStringNoCopy(), who,
			    key->isEqualTo(kAcceleratorPluginNameKey) ? kAcceleratorPluginName : kAcceleratorPluginClassName);
			keys->release();
			return kIOReturnBadArgument;
		}
	}
	keys->reset();
	while ((next = keys->getNextObject()) != NULL) {
		const OSSymbol * key = OSDynamicCast(OSSymbol, next);
		OSString * value = OSDynamicCast(OSString, dict->getObject(key));

		if (value->getLength() == 0) {
			removeProperty(key);
			IOLog("IOAcceleratorES: %s removed by %s\n", key->getCStringNoCopy(), who);
		} else if (setProperty(key, value)) {
			IOLog("IOAcceleratorES: %s = %s, set by %s\n", key->getCStringNoCopy(),
			    value->getCStringNoCopy(), who);
		} else {
			IOLog("IOAcceleratorES: %s could not be set\n", key->getCStringNoCopy());
			keys->release();
			return kIOReturnNoMemory;
		}
	}
	keys->release();
	return kIOReturnSuccess;
}

static void
publishAccelerator(IOService * provider)
{
	IOAcceleratorES * accelerator = OSTypeAlloc(IOAcceleratorES);
	uint32_t metal = 0;
	bool hasMetal = PE_parse_boot_argn("metal", &metal, sizeof(metal)) && metal != 0;
	bool hasArcturus = !hasMetal && PE_parse_boot_argn("arcturus", &metal, sizeof(metal)) && metal != 0;

	gAcceleratorTakesProperties = hasMetal || hasArcturus;
	if (accelerator != NULL && accelerator->init() && accelerator->attach(provider)) {
		accelerator->setName("sgx");
		accelerator->setProperty("ArcturusEngineVersion", "2.0-arcturus");
		accelerator->setProperty("ArcturusRenderer", "Adreno 618 Tile-First");
		/* (before registerService: whoever finds the service finds it with them) */
		if (gAcceleratorTakesProperties) {
			accelerator->setProperty(kAcceleratorPluginNameKey, kAcceleratorPluginName);
			accelerator->setProperty(kAcceleratorPluginClassNameKey, kAcceleratorPluginClassName);
			/* the first line to look for in the log of such a boot */
			IOLog("ArcturusEngine: %s=%u: bound ArcturusDevice via ArcturusEngine.bundle (SM7150 Adreno 618); "
			    "user space may remove or restore " kAcceleratorPluginNameKey " and " kAcceleratorPluginClassNameKey "\n",
			    hasArcturus ? "arcturus" : "metal", metal);
		}
		accelerator->registerService();
	}
	OSSafeReleaseNULL(accelerator);
}

/*
 * A picture from inside the kernel (the GPU driver's first ones): rows of 32-bit pixels, put at
 * the top left corner of the panel as they are and cut to its size.
 */
extern "C" void
MiniIOMobileFramebufferShow(const uint8_t * pixels, uint32_t width, uint32_t height, uint32_t rowBytes)
{
	static bool graphics = false;
	uint32_t columns = width < vinfo.v_width ? width : (uint32_t) vinfo.v_width;
	uint32_t rows = height < vinfo.v_height ? height : (uint32_t) vinfo.v_height;

	if (vinfo.v_baseaddr == 0 || vinfo.v_depth != 32) {
		return;
	}
	if (!graphics) {
		/* Direct GPU presentation bypasses drawLayer's console handover. */
		graphics = true;
		PE_initialize_console(NULL, kPEGraphicsMode);
		PE_initialize_console(NULL, kPEReleaseScreen);
	}
	for (uint32_t y = 0; y < rows; y++) {
		memcpy((void *) (vinfo.v_baseaddr + (size_t) y * vinfo.v_rowbytes), pixels + (size_t) y * rowBytes,
		    (size_t) columns * 4);
	}
}

/* The panel's size in pixels, as MiniIOMobileFramebufferShow() cuts to it (0 x 0: there is no framebuffer to show on). */
extern "C" void
MiniIOMobileFramebufferPanel(uint32_t * width, uint32_t * height)
{
	bool usable = vinfo.v_baseaddr != 0 && vinfo.v_depth == 32;

	*width = usable ? (uint32_t) vinfo.v_width : 0;
	*height = usable ? (uint32_t) vinfo.v_height : 0;
}

void
MiniIOMobileFramebufferStart(IOService * provider)
{
	IOMobileFramebuffer * fb = OSTypeAlloc(IOMobileFramebuffer);

	if (fb == NULL || !fb->init() || !fb->attach(provider)) {
		OSSafeReleaseNULL(fb);
		return;
	}
	if (fb->start(provider)) {
		publishDisplayNode();
		publishAccelerator(provider);
	} else {
		fb->detach(provider);
	}
	fb->release();
}
