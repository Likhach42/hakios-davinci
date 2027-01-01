export MakeInc_cmd=${SRCROOT}/makedefs/MakeInc.cmd
export MakeInc_def=${SRCROOT}/makedefs/MakeInc.def
export MakeInc_rule=${SRCROOT}/makedefs/MakeInc.rule
export MakeInc_dir=${SRCROOT}/makedefs/MakeInc.dir

include $(MakeInc_cmd)
include $(MakeInc_def)

# The headers of the board's drivers that another part of the kernel includes as well, as <sys/board/NAME.h>: iokit/Kernel has the
# programs' side of these, osfmk the processors'. Nothing is installed: they are the kernel's own. (What osfmk includes may not include
# <sys/types.h>: Mach has a dev_t and a clock_t of its own.)
EXPINC_SUBDIRS = uapi

EXPORT_MI_LIST = \
	alioth_call_route.h \
	audio.h \
	battery.h \
	bb_bridge.h \
	bt.h \
	cammotor.h \
	coachz_bb_channels.h \
	coachz_bb_control.h \
	coachz_bb_data.h \
	coachz_bb_pdp.h \
	coachz_bb_qmux.h \
	coachz_bb_sahara.h \
	cpu.h \
	darwin.uim_status.h \
	darwin.wds_binding.h \
	darwin_imsrtp_abi.h \
	display.h \
	drivers.h \
	gpu.h \
	hid.h \
	input.h \
	ipa.h \
	irq.h \
	loader.h \
	loc.h \
	lx.h \
	motion.h \
	nas.h \
	net.h \
	nfc.h \
	qmi.h \
	qrtr.h \
	services.h \
	sta.h \
	storage.h \
	trace.h \
	umi_baseband.h \
	umi_bb_pending.h \
	umi_ims_protocol.h \
	umi_voice_audio.h \
	umi_voice_audio_apr.h \
	umi_voice_audio_control.h \
	umi_voice_audio_session.h \
	umi_voice_route.h \
	var_template.h \
	vm.h

EXPORT_MI_DIR = sys/board

include $(MakeInc_rule)
include $(MakeInc_dir)
