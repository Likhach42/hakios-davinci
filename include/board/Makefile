export MakeInc_cmd=${SRCROOT}/makedefs/MakeInc.cmd
export MakeInc_def=${SRCROOT}/makedefs/MakeInc.def
export MakeInc_rule=${SRCROOT}/makedefs/MakeInc.rule
export MakeInc_dir=${SRCROOT}/makedefs/MakeInc.dir

include $(MakeInc_cmd)
include $(MakeInc_def)

INSTINC_SUBDIRS =
EXPINC_SUBDIRS =

KERNELFILES = $(notdir $(wildcard $(SOURCE)/*.h))
PRIVATE_KERNELFILES =

INSTALL_MI_LIST = ${DATAFILES}
INSTALL_MI_DIR = sys/board

EXPORT_MI_LIST = ${KERNELFILES}
EXPORT_MI_DIR = sys/board

include $(MakeInc_rule)

include $(MakeInc_dir)
