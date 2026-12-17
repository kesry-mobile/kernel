# SPDX-License-Identifier: GPL-2.0-only
#
# MediaTek ECCCI modem driver (MT6735/MT6737T), vendored from the 3.18 tree.
# 平台相关代码在 mt6735/；BSP 头文件的替身在 ../ccci_include/；
# 平台钩子实现在 ccci_platform_stubs.c。

subdir-ccflags-y += -I$(src)
subdir-ccflags-y += -I$(src)/mt6735
subdir-ccflags-y += -I$(src)/../ccci_include
subdir-ccflags-y += -I$(src)/../ccci_util
subdir-ccflags-y += -I$(src)/../ccci_util/mt6735

obj-$(CONFIG_MTK_ECCCI_DRIVER) += ccci.o
obj-$(CONFIG_MTK_ECCCI_DRIVER) += ccci_platform_stubs.o

ccci-y := ccci_core.o ccci_bm.o ccci_support.o ccci_modem.o ccci_swtp.o ccci_fsm.o
ccci-y += port_char.o port_net.o port_ipc.o port_cfg.o port_smem.o \
	  port_rpc.o port_sysmsg.o port_poller.o port_ctlmsg.o port_proxy.o
ccci-y += mdee_ctl.o mdee_dumper_v1.o mdee_dumper_v2.o

# 平台相关对象在 mt6735/ 子目录（ccci_platform.o、cldma_platform.o，C2K 时再加
# ccif_c2k_platform.o）；之前错写成顶层 ccci-y，kbuild 报
# "No rule to make target 'eccci/ccci_platform.o'"。
obj-$(CONFIG_MTK_ECCCI_DRIVER) += mt6735/

ifeq ($(CONFIG_MTK_ECCCI_CCIF), y)
ccci-y += ccci_ringbuf.o modem_ccif.o
endif
ifeq ($(CONFIG_MTK_ECCCI_CLDMA), y)
ccci-y += modem_cldma.o
endif
ifeq ($(CONFIG_MTK_ECCCI_C2K), y)
ccci-y += ccci_ringbuf.o modem_ccif_c2k.o ccif_c2k_platform.o
endif
ifeq ($(CONFIG_MTK_ECCCI_UT), y)
ccci-y += modem_ut.o
endif
