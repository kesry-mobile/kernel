# SPDX-License-Identifier: GPL-2.0
#
# Makefile for the GNSS subsystem.
#

obj-$(CONFIG_GNSS)			+= gnss.o
gnss-y := core.o

obj-$(CONFIG_GNSS_SERIAL)		+= gnss-serial.o
gnss-serial-y := serial.o

obj-$(CONFIG_GNSS_MTK_SERIAL)		+= gnss-mtk.o
gnss-mtk-y := mtk.o

obj-$(CONFIG_GNSS_SIRF_SERIAL)		+= gnss-sirf.o
gnss-sirf-y := sirf.o

obj-$(CONFIG_GNSS_UBX_SERIAL)		+= gnss-ubx.o
gnss-ubx-y := ubx.o

obj-$(CONFIG_GNSS_USB)			+= gnss-usb.o
gnss-usb-y := usb.o

# MediaTek CONNSYS (SoC combo) GNSS receiver - V168 port, round 84
# Kbuild names the object after the module (gnss-mtk-connsys) while the
# source keeps the platform-style name (mainline's drivers/gnss/mtk.c is the
# unrelated "globaltop,pa6h" UART module driver).
obj-$(CONFIG_GNSS_MTK_CONNSYS)	+= gnss-mtk-connsys.o
gnss-mtk-connsys-y		:= mtk-connsys.o
# MTK CONNSYS (WMT/STP) transport API; the symbols are exported by
# drivers/misc/mediatek/connectivity.
# MTK CONNSYS (WMT/STP) transport API; the symbols are exported by
# drivers/misc/mediatek/connectivity.  "ifdef" and not
# ccflags-$(CONFIG_...) on purpose: for a =m symbol the latter expands to
# ccflags-m, which kbuild ignores.
ifdef CONFIG_GNSS_MTK_CONNSYS
ccflags-y += \
	-DMTK_WCN_WMT_STP_EXP_SYMBOL_ABSTRACT \
	-I$(srctree)/drivers/misc/mediatek/connectivity/common/conn_soc/include \
	-I$(srctree)/drivers/misc/mediatek/connectivity/common/conn_soc/linux/include \
	-I$(srctree)/drivers/misc/mediatek/include/mt-plat
endif

