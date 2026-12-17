# SPDX-License-Identifier: GPL-2.0-only
#
# MediaTek CCCI utility library (MT6735/MT6737T), vendored from the 3.18 tree.

ccflags-y += -I$(src)
ccflags-y += -I$(src)/mt6735
ccflags-y += -I$(src)/../ccci_include

obj-$(CONFIG_MTK_CCCI_DEVICES) += ccci_util_lib.o
ccci_util_lib-y := ccci_util_lib_fo.o ccci_util_lib_load_img.o ccci_util_lib_sys.o
ccci_util_lib-y += ccci_private_log.o ccci_util_lib_time.o ccci_util_lib_main.o
ccci_util_lib-y += ccci_util_ld_md_errno.o ccci_util_dummy.o
obj-$(CONFIG_MTK_CCCI_DEVICES) += mt6735/ccci_off.o
