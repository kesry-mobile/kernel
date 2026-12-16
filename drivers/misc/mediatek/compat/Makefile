# V168: 原厂平台 API 的兼容 stub（PMIC/AEE/EMI-MPU/HPS 等尚未移植的部分）
ccflags-y += -I$(srctree)/drivers/misc/mediatek/include
ccflags-y += -I$(srctree)/drivers/misc/mediatek/include/mt-plat
ccflags-y += -I$(srctree)/drivers/misc/mediatek/include/mt-plat/$(MTK_PLATFORM)/include
ccflags-y += -I$(srctree)/drivers/misc/mediatek/include/mt-plat/$(MTK_PLATFORM)/include/mach

obj-$(CONFIG_MTK_COMBO) += wmt_compat_stubs.o
