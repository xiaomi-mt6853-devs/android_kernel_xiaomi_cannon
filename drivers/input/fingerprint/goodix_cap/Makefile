#
# Makefile for the fingerprint device.
#

ccflags-y += -I$(srctree)/drivers/misc/mediatek/include
ccflags-y += -I$(srctree)/drivers/misc/mediatek/include/mt-plat
ccflags-y += -I$(srctree)/drivers/misc/mediatek/include/mt-plat/$(MTK_PLATFORM)/include
ccflags-y += -I$(srctree)/drivers/misc/mediatek/base/power/include

obj-$(CONFIG_GOODIX_CAP_FINGERPRINT) := gf_spi_tee.o gf_spi_factory.o
