ifneq (, $(filter F%, $(SH_BUILD_ID)))
	EXTRA_CFLAGS += -DSHTPS_FACTORY_MODE_ENABLE
endif

ifeq ($(TARGET_BUILD_VARIANT),eng)
	EXTRA_CFLAGS += -DSHTPS_ENGINEER_BUILD_ENABLE
endif

obj-$(CONFIG_SHTPS_FOCALTECH_DEV)	+= 	shtps_fts.o				\
										shtps_fts_sub.o			\
										shtps_fts_ldm.o			\
										shtps_fts_devctl.o		\
										shtps_fts_debug.o

obj-$(CONFIG_SHTPS_FOCALTECH_DEV)	+= 	shtps_fwctl.o			\
										shtps_filter.o			\
										shtps_i2c.o

#obj-$(CONFIG_SHTPS_FOCALTECH_DEV)	+= 	filter/
obj-$(CONFIG_SHTPS_FOCALTECH_DEV)	+= 	fwctl/

obj-$(CONFIG_SHTPS_FOCALTECH_DEV)	+= 	shtps_fts_ex_fun.o		\
