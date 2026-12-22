# Built inside an SPDK tree: copy this directory to <spdk>/examples/nvme/dbbench and run make there
# (see README.md); the binary lands in <spdk>/build/examples/dbbench.
SPDK_ROOT_DIR := $(abspath $(CURDIR)/../../..)

APP = dbbench

include $(SPDK_ROOT_DIR)/mk/nvme.libtest.mk

CFLAGS += -I$(NVME_DIR)
