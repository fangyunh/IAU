# ORFS design config of the IAU2 tile P&R (plan 2026-12-02 sections 5, 6). run_pnr.sh passes IAU2_WORK (work dir with
# pnr_in.v, lef/, fp.mk, mpl.tcl, io.tcl), IAU2_PNR (this dir), IAU2_TOP and optionally IAU2_LEVERS; env PERIOD_PS.
IAU2_ROOT := $(abspath $(IAU2_PNR)/../../..)
include $(IAU2_WORK)/fp.mk
export DESIGN_NAME = $(IAU2_TOP)
export PLATFORM = asap7
export CORNER = TC
# the Yosys 0.64 netlist Gate 6 timed, prepped (Task 3): no synthesis in ORFS
export SYNTH_NETLIST_FILES = $(IAU2_WORK)/pnr_in.v
export VERILOG_FILES = $(SYNTH_NETLIST_FILES)
export SDC_FILE = $(IAU2_PNR)/iau2_pnr.sdc
# legalized bank LEFs (Task 2) and the bank timing views of the banks the netlist uses (fp.mk IAU2_BANKS)
export ADDITIONAL_LEFS = $(wildcard $(IAU2_WORK)/lef/*.lef)
IAU2_BANK_LIBS = $(foreach b,$(IAU2_BANKS),$(IAU2_ROOT)/.build/asap7/sram/lib/$(b).lib)
export ADDITIONAL_LIBS = $(IAU2_BANK_LIBS)
export MACRO_PLACEMENT_TCL = $(IAU2_WORK)/mpl.tcl
export IO_CONSTRAINTS = $(IAU2_WORK)/io.tcl
export PDN_TCL = $(IAU2_PNR)/pdn.tcl
# no Fmax in any stage report (plan section 2); override: the platform config.mk, read later, sets PLATFORM_TCL too
override export PLATFORM_TCL = $(IAU2_PNR)/platform.tcl
# macro halo 2 um: this ORFS has no MACRO_PLACE_HALO; rtl_macro_placer (run after mpl.tcl, every bank fixed) takes
# min channel = 2 x halo (platform 20 20 = 10 um halo, which a one-bank-high core cannot fit)
export RTLMP_MIN_CHANNEL_SIZE = 4 4
export HOLD_SLACK_MARGIN = 40
# single-sink clock nets (no CTS tree): buffer the port wire to the bank clk pin
export POST_CTS_TCL = $(IAU2_PNR)/post_cts.tcl
# kepler-formal: banks black-boxed by port-only stubs, their libs left out
export LEC_CHECK = 1
export LEC_AUX_VERILOG_FILES = $(IAU2_PNR)/lec_stubs.v
export REMOVE_LIBS_FOR_LEC = $(IAU2_BANK_LIBS)
# the banks ship no GDS
export GDS_ALLOW_EMPTY = srambank_.*|DFFHQN[VH][24].*
# fix-round levers (rtl/iau/pnr/levers/<name>.mk) win over everything above
ifneq ($(IAU2_LEVERS),)
include $(IAU2_LEVERS)
endif
