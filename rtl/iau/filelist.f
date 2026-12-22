// IAU2 RTL sources in compile order, read alike by lint, simulation and synthesis (S6.2). Paths are relative to
// the repo root. The ASAP7 bank models are not listed: simulation finds them with -y $ASAP7_DIR/sram/v,
// synthesis takes the banks from their liberty files.
rtl/iau/src/iau2_rf.v
rtl/iau/src/iau2_sram_sp.v
rtl/iau/src/iau2_fifo.v
rtl/iau/src/iau2_skid.v
rtl/iau/src/iau2_regs.v
rtl/iau/src/iau2_store.v
rtl/iau/src/iau2_slots.v
rtl/iau/src/iau2_qtable.v
rtl/iau/src/iau2_doorbell.v
rtl/iau/src/iau2_fetch.v
rtl/iau/src/iau2_intake.v
rtl/iau/src/iau2_responder.v
rtl/iau/src/iau2_cpl.v
rtl/iau/src/iau2_recw.v
rtl/iau/src/iau2_ctl.v
rtl/iau/src/iau2_tile.v
