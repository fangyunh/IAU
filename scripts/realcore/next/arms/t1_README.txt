T1 arms (IAU2 TS plan 2026-12-02, section 5). Files: t1_arms.csv (node, DSA), t1_lab_arms.csv (lab: swq / store, no DSA knobs),
t1_gate_arms.csv (node t1c_gate: S0n S0nt IAU2t; lab t1_gate_1 uses t1_lab_arms.csv, which also has IAU2m for the binary gate).
t1_arms.csv placeholders, substituted by the node points step (Task 10, e.g. sed on a copy) before gen_inv_points.py:
  @WQS@   the DSA work queues, '+'-separated (the points CSV allows no commas), e.g. /dev/dsa/wq0.0+/dev/dsa/wq2.0;
          scripts/realcore/lib.sh turns '+' into ',' when it exports IAU_CQ_DMA_WQS
  @ADDR@  svm or phys (Gate F decides)
TSd at knd1 (t1c_d1) takes H = the native hops of Task 13 as IAU2_TS_SSD_IN_NS / IAU2_TS_SSD_OUT_NS; the TSd row of that
campaign gets them appended on the node (not a file placeholder: the values exist only after Task 13). TSc (delivery
cldemote) is a deferred ablation arm (see docs/superpowers/iau2/ts/deferred.md).
