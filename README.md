# IAU: I/O Assistant Uncore

The I/O Assistant Uncore (IAU) is a hardware block that sits beside the CPU cores and does the per-I/O NVMe work that the SPDK driver otherwise does on a host core. The application core writes a compact descriptor of each I/O to a ring in memory and reads back a completion record. The IAU builds the submission queue entry, lets the SSD fetch it, takes the completion queue entry and writes the record.

This repository holds the RTL of the IAU, its host driver and software model inside an SPDK fork, the testbed that measures it against native SPDK, the measured data and the figures of the paper.

```
rtl/iau/             IAU tile RTL (Verilog) with its verification, synthesis and place-and-route flows
spdk/                SPDK fork: host driver, C model of the IAU, timing stand-in, emulated SSD, perf application
scripts/image/       build of the SPDK fork in a container
scripts/realcore/    testbed harness (targets, points, campaigns, checks, stage profiles)
scripts/plot/        scripts that draw the figures
tests/realcore/      unit tests of the harness, the C model and the host-to-IAU contract
docker/realcore/     build and unit-test container files
artifacts/bigann/    BigANN / DiskANN read trace replayed by the harness
results/             evaluation data (see results/README.md)
figures/             figures
```

## Quick start

Three examples, from the cheapest to the most expensive. Every command runs from the repository root, and none needs root.

| Example | What it does | Needs | Time on our server |
|---|---|---|---|
| 1 | reads the paper's numbers from the stored data | Python 3 | under 1 min |
| 2 | runs the testbed: native SPDK against the IAU on one core | Linux on x86-64, 8 CPUs on one socket, Docker, git, network | 3 min to build, 3 min to run |
| 3 | runs the RTL testbenches | Verilator, `7z`, `curl`, network | 5 min |

### 1. Read the paper's numbers from the stored data

The measured runs are in `results/`. This compares the IAU (arm `TSd`) with native SPDK (arm `S0nd`) on one core that replays the BigANN trace to four emulated SSDs:

```bash
python3 scripts/realcore/inv/analyze.py compare results/realcore/fxd_stage --base S0nd --test TSd
```

```
base,test,cell,n_base,n_test,base_ns,test_ns,delta_ns,spread_ns,real,gain_pct,delta_cyc
S0nd,TSd,nzq4d128,5,5,121.6129,62.2603,-59.3525,0.4957,True,95.3296,-121.96
S0nd,TSd,nzq4d32,5,5,118.5544,84.7047,-33.8497,4.3254,True,39.9621,-69.21
S0nd,TSd,nzq4d64,5,5,112.5314,63.0072,-49.5242,0.4236,True,78.6009,-101.92
...
```

The cell `nzq4d128` is four SSDs at a queue depth of 128 per SSD. `base_ns` and `test_ns` are the core time per I/O (median of 5 runs) and `gain_pct` is the IOPS gain. The +95.3 % at depth 128 is the 1.95x of the paper, and depths 32 and 64 give 1.40x and 1.79x.

The hardware numbers are stored the same way:

```bash
bash rtl/iau/run_regress.sh --repro all --from-results | grep -E ' (cp1_miops_300|area_tile_mm2|mem_sram_MB|pwr_total_w) '
```

```
REPRO cp1_miops_300 150.0 MIOPS source=results/iau_rtl/sim/perf/cp1/cp1_read_f300_d0_k16_h128.log
REPRO pwr_total_w 0.1835 W source=results/iau_rtl/syn/must_3333/power_tt.log,results/iau_rtl/syn/must_3333/area.rpt
REPRO area_tile_mm2 0.3312 mm2 source=results/iau_rtl/syn/must_3333/area.rpt
REPRO mem_sram_MB 0.7270 MB source=results/iau_rtl/syn/must_3333/area.rpt
```

`python3 scripts/plot/plot_eval.py` redraws the evaluation figures from the same data (needs matplotlib).

### 2. Run the testbed: native SPDK against the IAU

The testbed runs on one machine. `spdk_nvme_perf` runs on an application core with either the native SPDK driver or the IAU driver, and `nvmf_tgt` emulates the SSDs and the IAU on other cores of the same socket. The quick start uses CPU 0 for the application, CPUs 2-5 for the SSDs and CPUs 6-7 for the IAU.

Build both sides. The IAU side is this tree. The native side is upstream SPDK at commit 08e30b18 with two changes: our `perf.c` (trace replay) and the doorbell charge (`s0_dbcost.patch`).

```bash
# IAU side: the emulated SSDs and the IAU (nvmf_tgt), and spdk_nvme_perf with the IAU driver
scripts/image/build_spdk_host.sh --variant lean

# native SPDK side
git clone https://github.com/spdk/spdk.git .build/spdk-upstream
git -C .build/spdk-upstream checkout 08e30b18
git -C .build/spdk-upstream submodule update --init
S0_PERF_C=scripts/realcore/next/node/perf_p14.c S0_PATCHES=s0_dbcost scripts/realcore/next/make_s0_tree.sh
scripts/image/build_spdk_host.sh --variant upstream-harness-p14 --src .build/spdk-upstream-harness
```

Run both arms at queue depths 32, 64 and 128 (six points of 25 s each) and compare them:

```bash
python3 scripts/realcore/inv/gen_inv_points.py --repeats 1 --prefix quickstart \
    --arms scripts/realcore/next/arms/quickstart_arms.csv \
    --cells scripts/realcore/next/cells/quickstart_cells.csv > .build/quickstart_points.csv
scripts/realcore/campaign.sh .build/quickstart_points.csv quickstart      # writes results/realcore/quickstart/
python3 scripts/realcore/inv/check_l.py results/realcore/quickstart       # CHECK_L ok=6 fail=0
python3 scripts/realcore/inv/analyze.py compare results/realcore/quickstart --base S0nt --test TSs
```

On our build server (Xeon Gold 6134, 3.2 GHz, clock not pinned) the last command prints:

```
base,test,cell,n_base,n_test,base_ns,test_ns,delta_ns,spread_ns,real,gain_pct,delta_cyc
S0nt,TSs,nzq4d128,1,1,108.9544,53.7887,-55.1657,0.0,True,102.56,
S0nt,TSs,nzq4d32,1,1,101.8128,63.9174,-37.8954,0.0,True,59.2881,
S0nt,TSs,nzq4d64,1,1,104.855,54.3781,-50.4769,0.0,True,92.8259,
```

That is 1.59x, 1.93x and 2.03x the IOPS of native SPDK at depths 32, 64 and 128, where the paper's node gives 1.40x, 1.79x and 1.95x. With one repeat the columns `spread_ns` and `real` say nothing. `results/realcore/quickstart/ledger.csv` has the IOPS and latency of every point.

The quick start arms are not the paper's arms. In the paper's runs (`S0nd`, `TSd`) an Intel DSA device is the DMA engine that writes native SPDK's completions and the IAU's records, on a node with every core pinned at 2.1 GHz and with hugepages. That setup needs root (`scripts/realcore/next/node/`). In the quick start (`S0nt`, `TSs`) the emulating thread writes them with plain stores and the memory is regular memory. The drivers on the application core are the same. For a result you want to quote, use `--repeats 5` and a fixed clock.

The campaign stops its target after every point. If you interrupt it, run `scripts/realcore/stop_target.sh`.

### 3. Run the RTL testbenches

```bash
bash rtl/iau/syn/fetch_asap7.sh                                # ASAP7 cells and SRAM bank models, once, into .build/asap7
taskset -c 8-15 bash rtl/iau/run_unit.sh fifo --seeds 1        # the testbench of one block
taskset -c 8-15 bash rtl/iau/run_regress.sh --repro perf_cp1   # the whole tile: throughput bench at 300, 500 and 1,000 MHz
```

The unit testbench ends with `TB PASS iau2_fifo seed=1 checks=205079`. The bench builds the tile with Verilator, runs it, and compares every number with the stored one:

```
REPRO cp1_cpio_300 2.000 cycles/IO source=results/iau_rtl/repro/perf/cp1/cp1_read_f300_d0_k16_h128.log
REPRO_CMP cp1_cpio_300 stored=2.000 same
...
REPRO cp1_miops_300 150.0 MIOPS source=results/iau_rtl/repro/perf/cp1/cp1_read_f300_d0_k16_h128.log
REPRO_CMP cp1_miops_300 stored=150.0 same
...
REPRO DONE ids=14 failed=0 diff=0
```

One I/O every 2 cycles at 300 MHz is the 150 million IOPS of the paper. `bash rtl/iau/run_regress.sh --repro list` shows every stored result with the command that reruns it. `taskset -c 8-15 bash rtl/iau/run_regress.sh --quick` runs lint, all unit testbenches, the directed scenarios, random runs and the replay against the C model.

### CPU sets

The scripts default to the CPU split of our server: measurements on CPUs 0-7, builds and RTL jobs on CPUs 8-15. On another machine, change three things:

- `RC_BUILD_CPUS=0-7 scripts/image/build_spdk_host.sh ...` sets the CPUs of the build container (default `8-15,24-31`).
- `IAU_RTL_CPUS=0-7 taskset -c 0-7 bash rtl/iau/run_unit.sh ...` sets the CPU set the RTL runners accept (default `8-15`). They refuse to start under any other affinity or while a campaign runs, so that they never disturb a measurement.
- The cells file names the CPUs of a measurement in its columns `app_cpus`, `dev_cpus` and `engine_cpus`. Keep them on one socket and off the build CPUs.

## Paper results and their data

| In the paper | Data | Command |
|---|---|---|
| cycles per I/O by driver stage (`figures/cycle_breakdown.*`) | `results/realcore/fxd_stage_groups.csv`, made from `fxd_stage` | `python3 scripts/plot/plot_cycle_breakdown.py` |
| IOPS per core against queue depth, 1.40x to 1.95x (`figures/eval_depth.*`) | `results/realcore/fxd_stage/ledger.csv` | `python3 scripts/plot/plot_eval.py` |
| speedup per workload (`figures/eval_speedup.*`) | `results/realcore/fx_table.csv` (`fx_wr`), `fxd_stage` | `python3 scripts/plot/plot_eval.py` |
| one to eight application cores (`figures/eval_scaling.*`) | `results/realcore/fx_scaling.csv` | `python3 scripts/plot/plot_eval.py` |
| 150 million IOPS at 300 MHz | `results/iau_rtl/sim/perf/cp1/` | `run_regress.sh --repro perf_cp1` |
| 0.33 mm², 0.727 MB of SRAM and 0.18 W at 300 MHz on ASAP7 | `results/iau_rtl/syn/must_3333/` | `run_regress.sh --repro all --from-results` |

`results/README.md` describes every data folder.

## Names used in the code

The source uses the identifier `iau2` for this design (files `iau2_*.v`, `nvme_iau2.c`, `vfio_user_iau2*.c`, knobs `IAU2_*`, harness mode 7). In the data, the arm `TSd` is the IAU and the arm `S0nd` is native SPDK. The quick start arms `TSs` and `S0nt` are the same two drivers without the DMA engine.

## RTL

`rtl/iau/src/` holds the tile: `iau2_tile.v` is the top, with the register block (`regs`), the I/O entry store (`store`, `slots`), the queue pair table (`qtable`), the doorbell unit (`doorbell`), the descriptor fetch and intake (`fetch`, `intake`), the SQE builder (`responder`), the completion unit (`cpl`), the record writer (`recw`) and the control path (`ctl`). The tile has two parameter sets, `must` and `goal`. The paper's hardware numbers are the `must` build at a 3,333 ps clock.

| Folder | Content |
|---|---|
| `sva/`, `tb/`, `sim/` | assertions, unit testbenches, C++ tile testbench (directed scenarios, random runs, performance bench) |
| `replay/`, `exh/`, `mut/`, `cov/`, `lint/` | replay against the C model, exhaustive search on a small build, mutants, coverage, lint waivers |
| `syn/` | Yosys synthesis, OpenSTA timing and power, gate-level replay, memory plan |
| `pnr/` | OpenROAD place and route of the tile |
| `layout/` | field layout shared by the RTL and the C headers |

Tools used: Verilator 5.041, Yosys 0.64, Icarus Verilog 11.0, OpenSTA 3.1.0, and the ASAP7 7 nm kits, which `rtl/iau/syn/fetch_asap7.sh` downloads at pinned commits into `.build/asap7` (it needs `curl` and `7z`). The tools are taken from `PATH`, except OpenSTA, whose binary is given by the variable `STA`.

```bash
bash rtl/iau/syn/fetch_asap7.sh                         # ASAP7 standard cells and SRAM banks
bash rtl/iau/run_lint.sh all --build must               # lint of every module
bash rtl/iau/run_unit.sh all                            # unit testbenches
bash rtl/iau/run_regress.sh --quick                     # lint, units, scenarios, random runs, replay
bash rtl/iau/run_regress.sh --repro all --from-results  # every stored RTL result, read from results/iau_rtl
bash rtl/iau/run_regress.sh --repro list                # the result ids and the command that reruns each
```

The lint, unit and regression runners need the CPU pinning described under "CPU sets". `--repro list` and `--from-results` do not.

## Software

The SPDK fork runs both sides on one machine without root. `nvmf_tgt` serves emulated NVMe SSDs over vfio-user and runs the IAU model on its own cores. `spdk_nvme_perf` runs on the application cores, either on the native SPDK path or on the IAU host driver. Host and target share the queues, the doorbell page and the IAU's rings through mapped memory, so the native arm runs SPDK's own PCIe driver code.

| File | Content |
|---|---|
| `spdk/include/spdk_internal/iau2_abi.h` | host-to-IAU contract: descriptor, record, registration block |
| `spdk/lib/nvme/nvme_iau2.{c,h}` | host driver |
| `spdk/lib/nvmf/vfio_user_iau2_core.{c,h}` | C model of the IAU |
| `spdk/lib/nvmf/vfio_user_iau2.{c,h}` | model threads, ring mapping, instances |
| `spdk/lib/nvmf/vfio_user_iau2_ts*.{c,h}` | timing stand-in: the IAU's work replaced by its latency |
| `spdk/lib/nvmf/vfio_user_fastpath.{c,h}` | emulated SSD timing |
| `spdk/app/spdk_nvme_perf/perf.c` | load generator and trace replay |

Build (Docker, Ubuntu 22.04 container, output in `.build/spdk-host-<variant>/src/spdk/build/bin/`):

```bash
scripts/image/build_spdk_host.sh --variant lean
```

Tests:

```bash
python3 -m unittest discover -s tests/realcore -p 'test_*.py'
bash tests/realcore/run_c_tests.sh iau2abi iau2core iau2fq4 iau2glue iau2drive iau2ts
```

The `qcfg` and layout entries of `run_c_tests.sh` need a configured and built SPDK tree.

## Measurements

A point is one arm on one cell. Arms are in `scripts/realcore/next/arms/`, cells in `scripts/realcore/next/cells/`.

```bash
python3 scripts/realcore/inv/gen_inv_points.py --arms ARMS.csv --cells CELLS.csv --repeats 5 --prefix TAG > points.csv
scripts/realcore/campaign.sh points.csv CAMPAIGN        # writes results/realcore/CAMPAIGN/
python3 scripts/realcore/inv/check_l.py results/realcore/CAMPAIGN --expect-md
python3 scripts/realcore/inv/analyze.py compare results/realcore/CAMPAIGN --base BASE_ARM --test TEST_ARM
scripts/realcore/stop_target.sh
```

An arm row gives the build of `spdk_nvme_perf` (`variant`), the build of `nvmf_tgt` (`tgt_variant`), the driver (`mode`: 0 is the native SPDK path, 7 is the IAU driver), the knobs (`env`) and the trace (empty replays the BigANN trace, `none` uses the workload of the cell). A cell row gives the CPUs, the number of SSDs (`controllers`), the queue depth per SSD (`qd`), the workload and the SSD model. `gen_inv_points.py` rotates the arm order from repeat to repeat. `check_l.py` checks in the logs of every point that its knobs took effect.

| Knob | Meaning |
|---|---|
| `SPDK_DB_COST_NS=130`, `SPDK_DB_COST_IAU_NS=130` | core time charged for every doorbell write of the native driver and of the IAU driver |
| `IAU2_TS=1` | the IAU runs as the timing stand-in. Without it, mode 7 runs the C model |
| `IAU2_TS_DELIVERY`, `IAU_CQ_DMA` | how the IAU's records and native SPDK's completions are written: `dsa` is an Intel DSA device as the DMA engine. `IAU2_TS_DELIVERY=store`, or no `IAU_CQ_DMA`, is plain stores of the emulating thread |
| `IAU_DEV_MODEL=ctrlr`, `IAU_DEV_CHANNELS=64` | SSD model: every controller is one SSD with 64 channels, up to 16 million IOPS |

`ledger.csv` of a campaign has one row per point: `iops`, `busy_max` (the busiest emulating thread, as a fraction of its time), `p50_us` and `p99_us` (latency), `mmio_per_io` (doorbell writes per I/O), and `cycles_per_io` and `ghz` of the application core. The last two are filled when the campaign runs with `RC_CAMPAIGN_PERF_STAT=2`, which needs `perf`.

`scripts/realcore/next/node/` holds the node setup used for the paper's data: packages, builds, clock pinning and DSA setup (`cl_node.sh`, `cl_dsa.sh`). Its patches rebuild the measured binaries from this tree:

- `nx-t1d.patch` turns `spdk/` into the exact source of the IAU binaries behind `results/realcore/` (source digest in `nx-t1d.digest`, computed by `cl_srcsum.sh`). The tree here is 3 files newer.
- `nx-p14a.patch` gives the harness files of the native SPDK baseline. Its `perf.c` is also stored as `perf_p14.c`, which `make_s0_tree.sh` puts on upstream SPDK 08e30b18. The result is the source of the measured baseline (digest `upstream-harness-p14.digest`).

`cl_node.sh` expects the clone at the path of the measured runs (its variable `NR`). `scripts/realcore/next/stage_cycles.py` turns profiled runs into cycles per I/O by stage.

## Figures

```bash
python3 scripts/plot/plot_cycle_breakdown.py   # figures/cycle_breakdown.*
python3 scripts/plot/plot_eval.py              # figures/eval_depth.*, eval_speedup.*, eval_scaling.*
python3 scripts/plot/make_iau_symbol.py        # figures/iau_symbol.*
python3 scripts/plot/make_iau_pictures.py      # figures/iau_pic_*.*
python3 scripts/plot/plot_iau_overview.py      # figures/iau_overview.*, iau_flow.*
python3 scripts/plot/plot_iau_internals.py     # figures/iau_internals.*
```

The first two need matplotlib and read `results/realcore/`. The others need `rsvg-convert`.

## License

Apache License 2.0 (`LICENSE`). `spdk/` is a fork of SPDK and keeps its own license files.
