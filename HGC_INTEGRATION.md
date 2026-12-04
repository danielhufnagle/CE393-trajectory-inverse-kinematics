# HGC (Humanoid Gait Controller) top level: ZGS scheduler + APB bridge + IK

This adds Michael's part of the HGC (Humanoid Gait Controller) SoC next to Daniel's IK:

- the ZMP gait scheduler (ZGS);
- the APB bridge;
- the top level `hgc_top`.

`hgc_top` instantiates `ik_top` from `src/rtl/` unmodified. Integration was tested against this repo at commit `9c33187`.

## Files

| Path | Contents |
|---|---|
| `src/rtl/zgs_*.sv` | ZGS scheduler (9 files) |
| `src/rtl/hgc_apb_bridge.sv` | APB3 decode, IK register port, ARM bit |
| `src/rtl/hgc_top.sv` | Top level: bridge + `zgs_top` + `ik_top`, IRQ OR |
| `src/rtl/hgc.f` | Full design file list, ZGS + IK + top, paths from repo root |
| `src/tb/` | `tb_hgc_block.sv`, `tb_hgc_integration.sv`, `hgc_common.svh`, `hgc_block.f`, `run_hgc.sh` |
| `src/tb/hgc/single/` | Test data for the integration test |

## `hgc_top` ports

One clock (`PCLK`) and one active-low reset (`PRESETn`): asynchronous assert, synchronous release.

| Port | Dir | Width | Meaning |
|---|---|---:|---|
| `PSEL PENABLE PWRITE PADDR PWDATA` | in | 1/1/1/13/32 | APB3 slave, byte address |
| `PRDATA PREADY PSLVERR` | out | 32/1/1 | `PREADY` is always 1 |
| `irq_zgs irq_ik irq` | out | 1 | `irq = irq_zgs \| irq_ik` |
| `step_valid step_ready step_len step_last` | in/out/in/in | 1/1/16/1 | Optional external footstep planner. Tie `step_valid=0` if unused; steps can also be pushed over APB. |
| `joint_valid joint_ready joint_q` | out/in/out | 1/1/192 | `ik_top` `q_valid` / `q_ready` / `joint_q`, passed straight through |

The ZGS→IK trajectory stream (`traj_data`, `traj_user`, `traj_valid`, `traj_ready`, `traj_stale`) is internal to `hgc_top`.

## Address map

| Range | Target |
|---|---|
| `0x0000–0x0FFF` | ZGS registers |
| `0x1000–0x1FFF` | IK page. Native IK offset = `PADDR[7:0]`, e.g. `0x1014` = MADDR, `0x1018` = MDATA. |
| `0x10B4` | **ARM** (bit 0, RW, reset 0). Implemented in the bridge, not in `ik_top`. |

The bridge decodes every address in full before driving the IK port. Only aligned words that `ik_regs` maps (plus ARM) are accepted. Anything else gets `PSLVERR` and no strobe:

- unaligned addresses;
- addresses with `PADDR[11:8] != 0` on the IK page;
- holes in the map;
- writes to read-only registers.

The bridge also:

- generates `wr_en` only on a completed, error-free APB write, and never while `PRESETn` is low;
- returns `ik_top`'s `rdata` only on a successful read of the IK page, and drives `PRDATA = 0` at all other times.

Main ZGS registers:

| Address | Register |
|---|---|
| `0x0000` | ID, reads `5A475332` |
| `0x0004` | CTRL (WO). Bit 0 START, 1 STOP, 2 ABORT, 3 COMMIT, 4 FIFO_FLUSH. |
| `0x0008` | STATUS |
| `0x000C`, `0x0010` | IRQ_STATUS (W1C), IRQ_ENABLE |
| `0x0018` | STEP_PUSH: `{LAST, LEN[15:0]}` |
| `0x0040–0x0080` | Shadow configuration bank, 17 words. Installed with COMMIT. |
| `0x00C0–0x0100` | Active bank, read only |

## ARM and boot order

**START (`0x0004` bit 0) is rejected with `PSLVERR` while ARM = 0.** This stops the scheduler from sending trajectories into an IK that has not been programmed yet. Clearing ARM only blocks future STARTs: it does not stop a run in progress.

Boot order after reset:

1. Set MADDR = 0. Write the 1452 MDATA words in this order: weights L1/L2/L3, then biases, then shifts. Check that FLAGS shows no MEM_ERR.
2. Write GEOM, JLIM, DQ_MAX and DEADLINE.
3. Write the 17 ZGS shadow words, then COMMIT (CTRL = 8).
4. Write ARM = 1 as the last configuration write.
5. START (CTRL = 1).

`src/tb/hgc/single/setup.hex` is exactly this write sequence, for the ASTI profile. Each line is `address data`.

## Running the tests

Requires Xcelium (`xrun`); tested with 21.09. You can run the script from any directory:

```bash
bash src/tb/run_hgc.sh            # all three tests
bash src/tb/run_hgc.sh block      # B-01, B-02 (IK stub, none of Daniel's RTL)
bash src/tb/run_hgc.sh integration # I-03 (real ik_top)
```

Expected output, a few seconds in total:

```
SV B-01 PASS
SV B-02 PASS
SV I-03 PASS
```

Logs, traces and the Xcelium library go to `src/tb/build/`, which `src/tb/.gitignore` ignores.
The same tests also run in Icarus Verilog 13 (about 1 minute in total, most of it I-03):

```bash
SIM=icarus bash src/tb/run_hgc.sh
```

The testbenches avoid the SystemVerilog that Icarus lacks or gets wrong. Keep that in mind when you edit them:

- no `inside`: use `==` / range compares;
- no `case` on strings;
- no `string.getc()`: use `s[i]`;
- no `$isunknown(...)` as a task argument: use `(^(x)) !== 1'bx`;
- no `$fscanf` into a variable local to an automatic task: declare the target at module scope.

Logs, traces and the simulator libraries go to `src/tb/build/<sim>/`, which `src/tb/.gitignore` ignores.

| Test | What it checks |
|---|---|
| B-01 | Full 8 KB APB address sweep: decode, errors, IK write strobes, ARM blocking START. Uses a stub `ik_top`. |
| B-02 | ZGS COMMIT checks, step FIFO, planner backpressure on FLUSH, live configuration change |
| I-03 | Real `ik_top`. Rejects early START, loads `setup.hex`, runs one walk, compares all 601 `joint_q` words bit-exact with `joints.txt`, then drains. |

## About the golden data

Michael's Python reference model generated `setup.hex` and `joints.txt` from this repo at `9c33187`. The model used the `src/sw/nn_ik_*.hex` weights and the ASTI geometry.

**If you change the weights, GEOM/JLIM values or the IK arithmetic, I-03 will fail on the joint comparison even if nothing is wrong.** Ask Michael to regenerate both files for the new version.

B-01 and B-02 do not use the IK and are unaffected.

## Last result

On 2026-12-03 these files were added on top of `9c33187` and run with Xcelium 21.09: B-01, B-02 and I-03 passed. The only compiler messages were the standard DSEMEL / DSEM2009 notes.

## Synthesis

`src/syn/genus_synth.tcl` synthesizes `hgc_top` from `src/rtl/hgc.f`. `src/syn/constraints.sdc` sets 1 MHz on `PCLK`, with 30% of the cycle allowed for I/O.

1. Set `LIB_DIR` and `LIB_FILES` in the script.
2. Run it from `src/syn`:

   ```bash
   genus -files genus_synth.tcl -log genus.log
   ```

Reports go to `src/syn/reports/`. The netlist, SDC, SDF and Innovus database go to `src/syn/outputs/`. Both folders are ignored by git.

Expected size, from a technology-independent Yosys run: about 70k generic cells and 17k flip-flops. Half the area is the IK network memories (13k flip-flops without reset).

Timing at 1 MHz has a very large margin.

Before tape-out:

- **Reset synchronizer.** `hgc_top` sends `PRESETn` straight to the flip-flops, so the release of reset must already be synchronous to `PCLK`. Otherwise, add a two-flop synchronizer.
- **Pins.** The 300 port bits are fine for a block with edge pins, but too many for a pad ring.
