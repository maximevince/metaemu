# Ghidra module for the Imagination META HTP

Disassembler and decompiler support for the CPU of the FS2340, plus a script
that builds a Ghidra program from the decoded firmware. Written for Ghidra 12.2.

## Install

The module lives in `ghidra/META`. Link or copy it into the user's extension
directory; the Ghidra installation is not touched:

    mkdir -p ~/.config/ghidra/ghidra_12.2_DEV/Extensions
    ln -s "$PWD/ghidra/META" ~/.config/ghidra/ghidra_12.2_DEV/Extensions/META

The directory name is `ghidra_VERSION_RELEASE` from Help > About. Restart Ghidra.
It compiles `meta.slaspec` when the language is first used, so the module
directory must be writable. To compile by hand:

    /opt/ghidra/support/sleigh ghidra/META/data/languages/meta.slaspec

To leave the normal settings alone, set `XDG_CONFIG_HOME` to another directory
for both the link and the Ghidra command.

## Import the firmware

    cargo build --release -p metaemu-cli
    target/release/metaemu-cli export-ghidra --extracted EXTRACTED --out EXPORT
    mkdir -p PROJECT_DIR
    /opt/ghidra/support/analyzeHeadless PROJECT_DIR fs2340 \
        -import EXPORT/fs2340.map -loader BinaryLoader -processor META:LE:32:HTP \
        -preScript ImportFs2340.java EXPORT

`EXTRACTED` is the directory that `run-fs2340` takes. The imported file only
serves to create a program; the script replaces its memory. Import and analysis
take about a minute and a half.

In the GUI, open a project, start the CodeBrowser without a program, and run
`ImportFs2340.java` from the Script Manager (category META). It asks for the
export directory and creates `/fs2340`. Then run the auto-analysis.

## Address spaces

META reads data at storage addresses. It fetches MiniM code at execution
addresses, where the PC advances 4 per 16-bit halfword. Both ranges overlap: for
example 0xb3040000 is T0 data and also the execution address of MiniM code that
is stored at 0xb3020000. The language therefore has two spaces:

- `code` holds instructions at the addresses the PC takes. Each 4-byte slot of a
  MiniM block holds the 32-bit META word for the instruction that starts at that
  halfword. The context bit `wide` marks instructions that take two halfwords,
  so 8 bytes of PC space. Blocks with plain META code are stored unchanged. No
  two addresses in this space mean different things.
- `ram` holds the bytes as loads and stores see them, at the uncached addresses
  (bit 31 set) that the firmware uses. The cached addresses without bit 31 are
  byte-mapped blocks of the same memory.

The load overlays OLY1 to OLY6 share one address range and are Ghidra overlay
blocks (`OLY5_code`, `OLY5_data`, ...). References from overlay code into its own
data point at the resident `ram` block.

The decompiler treats every constant pointer as a `ram` address. For function
pointers that the import script recognises it puts a label `fn_ADDRESS` in `ram`
at the same number, so the output shows `&fn_b20e0300`. The function itself is
at `code:b20e0300`, and the instruction that builds the pointer has a reference
to it.

## Conventions

- Registers have their binutils names. Arguments: D1Ar1, D0Ar2, D1Ar3, D0Ar4,
  D1Ar5, D0Ar6, then the stack below A0StP. Result: D0Re0, with D1Re0 for 64 bits.
- The stack grows up.
- D0.16 to D1.31 and A0.8 to A1.15 are shared by the hardware threads and show up
  as global variables. So do control, trigger and trace registers.
- The import sets A1GbP to 0xb302f688 for T0 code and 0xb25d7fb8 for T1 code.
  Library code in `lib0` runs on both threads and keeps `unaff_A1GbP`.
- `MOVT reg,#hi` followed by `JUMP` or `CALL reg,#lo` shows the full target.
- The import turns off the analyzer "Non-Returning Functions - Discovered". It
  clears code it takes for unreachable, together with the `wide` marks.

## Limits

- DSP and FPU instructions decode with the right length but appear as opaque
  `dsp()` and `fpu()` operations. Their register effects are not modelled.
- The read pipeline (RD, RA) appears as `rd_push`, `rd_pop` and `rd_issue`.
- Hardware loops (TXL1START and the like) are not turned into control flow.
- Reads of TXSTATUS do not include the condition flags.
- `UNKNOWN` marks a MiniM instruction that the emulator's decoder does not know.
- Some branch tables whose bounds check is not next to the jump stay unresolved.

## Check

    ghidra/tools/check.sh EXPORT WORK_DIR [STATE_TRACE]

compares every instruction of the listing with the binutils disassembler in
`xtask/`. With a state trace it also runs the p-code of each traced instruction
and compares registers, flags, next PC and memory accesses with the emulator.
To record a trace, apply `ghidra/tools/state-trace.patch` to a scratch copy of
the source tree, build it, and run `run-fs2340` with `ST=trace.txt`.

`tools/scripts/CheckDecompiler.java` decompiles every function of an analysed
program and lists the ones with warnings.

`tools/scripts/DecompileMore.java` creates functions at listed entry points and
decompiles one address space. The dump misses functions that are only reached
through pointers, which is most of the DAB overlay (`OLY5_code`).

`META/data/languages/meta_reglists.sinc` is generated by `tools/gen_reglists.py`.

## Shared, annotated project

`tools/project.sh` keeps one analysed project that several people or agents can
use at once, outside any worktree (`$FS2340_GHIDRA`, default
`WORKSPACE/work/ghidra`). Names, comments and prototypes live as text in
`annotations/*.tsv`, applied by `tools/scripts/ApplyAnnotations.java`, so the
analysis is rebuildable and reviewable in git.

    tools/project.sh build    # import + analyse + apply annotations (~1 min)
    tools/project.sh apply    # re-apply annotations/*.tsv to the project
    tools/project.sh dump     # text dump: work/ghidra/text/{listing.txt,decompiled.c}
    tools/project.sh query OUT  dec ADDR... , xref ADDR... , callers ADDR [N] , \
                                calls ADDR , const VALUE... , str REGEX , name REGEX
    tools/project.sh run SCRIPT ARG...   # any GhidraScript on a private copy
    tools/project.sh path     # the .gpr to open in the GUI

`apply` takes a lock; `query`, `run` and `dump` work on a throwaway copy so any
number run together. A copy of the language module is kept per module version,
so a worktree with a different module does not disturb the shared project.
Nothing is written to the user's own Ghidra settings.

`annotations/*.tsv` lines are `KIND<TAB>ADDRESS<TAB>NAME<TAB>TEXT`:
`func` (name + comment a function), `proto` (a C prototype; NAME is `-`),
`label` (name + comment any address), `note` (a pre-comment on one
instruction). Code addresses are execution PCs; data addresses have bit 31 set.
`OLY5_code:` in front of an address names an overlay block.

### Reset, recovery and in-application DFU

`annotations/dfu-recovery.tsv` traces how the firmware reaches USB-DFU recovery.
Short version for V4.5.13 customisation 0082:

- The persistent status register is `0x0201503c` (word 7 of the block at
  `0x02015020`). The primary boot loader enters the secondary USB-DFU loader
  when bit `0x10` is set there at reset.
- `enter_dfu_recovery` (`b2007cf4`) sets exactly that bit and resets. It is
  **present but unreferenced** — no caller or pointer to it exists in the image,
  so no running-application action invokes it.
- The reachable reboots funnel a *mask* through `app_cmd_dispatch(0xd, mask)`
  -> UI event `0x100d` -> `0x105` -> `boot_status_or7(mask)` -> reset. The masks
  actually used are `0x0f` (`swreboot`), `0x40` (`factoryreset`) and `0x20`
  (network update, `sys.isu.control`). None sets the DFU bit `0x10`. This is read
  from the code; it was not run to completion in the emulator.

No path from the application to DFU was found. The published power-on key
combination (Standby/Mode + Alarm) was confirmed on a Majority Touro, not on
the CR-ST100S. The meaning of the bit also comes from that radio's boot loader;
the Kenwood's own is not in the update file. Seen in the emulator:
entering `enter_dfu_recovery` makes `[0x0201503c]=0x10` and reaches the reset
path; `monitor mmio-read 0201503c` confirms the value.
