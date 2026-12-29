# GDB stub

The emulator can wait for a debugger that speaks the GDB remote serial
protocol. `tools/mgdb.py` is the client written for it; stock GDB works with
restrictions (see below) because it does not know the META architecture.

## Quick start

```sh
P=/path/to/kenwood_st100s
target/release/metaemu-cli run-fs2340 --extracted $P/work/fs2340-0082 \
  --update-image $P/ir-mmi-FS2340-0000-0082_V4.5.13.707296-1A37.isu.bin \
  --thread 2 --gdb 1234

# in another terminal: interactive ...
tools/mgdb.py :1234
# ... or one command per argument
tools/mgdb.py :1234 'break 80912c64' continue 'regs D1.3 D0.3' bt
```

| Option | Meaning |
|---|---|
| `--gdb [ADDR:]PORT` | Listen. A bare port (or `:PORT`) is bound to 127.0.0.1. Port 0 picks a free one; the address is printed. |
| `--gdb-start halt` | Default: halt before the first instruction. |
| `--gdb-start run` | Run at once; connecting halts the machine. |
| `--gdb-start 1300000000` | Run to this instruction count, halt there and wait. Connecting earlier halts earlier. |
| `--gdb-arch meta\|i386` | Force a register description (see "Stock GDB"). |

The options exist on `run-fs2340`, `run-ram`, `run-flash`, `run-flash-rom` and
`isu`. `-b` breakpoints also stop into the debugger. The protocol has no
authentication and `monitor screenshot` writes files, so think twice before
binding to anything but the loopback address.

## Behaviour

- **Threads.** The META hardware threads T0..T3 are GDB threads 1..4. Only
  started threads are listed. Stops are all-stop. `vCont` can step one thread
  while the others run (`s:1;c`) or are held (`s:1`).
- **Time.** The emulated time stands still while the machine is halted. A
  breakpoint, watchpoint or step of the scheduled thread leaves the executed
  instruction stream unchanged. Holding a thread, or stepping one that is not
  scheduled, changes the interleaving.
- **Faults** (undecodable instruction, unmapped access) halt the machine with
  SIGILL or SIGSEGV instead of ending the run. The PC is that of the faulting
  instruction. Without a client the emulator waits for one.
- **Leaving.** `detach` (`D`) removes all breakpoints and lets the machine run;
  a client can connect again later. Closing the connection without a detach
  keeps the machine as it is, breakpoints included. `kill` (`k`) ends the run in
  the normal way, so `--panel-ppm` is still written.
- **Breakpoints** match on the execution PC, before the instruction. Software
  and hardware breakpoints are the same thing; no code is patched.
- **Watchpoints** stop after the access. `monitor why` gives the instruction,
  the old and the new value. Aliases of the same memory match.
  Only accesses by the CPU count: DMA and other bus masters are not seen. On
  FS2026 some ROM and library routines are replaced by native code: there reads
  are never seen, and for `memmove` (slot 0x0a4) neither are writes.
- **Blocking reads.** A thread waiting for a trigger (`MOV Dx,TXSTAT`) executes
  the same instruction again and again. A step returns with the same PC. A
  breakpoint there is reported once per arrival.
- **JIT (FS2026).** With breakpoints only, native code stays in use and is
  recompiled around them. Watchpoints, steps, held threads and the last 65,536
  instructions before an `until` target use the interpreter. The JIT polls
  interrupts less often, so timing then differs slightly from a free run.
- **JIT (FS2340).** Free runs use native code with exactly the timing of the
  interpreter. Under the debugger everything is interpreted (about 23 million
  instructions per second), with the same result.
- Breakpoints do not stop inside a handler the emulator itself calls to deliver
  an inter-thread message (FS2026 only).

## Addresses

Compact (MiniM) code has two addresses. The **execution PC** advances 4 per
16-bit halfword; it is what `PC`, `D1RtP` and breakpoints use. The halfwords are
**stored** at half the offset within the window:

| | |
|---|---|
| PC `80912c64` | stored at `80889632` |
| PC `b1932e40` | stored at `b1899720`, the same memory as `31899720` |

`m`, `M` and `X` (and `mem`, `x`, `poke`) access what a **data load** at that
address accesses. Reading at an execution PC of compact code therefore gives
unrelated bytes or an error. Use `monitor code <pc>` for the storage address and
`monitor dis <pc> [n]` for the instructions, expanded to 32 bits. The operands
printed by `dis` come from the emulator's simple formatter and are wrong for
several instruction forms; the word and the mnemonic are what is executed.

Peripheral registers and unmapped addresses are refused (`E0e`), because a read
can change a peripheral. `monitor mmio-read` and `monitor mmio-write` do a real
access when that is wanted. A read that starts in memory and runs off its end
returns the readable part.

## Registers

`D0.0`-`D0.31`, `D1.0`-`D1.31`, `A0.0`-`A0.15`, `A1.0`-`A1.15`, `PC`, `PCX`, the
control registers (`TXENABLE`, `TXMODE`, `TXSTATUS`, ...) and the trigger
registers (`TXSTAT`, `TXMASK`, `TXSTATI`, `TXMASKI`, `TXPOLL`, `TXGPIOI`,
`TXPOLLI`, `TXGPIOO`). On the FS2340 `D0/D1.16`-`31` and `A0/A1.8`-`15` are shared
by all threads.

| ABI name | Register | ABI name | Register |
|---|---|---|---|
| A0StP (stack, grows up) | `A0.0` | D1Ar1, D0Ar2 | `D1.3`, `D0.3` |
| A0FrP | `A0.1` | D1Ar3, D0Ar4 | `D1.2`, `D0.2` |
| D1RtP (return address) | `D1.4` | D1Ar5, D0Ar6 | `D1.1`, `D0.1` |
| A1GbP | `A1.0` | D0Re0, D1Re0 | `D0.0`, `D1.0` |

`TXENABLE`, `TXSTAT`, `TXSTATI`, `TXPOLL` and `TXPOLLI` are read-only here: their
read value is not their state. Reading them has no side effect.

## Stock GDB

GDB 18.1 (built with all targets) has no META architecture. Tried with it:

- **META registers only** (`--gdb-arch meta`): GDB answers "Architecture
  rejected target-supplied description" and has no registers. Only `monitor`
  is of use.
- **Stand-in** (`--gdb-arch i386`, the default when the client is a GDB): the
  target claims to be an i386 with all META registers as extra registers.
  Working: `continue`, `stepi`, Ctrl-C, `break *ADDR`, `hbreak`, `watch`,
  `rwatch`, `awatch`, `info threads`, `thread N`, `set scheduler-locking`,
  `x/NNx`, writing memory and registers, `monitor`, `detach`.
- An RV32 and an NDS32 stand-in were tried and dropped: GDB reads the
  instruction at the PC to step or to unwind there, which is impossible for
  compact code whose execution PC is not a data address.

```sh
gdb -ex 'target remote :1234'
(gdb) break *0x80912c64
(gdb) continue
(gdb) info registers D1.3 D0.3 PC
(gdb) p/x $edx
(gdb) monitor bt
```

Limits of the stand-in:

- `x/i`, `disassemble`, `bt` beyond frame 0, `finish`, `up`, `call` and
  everything else that depends on the instruction set or the ABI is meaningless
  or fails. Use `monitor dis` and `monitor bt`.
- A register name with a dot works in `info registers D1.3` but not in an
  expression. The i386 names do:

| `$eax` | `$ecx` | `$edx` | `$ebx` | `$esp` | `$ebp` | `$esi` | `$edi` | `$eip` |
|---|---|---|---|---|---|---|---|---|
| `D0.0` | `D1.0` | `D1.3` | `D0.3` | `A0.0` | `A0.1` | `D1.4` | `A1.0` | `PC` |

- `watch *(int*)ADDR` continues silently when a write leaves the value
  unchanged; that is GDB's rule. `mgdb.py` reports every write.

## Monitor commands

`monitor help` lists them: `insn`, `threads`, `why`, `dis`, `code`, `trace`,
`bt`, `tasks`, `screenshot`, `break`, `clear`, `until`, `mmio-read`,
`mmio-write`. Addresses are hexadecimal, counts decimal.

- `bt` lists every stack word that points behind a call instruction. There is no
  unwind information, so values left behind by finished calls are listed too.
- `tasks` searches the RAM for FS2340 task blocks by their layout, without
  relying on a list head. Freed blocks can show up.
- `screenshot [file.ppm]` writes on the emulator's host, relative to its
  working directory.

## mgdb.py

Python 3, standard library only. `mgdb.py --help` lists the commands. Addresses
and values are hexadecimal, counts decimal; an address can be an expression such
as `D1.3+c`. Commands come from the arguments, from a file (`-x`, `-` = standard
input) or from the prompt. The exit status is 1 when a command fails, and the
remaining ones are not executed.

```sh
# Who writes this word? Run at most 20 seconds.
tools/mgdb.py :1234 'watch 820167b4' 'continue 20' why bt

# Look at the first menu (about 2 minutes)
target/release/metaemu-cli run-fs2340 ... --gdb 1234 &
tools/mgdb.py :1234 -w 10 'goto 1700000000' 'thread 2' bt 'monitor tasks' 'monitor screenshot /tmp/menu.ppm' detach
```

`step` lets the other threads run, `only step` holds them. Connecting halts a
running machine, also on its way to a `--gdb-start` count; the count stays set,
so `continue` still stops there. `-w` retries until the port is open.

It can also be imported: `mgdb.Remote(host, port)` has `read_reg`, `read_mem`,
`resume`, `monitor` and so on.
