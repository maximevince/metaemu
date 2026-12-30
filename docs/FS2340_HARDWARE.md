# FS2340 (Venice X) hardware survey

Which hardware the FS2340 application firmware uses, and how far MetaEmu
models it. Firmware: V4.5.13, chain 0 of the update image.

Method: constant propagation over the disassembled firmware for every address
in 0x02000000-0x05000000, an MMIO trace of the first 150 M instructions, call
traces, and a 1.6 G instruction run up to the setup wizard. "Proven" means
the register use can be read from the code or the trace. "Inferred" means the
layout or purpose was concluded from similar chips or from context.

Accesses that hit no device go to a plain register store in `cpu.rs`: a read
returns the last value written, or 0. "Unmapped" below means exactly that.

System interrupt `n` of the firmware (`irq_attach`, 80916b0c) is line `n + 64`
of the controller at 0x04820000.

## Summary

| Part | Address | IRQ line | Status |
|---|---|---|---|
| System interrupt controller | 0x04820000 | - | modelled |
| SPI flash and panel serial port | 0x02016500 | 92 | modelled; contents kept with `--flash-state` |
| Second serial port | 0x02015e00 | 90 | modelled as a port with nothing attached |
| Serial DMA, 4 channels | 0x020140c0 | 118-121 | modelled |
| Key ladder ADC | 0x02017300, 0x02013148 | 95 | modelled |
| GPIO banks 2 and 3 | 0x02013090, 0x020130b0 | 126 | modelled |
| GPIO banks 0 and 1 | 0x02013050, 0x02013070 | - | only the panel output register 0x02013078 |
| PLL and chip status | 0x02013158, 0x0201315c | - | modelled as far as the boot needs |
| WLAN SDIO host | 0x02014800 | 88 | modelled (separate work: Wi-Fi, Bluetooth) |
| Infrared receiver | 0x02015200 | 110 | stub, wrongly labelled as panel control |
| Real-time clock | 0x02015100 | 109 | modelled |
| Watchdog and soft reset | 0x02015000 | - | modelled |
| Always-on GPIO 0-4 | 0x02015500 | 73 | unmapped |
| I2C master and amplifier | 0x02013200 | 93 | modelled; the amplifier settings have no effect on sound |
| USB OTG controller, host mode | 0x02020000 | 96 | modelled, with a USB stick made from a folder |
| Audio ports and DMA | 0x02013800, 0x02013a00, 0x02013e00, 0x02014000 | - | separate work |
| Radio memory (GRAM) | 0x37000000, 0xe2880000 | - | modelled, with its item formats |
| DAB/FM tuner | 0x02017000-0x0201733c | - | registers only; the channel can be read from them |
| DAB/FM signal conditioning processor (SCP) | 0x02041000 | 9 (raw) | gain control interrupt; its mixer and resampler settings are applied to the recording |
| DAB/FM modulation coprocessor (MCP) | 0x02001000 | 8 (raw) | its DAB and FM code is replaced natively |
| DAB sample pipelines | 0x02006000, 0x02054200-0x02055a08, 0x0207f000 | 36 (raw) | those of the two error correctors |
| Convolutional decoder (Viterbi) | 0x02048000 | pipeline 4 | modelled |
| Reed-Solomon decoder | 0x0204c000-0x0204d97c | pipeline 1 | modelled for the DAB+ code |
| Chip identity words | 0x02013160-0x0201316c | - | unmapped, reads 0 |
| Clock, pin and DDR set-up | several, see below | - | unmapped, writes only |

## Storage of settings

Proven. The firmware keeps its settings in a record log ("LSNVS" in its own
RAM log) that starts at flash offset 0x3d0000. It scans that log in 64 KiB
steps at boot (flash reads at 0x3d0000, 0x3df000, 0x3e0000, ...), and
writes about 25 KiB of defaults during a first boot. Reads, page program and
4 KiB sector erase already work in the emulated flash.

`--flash-state FILE` (metaemu-cli and metaemu-ui) keeps the flash in a file.
It is saved 0.2 s of emulated time after the last write, and at exit. With the
file, a second start goes straight to the main menu; without it, every start is
a first start with the setup wizard. Delete the file for a factory reset.

## Powerdown controller, 0x02015000

One block with the watchdog, clock, infrared receiver and always-on GPIO.
The offsets match the publicly documented powerdown controller (PDC) of other
chips from the same maker, and the firmware's accesses agree with it.

### Reset and watchdog

Proven: 809159d8 writes 1 to 0x02015000 and then loops; this is the reboot.
0x02015004 holds enable (bit 31) and period (bits 4:0). 0x02015008 and
0x0201500c take the tickle words 0xabcd1234 and 0x4321dcba. 0x02015018 and
0x02015024-0x0201503c are read and written as registers that survive a reset
(boot reason, 80915a18 and 80915b08).

The boot status is word 7 of the block at 0x02015020, 0x0201503c. Code that
reboots ORs a mask into it first. Bit 0x10 is the recovery (DFU) request:
b2007cf4 sets it and resets. According to `annotations/dfu-recovery.tsv`
in the [Ghidra repository](https://github.com/maximevince/ghidra-meta-htp)
nothing in this image calls that function, and the reachable
reboots use the masks 0x0f, 0x40 (factory reset) and 0x20 (update).

The firmware sets the watchdog to 0x8000000f. The public Linux driver of the
block (`imgpdc_wdt`) gives the period as 2^(n+1) cycles of 32.768 kHz, here 2 s,
and the cause of the last reset in bits 2:0 of 0x02015008 when read: 1 = timeout,
3 = soft reset. 80915b28 reads it only if bit 4 is set too, which is inferred to
mean that this block caused the reset. It goes into the fault report only.

Modelled in `fs2340_reset.rs`; `fs2340.rs::restart` loads the firmware again as
the boot loader does. The flash, the clock and 0x02015018-0x0201503c keep their
contents. What the boot loader itself does with the boot status is not known.

### Real-time clock

Proven. Driver 80915f28, handler 8091616c, IRQ 45.

| Offset | Use |
|---|---|
| 0x5100 | control: bit 0 run, bit 1 update of the time registers |
| 0x5104, 08, 0c | second, minute, hour |
| 0x5110, 14, 18 | day, month, year |
| 0x5134, 38, 3c | interrupt status, clear, enable; bit 0 = second |
| 0x5140 | oscillator set-up, 0x01388005 |

`clockTask` (b208a360) polls the seconds every 250 ms and adds the difference
to its own time. Without a model the seconds stay 0 and the clock of the radio
stands still. The rest of the system timing uses the CPU timers.

### Infrared receiver

Proven. Driver b2008914-b20091b0, IRQ 46, decoder b2008fec. The block at
0x02015200 is modelled as `Fs2340ResetBank::panel_control`, which only clears
the reset bit; the name in the source is wrong.

| Offset | Use |
|---|---|
| 0x5200 | control; bit 3 = reset, clears itself |
| 0x5204 | status; bits 5:0 = number of received bits |
| 0x5208, 0c | received data, low and high word |
| 0x5210-0x5224 | leader and bit timing |
| 0x5230-0x523c | match value and mask |
| 0x5240, 44, 48 | interrupt enable, status, clear |

The decoder wants 32 bits in NEC order: 16 bits of address, the command and
its complement. Zero bits count as a repeat of the last key.

### Always-on GPIO

Proven. GPIO numbers 0-4: 0x5500 output, 0x5580 input, 0x5584 polarity,
0x5588 type, 0x5594 clear, 0x5598 enable, IRQ 9, handler 809147e8. The WLAN
code drives GPIO 4 (b228d3a8).

## GPIO

Proven (driver 80913f5c-80914a40). GPIO n from 5 on: bank `(n - 5) / 16` at
`0x02013050 + 0x20 * bank`; +0 function, +4 direction, +8 output, +0xc input,
+0x10 polarity, +0x14 type, +0x18 enable, +0x1c status. Uses found:

| GPIO | Use |
|---|---|
| 0x14, 0x16, 0x18, 0x1a | panel lines, set up in b200af90; 0x16 is the panel's power or reset (inferred) |
| 0x1b | backlight: software PWM with 8 levels, b200b880, set-up at b20915f0. The level is percent * 8 / 100 (b2091080) |
| 0x34, 0x36 | navigate knob |
| 0x12, 0x22, 0x37 | output stage: power and mute, b20854cc, b2085538, b2085558 (inferred) |
| 0x13 | output that follows a system power state, b208edf8; standby (inferred) |
| 0x07 | input read by the main state machine, b2090ea0 from b20928b8; purpose unknown |
| 0x26 | input in b22ecb7c; purpose unknown |

The backlight therefore needs no device: brightness is the duty cycle of one
GPIO output. The picture does not show it today. No LED controller was found.

## I2C, 0x02013200

Proven. Driver b21ad668-b21ae658, IRQ 29. Only one slave is
addressed: 7-bit address 0x1c, from b200a388, as two-byte register writes.
Register 6 gets 0x40 or 0x41 and register 7 a level. This fits the mute and
master volume registers of an ST STA33x/STA35x class D amplifier (inferred).

Modelled in `peripherals/fs2340_i2c.rs`. The register layout is that of the
public Linux driver i2c-img-scb, not of `scb.rs`. The bus is idle, the
amplifier is a plain register file, and transfers take no time. The firmware
now completes its set-up of about 130 registers at boot. Before, status bits
0 and 2 (SCL and SDA) read 0, and each write failed after ten attempts.
Volume and mute are stored but not applied to the sound output.

## USB host, 0x02020000

Proven. A Synopsys DWC2 OTG core with DMA, host mode only. Register accessors
b20480bc (write) and b20480d0 (read), driver b2035400-b203ab00, interrupt 32
with handler b2047ad4, USB stack b2040000-b204f000, SCSI over bulk-only
transport b2048fd0-b204c000. Set-up values: GAHBCFG 0x2b, HCFG 4 (full speed
only), GRXFSIZ 0x306, GNPTXFSIZ 0x01800306, HPTXFSIZ 0x03000486.

The firmware requests a FIFO flush through GRSTCTL (0x02020010) and waits for
the bit to clear, without a timeout. DMA addresses count from the start of RAM:
bus 0x02601a40 is CPU 0x32601a40.

`fs2340_usb.rs` models the port, the host channels and their interrupts.
`--usb-dir DIR` plugs in a read-only FAT32 stick with the files of a folder,
through the mass storage device of `usb_host_fat32.rs`. The firmware enumerates
it, reads its capacity and shows folders and files in the USB menu. The number
of channels (GHWCFG2) and the size limits (GHWCFG3) are assumed values; the
driver adapts to them. Isochronous and split transfers are not modelled.

## DAB and FM

There is no external tuner. The receiver is on the chip and thread 0 drives it.
Three programmable or fixed blocks share the radio memory with the CPU:

    antenna -> tuner -> SCP -> radio memory <-> MCP -> soft bits -> error corrector -> bytes -> CPU
               PLL      mixer, filter,        OFDM demodulation     Viterbi, energy
               gain     resampler, AGC        (loaded code)         dispersal

Code: resident SCP, MCP and tuner drivers at b1947000-b1959700, the DAB physical
layer in overlay 5 ("DAB PHY V3.1.2"). Names: `annotations/dab.tsv` in
the [Ghidra repository](https://github.com/maximevince/ghidra-meta-htp).
Register values below were read from the running firmware, tuned to channel 5A.

**What the model does.** Without a recording, `fs2340_radio.rs` answers the MCP
commands of the DAB code as if the antenna received nothing. The full scan
visits channels 5A to 13F, reports "Keine Station gefunden" after about 83 s of
emulated time and opens the DAB menu. An FM search goes through the band once and
ends where it began.

With a signal both receivers work through to the loudspeaker. For DAB, a
recording or an RTL-SDR stick takes the place of the tuner, mixer and resampler, and
`fs2340_dab.rs` that of the code in the MCP. `fs2340_fec.rs` models the two error
correctors, which are hardware. Everything else is firmware: tuning, the control
loops for frequency and timing, the station list, the DAB+ superframes, the
HE-AAC decoder, text and pictures.

### Receiving a recording

    metaemu-cli run-fs2340 ... --radio-iq 223936=12A.cu8

`--radio-iq [FREQ_KHZ=]FILE` (or `--dab-iq`, its older name) may be given once per
channel, for DAB and FM. The file holds
unsigned 8-bit I and Q pairs at 2.048 Msps, as `rtl_sdr -s 2048000` writes them.
Without FREQ_KHZ the frequency is taken from a file name such as
`12A-223936kHz-2048k.cu8`. `METAEMU_RADIO_IQ` does the same for metaemu-ui, with
commas between recordings. Channels without a recording have no signal.

The recording repeats without end. At the seam the receiver loses the frame and
finds it again; the sound stops for one to two seconds.

### Receiving live

    metaemu-cli run-fs2340 ... --sdr[=HOST:PORT] [--sdr-gain DB]

`--sdr` (`METAEMU_SDR`, `METAEMU_SDR_GAIN`) receives with an RTL-SDR stick through
`rtl_tcp`, which it starts itself unless an address is given (`sdr.rs`). The stick
moves to another DAB channel when the firmware sends a command there; the small
corrections of the frequency loop are done in the mixer model. Every search ties
the emulated time to the sample 0.2 s before the newest one. An emulator that is
ahead waits for samples. One that is more than 3.8 s behind skips whole
transmission frames, so that the receiver keeps its timing.

### Core clock

Both options also set the core clock to 341 MHz. The firmware programs the divider
of the 1 MHz timer, 0x04830140, with 0x154 (80910f48), so this is the real clock.
The emulator's usual 166 MHz leaves too little for the AAC decoder while thread 1
computes a key, which it does after every start. `METAEMU_CPU_MHZ` overrides it.

### Radio memory

512 KiB (assumed) at 0x37000000, seen again at 0xe2880000, from where the
overlays run. It holds 24-bit items; item n is at byte 3n. Three windows show
item n as the word at 4n: 0x34000000 has it in bits 31:8, 0x35000000 in bits
23:0, 0x36000000 as two 12-bit halves in bits 31:20 and 15:4. As everywhere,
bit 31 of the address selects the cached or uncached alias.

### Tuner

Programmed by b1949848(frequency in Hz) from a queue (b194aec0). The front end
mixes to an intermediate frequency of 1.75 MHz with the oscillator below the
channel, and the SCP mixer brings the channel to 0 Hz:

    VCO     = 38.4 MHz / (R + 1) * (128 + N + F / 2^18)
              R = 0x02017304 bits 29:28, N = bits 6:0, F = bits 25:8
    LO      = VCO / D             D = 0x02017324 bits 10:0
    clock   = VCO / 320           sample clock of the SCP, about 9.74 MHz
    mixer   = clock * P / 2^26    P = (0x02041100 >> 29) << 23, plus
                                  0x02041104 >> 8 as a signed 24-bit number
    channel = LO + mixer

For 5A: VCO 3117.204 MHz, D 18, LO 173.178 MHz, mixer 1.750 MHz, channel
174.928028 MHz. The formula gave the requested frequency within 170 Hz for each
of the first 37 channels of a scan. 0x02017334 bits 30:29 = 0 means the VCO is
calibrated, 0x0201733c is the state of the analogue gain control. A plain
register store satisfies both.

### Signal conditioning processor

Values are in bits 31:8 of each register.

| Register | Use |
|---|---|
| +0x08, 0c, 10 | interrupt status, enable, clear |
| +0x50, 54, 58 | power measurement: control and window, input, output |
| +0x60-0x6c | IQ balance |
| +0x74, 78, 7c | digital gain |
| +0xc0, c4, c8 | level thresholds, window length minus one (from bit 14) |
| +0xd0, d4, d8, dc | overflow count and level of the last window, I and Q |
| +0x100, 104 | mixer frequency |
| +0x120, 124 | resampling ratio: 0xcaf165 / 2^24 = clock / (6 * 2.048 MHz) |
| +0x128-0x140 | filter coefficients |
| +0x1a0, a4, a8 | symbol length, symbols per frame, null symbol length |

The output rate is 2.048 MHz: the ratio above gives it, and the symbol length
written for mode I is 2552. Interrupt bits, before the shift by 8: 0x800000 end
of a gain control window (0.5 ms at first; 200 of them start the search),
0x400000 symbol timer, 0x80000 end of a power measurement.

The samples go to the radio memory through pipeline 0 (`scpPipeline0`), into two
alternating buffers at MCP items 0 and 0x800. The counters at 0x0207f840 (buffer
address), 0x0207f844 (samples to keep) and 0x0207f84c (samples to skip) are set
by b703f324: in reception 2048 to keep and 504 to skip, which is one symbol
without its guard interval, and the null symbol length minus 2048 at the start of a
frame. One sample per item, I and Q in the two 12-bit halves, is inferred from
the item formats; which half is I was not determined. The model does not fill
these buffers, since only the MCP code reads them.

### Modulation coprocessor

+0x04 control (0x80000000 reset, 0x40000000 run), +0x10, 14, 18 interrupt
enable, status, clear, +0x200 code address (bit 31 = ready), +0x218 code, three
words per instruction, +0x220 program counter. The DAB code has 1568
instructions. The instruction set is not documented. Data item a below 0x18000
is item a + (0x0204e824 >> 8) of the radio memory (0x408 for DAB), from 0x18000
on a - 0x18000 + (0x0204e828 >> 8) (0x4808).

A command is a code address written to item 0x18020. Events come back in a ring
of 16: codes at 0x19004, values at 0x19014, write index 0x19024, read index
0x19025, with interrupt bit 29.

| Command | Use | Event | Meaning of the value |
|---|---|---|---|
| 0xaa | prepare a program change | 9 | ready: the CPU sets the buffers and sends the next command |
| 0xc2 | idle | 4 | command taken (after every command) |
| 0xd0 | find the null symbol | 3 | correlation, above 1000 = found |
| 0xc9 | frame timing | 8 | position in the frame, in symbols |
| 0xf7 | carrier offset | 7 | whole carriers, within +-1000; outside: the CPU moves the tuner by 1 kHz and repeats |
| 0xe4 | reception | 5, 1, 2, 6 | see below |
| 0xd7 | spectrum | 10 | below 0x2800 = interferer, position in item 0x1b66a |

The search tries the four modes in turn. After five rounds without a
correlation it reports no signal. Without event 4 the firmware waits forever in
b7036964.

This document called command 0xc9 the coarse frequency. It is the timing: the
handler (b7038940) moves the symbol counter by 2552 samples per step, plus 1528
for less than five steps and 1632 above. The samples to skip go through items
0x4102 (once), 0x4103 and 0x4104.

Events during reception:

| Event | Value |
|---|---|
| 5 | number of the symbol now stored: 0 null, 1 phase reference, 2-4 FIC, 5-76 MSC. Starts the decoding jobs that wait for it |
| 1 | a logical frame (24 ms) is complete: value of the frame counter, item 0x19813, modulo 5000. Its job is released only if the value is the expected one |
| 2 | carrier offset, a fraction of the carrier spacing in Q15 |
| 6 | timing error in samples, within +-504. Also drives the resampling ratio |

What to do with symbol m is in the flags at item 0x196e9 + (item 0x19816) + m:
1 receive, 2 store, 4 report, 8 last symbol of a logical frame. The bitmap of
the wanted capacity units is at 0x19064 + (item 0x19817), 54 words.

Soft bits have 4 bits, are signed and positive for a transmitted 0. Bit k of a
symbol goes to stream k modulo 16. The FIC streams start at the items listed from
0x409c, the row of the MSC ring at those from 0x40ac. The sign and the order are
confirmed by reception; the scale is the model's own.

### Convolutional decoder, 0x02048000

It does the depuncturing, the Viterbi decoding and the energy dispersal of the
FIC and of each MSC subchannel. The settings are those of EN 300 401:

- 0x02048004, 08: generators 0x5b, 0x79, 0x65 (octal 133, 171, 145; 133 twice);
- 0x02048018-28, once per segment: puncturing vector, steps minus one, number of
  blocks. The 24 vectors PI_1 to PI_24 are at e28ba8e0. The FIC uses 21 blocks
  of PI_16 and 3 of PI_15. Last segment: 6 steps with 0xcccccc;
- 0x0204802c = 0x221 (x^9 + x^5 + 1), 0x02048030 = all ones: energy dispersal;
- 0x02048000 = 0xa0000 starts; 0x02048044 >> 16 is the number of corrected bits.
  0x0204804c >> 8 is read as well, purpose unknown.

Pipeline 3 (0x0207f86c start, f874 base item, f87c length in units of four soft
bits, f880 item of the pointers) brings the soft bits through 16 pointers, one
for each stream. For the MSC the pointers run through a ring of 136 rows, which
does the time deinterleaving (b70479a0). Pipeline 4 (0x0207f878) writes packed
bytes. Its descriptor is at item 0xe1: 0xe2 the number of bytes, 0xe4 the
destination item. The output goes to the radio memory, not to ordinary memory as
this document said.

A finished pipeline raises raw line 36: 0x0207f400 bits 15:8 hold its number,
0x02055a08 clears, 0x02055a04 enables.

### Reed-Solomon decoder, 0x0204c000

RS(120,110) of the DAB+ superframes, one column at a time, corrected in place.
0x0204c000 holds the field polynomial (0x1d in bits 15:8, that is 0x11d) and at
+0x14 the length, 0x0204d804 the number of parity bytes. Writing 0x0204d97c and
then 0x0207f848 starts it; pipeline 1 reports the end. Items: 0x91 number of
words, 0xde item of the data, 0x7f total of corrected symbols, 0x97 total of
uncorrectable words. The totals wrap at 2^24. Items 0x73 and 0x7d are two more
totals of unknown meaning.

### Audio decoder

Thread 0 decodes HE-AAC with 960-sample frames in software. The kernels at
0x80891000-0x80894960 use DSP instructions that no other part of the firmware
had needed. Their meaning was worked out from what each kernel has to
compute, and checked by comparing its output with the formula:

- `DLO ADD`/`DLO SUB` halve the result. Only the first pass of the FFTs uses
  them. With plain sums the core signal is 2 times and the output 8 times too
  large, with halving both have the level of other decoders. The rounding is
  assumed.
- `DH Tn`: both units compute, one accesses memory.
- `W` templates and `MOVW RAMX`: signed 16-bit memory operands.
- TXMODE bits 1:0 = 0 or 1: multiplications take the signed low halves.
- TXMODE address modes 4 to 7: bit-reversed steps for units of 1, 2, 4, 8 bytes.
- `D SETD [..],Tn` and `D GETD Tn,[..]` save and restore template definitions.
- `MDRD #n` drops n entries, one more than the bits set in 13:7.
- A conditional move from the read pipeline takes its entry even if the
  condition is false.
- The `M` flag of multiplications is ignored: its effect is not known, and no
  comparison showed a difference.

| Kernel | Work |
|---|---|
| 808927e4, 80893288, 80893e24, 80893bdc, 80892930 | IMDCT: twiddle, FFT of 32, twiddle, DFT of 15, twiddle |
| 80891858 | scaling |
| 808916e8 | window and overlap, 16-bit output |
| 80891ac8, 80892494, 80892524 | SBR analysis: window, bit reversal, FFT of 16 |
| 808920a0 | SBR high frequency generation |
| 80892c48, 80892a88, 80891918 | SBR synthesis: DCT around the FFT of 32, window |

### How reception was checked

With a 45 s recording of channel 12A (ensemble "DAB+ VRT", MER about 9 dB):

- the full scan finds 14 stations, and the list and the station screen show
  names, text and slideshow pictures;
- the sound of three stations was compared with an independent chain (own
  demodulator and Reed-Solomon decoder, then a common AAC library), two of them
  for 30 s without interruption. In blocks of 0.5 s the correlation of the whole
  band is above 0.997 for one and above 0.98 for the other, which has
  parametric stereo. Below 5 kHz the difference is typically 32 to 35 dB under the
  signal. The level in bands of 2 kHz agrees within 0.2 dB up to 20 kHz (two
  stations);
- the interpreter and the native code generator give the same sound file.

The recording is not part of the repository. The tests make their own signals:
an OFDM frame with frequency offset and noise for the receiver, encoded blocks for
the two decoders.

Not done: DAB modes II to IV (only recognised as absent), the older MP2
audio, conditional access.

### FM

Overlay 6 receives FM with another MCP program of 1286 instructions, which
`fs2340_fm.rs` replaces natively. Station search, soft mute, the stereo switch,
RDS and the signal display are firmware. The map registers are 0xb800 and 0x44b800;
the first one tells the model which program runs.

The mixer moves the station from 175 kHz below the oscillator to 0 Hz. In FM its
value means half of what the DAB formula gives, so the channel is LO + mixer / 2.
Checked at every step of a search from 87.50 to 101.40 MHz.

There is no mailbox. The CPU and the MCP exchange records through four queues
(b703e87c, b703e728) and interrupt bit 29. Five items describe a queue: first data
item, items per record, position of the MCP, position of the CPU, size. It is empty
when both positions are equal, so it holds one record less than its size.

| Queue | Record | Direction | Content |
|---|---|---|---|
| 0x1c60 | 50 items | to the MCP | flags (8 = stereo), item of the next sound buffer or -1, filter settings |
| 0x1d00 | 34 items | to the CPU | one per 10 ms, see below |
| 0x1d6b | 9 items | to the CPU | an unknown item, then 8 RDS bits in bit 22, after differential decoding |
| 0x1d8b | 2 items | to the CPU | pilot and state again; not used by the model |

| Status item | Meaning |
|---|---|
| 1 | item of the finished sound buffer, -1 for none |
| 3 | level of the pilot tone. Times 1024 and divided by the digital gain: stereo above 300000, mono below 100000 (b703a400) |
| 4, 6 | quality: item 4 above 14800 for stereo; the other limits belong to criteria that the search does not enable |
| 8 | state: 3 = station received. Anything else keeps the soft mute closed (b703a864, b703a930) |
| 13-22 | frequency offset: the sum of the ten divided by 243 is in Hz |
| 23-32 | noise |

A sound buffer has 480 stereo samples at 48 kHz, 24 bits, left first. The firmware
multiplies them by 3 and sends them through the low pass of the soft mute
(b703359c, b703114c).

A search steps by 50 kHz and takes about 33 records per step. It stops where the
frequency offset is below 27 kHz and the signal strength above -74 dBm. The strength
comes from SCP register +0x58, the power behind the channel filter, and the
gains (b7037a40, b7034374). Stereo needs about -63 dBm.

Inferred from these limits, not known: the scale of the measurements. The model
reports the power of the carrier alone, estimated from how much the envelope varies,
and none if noise prevails. The strength shown therefore depends on the gain of
the stick and is no real level.

One recording holds all stations up to 800 kHz from its centre. The stick stays
where it is while stations are that close, and otherwise moves 500 kHz ahead of the
search. Each move costs about 0.4 s, in which the emulation waits.

Checked with a 45 s recording of three stations: the sound that leaves the firmware
has a correlation above 0.998 with an independent demodulator in both channels, and
above 0.999 in the difference of the channels. Station names and radio text appear.
Live, a search stopped at five stations in a row, each a carrier that a
separate measurement shows too. The tests make their own station with stereo and RDS.

`dabfm.rs` answers commands of a separate tuner module and does not help.

## Other blocks

Unmapped, and the firmware only configures them, so the register store is
enough:

- 0x02012000-0x02012084 block resets and clock gates.
- 0x02013004-0x02013128 and 0x0201317c-0x02013188 clocks, PLL, pin functions.
- 0x02013130-0x0201313c clock frequency measurement (809166dc).
- 0x02013144-0x02013154 audio clocks (b193abe0-b193b5e4).
- 0x02014c00-0x02014d0c clock enables; 0x02014c08 bit 1 is the 32 kHz clock.
- 0x02016000-0x0201687c, 0x02016c24-0x02016c80 DDR controller, set by the loader.
- 0x04000000, 0x04830000 core debug, cache and MMU control.

0x02013160-0x0201316c holds four words that differ per chip. The firmware
hashes them with the MAC address into an identifier (b2003efc), and derives a
trim value from the first (80917370). They read 0. This is not a random
generator; none was found. Encryption is done in software.

Timers: the firmware uses the timers of the CPU core only. No other hardware
timer was found.

## Overlays

The image holds six chains. Chain 0 is resident; chains 1-5 are the overlays
meta_oly1, 2, 4, 5 and 6. They run in the radio memory. Thread 1 loads them from
the update image in flash (b2002328, b20023ec): 1 and 2 at 0x37000000, 4, 5 and 6
at 0x37018798. DAB loads 1, 4 and then 5; FM uses 6.

The loader finds the index of compressed blocks ("enco") through the word at
flash offset 8. That area belongs to the boot loader and is not part of the
update image, so `fs2340_serial.rs` supplies the word. Without it no overlay
loads.

## Not located

Headphone detection and the auxiliary input were not found as separate
devices. GPIO 0x07 and 0x26 are the candidates for a detection contact.
