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
| Watchdog and soft reset | 0x02015000 | - | unmapped; a reboot request hangs |
| Always-on GPIO 0-4 | 0x02015500 | 73 | unmapped |
| I2C master and amplifier | 0x02013200 | 93 | modelled; the amplifier settings have no effect on sound |
| USB OTG controller, host mode | 0x02020000 | 96 | modelled, with a USB stick made from a folder |
| Audio ports and DMA | 0x02013800, 0x02013a00, 0x02013e00, 0x02014000 | - | separate work |
| DAB/FM front end | 0x02017000, 0x02055600, 0x0207f000, 0x02006000 | - | unmapped |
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
b2007cf4 sets it and resets. According to `ghidra/annotations/dfu-recovery.tsv`
(branch `fs2340`) nothing in this image calls that function, and the reachable
reboots use the masks 0x0f, 0x40 (factory reset) and 0x20 (update).

Not modelled. A model has to keep this block and the flash over the reset, and
load the firmware again as the boot loader does.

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

There is no external tuner. The receiver is on the chip, driven by thread 0:
set-up and gain control at 0x02017000-0x0201733c (b1947348, b1948620-b194bc28),
sample transfer at 0x02055600-0x02055a08 and 0x0207f000 (b19521d8), and a
second block at 0x02006000 (b19535fc). OFDM demodulation, Viterbi and Fire
code checks run in software (`dabphyTask`, b194d4c8, "Fire code failed").

A model has to supply baseband samples of a real or synthetic DAB ensemble at
the rate and format that this block delivers, and thread 0 has to demodulate
them. `dabfm.rs` answers commands of a separate tuner module and does not help.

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
meta_oly1, 2, 4, 5 and 6. Their load path from flash has not been
examined, nor when the firmware needs them.

## Not located

Headphone detection and the auxiliary input were not found as separate
devices. GPIO 0x07 and 0x26 are the candidates for a detection contact.
