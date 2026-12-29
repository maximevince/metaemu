#!/usr/bin/env python3
"""Small debugger client for the metaemu GDB stub (docs/GDB.md).

Speaks the GDB remote serial protocol directly, because stock GDB does not know
the META architecture. Only the Python standard library is used.

  mgdb.py :1234                                   interactive
  mgdb.py :1234 'break 80912c64' c 'regs D1.3'    one command per argument
  mgdb.py :1234 -x script.mgdb                    commands from a file (- = stdin)

Leaving the client keeps the machine as it is (halted, with its breakpoints), so
several one-shot calls can follow each other. 'detach' removes the breakpoints
and lets the machine run.
"""

import argparse
import re
import select
import signal
import socket
import sys
import time
import xml.etree.ElementTree as ElementTree

HELP = """\
Addresses and values are hexadecimal, counts are decimal. Every address may be
an expression of numbers and registers with + and -, for example D1.3+c.
  regs [name...]             registers of the selected thread (default: the main ones; all)
  set <reg> <value>          write a register
  mem <addr> [bytes]         hex dump (also x); as a data load at <addr> would read
  word <addr> [n]            32-bit words
  str <addr>                 zero-terminated text
  poke <addr> <value>        write a 32-bit word
  fill <addr> <hex bytes>    write bytes
  dump <addr> <bytes> <file> save memory to a file
  break <pc> / delete <pc>   breakpoint on an execution PC (also b, d)
  watch|rwatch|awatch <addr> [bytes]    stop after a write | read | either
  unwatch <addr> [bytes]     remove watchpoints at <addr>
  info                       breakpoints and watchpoints
  continue [seconds]         run (also c); interrupt after that many seconds
  step [n]                   step the selected thread, others keep running (also s)
  only step [n]              step it while the other threads are held
  only continue [seconds]    run only the selected thread
  until <pc>                 run to a temporary breakpoint
  goto <insn>                run to an instruction count
  threads / thread <n>       list / select a thread (1 = T0, 2 = T1)
  bt                         return-address candidates on the stack
  dis [pc [n]]               instructions
  why                        details of the last stop
  monitor <command>          command of the stub, see 'monitor help' (also mon)
  echo <text> / sleep <s> / detach / kill / quit
Ctrl-C while the machine runs interrupts it."""

MAIN_REGS = (["PC", "PCX", "TXSTATUS"] + [f"D0.{n}" for n in range(8)] + [f"D1.{n}" for n in range(8)]
             + [f"A0.{n}" for n in range(4)] + [f"A1.{n}" for n in range(4)])


class Error(Exception):
    """A command failed; the connection is still usable."""


class Disconnected(Error):
    pass


class Remote:
    """Protocol layer: packets, registers, memory, execution."""

    def __init__(self, host, port, timeout=30.0):
        self.timeout = timeout
        self.buf = b""
        self.no_ack = False
        self.sock = socket.create_connection((host, port), timeout)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        features = self.request("qSupported:swbreak+;hwbreak+;vContSupported+")
        self.packet_size = 0x400
        for item in features.split(";"):
            if item.startswith("PacketSize="):
                self.packet_size = int(item[11:], 16)
        if "QStartNoAckMode+" in features and self.request("QStartNoAckMode") == "OK":
            self.no_ack = True
        self.regs = self._read_description()
        self.stop = self.request("?")
        self.thread = self._stop_thread(self.stop) or 1
        self.points = set()

    def close(self):
        self.sock.close()

    # -- framing

    def _fill(self, deadline):
        left = None if deadline is None else max(0.0, deadline - time.monotonic())
        if not select.select([self.sock], [], [], left)[0]:
            raise TimeoutError
        data = self.sock.recv(65536)
        if not data:
            raise Disconnected("the emulator closed the connection")
        self.buf += data

    def send(self, data):
        body = b"".join(bytes([0x7D, b ^ 0x20]) if b in b"#$}*" else bytes([b]) for b in data)
        self.frame = b"$" + body + b"#%02x" % (sum(body) & 0xFF)
        self.sock.sendall(self.frame)

    def receive(self, deadline=None):
        """Next packet as bytes. Raises TimeoutError at the deadline."""
        while True:
            start = self.buf.find(b"$")
            if not self.no_ack and b"-" in (self.buf if start < 0 else self.buf[:start]):
                self.buf = self.buf[max(start, 0):] if start >= 0 else b""
                self.sock.sendall(self.frame)
                continue
            end = self.buf.find(b"#", start) if start >= 0 else -1
            if end < 0 or len(self.buf) < end + 3:
                self._fill(deadline)
                continue
            body, given = self.buf[start + 1:end], self.buf[end + 1:end + 3]
            self.buf = self.buf[end + 3:]
            good = given.lower() == b"%02x" % (sum(body) & 0xFF)
            if not self.no_ack:
                self.sock.sendall(b"+" if good else b"-")
            if good:
                return self._unescape(body)
            if self.no_ack:
                raise Error("packet with a wrong checksum")

    @staticmethod
    def _unescape(body):
        out, i = bytearray(), 0
        while i < len(body):
            if body[i] == 0x7D and i + 1 < len(body):
                out.append(body[i + 1] ^ 0x20)
                i += 2
            elif body[i] == 0x2A and out and i + 1 < len(body):
                out += bytes([out[-1]]) * (body[i + 1] - 29)
                i += 2
            else:
                out.append(body[i])
                i += 1
        return bytes(out)

    def request(self, text):
        self.send(text.encode() if isinstance(text, str) else text)
        try:
            return self.receive(time.monotonic() + self.timeout).decode("latin-1")
        except TimeoutError:
            raise Disconnected(f"no answer within {self.timeout:g} s") from None

    def checked(self, text, what):
        reply = self.request(text)
        if reply == "" or re.fullmatch(r"E[0-9a-fA-F]{2}", reply):
            raise Error(f"{what}: {'not supported' if reply == '' else 'refused (' + reply + ')'}")
        return reply

    # -- registers and memory

    def _read_description(self):
        xml = ""
        while True:
            part = self.checked(f"qXfer:features:read:target.xml:{len(xml):x},{self.packet_size - 32:x}", "target description")
            xml += part[1:]
            if part[0] == "l":
                break
        regs, number = {}, 0
        for reg in ElementTree.fromstring(xml).iter("reg"):
            number = int(reg.get("regnum", number))
            regs[reg.get("name")] = number
            number += 1
        return regs

    def reg_name(self, name):
        if name in self.regs:
            return name
        match = [r for r in self.regs if r.lower() == name.lower()]
        if not match:
            raise Error(f"unknown register '{name}'")
        return match[0]

    def select(self, thread):
        self.checked(f"Hg{thread:x}", f"thread {thread}")
        self.thread = thread

    def read_reg(self, name):
        name = self.reg_name(name)
        return int.from_bytes(bytes.fromhex(self.checked(f"p{self.regs[name]:x}", name)), "little")

    def read_regs(self):
        raw = self.checked("g", "registers")
        value = lambda n: raw[8 * n:8 * n + 8]
        return {name: int.from_bytes(bytes.fromhex(value(n)), "little") for name, n in self.regs.items() if "x" not in value(n)}

    def write_reg(self, name, value):
        name = self.reg_name(name)
        self.checked(f"P{self.regs[name]:x}={(value & 0xFFFFFFFF).to_bytes(4, 'little').hex()}", f"write {name}")

    def read_mem(self, addr, size):
        out, chunk = b"", self.packet_size // 2 - 64
        while len(out) < size:
            at = (addr + len(out)) & 0xFFFFFFFF
            reply = self.request(f"m{at:x},{min(chunk, size - len(out)):x}")
            if not reply or reply[0] == "E":
                if out:
                    break
                raise Error(f"{at:08x} is not plain memory (peripherals: monitor mmio-read)")
            out += bytes.fromhex(reply)
        return out

    def write_mem(self, addr, data):
        chunk = self.packet_size // 2 - 64
        for i in range(0, len(data), chunk):
            part = data[i:i + chunk]
            at = (addr + i) & 0xFFFFFFFF
            self.checked(b"X%x,%x:" % (at, len(part)) + part, f"write at {at:08x}")

    def monitor(self, line):
        self.send(b"qRcmd," + line.encode().hex().encode())
        out, deadline = "", time.monotonic() + self.timeout
        while True:
            try:
                reply = self.receive(deadline).decode("latin-1")
            except TimeoutError:
                raise Disconnected("no answer to the monitor command") from None
            if reply == "OK":
                return out
            if reply[:1] != "O":
                raise Error(f"monitor: {reply or 'not supported'}")
            out += bytes.fromhex(reply[1:]).decode("utf-8", "replace")

    # -- breakpoints and execution

    def point(self, kind, addr, size, insert=True):
        self.checked(f"{'Z' if insert else 'z'}{kind},{addr:x},{size:x}", "breakpoint")

    def resume(self, action, seconds=None):
        """Send a vCont action and return the stop reply. Ctrl-C interrupts."""
        pressed = []
        def on_interrupt(_signal, _frame):
            pressed.append(True)
            self.sock.sendall(b"\x03")
            if len(pressed) > 2:
                raise KeyboardInterrupt
        previous = None
        try:
            previous = signal.signal(signal.SIGINT, on_interrupt)
        except ValueError:
            pass  # not the main thread
        try:
            self.send(f"vCont;{action}".encode())
            deadline = None if seconds is None else time.monotonic() + seconds
            while True:
                try:
                    reply = self.receive(deadline).decode("latin-1")
                except TimeoutError:
                    self.sock.sendall(b"\x03")
                    deadline = None
                    continue
                if reply[:1] == "O":
                    continue
                if reply[:1] not in "TSWX" or not reply:
                    raise Error(f"the machine did not resume: {reply or 'not supported'}")
                break
        finally:
            if previous is not None:
                signal.signal(signal.SIGINT, previous)
        self.stop = reply
        self.thread = self._stop_thread(reply) or self.thread
        return reply

    @staticmethod
    def _stop_thread(reply):
        match = re.search(r"thread:([0-9a-fA-F]+)", reply)
        return int(match.group(1), 16) if match else None


class Shell:
    """Command layer."""

    ALIASES = {"b": "break", "d": "delete", "c": "continue", "s": "step", "si": "step", "stepi": "step",
               "x": "mem", "mon": "monitor", "backtrace": "bt", "q": "quit", "exit": "quit", "?": "help"}

    def __init__(self, remote):
        self.r = remote
        self.done = False

    def value(self, text):
        total = 0
        parts = re.findall(r"([+-]?)([^+-]+)", text)
        if not parts or "".join(a + b for a, b in parts) != text:
            raise Error(f"bad expression '{text}'")
        for sign, item in parts:
            if re.fullmatch(r"(0[xX])?[0-9a-fA-F]+", item):
                v = int(item, 16)
            else:
                v = self.r.read_reg(item.lstrip("$"))
            total += -v if sign == "-" else v
        return total & 0xFFFFFFFF

    @staticmethod
    def count(args, index, default):
        try:
            return int(args[index]) if len(args) > index else default
        except ValueError:
            raise Error(f"bad count '{args[index]}'") from None

    @staticmethod
    def seconds(args):
        try:
            return float(args[0]) if args else None
        except ValueError:
            raise Error(f"bad number of seconds '{args[0]}'") from None

    def run(self, line):
        line = line.strip()
        if not line or line.startswith("#"):
            return
        name, _, rest = line.partition(" ")
        name = self.ALIASES.get(name, name)
        method = getattr(self, "do_" + name, None)
        if method is None:
            raise Error(f"unknown command '{name}', try 'help'")
        try:
            if name in ("monitor", "echo"):
                method(rest.strip())
            else:
                method(*([rest.split()]))
        except IndexError:
            raise Error(f"missing argument, see 'help' for '{name}'") from None

    def show_stop(self):
        if self.r.stop[:1] in "WX":
            print("the emulator has ended the run")
            self.done = True
            return
        print(self.r.monitor("why").strip())
        print(self.r.monitor("dis " + f"{self.r.read_reg('PC'):x} 1").rstrip())

    # -- inspection

    def do_help(self, _args):
        print(HELP)

    def do_regs(self, args):
        if args and args != ["all"]:
            for name in args:
                name = self.r.reg_name(name)
                print(f"{name}={self.r.read_reg(name):08x}")
            return
        values = self.r.read_regs()
        names = [n for n in (values if args else MAIN_REGS) if n in values]
        for i in range(0, len(names), 4):
            print("  ".join(f"{n:>9}={values[n]:08x}" for n in names[i:i + 4]))

    def do_set(self, args):
        self.r.write_reg(args[0], self.value(args[1]))

    def do_mem(self, args):
        addr = self.value(args[0])
        data = self.r.read_mem(addr, self.count(args, 1, 64))
        for i in range(0, len(data), 16):
            row = data[i:i + 16]
            text = "".join(chr(b) if 32 <= b < 127 else "." for b in row)
            print(f"{(addr + i) & 0xFFFFFFFF:08x}: {row.hex(' '):47}  {text}")

    def do_word(self, args):
        addr, n = self.value(args[0]), self.count(args, 1, 1)
        data = self.r.read_mem(addr, 4 * n)
        words = [int.from_bytes(data[i:i + 4], "little") for i in range(0, len(data) - 3, 4)]
        for i in range(0, len(words), 4):
            print(f"{(addr + 4 * i) & 0xFFFFFFFF:08x}: " + " ".join(f"{w:08x}" for w in words[i:i + 4]))

    def do_str(self, args):
        addr, out = self.value(args[0]), b""
        while b"\0" not in out and len(out) < 4096:
            part = self.r.read_mem((addr + len(out)) & 0xFFFFFFFF, 64)
            out += part
            if len(part) < 64:
                break
        print(repr(out.split(b"\0")[0].decode("latin-1")))

    def do_poke(self, args):
        self.r.write_mem(self.value(args[0]), self.value(args[1]).to_bytes(4, "little"))

    def do_fill(self, args):
        try:
            data = bytes.fromhex("".join(args[1:]))
        except ValueError:
            raise Error("bad hexadecimal bytes") from None
        self.r.write_mem(self.value(args[0]), data)

    def do_dump(self, args):
        data = self.r.read_mem(self.value(args[0]), int(args[1], 0))
        with open(args[2], "wb") as out:
            out.write(data)
        print(f"{len(data)} bytes -> {args[2]}")

    def do_dis(self, args):
        pc = self.value(args[0] if args else "PC")
        print(self.r.monitor(f"dis {pc:x} {self.count(args, 1, 8)}").rstrip())

    def do_bt(self, _args):
        print(self.r.monitor(f"bt {self.r.thread}").rstrip())

    def do_why(self, _args):
        print(self.r.monitor("why").rstrip())

    def do_monitor(self, line):
        print(self.r.monitor(line).rstrip())

    # -- breakpoints

    def do_break(self, args):
        self.r.point(0, self.value(args[0]), 4)

    def do_delete(self, args):
        self.r.point(0, self.value(args[0]), 4, insert=False)

    def _watch(self, kind, args):
        self.r.point(kind, self.value(args[0]), self.count(args, 1, 4))

    def do_watch(self, args):
        self._watch(2, args)

    def do_rwatch(self, args):
        self._watch(3, args)

    def do_awatch(self, args):
        self._watch(4, args)

    def do_unwatch(self, args):
        for kind in (2, 3, 4):
            self.r.point(kind, self.value(args[0]), self.count(args, 1, 4), insert=False)

    def do_info(self, _args):
        print(self.r.monitor("break").rstrip())

    # -- execution

    def _go(self, action, seconds=None):
        self.r.resume(action, seconds)
        self.show_stop()

    def do_continue(self, args):
        self._go("c", self.seconds(args))

    def _step(self, args, others):
        thread = self.r.thread
        for _ in range(self.count(args, 0, 1)):
            self.r.resume(f"s:{thread:x}{others}")
            if self.r.thread != thread or not self.r.monitor("why").strip().endswith(": step"):
                break
        self.show_stop()

    def do_step(self, args):
        self._step(args, ";c")

    def do_only(self, args):
        what = self.ALIASES.get(args[0], args[0])
        if what == "step":
            self._step(args[1:], "")
        elif what == "continue":
            self._go(f"c:{self.r.thread:x}", self.seconds(args[1:]))
        else:
            raise Error("usage: only step [n] | only continue [seconds]")

    def do_until(self, args):
        pc = self.value(args[0])
        known = f"break {pc:08x} " in self.r.monitor("break")
        self.r.point(0, pc, 4)
        try:
            self._go("c")
        finally:
            if not known and not self.done:
                self.r.point(0, pc, 4, insert=False)

    def do_goto(self, args):
        reply = self.r.monitor(f"until {args[0]}")
        if reply.startswith("error"):
            raise Error(reply.strip())
        self._go("c")

    def do_threads(self, _args):
        print(self.r.monitor("threads").rstrip())

    def do_thread(self, args):
        if args:
            self.r.select(self.count(args, 0, 1))
        print(f"thread {self.r.thread} (T{self.r.thread - 1}) pc={self.r.read_reg('PC'):08x}")

    # -- session

    def do_echo(self, text):
        print(text)

    def do_sleep(self, args):
        time.sleep(float(args[0]))

    def do_detach(self, _args):
        self.r.checked("D", "detach")
        self.done = True

    def do_kill(self, _args):
        self.r.send(b"k")
        self.done = True

    def do_quit(self, _args):
        self.done = True


def address(text):
    host, colon, port = text.rpartition(":")
    try:
        return (host or "127.0.0.1"), int(port if colon else text)
    except ValueError:
        raise argparse.ArgumentTypeError("expected [host]:port") from None


def interactive(shell):
    try:
        import readline  # noqa: F401  line editing and history
    except ImportError:
        pass
    shell.show_stop()
    last = ""
    while not shell.done:
        try:
            line = input("(mgdb) ")
        except EOFError:
            print()
            return
        except KeyboardInterrupt:
            print()
            continue
        # An empty line repeats a step, as in GDB.
        if not line.strip() and last.split(" ")[0] in ("s", "si", "step", "stepi", "only"):
            line = last
        last = line
        try:
            shell.run(line)
        except Disconnected:
            raise
        except (Error, OSError) as error:
            print(f"error: {error}")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter, epilog=HELP)
    parser.add_argument("target", type=address, metavar="[HOST]:PORT")
    parser.add_argument("commands", nargs="*", metavar="COMMAND")
    parser.add_argument("-x", "--script", metavar="FILE", help="run the commands of a file first")
    parser.add_argument("-i", "--interactive", action="store_true", help="stay interactive after the commands")
    parser.add_argument("-w", "--wait", type=float, default=0, metavar="S", help="keep trying to connect for S seconds")
    options = parser.parse_args()

    commands = []
    if options.script:
        with (sys.stdin if options.script == "-" else open(options.script, encoding="utf-8")) as source:
            commands += [line.rstrip("\n") for line in source]
    commands += options.commands

    give_up = time.monotonic() + options.wait
    while True:
        try:
            remote = Remote(*options.target)
            break
        except ConnectionRefusedError as error:
            if time.monotonic() >= give_up:
                sys.exit(f"mgdb: {options.target[0]}:{options.target[1]}: {error.strerror}")
            time.sleep(0.2)
    shell = Shell(remote)
    try:
        for line in commands:
            try:
                shell.run(line)
            except (Error, OSError) as error:
                sys.exit(f"mgdb: {line.strip()}: {error}")
            sys.stdout.flush()
            if shell.done:
                break
        if not shell.done and (options.interactive or not commands):
            interactive(shell)
    except Error as error:
        sys.exit(f"mgdb: {error}")
    finally:
        remote.close()


if __name__ == "__main__":
    main()
