#!/usr/bin/env python3
"""Compare a Ghidra listing with the binutils disassembler.

usage: compare_disassembly.py LISTING METAG_WORDS [STATE_TRACE]

LISTING comes from scripts/DumpInstructions.java and METAG_WORDS is the binary
built from metag_words.c. A state trace adds a check of the instruction lengths
that the emulator used. DSP instructions are opaque in Ghidra and only counted.
"""
import collections
import re
import subprocess
import sys


def normalise(operands):
    """Write all immediates as unsigned 32-bit decimals."""
    operands = operands.replace(" ", "").replace("0x-", "-0x")
    operands = re.sub(r"(?<![\w.])-?0x[0-9a-fA-F]+", lambda m: str(int(m[0], 16)), operands)
    return re.sub(r"#(-\d+)", lambda m: "#%d" % (int(m[1]) & 0xFFFFFFFF), operands)


def main():
    listing = []
    for line in open(sys.argv[1]):
        text, _, flows = line.rstrip("\n").partition(" |")
        address, word, length, instruction = text.split(" ", 3)
        listing.append((address.split(":")[-1], word, int(length), instruction, flows))
    lengths = {}
    if len(sys.argv) > 3:
        for line in open(sys.argv[3]):
            pc, _, length = line.split(" ", 3)[:3]
            lengths[pc] = int(length)
    words = "".join(f"{pc} {word}\n" for pc, word, *_ in listing)
    oracle = subprocess.run([sys.argv[2]], input=words, capture_output=True, text=True, check=True)

    counts = collections.Counter()
    examples = collections.defaultdict(list)

    def note(kind, *detail):
        counts[kind] += 1
        if len(examples[kind]) < 3:
            examples[kind].append(" ".join(map(str, detail)))

    for (pc, word, length, instruction, flows), line in zip(listing, oracle.stdout.splitlines(), strict=True):
        fields = line.split()[2:]
        name, _, operands = instruction.partition(" ")
        if pc in lengths and lengths[pc] != length:
            note("length", pc, word, length, lengths[pc])
        if name.startswith(("DSP.", "FPU", "QUICKROT", "UNKNOWN")):
            note("opaque")
            continue
        expected = normalise("".join(fields[1:]))
        got = normalise(operands)
        if name in ("JUMP", "CALL") and flows:
            # Ghidra shows the full target, binutils the low half.
            register, _, target = got.partition(",")
            got = f"{register},#{int(target) & 0xFFFF}" if not target.startswith("#") else got
        if name != fields[0] or got != expected:
            note("text", pc, word, " ".join(fields), "/", instruction)
            continue
        if (name[0] == "B" and not name.startswith("BEX") or name == "CALLR") and name[:3] != "BNV":
            target = re.search(r"0x([0-9a-f]+)$", fields[-1])
            if target and target[1] not in flows:
                note("target", pc, word, " ".join(fields), "/", flows)
                continue
        counts["equal"] += 1
    print(len(listing), "instructions:", dict(counts))
    for kind, lines in examples.items():
        if kind != "opaque":
            print(*(f"  {kind}: {line}" for line in lines), sep="\n")
    return any(counts[k] for k in ("length", "text", "target"))


if __name__ == "__main__":
    sys.exit(main())
