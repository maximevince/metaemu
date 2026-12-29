// Compares the p-code of single instructions with what the emulator did.
//
// Usage: CheckSemantics.java STATE_TRACE REPORT
//
// Each trace line holds the register state before and after one executed
// instruction and its memory accesses (see tools/state-trace.patch). The script
// evaluates the raw p-code on the state before and compares registers, flags,
// next PC and stores with the state after.
//
// @category META
import java.io.*;
import java.nio.file.*;
import java.util.*;

import ghidra.app.cmd.disassemble.DisassembleCommand;
import ghidra.app.script.GhidraScript;
import ghidra.program.model.address.*;
import ghidra.program.model.lang.Register;
import ghidra.program.model.listing.Instruction;
import ghidra.program.model.pcode.*;

public class CheckSemantics extends GhidraScript {
	/** The instruction uses an operation that has no p-code definition. */
	private static class Opaque extends Exception {
		Opaque(String what) {
			super(what);
		}
	}

	private static final int CONTROL = 0x200;
	private static final int TRIGGER = 0x280;

	private final Map<Long, Byte> registers = new HashMap<>();
	private final Map<Long, Byte> unique = new HashMap<>();
	private final Map<Long, Integer> memory = new HashMap<>();
	private final Set<Long> loaded = new HashSet<>();
	private final TreeMap<Long, Integer> stored = new TreeMap<>();
	private long next;

	@Override
	protected void run() throws Exception {
		String[] args = getScriptArgs();
		AddressSpace code = currentProgram.getAddressFactory().getDefaultAddressSpace();
		AddressSet missing = new AddressSet();
		try (BufferedReader in = Files.newBufferedReader(Path.of(args[0]))) {
			for (String line; (line = in.readLine()) != null;) {
				Address at = code.getAddress(Long.parseLong(line.substring(0, line.indexOf(' ')), 16));
				if (getInstructionAt(at) == null) {
					missing.add(at);
				}
			}
		}
		new DisassembleCommand(missing, missing, false).applyTo(currentProgram, monitor);

		Map<String, Integer> differences = new TreeMap<>();
		Map<String, Integer> opaque = new TreeMap<>();
		Set<Long> matchedPcs = new HashSet<>();
		Set<Long> badPcs = new HashSet<>();
		int total = 0;
		int equal = 0;
		int skipped = 0;
		try (BufferedReader in = Files.newBufferedReader(Path.of(args[0]));
				PrintWriter out = new PrintWriter(new FileWriter(args[1]))) {
			for (String line; (line = in.readLine()) != null;) {
				if ((++total & 0xfff) == 0) {
					monitor.checkCancelled();
				}
				String[] part = line.split(" \\| ?", -1);
				String[] before = part[0].trim().split(" ");
				String[] after = part[1].trim().split(" ");
				long pc = Long.parseLong(before[0], 16);
				Instruction instruction = getInstructionAt(code.getAddress(pc));
				String name = instruction == null ? "?" : instruction.getMnemonicString();
				String difference;
				try {
					load(before, 5);
					loadMemory(part[2]);
					execute(instruction);
					difference = compare(before, after, part[2], part[3]);
				}
				catch (Opaque e) {
					skipped++;
					opaque.merge(name + ": " + e.getMessage(), 1, Integer::sum);
					continue;
				}
				if (difference.isEmpty()) {
					equal++;
					matchedPcs.add(pc);
				}
				else {
					badPcs.add(pc);
					String kind = name + ":" + difference.replaceAll("=[^ ]*", "");
					if (differences.merge(kind, 1, Integer::sum) <= 5) {
						out.println(before[0] + " " + before[1] + " " + instruction + difference);
					}
				}
			}
			out.println();
			differences.forEach((k, v) -> out.println(v + " different " + k));
			opaque.forEach((k, v) -> out.println(v + " opaque " + k));
		}
		println("executions: " + total + ", equal: " + equal + ", different: " +
			(total - equal - skipped) + ", opaque: " + skipped);
		println("instruction addresses equal: " + matchedPcs.size() + ", with a difference: " +
			badPcs.size());
	}

	private static long hex(String text) {
		return Long.parseLong(text, 16);
	}

	private void put(Map<Long, Byte> space, long offset, int size, long value) {
		for (int i = 0; i < size; i++) {
			space.put(offset + i, (byte) (value >>> 8 * i));
		}
	}

	private long get(Map<Long, Byte> space, long offset, int size) {
		long value = 0;
		for (int i = 0; i < size; i++) {
			value |= (space.getOrDefault(offset + i, (byte) 0) & 0xffL) << 8 * i;
		}
		return value;
	}

	// State: flags D0[32] D1[32] A0[16] A1[16] CT[32] TR[8] PCX
	private void load(String[] f, int at) {
		registers.clear();
		unique.clear();
		int flags = Integer.parseInt(f[at++], 16);
		for (int i = 0; i < 4; i++) {
			put(registers, 0x310 + i, 1, flags >> (3 - i) & 1);
		}
		for (int unit = 0; unit < 2; unit++) {
			for (int i = 0; i < 32; i++) {
				put(registers, 8 * i + 4 * unit, 4, hex(f[at++]));
			}
		}
		for (int unit = 0; unit < 2; unit++) {
			for (int i = 0; i < 16; i++) {
				put(registers, 0x100 + 8 * i + 4 * unit, 4, hex(f[at++]));
			}
		}
		for (int i = 0; i < 32; i++) {
			put(registers, CONTROL + 4 * i, 4, hex(f[at++]));
		}
		for (int i = 0; i < 8; i++) {
			put(registers, TRIGGER + 4 * i, 4, hex(f[at++]));
		}
		put(registers, 0x304, 4, hex(f[at]));
	}

	private void loadMemory(String text) {
		memory.clear();
		loaded.clear();
		stored.clear();
		String[] f = text.trim().split(" ");
		for (int i = 1; i < f.length; i++) {
			String[] access = f[i].split(":");
			memory.put(hex(access[0]), Integer.parseInt(access[1], 16));
		}
	}

	private String compare(String[] before, String[] after, String loads, String stores) {
		StringBuilder out = new StringBuilder();
		if (next != hex(after[0])) {
			out.append(" PC=" + Long.toHexString(next) + "/" + after[0]);
		}
		Map<Long, Byte> mine = new HashMap<>(registers);
		load(after, 1);
		String[] flagNames = { "Z", "N", "C", "V" };
		for (int i = 0; i < 4; i++) {
			long a = get(mine, 0x310 + i, 1);
			long b = get(registers, 0x310 + i, 1);
			if (a != b) {
				out.append(" " + flagNames[i] + "=" + a + "/" + b);
			}
		}
		for (long offset = 0; offset < TRIGGER + 0x20; offset += 4) {
			if (offset >= 0x180 && offset < CONTROL) {
				continue;
			}
			// The flags are part of TXSTATUS and compared above.
			long mask = offset == CONTROL + 8 ? 0xfffff0f0L : 0xffffffffL;
			long a = get(mine, offset, 4) & mask;
			long b = get(registers, offset, 4) & mask;
			if (a != b) {
				Register register = currentProgram.getRegister(
					currentProgram.getAddressFactory().getRegisterSpace().getAddress(offset), 4);
				out.append(" " + register + "=" + Long.toHexString(a) + "/" + Long.toHexString(b));
			}
		}
		TreeMap<Long, Integer> expected = new TreeMap<>();
		String[] f = stores.trim().split(" ");
		for (int i = 1; i < f.length; i++) {
			String[] access = f[i].split(":");
			for (int k = 0; k < Integer.parseInt(access[2]); k++) {
				expected.put(hex(access[0]) + k, (int) (hex(access[1]) >>> 8 * k) & 0xff);
			}
		}
		if (!expected.equals(stored)) {
			out.append(" STORE=" + stored + "/" + expected);
		}
		if (!loaded.equals(memory.keySet())) {
			out.append(" LOAD=" + loaded + "/" + memory.keySet());
		}
		return out.toString().replace(", ", ",");
	}

	private long read(Varnode v) {
		if (v.isConstant()) {
			return v.getOffset() & mask(v.getSize());
		}
		return get(v.isUnique() ? unique : registers, v.getOffset(), v.getSize());
	}

	private static long mask(int size) {
		return size >= 8 ? -1 : (1L << 8 * size) - 1;
	}

	private static long signed(long value, int size) {
		int shift = 64 - 8 * size;
		return value << shift >> shift;
	}

	private void execute(Instruction instruction) throws Opaque {
		if (instruction == null) {
			throw new Opaque("no instruction");
		}
		PcodeOp[] ops = instruction.getPcode();
		next = instruction.getAddress().getOffset() + instruction.getLength();
		int index = 0;
		while (index < ops.length) {
			PcodeOp op = ops[index];
			int code = op.getOpcode();
			Varnode in0 = op.getNumInputs() > 0 ? op.getInput(0) : null;
			switch (code) {
				case PcodeOp.CBRANCH:
					if (read(op.getInput(1)) == 0) {
						index++;
						continue;
					}
				// fall through
				case PcodeOp.BRANCH:
					if (in0.isConstant()) {
						index += (int) in0.getOffset();
						continue;
					}
					next = in0.getOffset();
					return;
				case PcodeOp.CALL:
					next = in0.getOffset();
					return;
				case PcodeOp.BRANCHIND:
				case PcodeOp.CALLIND:
				case PcodeOp.RETURN:
					next = read(in0);
					return;
				case PcodeOp.CALLOTHER:
					throw new Opaque(
						currentProgram.getLanguage().getUserDefinedOpName((int) in0.getOffset()));
				case PcodeOp.LOAD: {
					long address = read(op.getInput(1));
					long value = 0;
					for (int i = 0; i < op.getOutput().getSize(); i++) {
						int b = memory.getOrDefault(address + i, 0);
						if (b == 0x100) {
							throw new Opaque("I/O read");
						}
						loaded.add(address + i);
						value |= (long) b << 8 * i;
					}
					write(op.getOutput(), value);
					break;
				}
				case PcodeOp.STORE: {
					long address = read(op.getInput(1));
					long value = read(op.getInput(2));
					for (int i = 0; i < op.getInput(2).getSize(); i++) {
						stored.put(address + i, (int) (value >>> 8 * i) & 0xff);
					}
					break;
				}
				default:
					write(op.getOutput(), evaluate(op));
			}
			index++;
		}
	}

	private void write(Varnode v, long value) {
		put(v.isUnique() ? unique : registers, v.getOffset(), v.getSize(), value);
	}

	private long evaluate(PcodeOp op) throws Opaque {
		int size = op.getInput(0).getSize();
		long a = read(op.getInput(0));
		long b = op.getNumInputs() > 1 ? read(op.getInput(1)) : 0;
		long sa = signed(a, size);
		long sb = op.getNumInputs() > 1 ? signed(b, op.getInput(1).getSize()) : 0;
		int bits = 8 * size;
		return switch (op.getOpcode()) {
			case PcodeOp.COPY, PcodeOp.INT_ZEXT -> a;
			case PcodeOp.INT_SEXT -> sa;
			case PcodeOp.INT_ADD -> a + b;
			case PcodeOp.INT_SUB -> a - b;
			case PcodeOp.INT_MULT -> a * b;
			case PcodeOp.INT_AND, PcodeOp.BOOL_AND -> a & b;
			case PcodeOp.INT_OR, PcodeOp.BOOL_OR -> a | b;
			case PcodeOp.INT_XOR, PcodeOp.BOOL_XOR -> a ^ b;
			case PcodeOp.INT_NEGATE -> ~a;
			case PcodeOp.INT_2COMP -> -a;
			case PcodeOp.BOOL_NEGATE -> a ^ 1;
			case PcodeOp.INT_LEFT -> b >= bits ? 0 : a << b;
			case PcodeOp.INT_RIGHT -> b >= bits ? 0 : a >>> b;
			case PcodeOp.INT_SRIGHT -> sa >> Math.min(b, bits - 1);
			case PcodeOp.INT_EQUAL -> a == b ? 1 : 0;
			case PcodeOp.INT_NOTEQUAL -> a != b ? 1 : 0;
			case PcodeOp.INT_LESS -> Long.compareUnsigned(a, b) < 0 ? 1 : 0;
			case PcodeOp.INT_LESSEQUAL -> Long.compareUnsigned(a, b) <= 0 ? 1 : 0;
			case PcodeOp.INT_SLESS -> sa < sb ? 1 : 0;
			case PcodeOp.INT_SLESSEQUAL -> sa <= sb ? 1 : 0;
			case PcodeOp.INT_CARRY -> Long.compareUnsigned(a + b & mask(size), a) < 0 ? 1 : 0;
			case PcodeOp.INT_SCARRY -> signed(sa + sb, size) != sa + sb ? 1 : 0;
			case PcodeOp.INT_SBORROW -> signed(sa - sb, size) != sa - sb ? 1 : 0;
			case PcodeOp.SUBPIECE -> a >>> 8 * b;
			case PcodeOp.PIECE -> a << 8 * op.getInput(1).getSize() | b;
			case PcodeOp.LZCOUNT -> Long.numberOfLeadingZeros(a) - (64 - bits);
			default -> throw new Opaque("p-code " + op.getMnemonic());
		};
	}
}
