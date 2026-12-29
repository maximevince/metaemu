// Answers questions about the FS2340 program from the command line.
//
// Arguments: OUTPUT_FILE COMMAND ARG... [, COMMAND ARG...]
//   dec ADDR...       decompile the functions that contain these addresses
//   dis ADDR COUNT    instructions
//   xref ADDR...      references to an address, in either space
//   callers ADDR [N]  call tree upwards, N levels (default 4)
//   calls ADDR        functions called
//   const VALUE...    instructions with this resolved constant or reference
//   str REGEX         strings in data that match, with their references
//   name REGEX        functions and labels whose name matches
//
// @category META
import java.io.*;
import java.util.*;
import java.util.regex.Pattern;

import ghidra.app.decompiler.*;
import ghidra.app.script.GhidraScript;
import ghidra.program.model.address.*;
import ghidra.program.model.listing.*;
import ghidra.program.model.mem.MemoryBlock;
import ghidra.program.model.symbol.*;

public class Query extends GhidraScript {
	private PrintWriter out;
	private AddressSpace code;
	private AddressSpace ram;
	private DecompInterface decompiler;

	@Override
	protected void run() throws Exception {
		String[] args = getScriptArgs();
		code = currentProgram.getAddressFactory().getDefaultAddressSpace();
		ram = currentProgram.getLanguage().getDefaultDataSpace();
		try (PrintWriter w = new PrintWriter(args[0])) {
			out = w;
			List<String> command = new ArrayList<>();
			for (int i = 1; i <= args.length; i++) {
				if (i == args.length || args[i].equals(",")) {
					if (!command.isEmpty()) {
						run(command.get(0), command.subList(1, command.size()));
					}
					command.clear();
				}
				else {
					command.add(args[i]);
				}
			}
		}
	}

	private void run(String c, List<String> a) throws Exception {
		out.println("==== " + c + " " + String.join(" ", a));
		switch (c) {
			case "dec" -> {
				for (String s : a) {
					decompile(value(s));
				}
			}
			case "dis" -> {
				Instruction i = currentProgram.getListing().getInstructionContaining(code.getAddress(value(a.get(0))));
				for (int n = Integer.parseInt(a.get(1)); n > 0 && i != null; n--, i = i.getNext()) {
					out.println(line(i));
				}
			}
			case "xref" -> {
				for (String s : a) {
					out.println("-- " + s);
					references(value(s));
				}
			}
			case "callers" -> callers(getFunctionContaining(code.getAddress(value(a.get(0)))),
				a.size() > 1 ? Integer.parseInt(a.get(1)) : 4, "", new HashSet<>());
			case "calls" -> {
				Function f = getFunctionContaining(code.getAddress(value(a.get(0))));
				for (Function g : f.getCalledFunctions(monitor)) {
					out.println(g.getEntryPoint() + " " + g.getName());
				}
			}
			case "const" -> constants(a);
			case "str" -> strings(Pattern.compile(a.get(0), Pattern.CASE_INSENSITIVE));
			case "name" -> {
				Pattern p = Pattern.compile(a.get(0), Pattern.CASE_INSENSITIVE);
				for (Symbol s : currentProgram.getSymbolTable().getAllSymbols(false)) {
					if (p.matcher(s.getName()).find()) {
						out.println(s.getAddress() + " " + s.getName() + " " + s.getSymbolType());
					}
				}
			}
			default -> out.println("unknown command");
		}
	}

	private static long value(String s) {
		return Long.parseLong(s.replaceFirst("^0x", ""), 16);
	}

	private String line(Instruction i) {
		Function f = getFunctionContaining(i.getAddress());
		return i.getAddress() + "  " + (f == null ? "-" : f.getName()) + "  " + i;
	}

	private void decompile(long v) throws Exception {
		Function f = getFunctionContaining(code.getAddress(v));
		if (f == null) {
			out.printf("// no function at %08x%n", v);
			return;
		}
		if (decompiler == null) {
			decompiler = new DecompInterface();
			decompiler.openProgram(currentProgram);
		}
		DecompileResults r = decompiler.decompileFunction(f, 60, monitor);
		out.println("// " + f.getEntryPoint());
		out.println(r.decompileCompleted() ? r.getDecompiledFunction().getC() : r.getErrorMessage());
	}

	private void references(long v) {
		for (AddressSpace space : new AddressSpace[] { code, ram }) {
			for (Reference r : getReferencesTo(space.getAddress(v))) {
				Instruction i = getInstructionAt(r.getFromAddress());
				out.println("  " + r.getReferenceType() + "  "
					+ (i != null ? line(i) : r.getFromAddress() + "  (data)"));
			}
		}
		// Words in data that hold the value (tables of function pointers).
		byte[] b = { (byte) v, (byte) (v >> 8), (byte) (v >> 16), (byte) (v >> 24) };
		Address at = ram.getMinAddress();
		for (int n = 0; n < 50; n++) {
			at = currentProgram.getMemory().findBytes(at, ram.getMaxAddress(), b, null, true, monitor);
			if (at == null) {
				break;
			}
			if ((at.getOffset() & 3) == 0) {
				MemoryBlock block = currentProgram.getMemory().getBlock(at);
				if (!block.isMapped()) {
					out.println("  WORD  " + at + "  in " + block.getName());
				}
			}
			at = at.next();
		}
	}

	private void callers(Function f, int depth, String indent, Set<Function> seen) {
		if (f == null) {
			out.println(indent + "none");
			return;
		}
		out.println(indent + f.getEntryPoint() + " " + f.getName());
		if (depth == 0 || !seen.add(f)) {
			return;
		}
		Set<Function> direct = f.getCallingFunctions(monitor);
		for (Function g : direct) {
			callers(g, depth - 1, indent + "  ", seen);
		}
		if (direct.isEmpty()) {
			out.println(indent + "  no direct calls; references:");
			references(f.getEntryPoint().getOffset());
		}
	}

	private void constants(List<String> a) {
		Set<Long> want = new HashSet<>();
		for (String s : a) {
			want.add(value(s));
		}
		InstructionIterator it = currentProgram.getListing().getInstructions(true);
		while (it.hasNext()) {
			Instruction i = it.next();
			boolean hit = false;
			for (Reference r : i.getReferencesFrom()) {
				hit |= want.contains(r.getToAddress().getOffset());
			}
			for (int k = 0; k < i.getNumOperands() && !hit; k++) {
				for (Object o : i.getOpObjects(k)) {
					hit |= o instanceof ghidra.program.model.scalar.Scalar s && want.contains(s.getUnsignedValue());
				}
			}
			if (hit) {
				out.println(line(i));
			}
		}
	}

	private void strings(Pattern p) throws Exception {
		for (MemoryBlock block : currentProgram.getMemory().getBlocks()) {
			if (!block.isInitialized() || block.isMapped() || block.getStart().getAddressSpace() != ram && !block.isOverlay()) {
				continue;
			}
			byte[] b = new byte[(int) block.getSize()];
			block.getBytes(block.getStart(), b);
			for (int i = 0, start = 0; i < b.length; i++) {
				if (b[i] >= 0x20 && b[i] < 0x7f) {
					continue;
				}
				if (i - start >= 4) {
					String s = new String(b, start, i - start, "US-ASCII");
					if (p.matcher(s).find()) {
						Address at = block.getStart().add(start);
						out.println(at + "  \"" + (s.length() > 160 ? s.substring(0, 160) : s) + "\"");
						references(at.getOffset());
					}
				}
				start = i + 1;
			}
		}
	}
}
