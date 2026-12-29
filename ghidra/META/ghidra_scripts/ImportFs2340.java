// Builds a program from the output of "metaemu-cli export-ghidra".
//
// GUI: run it from the Script Manager and choose the export directory. With no
// program open it creates one in the project root.
// Headless: -postScript ImportFs2340.java EXPORT_DIR on any program that uses
// the language META:LE:32:HTP. Existing memory blocks are replaced.
//
// @category META
import java.io.ByteArrayInputStream;
import java.io.File;
import java.math.BigInteger;
import java.nio.file.Files;
import java.util.*;

import ghidra.app.cmd.disassemble.DisassembleCommand;
import ghidra.app.cmd.function.CreateFunctionCmd;
import ghidra.app.plugin.core.analysis.AutoAnalysisManager;
import ghidra.app.script.GhidraScript;
import ghidra.framework.model.DomainFolder;
import ghidra.program.database.ProgramDB;
import ghidra.program.model.address.*;
import ghidra.program.model.lang.*;
import ghidra.program.model.listing.*;
import ghidra.program.model.mem.*;
import ghidra.program.model.symbol.*;

public class ImportFs2340 extends GhidraScript {
	private static final String LANGUAGE = "META:LE:32:HTP";

	private static class Code {
		String name;
		Address start;
		int[] words;
		boolean[] wide;

		long base() {
			return start.getOffset();
		}

		boolean contains(long address) {
			return address >= base() && address < base() + 4L * words.length && (address & 3) == 0;
		}

		int word(long address) {
			return words[(int) ((address - base()) >> 2)];
		}
	}

	private Program program;
	private Memory memory;
	private AddressSpace codeSpace;
	private AddressSpace dataSpace;
	private byte[] image;
	private final List<Code> codes = new ArrayList<>();
	private final List<long[]> dataRanges = new ArrayList<>();
	private final Map<String, Long> globalPointers = new LinkedHashMap<>();
	private final Map<Long, String> entries = new LinkedHashMap<>();

	@Override
	protected void run() throws Exception {
		String[] args = getScriptArgs();
		File dir = args.length > 0 ? new File(args[0])
				: askDirectory("FS2340 export directory", "Import");
		image = Files.readAllBytes(new File(dir, "fs2340.bin").toPath());
		List<String> map = Files.readAllLines(new File(dir, "fs2340.map").toPath());

		program = currentProgram;
		boolean created = program == null;
		if (created) {
			Language language = getLanguage(new LanguageID(LANGUAGE));
			program = new ProgramDB("fs2340", language, language.getDefaultCompilerSpec(), this);
		}
		if (!program.getLanguageID().getIdAsString().equals(LANGUAGE)) {
			throw new IllegalArgumentException("the program must use language " + LANGUAGE);
		}
		int transaction = program.startTransaction("Import FS2340");
		boolean ok = false;
		try {
			build(map);
			ok = true;
		}
		finally {
			program.endTransaction(transaction, ok);
			if (created && !ok) {
				program.release(this);
			}
		}
		if (created) {
			DomainFolder root = state.getProject().getProjectData().getRootFolder();
			root.createFile("fs2340", program, monitor);
			openProgram(program);
			program.release(this);
		}
	}

	private void build(List<String> map) throws Exception {
		memory = program.getMemory();
		codeSpace = program.getAddressFactory().getDefaultAddressSpace();
		dataSpace = program.getLanguage().getDefaultDataSpace();
		for (MemoryBlock block : memory.getBlocks()) {
			memory.removeBlock(block, monitor);
		}
		for (String line : map) {
			monitor.checkCancelled();
			String[] f = line.trim().split("\\s+");
			switch (f[0]) {
				case "entry" -> entries.put(hex(f[1]), f[2]);
				case "gp" -> globalPointers.put(f[1], hex(f[2]));
				case "code" -> addCode(f);
				case "data" -> addData(f);
				case "bss" -> {
					MemoryBlock block = memory.createUninitializedBlock(f[1], data(hex(f[2])),
						hex(f[3]), false);
					block.setPermissions(true, true, false);
				}
				case "io" -> {
					MemoryBlock block = memory.createUninitializedBlock(f[1], data(hex(f[2])),
						hex(f[3]), false);
					block.setPermissions(true, true, false);
					block.setVolatile(true);
				}
				case "alias" -> {
					MemoryBlock block = memory.createByteMappedBlock(f[1], data(hex(f[2])),
						data(hex(f[4])), hex(f[3]), false);
					block.setPermissions(true, true, false);
				}
				default -> throw new IllegalArgumentException("unknown map record: " + line);
			}
		}
		setContext();
		// When this analyzer decides that a function does not return, it clears
		// the code after each call together with the instruction length marks.
		program.getOptions(Program.ANALYSIS_PROPERTIES)
				.setBoolean("Non-Returning Functions - Discovered", false);
		AutoAnalysisManager.getAnalysisManager(program).initializeOptions();
		findFunctions();
	}

	private static long hex(String text) {
		return Long.parseLong(text, 16);
	}

	private Address data(long offset) {
		return dataSpace.getAddress(offset);
	}

	private MemoryBlock addBlock(String space, String suffix, String name, AddressSpace base,
			long start, long length, long offset) throws Exception {
		AddressSpace target = base;
		if (!space.equals("-")) {
			String overlay = space + suffix;
			target = program.getAddressFactory().getAddressSpace(overlay);
			if (target == null) {
				target = program.createOverlaySpace(overlay, base);
			}
		}
		return memory.createInitializedBlock(name, target.getAddressInThisSpaceOnly(start),
			new ByteArrayInputStream(image, (int) offset, (int) length), length, monitor, false);
	}

	// code SPACE NAME START LENGTH OFFSET WIDEOFF
	private void addCode(String[] f) throws Exception {
		long length = hex(f[4]);
		int offset = (int) hex(f[5]);
		MemoryBlock block =
			addBlock(f[1], "_code", f[2], codeSpace, hex(f[3]), length, offset);
		block.setPermissions(true, false, true);

		Code code = new Code();
		code.name = f[2];
		code.start = block.getStart();
		code.words = new int[(int) (length / 4)];
		code.wide = new boolean[code.words.length];
		int bitmap = f[6].equals("-") ? -1 : (int) hex(f[6]);
		for (int i = 0; i < code.words.length; i++) {
			code.words[i] = read32(offset + 4 * i);
			code.wide[i] = bitmap >= 0 && (image[bitmap + i / 8] >> (i % 8) & 1) != 0;
		}
		codes.add(code);
	}

	// data SPACE NAME START LENGTH OFFSET
	private void addData(String[] f) throws Exception {
		MemoryBlock block =
			addBlock(f[1], "_data", f[2], dataSpace, hex(f[3]), hex(f[4]), hex(f[5]));
		block.setPermissions(true, true, false);
		dataRanges.add(new long[] { hex(f[5]), hex(f[4]) });
	}

	private int read32(int at) {
		return image[at] & 0xff | (image[at + 1] & 0xff) << 8 | (image[at + 2] & 0xff) << 16 |
			image[at + 3] << 24;
	}

	private void setContext() throws Exception {
		ProgramContext context = program.getProgramContext();
		Register wide = context.getRegister("wide");
		Register globalPointer = context.getRegister("A1GbP");
		for (Code code : codes) {
			monitor.setMessage("Marking instruction lengths in " + code.name);
			for (int i = 0; i < code.words.length;) {
				int end = i;
				while (end < code.words.length && code.wide[end] == code.wide[i]) {
					end++;
				}
				if (code.wide[i]) {
					context.setValue(wide, code.start.add(4L * i), code.start.add(4L * end - 1),
						BigInteger.ONE);
				}
				i = end;
			}
			for (Map.Entry<String, Long> gp : globalPointers.entrySet()) {
				if (code.name.startsWith(gp.getKey())) {
					context.setValue(globalPointer, code.start,
						code.start.add(4L * code.words.length - 1),
						BigInteger.valueOf(gp.getValue()));
				}
			}
		}
	}

	private Code codeAt(long address, Code from) {
		if (from != null && from.contains(address)) {
			return from;
		}
		for (Code code : codes) {
			if (code.start.getAddressSpace() == codeSpace && code.contains(address)) {
				return code;
			}
		}
		return null;
	}

	/** Saves the frame pointer or pushes registers, as functions with a frame start. */
	private static boolean isPrologue(int word) {
		if (word == 0xa3090c20) { // MOV D0FrT,A0FrP
			return true;
		}
		int op = word >>> 24;
		if (op == 0xb8 || op == 0xb9) { // MSETD/MSETL [A0StP++]
			return (word >>> 5 & 3) == 3 && (word >>> 14 & 31) == 0;
		}
		if (op == 0xb6 || op == 0xb7) { // SETD/SETL [A0StP+#n++]
			return (word >>> 5 & 3) == 3 && (word >>> 14 & 31) == 0 && (word & 0x81) == 0x81 &&
				(word >>> 8 & 0x20) == 0;
		}
		return false;
	}

	/** Instructions after which execution does not continue. */
	private static boolean endsFlow(int word) {
		return (word & 0xffffc01f) == 0xa3200000 && (word >>> 5 & 15) == 5 // MOV PC,D1RtP
			|| (word & 0xff00001f) == 0xa0000000 // B
			|| (word & 0xff000004) == 0xac000000; // JUMP
	}

	/**
	 * Functions are reached through direct calls, through MOVT/ADD constants and
	 * through tables in data. A constant only counts when its target looks like
	 * the start of a function.
	 */
	private void findFunctions() throws Exception {
		TreeMap<Address, Integer> starts = new TreeMap<>();
		Map<Address, Set<Address>> constants = new HashMap<>();
		Set<Address> boundaries = new HashSet<>();
		for (Map.Entry<Long, String> entry : entries.entrySet()) {
			Address address = codeSpace.getAddress(entry.getKey());
			program.getSymbolTable().createLabel(address, entry.getValue(), SourceType.IMPORTED);
			program.getSymbolTable().addExternalEntryPoint(address);
			starts.put(address, 1);
		}
		for (Code code : codes) {
			boolean ended = true;
			for (int i = 0; i < code.words.length; i += code.wide[i] ? 2 : 1) {
				if (ended && code.words[i] != -1) {
					boundaries.add(code.start.add(4L * i));
				}
				ended = code.words[i] == -1 || endsFlow(code.words[i]) ||
					code.words[i] == 0xa0fffffe && ended;
			}
		}
		int calls = 0;
		record Constant(long value, Code from, Address at) {}
		List<Constant> candidates = new ArrayList<>();
		for (Code code : codes) {
			monitor.checkCancelled();
			// Last MOVT per register: value and the slot it was seen in.
			long[] high = new long[128];
			int[] seen = new int[128];
			Arrays.fill(seen, -1000);
			for (int i = 0; i < code.words.length; i += code.wide[i] ? 2 : 1) {
				int word = code.words[i];
				long pc = code.base() + 4L * i;
				int op = word >>> 25;
				boolean address = op == 0x41;
				int unit = (address ? 2 : 0) + (word >>> 24 & 1);
				int reg = unit * 32 + (word >>> 19 & 31);
				long imm = word >>> 3 & 0xffff;
				if ((op == 0x01 || address) && (word & 7) == 5) {
					high[reg] = imm << 16;
					seen[reg] = i;
				}
				else if ((op == 0x01 || address) && (word & 5) == 0 && i - seen[reg] < 40) {
					long low = (word & 2) != 0 ? (short) imm : imm;
					candidates.add(new Constant(high[reg] + low & 0xffffffffL, code,
						code.start.add(4L * i)));
				}
				else if (word >>> 24 == 0xab) {
					long target = pc + ((long) (word << 8 >> 13) << 2) & 0xffffffffL;
					Code to = codeAt(target, code);
					if (to != null && to.word(target) != -1) {
						starts.merge(to.start.getAddressSpace().getAddress(target), 1,
							Integer::sum);
						calls++;
					}
				}
				else if (word >>> 24 == 0xac && (word & 4) != 0) {
					int[] units = { 3, 0, 1, 2 }; // A1 D0 D1 A0
					int from = units[word & 3] * 32 + (word >>> 19 & 31);
					Code to = codeAt(high[from] + imm, code);
					if (seen[from] >= i - 2 && to != null) {
						starts.merge(to.start.getAddressSpace().getAddress(high[from] + imm), 1,
							Integer::sum);
						calls++;
					}
				}
			}
		}
		for (Constant c : candidates) {
			addConstant(c.value, c.from, c.at, boundaries, starts, constants);
		}
		int inCode = constants.size();
		for (long[] range : dataRanges) {
			for (long at = range[0] + 3 & ~3L; at + 4 <= range[0] + range[1]; at += 4) {
				addConstant(read32((int) at) & 0xffffffffL, null, null, boundaries, starts,
					constants);
			}
		}
		println("function starts: " + starts.size() + " (" + calls + " direct calls, " + inCode +
			" constants in code, " + (constants.size() - inCode) + " more in data)");

		AddressSet set = new AddressSet();
		starts.keySet().forEach(a -> set.add(a));
		monitor.setMessage("Disassembling");
		new DisassembleCommand(set, null, true).applyTo(program, monitor);
		monitor.setMessage("Creating functions");
		AddressSet bodies = new AddressSet();
		for (Address start : starts.keySet()) {
			if (program.getListing().getInstructionAt(start) != null) {
				bodies.add(start);
			}
		}
		new CreateFunctionCmd(bodies, SourceType.ANALYSIS).applyTo(program, monitor);
		disassembleBranchTables();
		labelPointers(constants);
	}

	/**
	 * Switches add the scaled case number to the PC and land in a table of
	 * branches. The decompiler recovers the table, but it decodes targets that
	 * are not in the listing without their length marks.
	 */
	private void disassembleBranchTables() throws Exception {
		AddressSet tables = new AddressSet();
		for (Code code : codes) {
			for (int i = 0; i < code.words.length; i += code.wide[i] ? 2 : 1) {
				if ((code.words[i] & 0xfef841e1) != 0x840000a0 ||
					(code.words[i] >>> 14 & 31) != 16) {
					continue; // not ADDcc PC,CPCn,register
				}
				int at = i + (code.wide[i] ? 2 : 1);
				while (at < code.words.length && (code.words[at] & 0xff00001f) == 0xa0000000) {
					tables.add(code.start.add(4L * at));
					at += code.wide[at] ? 2 : 1;
				}
			}
		}
		new DisassembleCommand(tables, null, true).applyTo(program, monitor);
	}

	private void addConstant(long value, Code from, Address at, Set<Address> boundaries,
			Map<Address, Integer> starts, Map<Address, Set<Address>> constants) {
		Code to = codeAt(value, from);
		if (to == null) {
			return;
		}
		Address target = to.start.getAddressSpace().getAddress(value);
		if (!isPrologue(to.word(value)) || !boundaries.contains(target)) {
			// A function without a frame is accepted if direct calls confirm it.
			if (!starts.containsKey(target)) {
				return;
			}
		}
		starts.merge(target, 1, Integer::sum);
		Set<Address> sites = constants.computeIfAbsent(target, k -> new HashSet<>());
		if (at != null) {
			sites.add(at);
		}
	}

	/**
	 * The decompiler takes every constant pointer as a data address. A label
	 * with the name of the function at that address makes it print &name.
	 */
	private void labelPointers(Map<Address, Set<Address>> constants) throws Exception {
		SymbolTable symbols = program.getSymbolTable();
		ReferenceManager references = program.getReferenceManager();
		for (Map.Entry<Address, Set<Address>> entry : constants.entrySet()) {
			Address target = entry.getKey();
			Function function = program.getFunctionManager().getFunctionAt(target);
			if (function == null) {
				continue;
			}
			Address shadow = data(target.getOffset());
			if (memory.contains(shadow)) {
				symbols.createLabel(shadow, "fn_" + Long.toHexString(target.getOffset()),
					SourceType.ANALYSIS);
			}
			for (Address site : entry.getValue()) {
				if (program.getListing().getInstructionAt(site) != null) {
					references.addMemoryReference(site, target, RefType.DATA,
						SourceType.ANALYSIS, 0);
				}
			}
		}
	}
}
