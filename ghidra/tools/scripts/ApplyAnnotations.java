// Applies the text annotations of the FS2340 firmware to the open program.
//
// Argument: a directory with *.tsv files. Each line has four tab-separated
// fields, KIND ADDRESS NAME TEXT; lines that start with # are comments.
//
//   func   code address  name  comment    create or rename a function
//   proto  code address  -     C prototype
//   label  code or data address  name  comment
//   note   code address  -     comment before one instruction
//
// Code addresses are execution PCs, data addresses have bit 31 set, and
// peripheral registers are written as they are. "data:" in front of an address
// forces the data space; "OLY5_code:" names an overlay block. Existing names from analysis are replaced, names
// given by hand are kept and reported.
//
// @category META
import java.io.File;
import java.nio.file.Files;
import java.util.*;

import ghidra.app.cmd.function.ApplyFunctionSignatureCmd;
import ghidra.app.script.GhidraScript;
import ghidra.app.util.parser.FunctionSignatureParser;
import ghidra.program.model.address.Address;
import ghidra.program.model.data.FunctionDefinitionDataType;
import ghidra.program.model.listing.*;
import ghidra.program.model.symbol.*;

public class ApplyAnnotations extends GhidraScript {
	@Override
	protected void run() throws Exception {
		File[] files = new File(getScriptArgs()[0]).listFiles((d, n) -> n.endsWith(".tsv"));
		Arrays.sort(files);
		int count = 0;
		int bad = 0;
		for (File file : files) {
			int line = 0;
			for (String text : Files.readAllLines(file.toPath())) {
				line++;
				if (text.isBlank() || text.startsWith("#")) {
					continue;
				}
				String[] f = text.split("\t", 4);
				String problem;
				try {
					problem = f.length < 3 ? "needs 3 or 4 fields"
							: apply(f[0], f[1], f[2], f.length > 3 ? f[3] : "");
				}
				catch (Exception e) {
					problem = e.toString();
				}
				if (problem != null) {
					println(file.getName() + ":" + line + ": " + problem);
					bad++;
				}
				count++;
			}
		}
		println(count + " annotations, " + bad + " problems");
	}

	private String apply(String kind, String where, String name, String text) throws Exception {
		Address a = address(where, kind);
		if (a == null) {
			return "no memory at " + where;
		}
		switch (kind) {
			case "func" -> {
				Function f = getFunctionAt(a);
				if (f == null) {
					if (getInstructionAt(a) == null) {
						disassemble(a);
					}
					f = createFunction(a, name);
				}
				if (f == null) {
					return "cannot create a function at " + where;
				}
				String problem = rename(f.getSymbol(), name);
				if (!text.isEmpty()) {
					f.setComment(text);
				}
				Address pointer = currentProgram.getLanguage().getDefaultDataSpace().getAddress(a.getOffset());
				Symbol p = currentProgram.getSymbolTable().getPrimarySymbol(pointer);
				if (p != null && p.getName().startsWith("fn_")) {
					p.setName("fn_" + name, SourceType.USER_DEFINED);
				}
				return problem;
			}
			case "proto" -> {
				Function f = getFunctionAt(a);
				if (f == null) {
					return "no function at " + where;
				}
				String sig = text.contains("(") && !text.matches(".*\\b" + f.getName() + "\\s*\\(.*")
					? text.replaceFirst("\\(", " " + f.getName() + "(") : text;
				FunctionDefinitionDataType d = new FunctionSignatureParser(
					currentProgram.getDataTypeManager(), null).parse(f.getSignature(), sig);
				d.setName(f.getName());
				ApplyFunctionSignatureCmd c = new ApplyFunctionSignatureCmd(a, d, SourceType.USER_DEFINED);
				return c.applyTo(currentProgram) ? null : c.getStatusMsg();
			}
			case "label" -> {
				Symbol s = getSymbolAt(a);
				String problem = null;
				if (s == null || s.isDynamic()) {
					createLabel(a, name, true, SourceType.USER_DEFINED);
				}
				else {
					problem = rename(s, name);
				}
				if (!text.isEmpty()) {
					setPlateComment(a, text);
				}
				return problem;
			}
			case "note" -> setPreComment(a, text);
			default -> {
				return "unknown kind " + kind;
			}
		}
		return null;
	}

	private String rename(Symbol s, String name) throws Exception {
		if (s.getName().equals(name)) {
			return null;
		}
		if (s.getSource() == SourceType.USER_DEFINED && !s.getName().startsWith("fn_")) {
			String old = s.getName();
			s.setName(name, SourceType.USER_DEFINED);
			return "replaced earlier name " + old + " by " + name;
		}
		s.setName(name, SourceType.USER_DEFINED);
		return null;
	}

	private Address address(String s, String kind) {
		if (s.startsWith("OLY")) {
			String[] f = s.split(":", 2);
			var space = currentProgram.getAddressFactory().getAddressSpace(f[0]);
			Address a = space == null ? null : space.getAddress(Long.parseLong(f[1], 16));
			return a != null && currentProgram.getMemory().contains(a) ? a : null;
		}
		boolean data = s.startsWith("data:");
		long v = Long.parseLong(s.replaceFirst("^(data|code):", "").replaceFirst("^0x", ""), 16);
		Address code = currentProgram.getAddressFactory().getDefaultAddressSpace().getAddress(v);
		Address ram = currentProgram.getLanguage().getDefaultDataSpace().getAddress(v);
		if (!kind.equals("label")) {
			return currentProgram.getMemory().contains(code) ? code : null;
		}
		if (s.startsWith("code:")) {
			return code;
		}
		return data || currentProgram.getMemory().contains(ram) || v < 0x10000000L ? ram : code;
	}
}
