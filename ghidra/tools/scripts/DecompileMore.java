// Creates functions at the given entry points, then decompiles a whole address space.
// For code that is only reached through pointers or calls between modules, such
// as the DAB overlay. Use it on a private copy (project.sh run).
//
// Arguments: OUT SPACE ENTRIES, where ENTRIES is a file with one hexadecimal
// address per line, for example "oly5.c OLY5_code entries.txt".
//
// @category META
import java.io.*;
import java.nio.file.*;

import ghidra.app.decompiler.*;
import ghidra.app.script.GhidraScript;
import ghidra.program.model.address.*;
import ghidra.program.model.listing.*;

public class DecompileMore extends GhidraScript {
	@Override
	protected void run() throws Exception {
		String[] args = getScriptArgs();
		AddressSpace space = currentProgram.getAddressFactory().getAddressSpace(args[1]);
		for (String line : Files.readAllLines(Paths.get(args[2]))) {
			if (line.isBlank()) {
				continue;
			}
			Address a = space.getAddress(Long.parseLong(line.trim(), 16));
			if (getInstructionAt(a) == null) {
				disassemble(a);
			}
			if (getFunctionAt(a) == null && createFunction(a, null) == null) {
				println("no function at " + a);
			}
		}
		analyzeChanges(currentProgram);
		DecompInterface d = new DecompInterface();
		d.openProgram(currentProgram);
		int n = 0;
		try (PrintWriter w = new PrintWriter(args[0])) {
			for (Function f : currentProgram.getFunctionManager().getFunctions(
					new AddressSet(space.getMinAddress(), space.getMaxAddress()), true)) {
				DecompileResults r = d.decompileFunction(f, 60, monitor);
				w.println("// " + f.getEntryPoint());
				w.println(r.decompileCompleted() ? r.getDecompiledFunction().getC() : "// " + r.getErrorMessage());
				n++;
			}
		}
		d.dispose();
		println(n + " functions");
	}
}
