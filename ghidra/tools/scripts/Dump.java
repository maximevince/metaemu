// Writes the whole program as text, for searching without starting Ghidra:
// OUT/listing.txt (address, function, instruction) and OUT/decompiled.c.
//
// Argument: the output directory.
//
// @category META
import java.io.*;
import java.util.*;
import java.util.concurrent.*;

import ghidra.app.decompiler.*;
import ghidra.app.script.GhidraScript;
import ghidra.program.model.listing.*;
import ghidra.util.task.TaskMonitor;

public class Dump extends GhidraScript {
	@Override
	protected void run() throws Exception {
		File dir = new File(getScriptArgs()[0]);
		try (PrintWriter w = new PrintWriter(new BufferedWriter(new FileWriter(new File(dir, "listing.txt"))))) {
			InstructionIterator it = currentProgram.getListing().getInstructions(true);
			while (it.hasNext()) {
				Instruction i = it.next();
				Function f = getFunctionContaining(i.getAddress());
				String note = i.getComment(CodeUnit.PRE_COMMENT);
				w.println(i.getAddress().toString().replace("code:", "") + "  "
					+ (f == null ? "-" : f.getName()) + "  " + i
					+ (note == null ? "" : "  ; " + note.replace('\n', ' ')));
			}
		}
		List<Function> functions = new ArrayList<>();
		currentProgram.getFunctionManager().getFunctions(true).forEach(functions::add);
		String[] text = new String[functions.size()];
		int workers = 6;
		ExecutorService pool = Executors.newFixedThreadPool(workers);
		List<Future<?>> done = new ArrayList<>();
		for (int k = 0; k < workers; k++) {
			int first = k;
			done.add(pool.submit(() -> {
				DecompInterface d = new DecompInterface();
				d.openProgram(currentProgram);
				for (int i = first; i < text.length; i += workers) {
					Function f = functions.get(i);
					DecompileResults r = d.decompileFunction(f, 30, TaskMonitor.DUMMY);
					text[i] = "// " + f.getEntryPoint() + "\n" + (r.decompileCompleted()
							? r.getDecompiledFunction().getC() : "// " + r.getErrorMessage() + "\n");
				}
				d.dispose();
			}));
		}
		for (Future<?> f : done) {
			f.get();
		}
		pool.shutdown();
		try (PrintWriter w = new PrintWriter(new BufferedWriter(new FileWriter(new File(dir, "decompiled.c"))))) {
			for (String s : text) {
				w.println(s);
			}
		}
		println(functions.size() + " functions");
	}
}
