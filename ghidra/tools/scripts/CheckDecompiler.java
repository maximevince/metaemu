// Decompiles every function and counts the ones that show a problem.
//
// Usage: CheckDecompiler.java REPORT
//
// @category META
import java.io.*;
import java.util.*;
import java.util.concurrent.ConcurrentLinkedQueue;

import ghidra.app.decompiler.*;
import ghidra.app.decompiler.parallel.*;
import ghidra.app.script.GhidraScript;
import ghidra.program.model.listing.*;
import ghidra.util.task.TaskMonitor;

public class CheckDecompiler extends GhidraScript {
	private static final String[] MARKS = { "halt_baddata", "Bad instruction",
		"Could not recover jumptable", "overlaps instruction", "Type propagation", "in_stack_",
		"unaff_", "extraout_", "dsp(", "rd_pop", "Removing unreachable" };

	@Override
	protected void run() throws Exception {
		Map<String, Integer> counts = new TreeMap<>();
		Queue<String> lines = new ConcurrentLinkedQueue<>();
		DecompilerCallback<Integer> callback = new DecompilerCallback<>(currentProgram,
			d -> d.openProgram(currentProgram)) {
			@Override
			public Integer process(DecompileResults results, TaskMonitor m) {
				Function function = results.getFunction();
				if (!results.decompileCompleted() || results.getDecompiledFunction() == null) {
					lines.add("failed " + function.getEntryPoint() + " " +
						String.valueOf(results.getErrorMessage()).trim().replace('\n', ' '));
					return 0;
				}
				String text = results.getDecompiledFunction().getC();
				for (String mark : MARKS) {
					if (text.contains(mark)) {
						lines.add(mark + " " + function.getEntryPoint());
					}
				}
				return 0;
			}
		};
		callback.setTimeout(60);
		int functions = currentProgram.getFunctionManager().getFunctionCount();
		try {
			List<Function> all = new ArrayList<>();
			currentProgram.getFunctionManager().getFunctions(true).forEach(all::add);
			ParallelDecompiler.decompileFunctions(callback, all, monitor);
		}
		finally {
			callback.dispose();
		}
		try (PrintWriter out = new PrintWriter(report())) {
			for (String line : new TreeSet<>(lines)) {
				out.println(line);
				counts.merge(line.replaceAll(" [A-Z0-9a-z_]*:+[0-9a-f]+.*", ""), 1, Integer::sum);
			}
		}
		Iterator<Bookmark> errors =
			currentProgram.getBookmarkManager().getBookmarksIterator(BookmarkType.ERROR);
		int bad = 0;
		while (errors.hasNext()) {
			errors.next();
			bad++;
		}
		println("functions: " + functions + ", instructions: " +
			currentProgram.getListing().getNumInstructions() + ", error bookmarks: " + bad);
		println("functions with: " + counts);
	}

	private String report() {
		return getScriptArgs()[0];
	}
}
