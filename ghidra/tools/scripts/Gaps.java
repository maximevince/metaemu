// Disassembles the parts of the code blocks that analysis did not reach and
// prints what is found there. Use it on a private copy (project.sh run).
//
// Argument: an output file. Each run of new instructions starts with "##".
//
// @category META
import java.io.*;

import ghidra.app.script.GhidraScript;
import ghidra.program.model.address.*;
import ghidra.program.model.listing.*;
import ghidra.program.model.mem.MemoryBlock;

public class Gaps extends GhidraScript {
	@Override
	protected void run() throws Exception {
		Listing listing = currentProgram.getListing();
		AddressSet left = new AddressSet();
		for (MemoryBlock b : currentProgram.getMemory().getBlocks()) {
			if (b.isExecute() && b.isInitialized()) {
				left.add(b.getStart(), b.getEnd());
			}
		}
		long all = left.getNumAddresses();
		InstructionIterator it = listing.getInstructions(left, true);
		AddressSet used = new AddressSet();
		while (it.hasNext()) {
			Instruction i = it.next();
			used.add(i.getMinAddress(), i.getMaxAddress());
		}
		left.delete(used);
		println("not disassembled: " + left.getNumAddresses() + " of " + all + " addresses in " + left.getNumAddressRanges() + " gaps");
		try (PrintWriter w = new PrintWriter(args0())) {
			for (AddressRange r : left.getAddressRanges()) {
				Address a = r.getMinAddress();
				boolean head = false;
				while (a != null && a.compareTo(r.getMaxAddress()) <= 0) {
					Instruction i = getInstructionAt(a);
					if (i == null) {
						disassemble(a);
						i = getInstructionAt(a);
					}
					if (i == null) {
						a = a.addNoWrap(4);
						head = false;
						continue;
					}
					if (!head) {
						w.println("## " + a);
						head = true;
					}
					w.println(i.getAddress() + "  " + i);
					a = i.getMaxAddress().addNoWrap(1);
				}
			}
		}
	}

	private String args0() {
		return getScriptArgs()[0];
	}
}
