// Writes one line per instruction: ADDRESS WORD LENGTH TEXT | FLOW TARGETS
//
// Usage: DumpInstructions.java OUTPUT [ADDRESS_LIST]
// Without a list it writes every instruction in the listing. With a list (one
// hexadecimal `code` address per line) it writes those addresses, after
// disassembling the ones that are not in the listing yet.
//
// @category META
import java.io.*;
import java.nio.file.*;
import java.util.*;

import ghidra.app.cmd.disassemble.DisassembleCommand;
import ghidra.app.script.GhidraScript;
import ghidra.program.model.address.*;
import ghidra.program.model.listing.Instruction;

public class DumpInstructions extends GhidraScript {
	@Override
	protected void run() throws Exception {
		String[] args = getScriptArgs();
		int bad = 0;
		int count = 0;
		try (PrintWriter out = new PrintWriter(new BufferedWriter(new FileWriter(args[0])))) {
			if (args.length > 1) {
				AddressSet missing = new AddressSet();
				List<Address> list = new ArrayList<>();
				for (String line : Files.readAllLines(Path.of(args[1]))) {
					Address at = currentProgram.getAddressFactory().getDefaultAddressSpace()
							.getAddress(Long.parseLong(line.trim(), 16));
					list.add(at);
					if (getInstructionAt(at) == null) {
						missing.add(at);
					}
				}
				new DisassembleCommand(missing, missing, false).applyTo(currentProgram, monitor);
				for (Address at : list) {
					Instruction instruction = getInstructionAt(at);
					if (instruction == null) {
						out.println(at + " 0 0 BAD |");
						bad++;
						continue;
					}
					print(out, instruction);
					count++;
				}
			}
			else {
				for (Instruction i : currentProgram.getListing().getInstructions(true)) {
					print(out, i);
					count++;
				}
			}
		}
		println("instructions: " + count + ", undecodable: " + bad);
	}

	private void print(PrintWriter out, Instruction i) throws Exception {
		out.println(i.getAddress() + " " + Integer.toHexString(i.getInt(0)) + " " +
			i.getLength() + " " + i + " | " +
			String.join(" ", Arrays.stream(i.getFlows()).map(Address::toString).toList()));
	}
}
