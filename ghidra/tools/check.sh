#!/bin/sh
# Check the META module against binutils and, with a state trace, against the
# emulator.
#
# usage: check.sh EXPORT_DIR WORK_DIR [STATE_TRACE]
#
# Uses its own Ghidra settings in WORK_DIR. GHIDRA_HOME defaults to /opt/ghidra.
set -eu
export_dir=$(realpath "$1")
mkdir -p "$2"
work=$(realpath "$2")
trace=${3:+$(realpath "$3")}
here=$(dirname "$(realpath "$0")")
ghidra=${GHIDRA_HOME:-/opt/ghidra}

version=$(sed -n 's/^application.version=//p' "$ghidra/Ghidra/application.properties")
release=$(sed -n 's/^application.release.name=//p' "$ghidra/Ghidra/application.properties")
export XDG_CONFIG_HOME="$work/config" XDG_CACHE_HOME="$work/cache"
extensions="$XDG_CONFIG_HOME/ghidra/ghidra_${version}_$release/Extensions"
mkdir -p "$extensions" "$XDG_CACHE_HOME" "$work/include/opcode" "$work/project"
ln -sfn "$here/../META" "$extensions/META"

for header in sysdep.h disassemble.h opintl.h opcode/metag.h; do
	: > "$work/include/$header"
done
${CC:-cc} -w -I "$work/include" -o "$work/metag_words" "$here/metag_words.c"

headless() {
	"$ghidra/support/analyzeHeadless" "$work/project" check "$@" > "$work/headless.log" 2>&1 || true
	if grep -E 'ERROR (REPORT|Abort)' "$work/headless.log"; then exit 1; fi
	sed -n 's/^INFO  \([A-Za-z0-9]*\.java> .*\) (GhidraScript).*/\1/p' "$work/headless.log"
}

headless -import "$export_dir/fs2340.map" -loader BinaryLoader -processor META:LE:32:HTP \
	-noanalysis -overwrite -postScript ImportFs2340.java "$export_dir"
headless -process fs2340.map -noanalysis -readOnly -scriptPath "$here/scripts" \
	-postScript DumpInstructions.java "$work/listing.txt"
python3 "$here/compare_disassembly.py" "$work/listing.txt" "$work/metag_words" $trace
if [ -n "$trace" ]; then
	headless -process fs2340.map -noanalysis -readOnly -scriptPath "$here/scripts" \
		-postScript CheckSemantics.java "$trace" "$work/semantics.txt"
	echo "details: $work/semantics.txt"
fi
