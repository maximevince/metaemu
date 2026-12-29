#!/bin/bash
# Shared Ghidra project of the FS2340 firmware, for several people or agents.
#
#   project.sh build                 create and analyse the project (3 minutes)
#   project.sh apply                 put ghidra/annotations/*.tsv into it
#   project.sh query OUT COMMAND...  look things up, see tools/scripts/Query.java
#   project.sh run SCRIPT ARG...     run any script on a private copy
#   project.sh dump                  refresh the text dump in WORKSPACE/work/ghidra/text
#   project.sh path                  print the project file to open in the GUI
#
# The project lives outside the source tree, in $FS2340_GHIDRA (default
# WORKSPACE/work/ghidra). "apply" takes a lock; "query" and "run" work on a
# private copy that is removed afterwards, so any number can run together.
# Nothing is written to the user's own Ghidra settings.
set -eu
here=$(cd "$(dirname "$0")/.." && pwd)
if [ -z "${FS2340_GHIDRA:-}" ]; then
  up=$here
  while [ "$up" != / ] && [ ! -d "$up/work/fs2340-0082" ]; do up=$(dirname "$up"); done
  [ "$up" != / ] || { echo "set FS2340_GHIDRA to the shared directory" >&2; exit 1; }
  FS2340_GHIDRA=$up/work/ghidra
fi
root=$FS2340_GHIDRA
ghidra=${GHIDRA_HOME:-/opt/ghidra}
mkdir -p "$root"

# A copy of the language module per version, so that worktrees with a different
# module do not disturb each other.
settings() {
  local sum
  sum=$(cd "$here/META" && find . -type f ! -name '*.sla' ! -name '*.lock' -print0 | sort -z | xargs -0 cat | md5sum | cut -c1-10)
  export XDG_CONFIG_HOME=$root/settings-$sum/config XDG_CACHE_HOME=$root/settings-$sum/cache
  local version; version=$(sed -n 's/^application.version=//p' "$ghidra/Ghidra/application.properties")_$(sed -n 's/^application.release.name=//p' "$ghidra/Ghidra/application.properties")
  local ext=$XDG_CONFIG_HOME/ghidra/ghidra_$version/Extensions
  exec 8>"$root/settings.lock"; flock 8
  if [ ! -f "$ext/META/data/languages/meta.sla" ]; then
    mkdir -p "$ext" "$XDG_CACHE_HOME"
    rm -rf "$ext/META"; cp -r "$here/META" "$ext/META"
    "$ghidra/support/sleigh" "$ext/META/data/languages/meta.slaspec" > "$root/sleigh.log" 2>&1
  fi
  flock -u 8
}

headless() { "$ghidra/support/analyzeHeadless" "$@"; }
# Script output only; anything else goes to the log.
output() { tee "$1" | sed -n 's/^INFO  [A-Za-z0-9]*\.java> \(.*\) (GhidraScript) *$/\1/p; /^ERROR/p; /^\tat .*\.java:/p'; }
scripts="$here/tools/scripts"

private_copy() {
  exec 9>"$root/project.lock"; flock -s 9
  copy=$(mktemp -d "$root/copy.XXXXXX"); trap 'rm -rf "$copy"' EXIT
  cp -r "$root/project/fs2340.gpr" "$root/project/fs2340.rep" "$copy/"
  flock -u 9
}

cmd=${1:-help}; [ $# -gt 0 ] && shift
case $cmd in
  build)
    [ -d "$root/export" ] || { echo "first run: metaemu-cli export-ghidra --extracted DIR --out $root/export" >&2; exit 1; }
    settings
    exec 9>"$root/project.lock"; flock 9
    [ ! -e "$root/project" ] || { echo "$root/project exists; move it away first" >&2; exit 1; }
    mkdir "$root/project"
    headless "$root/project" fs2340 -import "$root/export/fs2340.map" -loader BinaryLoader \
      -processor META:LE:32:HTP -preScript ImportFs2340.java "$root/export" \
      -scriptPath "$scripts" -postScript ApplyAnnotations.java "$here/annotations" 2>&1 | output "$root/build.log" ;;
  apply)
    settings
    exec 9>"$root/project.lock"; flock 9
    headless "$root/project" fs2340 -process fs2340.map -noanalysis -scriptPath "$scripts" \
      -postScript ApplyAnnotations.java "$here/annotations" 2>&1 | output "$root/apply.log" ;;
  query|run)
    settings; private_copy
    [ "$cmd" = run ] && { script=$1; shift; } || script=Query.java
    headless "$copy" fs2340 -process fs2340.map -noanalysis -readOnly \
      -scriptPath "$scripts;$(dirname "$script")" -postScript "$(basename "$script")" "$@" 2>&1 | output "$copy/log" ;;
  dump)
    settings; private_copy
    mkdir "$copy/text"; mkdir -p "$root/text"
    headless "$copy" fs2340 -process fs2340.map -noanalysis -readOnly \
      -scriptPath "$scripts" -postScript Dump.java "$copy/text" 2>&1 | output "$copy/log"
    mv "$copy"/text/* "$root/text/" ;;
  path) echo "$root/project/fs2340.gpr" ;;
  *) sed -n '2,16s/^# \{0,1\}//p' "$0" ;;
esac
