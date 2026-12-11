#!/usr/bin/env bash
# The files this repository copied from gsim-core are still gsim-core's, byte for byte.
#
# gsim-core#170, rule 2: a copy declares its source, and something fails when they diverge. The
# skills every repository must follow (gsim-core#158, #170) are written once, in gsim-core, and
# copied into each repository so that an agent working in a fresh clone has their text. A copy
# nobody checks is a second source of truth, so this compares every listed file with gsim-core's
# default branch.
#
# The list is `.agents/skills/COPIED_FROM_GSIM_CORE`: one repository-relative path per line, the
# same path in both repositories. Blank lines and `#` comments are ignored. This script is itself
# a copy and lists itself.
#
# It never passes vacuously. It fails when the list is missing or empty, when a listed file is
# missing here, when gsim-core's copy cannot be fetched, and when it compared nothing.
#
# GSIM_CORE_RAW_BASE overrides where gsim-core's files are read from (any URL curl reads,
# file:// included). gsim-core's own CI uses that to show this script failing; nothing else
# should set it.
set -euo pipefail

cd "$(git rev-parse --show-toplevel)"

readonly LIST=".agents/skills/COPIED_FROM_GSIM_CORE"
readonly BASE="${GSIM_CORE_RAW_BASE:-https://raw.githubusercontent.com/GLODI-Engineering/gsim-core/master}"

fail=0
hint() { printf '  hint: %s\n' "$1"; }

if [ ! -f "$LIST" ]; then
  echo "✗ $LIST does not exist"
  hint "list the files copied from gsim-core there, one path per line"
  exit 1
fi

scratch=$(mktemp -d)
trap 'rm -rf "$scratch"' EXIT

compared=0
while IFS= read -r raw || [ -n "$raw" ]; do
  path="${raw%%#*}"
  path="$(printf '%s' "$path" | sed -e 's/^[[:space:]]*//' -e 's/[[:space:]]*$//')"
  [ -n "$path" ] || continue

  if [ ! -f "$path" ]; then
    echo "✗ $path is listed and not present"
    fail=1
    continue
  fi
  upstream="$scratch/upstream"
  if ! curl -fsSL --retry 2 -o "$upstream" "$BASE/$path"; then
    echo "✗ $path: could not read gsim-core's copy at $BASE/$path"
    fail=1
    continue
  fi
  if cmp -s "$path" "$upstream"; then
    echo "✓ $path"
  else
    echo "✗ $path differs from gsim-core's"
    diff -u "$upstream" "$path" | head -20 | sed 's/^/    /' || true
    fail=1
  fi
  compared=$((compared + 1))
done <"$LIST"

if [ "$compared" -eq 0 ] && [ "$fail" -eq 0 ]; then
  echo "✗ $LIST lists no file, so nothing was compared"
  fail=1
fi

if [ "$fail" -ne 0 ]; then
  hint "copy the file again from gsim-core's default branch; a change to it is made in gsim-core first"
  exit 1
fi
echo "$compared file(s) match gsim-core."
