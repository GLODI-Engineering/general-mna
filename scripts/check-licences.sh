#!/usr/bin/env bash
# The published crate declares the licence it ships, and ships its text (gsim-core#170, rule 4).
#
# Rule 4's evidence is that fourteen of seventeen crates in this project shipped no licence file
# until someone looked, because cargo never looks above a crate directory. This repository's one
# crate is published to crates.io (`publish = true`), so the three things that must agree are
# checked here, with gsim-core's `check-licences.sh` as the model:
#   - what Cargo.toml declares;
#   - what the root LICENSE says;
#   - what `cargo package --list` would actually put in the tarball -- the packaged file list,
#     not the working tree, so an `exclude` or an `include` that drops the text is caught.
#
# Not covered: python/pyproject.toml. That package is built locally by maturin for the tests and
# the notebooks and is not published anywhere; it declares no licence, which is tracked on its
# own issue (#130) rather than passed off as covered here.
set -euo pipefail

cd "$(dirname "$0")/.."

readonly EXPECTED="AGPL-3.0-or-later"
readonly HEADER="GNU AFFERO GENERAL PUBLIC LICENSE"

fail=0
note() { printf '  %s\n' "$1"; fail=1; }

echo "Licences:"

declared=$(sed -n 's/^license *= *"\(.*\)"/\1/p' Cargo.toml | head -1)
if [ "$declared" = "$EXPECTED" ]; then
  echo "  ✓ Cargo.toml declares $EXPECTED"
else
  note "✗ Cargo.toml declares '${declared:-nothing}', expected '$EXPECTED'"
fi

if head -2 LICENSE | grep -q "$HEADER"; then
  echo "  ✓ LICENSE is the $HEADER text"
else
  note "✗ LICENSE does not begin with the $HEADER text"
fi

# `--allow-dirty` so the check reads the files as they are, committed or not; the list is what
# `cargo publish` would package from this tree.
if ! packaged=$(cargo package -p general-mna --list --allow-dirty 2>&1); then
  note "✗ cargo package --list failed:"
  printf '%s\n' "$packaged" | sed 's/^/      /'
elif [ -z "$packaged" ]; then
  note "✗ cargo package --list named no file at all"
elif printf '%s\n' "$packaged" | grep -qx 'LICENSE'; then
  echo "  ✓ the packaged crate carries LICENSE"
else
  note "✗ the packaged crate carries no LICENSE, so a published tarball would ship none"
fi

if [ "$fail" -ne 0 ]; then
  echo
  echo "Licence check failed."
  printf '  hint: %s\n' "the licence is declared in Cargo.toml and shipped by cargo package; fix the declaration or the package's include/exclude, never this check"
  exit 1
fi
echo "All licences agree."
