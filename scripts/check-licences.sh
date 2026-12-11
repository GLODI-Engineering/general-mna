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
# The Python package (python/pyproject.toml) is not published today, but a wheel or sdist built
# from it is a distribution all the same, and until #130 it carried no licence at all. So the
# same three things are checked on what maturin actually builds, not on pyproject.toml: the
# `License-Expression` in the wheel's METADATA and the sdist's PKG-INFO, and the LICENSE each
# carries, compared byte for byte with the root one. Needs `maturin` on PATH.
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

# The Python package. Built into a temporary directory, removed on exit.
dist=$(mktemp -d)
trap 'rm -r -- "$dist"' EXIT
if ! command -v maturin >/dev/null; then
  note "✗ maturin is not on PATH, so the Python package's wheel and sdist cannot be checked"
elif ! built=$(cd python && maturin build --quiet --out "$dist" 2>&1 && maturin sdist --out "$dist" 2>&1); then
  note "✗ maturin could not build the Python package:"
  printf '%s\n' "$built" | sed 's/^/      /'
else
  if ! verdicts=$(python3 - "$dist" "$EXPECTED" LICENSE <<'PY'
import pathlib, sys, tarfile, zipfile

dist, expected, root = pathlib.Path(sys.argv[1]), sys.argv[2], pathlib.Path(sys.argv[3]).read_bytes()
failed = False

def judge(kind, metadata, licences):
    global failed
    declared = [l.split(":", 1)[1].strip() for l in metadata.splitlines() if l.startswith("License-Expression:")]
    if declared != [expected]:
        print(f"✗ the {kind} declares License-Expression {declared or 'nothing'}, expected {expected}")
        failed = True
    elif root not in licences:
        print(f"✗ the {kind} carries no LICENSE with the root LICENSE's text")
        failed = True
    else:
        print(f"✓ the {kind} declares {expected} and carries the same LICENSE text")

wheels, sdists = sorted(dist.glob("*.whl")), sorted(dist.glob("*.tar.gz"))
if len(wheels) != 1 or len(sdists) != 1:
    print(f"✗ expected one wheel and one sdist, found {[p.name for p in dist.iterdir()]}")
    sys.exit(1)
with zipfile.ZipFile(wheels[0]) as z:
    names = z.namelist()
    meta = next(n for n in names if n.endswith(".dist-info/METADATA"))
    judge("wheel", z.read(meta).decode(),
          [z.read(n) for n in names if ".dist-info/licenses/" in n])
with tarfile.open(sdists[0]) as t:
    top = t.getnames()[0].split("/")[0]
    judge("sdist", t.extractfile(f"{top}/PKG-INFO").read().decode(),
          [t.extractfile(f"{top}/LICENSE").read()] if f"{top}/LICENSE" in t.getnames() else [])
sys.exit(1 if failed else 0)
PY
  ); then
    fail=1
  fi
  printf '%s\n' "$verdicts" | sed 's/^/  /'
fi

if [ "$fail" -ne 0 ]; then
  echo
  echo "Licence check failed."
  printf '  hint: %s\n' "the licence is declared in Cargo.toml and python/pyproject.toml and shipped by cargo package and maturin; fix the declaration or what the package includes, never this check"
  exit 1
fi
echo "All licences agree."
