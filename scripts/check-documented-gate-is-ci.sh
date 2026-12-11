#!/usr/bin/env bash
# The gate the documents name is the gate CI runs (gsim-core#170, rule 6).
#
# This repository is the rule's evidence: it documented `make test` as its gate while CI ran two
# cargo-only jobs, so the Python suite -- the binding checked against SymPy and the hand
# derivations, the published notebooks -- never ran on a pull request (#107).
#
# So there is one gate, scripts/gates.sh (`make test` runs it), and this checks that:
#   - CI runs it;
#   - AGENTS.md, README.md and CONTRIBUTING.md each name it;
#   - none of their code blocks spells a gate command of its own -- a cargo fmt/clippy/test/doc,
#     or the Python half's unittest run -- which is how the variants come back.
set -euo pipefail

cd "$(git rev-parse --show-toplevel)"

hint() { printf '  hint: %s\n' "$1"; }
fail=0

if grep -qE '^[[:space:]]*(-[[:space:]]+)?run:[[:space:]]*\./scripts/gates\.sh[[:space:]]*$' .github/workflows/ci.yml; then
  echo "✓ CI runs scripts/gates.sh"
else
  echo "✗ .github/workflows/ci.yml has no step running ./scripts/gates.sh"
  fail=1
fi

for doc in AGENTS.md README.md CONTRIBUTING.md; do
  if grep -q 'scripts/gates.sh' "$doc"; then
    echo "✓ $doc names scripts/gates.sh"
  else
    echo "✗ $doc does not name scripts/gates.sh"
    fail=1
  fi
  while IFS= read -r line; do
    echo "✗ $doc spells a gate command of its own: $line"
    fail=1
  done < <(awk '/^[[:space:]]*```/ { inside = !inside; next }
                inside && /^[[:space:]]*(RUSTDOCFLAGS=[^ ]+[[:space:]]+)?cargo[[:space:]]+(fmt|clippy|test|doc)([[:space:]]|$)/ { print; next }
                inside && /unittest[[:space:]]+discover/ { print }' "$doc")
done

if [ "$fail" -ne 0 ]; then
  hint "change scripts/gates.sh and point the documents at it, rather than listing commands"
  exit 1
fi
