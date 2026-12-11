#!/usr/bin/env bash
# Every cargo invocation in a gate names its scope (gsim-core#170, rule 5).
#
# This repository is where the rule comes from: `cargo fmt --all` here handed rustfmt 102 crate
# roots, 10 of them in this repository, reached through path dependencies into the sibling
# checkouts. Without `--check` it rewrote other repositories' files, and in a checkout without
# those siblings it exited 0 having checked a tenth of what it claimed (GOTCHA-004).
#
# Read: scripts/gates.sh, the Makefile, .pre-commit-config.yaml, every workflow and every tracked
# scripts/*.sh and python/*.sh; comment lines, and a line's ` #` tail, skipped. Refused:
#   - `cargo fmt` without `-p`/`--package`/`--manifest-path` (so `--all` and the bare form);
#   - `cargo clippy|test|doc|build|check` without one of those or `--workspace`.
# And the `cargo fmt -p` list in scripts/gates.sh is exactly this repository's packages, read from
# `cargo metadata --no-deps`, so a package added later cannot be left out of the scope silently.
#
# scripts/gate-guard.sh is the older, narrower guard (`cargo fmt --all` only, with its own
# self-test); both run, and this one is the rule-5 check gsim-core's write-a-gate names.
set -euo pipefail

cd "$(git rev-parse --show-toplevel)"

hint() { printf '  hint: %s\n' "$1"; }

self="scripts/check-gate-scope.sh"
files=()
for f in scripts/gates.sh Makefile .pre-commit-config.yaml; do
  [ -f "$f" ] && files+=("$f")
done
while IFS= read -r f; do
  case "$f" in "$self" | scripts/gates.sh | scripts/gate-guard.sh | scripts/gate-guard-test.sh) continue ;; esac
  [ -f "$f" ] && files+=("$f")
done < <(git ls-files -- '.github/workflows/*.yml' '.github/workflows/*.yaml' 'scripts/*.sh' 'python/*.sh')

fail=0
seen=0
for f in "${files[@]}"; do
  while IFS= read -r hit; do
    lineno="${hit%%:*}"
    cmd="${hit#*:}"
    case "$cmd" in
      *name:*) continue ;; # a step's or a hook's title, not a command
    esac
    seen=$((seen + 1))
    if printf '%s' "$cmd" | grep -qE 'cargo[[:space:]]+fmt'; then
      if ! printf '%s' "$cmd" | grep -qE '(^|[[:space:]])(-p|--package|--manifest-path)([[:space:]]|=)'; then
        echo "✗ $f:$lineno: cargo fmt without a named package:$cmd"
        fail=1
      fi
    elif ! printf '%s' "$cmd" | grep -qE '(^|[[:space:]])(-p|--package|--manifest-path|--workspace)([[:space:]]|=)'; then
      echo "✗ $f:$lineno: cargo without a named scope:$cmd"
      fail=1
    fi
  done < <(awk '/^[[:space:]]*#/ { next }
                { line = $0; sub(/[[:space:]]#.*$/, "", line)
                  if (line ~ /cargo[[:space:]]+(fmt|clippy|test|doc|build|check)([^-[:alnum:]_]|$)/)
                    printf "%d:%s\n", FNR, line }' "$f")
done

listed=$({ grep -E '^[[:space:]]*cargo[[:space:]]+fmt' scripts/gates.sh || true; } \
  | { grep -oE -- '-p[[:space:]]+[A-Za-z0-9_-]+' || true; } | awk '{print $2}' | sort -u)
members=$(cargo metadata --no-deps --format-version 1 \
  | python3 -c 'import json, sys; print("\n".join(sorted(p["name"] for p in json.load(sys.stdin)["packages"])))')
if [ -z "$members" ]; then
  echo "✗ cargo metadata named no package in this repository"
  fail=1
elif [ "$listed" != "$members" ]; then
  echo "✗ scripts/gates.sh formats [$(echo $listed)] and this repository's packages are [$(echo $members)]"
  fail=1
fi

if [ "$seen" -eq 0 ]; then
  echo "✗ no cargo invocation found in ${files[*]}"
  hint "the gate files moved, or this script reads the wrong ones"
  exit 1
fi
if [ "$fail" -ne 0 ]; then
  hint "name the package (-p general-mna) or --workspace, with a comment saying why the broader form is wrong"
  exit 1
fi
echo "$seen cargo invocation(s), every one scoped; the fmt scope is every package."
