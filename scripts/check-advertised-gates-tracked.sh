#!/usr/bin/env bash
# Every script a gate runs, or a document tells a contributor to run, is tracked in git.
#
# gsim-core#170, rule 3. A repository advertised a pre-commit hook whose script was gitignored, so
# a fresh clone could not run it; and this repository's CONTRIBUTING.md told contributors to run
# a script that had been deleted from the repository it named. Neither could go red.
#
# Read: the pre-commit config, every workflow, a Makefile, and the fenced code blocks of
# README.md, CONTRIBUTING.md and AGENTS.md (prose may name another repository's files; a code
# block is a command someone is told to run here). Every token that looks like a repository
# script -- a path ending .sh .bash .py .mjs .cjs .js .ts .ps1, not a URL, not a module import,
# not in a `//` comment, not under a directory a build creates -- must be a file `git ls-files`
# knows. `make <target>` in those places needs a tracked Makefile that defines the target.
#
# It never passes vacuously: it fails when it found no reference at all, because then either the
# repository advertises no gate or this script stopped reading what it should.
set -euo pipefail

cd "$(git rev-parse --show-toplevel)"

hint() { printf '  hint: %s\n' "$1"; }

sources=()
for f in .pre-commit-config.yaml .pre-commit-config.yml Makefile; do
  [ -f "$f" ] && sources+=("$f")
done
while IFS= read -r f; do sources+=("$f"); done < <(ls .github/workflows/*.yml .github/workflows/*.yaml 2>/dev/null || true)

# The fenced blocks of the documents, one line each, prefixed with where they came from.
docs_blocks() {
  for f in README.md CONTRIBUTING.md AGENTS.md; do
    [ -f "$f" ] || continue
    awk -v f="$f" '/^[[:space:]]*```/ { inside = !inside; next } inside { print f ": " $0 }' "$f"
  done
}

# Every candidate reference as "<where>: <token>".
references() {
  local f
  for f in "${sources[@]}"; do
    grep -v '^[[:space:]]*#' "$f" | sed "s|^|$f: |"
  done
  docs_blocks
}

script_re='[A-Za-z0-9_./-]*[A-Za-z0-9_-]\.(sh|bash|py|mjs|cjs|js|ts|ps1)\b'
found=0
fail=0
while IFS= read -r line; do
  where="${line%%: *}"
  text="${line#*: }"
  # A URL, or an action reference, names something outside this repository.
  text="$(printf '%s' "$text" | sed -E 's#[a-z]+://[^[:space:]]+##g; s#uses:[[:space:]]*[^[:space:]]+##g')"
  # A comment inside an inline script, and a module import, name no file of this repository.
  text="$(printf '%s' "$text" | sed -E 's#//.*$##')"
  case "$text" in
    *import\ * | *require\(*) continue ;;
  esac
  while IFS= read -r token; do
    [ -n "$token" ] || continue
    token="${token#./}"
    case "$token" in
      */*) ;;
      *) continue ;; # a bare file name is an argument or an output, not a script path
    esac
    case "$token" in
      target/* | node_modules/* | dist/* | build/* | pkg/* | wheels/* | /*) continue ;;
    esac
    found=$((found + 1))
    if ! git ls-files --error-unmatch -- "$token" >/dev/null 2>&1; then
      echo "✗ $where runs or advertises $token, which is not tracked"
      fail=1
    fi
  done < <(printf '%s\n' "$text" | grep -oE "$script_re" || true)

  while IFS= read -r target; do
    [ -n "$target" ] || continue
    found=$((found + 1))
    if ! git ls-files --error-unmatch -- Makefile >/dev/null 2>&1; then
      echo "✗ $where runs 'make $target', and no Makefile is tracked"
      fail=1
    elif ! grep -qE "^${target}[[:space:]]*:" Makefile; then
      echo "✗ $where runs 'make $target', which the Makefile does not define"
      fail=1
    fi
  done < <(printf '%s\n' "$text" | grep -oE '(^|[[:space:]])make[[:space:]]+[A-Za-z0-9_-]+' | awk '{print $2}' || true)
done < <(references)

if [ "$found" -eq 0 ]; then
  echo "✗ no gate script or make target is referenced anywhere this reads"
  hint "if the repository has gates, this script is not reading where they are declared"
  exit 1
fi
if [ "$fail" -ne 0 ]; then
  hint "track the file (and remove it from .gitignore), or stop advertising it"
  exit 1
fi
echo "$found advertised gate reference(s), every one tracked."
