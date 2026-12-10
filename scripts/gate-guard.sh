#!/usr/bin/env bash
# Refuse `cargo fmt --all` in this repository's gate files (#105).
#
# `--all` walks this crate's path dependencies into the sibling repositories' own
# workspaces: it checks ~100 files there and, without `--check`, rewrites them. Every gate
# here therefore runs `cargo fmt -p general-mna` instead -- see GOTCHA-004. Comments beside
# each invocation say so, but a comment does not stop the reflex; this script does.
#
# Gate files: Makefile, .pre-commit-config.yaml, .github/workflows/*.yml and every tracked
# scripts/*.sh except this one (it has to spell the command in its own message). Prose --
# the journal, docs/gotchas, README -- is deliberately not scanned: it has to be able to
# quote the command it warns against. Comment lines in the gate files are prose too, so a
# line whose first non-blank character is `#`, and the ` #...` tail of any line, are
# ignored.
#
# Usage: scripts/gate-guard.sh [repository-root]   (default: the enclosing git checkout)
set -euo pipefail

root="${1:-$(git rev-parse --show-toplevel)}"
cd "$root"

self="scripts/gate-guard.sh"
files=()
for f in Makefile .pre-commit-config.yaml; do
    [[ -f "$f" ]] && files+=("$f")
done
while IFS= read -r f; do
    [[ "$f" == "$self" || ! -f "$f" ]] || files+=("$f")
done < <(git ls-files -- '.github/workflows/*.yml' 'scripts/*.sh')

found=0
for f in "${files[@]}"; do
    # Drop comment lines and trailing ` #` comments, then look for `cargo fmt ... --all`
    # where `--all` is the whole flag (not `--all-targets`, `--allow-...`).
    hits="$(awk '
        /^[[:space:]]*#/ { next }
        {
            line = $0
            sub(/[[:space:]]#.*$/, "", line)
            if (line ~ /cargo[[:space:]]+fmt([[:space:]].*)?[[:space:]]--all([^-[:alnum:]_]|$)/)
                printf "%s:%d: %s\n", FILENAME, FNR, $0
        }' "$f")"
    if [[ -n "$hits" ]]; then
        printf '%s\n' "$hits" >&2
        found=1
    fi
done

if (( found )); then
    cat >&2 <<'EOF'

gate-guard: `cargo fmt --all` in a gate file. Use `cargo fmt -p general-mna` instead.
`--all` walks this crate's path dependencies into the sibling repositories' workspaces,
checks ~100 of their files and, without `--check`, rewrites them. See
docs/gotchas/GOTCHA-004-cargo-fmt-all-reaches-into-the-sibling-repositories.md (#98, #105).
EOF
    exit 1
fi
