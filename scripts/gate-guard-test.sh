#!/usr/bin/env bash
# Tests for scripts/gate-guard.sh (#105). Each case builds a throwaway git repository with
# the gate files of this one, adds one line, and checks the guard's exit status -- and, when
# it fails, that its message names `cargo fmt -p general-mna` and GOTCHA-004.
#
# The forbidden command is assembled at run time so that this file, itself a tracked
# scripts/*.sh the guard scans, never contains it.
set -euo pipefail

guard="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/gate-guard.sh"
bad="cargo fmt --""all"
work="$(mktemp -d)"
trap 'rm -rf "$work"' EXIT

failures=0
n=0

# make_repo DIR: a minimal repository holding clean copies of the gate files.
make_repo() {
    local dir="$1"
    mkdir -p "$dir/.github/workflows" "$dir/scripts" "$dir/docs/journal"
    printf 'test:\n\tcargo fmt -p general-mna -- --check\n' >"$dir/Makefile"
    printf 'repos: []\n' >"$dir/.pre-commit-config.yaml"
    printf 'jobs: {}\n' >"$dir/.github/workflows/ci.yml"
    printf '#!/usr/bin/env bash\ntrue\n' >"$dir/scripts/tool.sh"
    printf '# Journal\n' >"$dir/docs/journal/2026-12.md"
    git -C "$dir" init -q
    git -C "$dir" add -A
}

# expect NAME WANT(pass|fail) FILE LINE
expect() {
    local name="$1" want="$2" file="$3" line="$4" dir out status
    n=$((n + 1))
    dir="$work/case$n"
    make_repo "$dir"
    printf '%s\n' "$line" >>"$dir/$file"
    git -C "$dir" add -A
    set +e
    out="$(bash "$guard" "$dir" 2>&1)"
    status=$?
    set -e
    local got=pass
    (( status == 0 )) || got=fail
    if [[ "$got" != "$want" ]]; then
        echo "FAIL  $name: expected $want, got $got (exit $status)"
        printf '%s\n' "$out" | sed 's/^/      /'
        failures=$((failures + 1))
        return
    fi
    if [[ "$want" == fail ]] && ! { grep -qF 'cargo fmt -p general-mna' <<<"$out" && grep -qF 'GOTCHA-004' <<<"$out"; }; then
        echo "FAIL  $name: failed, but the message does not name cargo fmt -p general-mna and GOTCHA-004"
        printf '%s\n' "$out" | sed 's/^/      /'
        failures=$((failures + 1))
        return
    fi
    echo "ok    $name ($got)"
}

# The five cases from #105.
expect "Makefile recipe"            fail Makefile                  "$(printf '\t%s -- --check' "$bad")"
expect "pre-commit hook entry"      fail .pre-commit-config.yaml   "        entry: $bad -- --check"
expect "workflow step"              fail .github/workflows/ci.yml  "        run: $bad -- --check"
expect "scoped command"             pass Makefile                  "$(printf '\tcargo fmt -p general-mna')"
expect "journal mention"            pass docs/journal/2026-12.md   "Never run \`$bad\` here (GOTCHA-004)."

# Beyond the five: tracked scripts are gate files, comments are prose, and the flag must be
# the whole word.
expect "tracked script"             fail scripts/tool.sh           "$bad"
expect "comment line in Makefile"   pass Makefile                  "# NOT \`$bad\`: see GOTCHA-004"
expect "trailing comment"           pass .github/workflows/ci.yml  "        run: cargo fmt -p general-mna -- --check  # not $bad"
expect "--all-targets is not --all" pass Makefile                  "$(printf '\tcargo fmt -p general-mna --all-targets')"

# The repository itself must pass.
n=$((n + 1))
if bash "$guard"; then
    echo "ok    this repository passes"
else
    echo "FAIL  this repository fails its own guard"
    failures=$((failures + 1))
fi

echo "$((n - failures))/$n passed"
(( failures == 0 ))
