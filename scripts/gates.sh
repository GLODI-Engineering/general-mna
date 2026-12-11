#!/usr/bin/env bash
# The gate. What AGENTS.md, README.md and CONTRIBUTING.md tell you to run before pushing (`make
# test` runs this file), and what CI's "Gates" job runs -- the same file, so the documented gate
# and the green check cannot be two things with one name (gsim-core#170, rule 6; #107 here, where
# CI ran the cargo half only and the Python suite never ran on a pull request).
#
# Every cargo invocation names its scope (rule 5): `-p general-mna`, this repository's one
# package. `cargo fmt --all` walks this crate's path dependencies into the sibling repositories'
# workspaces, checks ~100 of their files and, without `--check`, rewrites them (GOTCHA-004).
# `cargo clippy`/`test`/`doc` without `-p` would also reach into the siblings' workspaces the day
# one of them is resolved as a member. `check-gate-scope.sh` rejects the unscoped forms.
#
# Needs the sibling checkouts `../spice-lsp`, `../general-simulator` and
# `../gs-waveform-measurements` (see Cargo.toml and ci.yml), Python 3 with SymPy and NumPy, and
# `maturin` (check-licences.sh builds the Python package's wheel and sdist).
#
# What does not run here, and why:
#   - `python/tests/test_pdf_reproducibility.py` runs and SKIPS where `pdflatex` is absent, which
#     is CI: its reasons are in ci.yml beside the job. `make artifacts` followed by
#     `git diff --exit-code -- notebooks artifacts` is the author's step (the `commit` skill).
#   - `check-skill-copies.sh` fetches gsim-core's files over the network, so it runs in CI's
#     `shared-files-match-gsim-core` job instead, beside the two other shared checks.
set -euo pipefail

cd "$(dirname "$0")/.."

step() { printf '\n== %s\n' "$*"; }

# The PyO3 binding the Python half imports (`python/general_mna/_native.so`).
step "binding"
./python/build_binding.sh

step "rustfmt"
cargo fmt -p general-mna -- --check

# Both feature sets: the default build is what crates.io users get, and `python` is what the
# binding and its tests compile.
step "clippy"
cargo clippy -p general-mna --all-targets -- -D warnings
cargo clippy -p general-mna --all-targets --features python -- -D warnings

# `--all-targets` builds the examples but leaves the doc tests out, so they run on their own.
step "test"
cargo test -p general-mna --all-targets
cargo test -p general-mna --all-targets --features python
cargo test -p general-mna --doc

# Warnings denied (#131): a public doc linking to a private item, or a `|` inside a table
# cell's math, renders wrong on docs.rs while every other gate stays green.
step "doc"
RUSTDOCFLAGS="-D warnings" cargo doc -p general-mna --no-deps

step "python"
PYTHONPATH=python python3 -W error -m unittest discover -s python/tests -v
python3 -W error -m compileall -q python scripts
PYTHONPATH=python python3 -W error scripts/validate_notebooks.py

step "repository checks"
bash scripts/gate-guard.sh
bash scripts/gate-guard-test.sh
./scripts/check-licences.sh
./scripts/check-anchored-statements.sh
./scripts/check-advertised-gates-tracked.sh
./scripts/check-gate-scope.sh
./scripts/check-documented-gate-is-ci.sh

printf '\nAll gates passed.\n'
