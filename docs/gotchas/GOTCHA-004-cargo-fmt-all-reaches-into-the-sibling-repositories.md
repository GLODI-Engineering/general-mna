---
id: GOTCHA-004
discovered: 2026-12-09
discovered_by: contributor
scope:
  - Makefile
  - .pre-commit-config.yaml
  - .github/workflows/ci.yml
severity: high
status: fixed
reproducibility: full
tags: [toolchain, rustfmt, cargo, gates, cross-repo]
---

# GOTCHA-004 — `cargo fmt --all` in this repository formats three other repositories

## Symptom

Three distinct faults, all from one word:

1. **A gate goes red for code that is not in this repository.** `cargo fmt --all -- --check`
   run from `general-mna` reports

   ```text
   Diff in .../general-simulator/crates/dae-runtime/src/diagnostic.rs:433
   Diff in .../general-simulator/crates/general-simulator-cli/src/main.rs:558
   ```

   while `cargo fmt -p general-mna -- --check` is clean. Neither crate is a dependency of
   this one. Anyone mid-edit in `../general-simulator` makes this repository's `pre-commit`
   and `make test` red, and the failure names their file, not yours. Observed live: the gate
   passed, then failed four minutes later, with nothing changed here.

2. **The gate can rewrite the other repository.** `cargo fmt --all` *without* `--check` is the
   natural reflex when the hook complains, and it writes the sibling files it just named — in
   repositories `AGENTS.md` declares read-only, including a colleague's untracked in-flight
   file.

3. **It is not even reliable about what it covers.** With the sibling checkouts absent,
   `cargo fmt --all -- --check` silently formats only this package and **exits 0** — no
   warning that the dozen crates it claims to cover were skipped, even though a full
   `cargo metadata` in the same directory fails with `error: no matching package named
   continuous-blocks found`. So `--all` is both too wide and, on a different machine, too
   narrow, with no visible difference between the two.

## Reproduction

Full, with `cargo 1.100.0` / `rustfmt 1.11.0-stable`, the three sibling checkouts beside this
one.

**The scope, without changing a byte anywhere** — `cargo fmt --all --verbose -- --check`
prints each crate root it hands to rustfmt. From `general-mna` it named **102 crate roots, 10
of them in this repository**:

| repository | crate roots handed to rustfmt |
|---|---|
| `general-mna` (this one) | 10 |
| `general-simulator` (10 crates with targets) | 87 |
| `spice-lsp` | 3 |
| `gs-waveform-measurements` | 2 |

The three sibling counts are not stable, and that is part of the point: an hour earlier the
same command named 88 in `general-simulator`, because test targets are auto-discovered from
`tests/` and a colleague's untracked scratch tests had come and gone in between. This gate's
scope was a function of someone else's unsaved work.

`cargo fmt -p general-mna --verbose -- --check` names 10, all of them in this repository.

**That it fails on the sibling's code.** Put one formatting violation in a crate this one does
not depend on — `../general-simulator/crates/gsim-rules/tests/zz_probe.rs`, *untracked*,
which is enough:

```console
$ cargo fmt --all -- --check          # from general-mna
Diff in .../general-simulator/crates/gsim-rules/tests/zz_probe.rs:1:
$ echo $?
1
$ cargo fmt -p general-mna -- --check
$ echo $?
0
```

**That the scoped command still catches this repository's own code.** Appending
`fn   __probe( )  ->u8{let  y=1;y}` to `src/matrix.rs` or to `tests/mna.rs` makes
`cargo fmt -p general-mna -- --check` exit 1 and name that file — `src/matrix.rs:157`,
`tests/mna.rs:1262`. The package's lib target carries everything `mod`-reachable from
`src/lib.rs`, so no `src/` file is lost by dropping `--all`.

**Fault 3**, from a copy of this repository's `Cargo.toml`, `Cargo.lock`, `src/`, `tests/` and
`examples/` in a directory with no siblings beside it:

```console
$ cargo metadata --format-version 1 >/dev/null; echo $?
101                                     # error: no matching package named `continuous-blocks`
$ cargo fmt --all -- --check; echo $?
0                                       # silently formatted this package alone
$ cargo fmt -p general-mna -- --check; echo $?
0                                       # same 10 files, and this one means it
```

## Root cause

`cargo fmt --all` does not mean "this workspace". `cargo-fmt` resolves `--all` by walking
**path dependencies recursively**: for each one it reads the dependency's own manifest, which
belongs to that sibling's workspace, and takes every member of it. This crate's manifest
carries three such dependencies by design (`path` for the local checkout, `version` for
crates.io — see the comment in `Cargo.toml`), so the walk enters `general-simulator`'s
11-member workspace, `spice-lsp`, and then `gs-waveform-measurements`, which
`general-simulator`'s CLI member points at in turn. `cargo metadata --no-deps` is right that
this workspace has exactly one member; `--all` never asks it.

The silent-narrowing half (fault 3) is the same walk failing to resolve a path that is not
there, with the error swallowed rather than reported.

## Fix or workaround

`cargo fmt -p general-mna`. The package name is this repository's entire content, so the
scope is exact, and naming it means a rename or a split fails the gate loudly instead of
quietly shrinking it. It also needs no sibling checkout at all, because non-`--all` `cargo
fmt` resolves through `cargo metadata --no-deps`.

**Two mechanisms that look equivalent and are not** — both tested, both still fail on the
sibling's file with exit 1:

- **`rustfmt.toml` with `ignore = ["../general-simulator"]`** in this repository. rustfmt
  loads the config file nearest *each input file*, so a sibling file is governed by the
  sibling's directory, not by ours; and `ignore` paths outside the project are not honoured.
- **`[workspace] exclude = ["../general-simulator", ...]`** in this `Cargo.toml`. `exclude`
  suppresses *member globbing* under the workspace root. These crates are not members and
  are not under the root; they arrive as path dependencies, which `exclude` says nothing
  about.

Trade-off of the fix, stated so nobody has to rediscover it: this repository no longer checks
the formatting of `continuous-blocks`, `pwl-devices`, `general-spice-core` or anything else
next door. That is correct — each of those repositories runs its own
`cargo fmt`/`clippy`/`test` in its own CI, and a change here cannot fix a violation there
anyway.

## Prevention

- Every gate invocation in this repository is `cargo fmt -p general-mna`, each with a comment
  beside it saying what the scope is and why `--all` is wrong: `Makefile`'s `test` target,
  `.pre-commit-config.yaml`'s `cargo-fmt` hook, and `.github/workflows/ci.yml`'s fmt step.
- `AGENTS.md` states that read-only siblings include formatters, and that `cargo fmt --all` is
  never run here.
- `scripts/gate-guard.sh` (tracked, #105) fails if `cargo fmt` with `--all` appears in a gate
  file — `Makefile`, `.pre-commit-config.yaml`, `.github/workflows/*.yml` or a tracked
  `scripts/*.sh` — and names `cargo fmt -p general-mna` and this gotcha. It runs as the
  `gate-guard` pre-commit hook and as CI's `gate-guard` job, with its tests in
  `scripts/gate-guard-test.sh`. Prose is not scanned, comment lines in the gate files included,
  so the journal, this file and the comments beside each invocation may still quote the command.
  Before #105 this guard was written and left out, because the only local-hook script was
  gitignored and a guard there would have protected one machine.

## References

- Issue #98 — `cargo fmt --all` checks (and can rewrite) the sibling `general-simulator`
  workspace, so unrelated work there blocks a commit here.
- `Cargo.toml` — why `path` + `version` are both kept on the three sibling dependencies.
- `.github/workflows/ci.yml` — the four-checkout layout, and why clippy/test/doc still need
  it while fmt does not.
- `docs/journal/2026-09.md` — the earlier note that `cargo fmt --all` loads every member
  manifest of the sibling workspace, recorded before the consequence was understood.
- Issue #105 — the tracked guard against `cargo fmt --all` returning to a gate file.
- `scripts/gate-guard.sh`, `scripts/gate-guard-test.sh` — the guard and its cases.

## History

- 2026-12-09: Discovered while fixing #98; the `--all` invocations replaced and the guard
  added in the same change. Status `fixed` refers to this repository's gates — the
  `cargo fmt --all` behaviour itself is `cargo-fmt`'s and is unchanged, so a hand-typed
  `cargo fmt --all` here is still live.
- 2026-12-10: The mechanical guard landed (#105): `scripts/gate-guard.sh`, run from pre-commit
  and CI.
