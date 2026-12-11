---
name: write-a-gate
description: Add, change or rely on a gate - a test, a CI job, a check script, a pre-commit hook, a make target - or copy a file from another repository. Use when writing any check meant to fail, when documenting how to verify a change, when a list of names is written by hand, and when a file is copied in rather than derived.
---

# Write a gate that cannot lie

Six gates in this project were found lying on 8 and 9 December 2026. Each one was green, and was
checking less than its name said, or something other than what it said. Each rule below comes
from one of them (gsim-core#170).

A rule marked **gated** has a check that fails when it is broken. A rule marked **prose** depends
on you, because what it guards differs too much from one repository to the next for one check to
hold it.

This file is written once, in `gsim-core`, and copied byte for byte into every repository of the
project. A copy that differs fails that repository's `check-skill-copies.sh` (rule 2). Change it in
`gsim-core` first.

## Rules applied

- `AGENTS.md`, "Authority order": mechanical gates outrank prose, including this prose.
- [`write-documentation`](../write-documentation/SKILL.md): a gate's comment, and every document
  naming a gate, is a statement and needs an anchor. A gate is the strongest anchor there is.

## Rule 1 - No second source of truth: derive it, or gate the copy

**Prose, with a gate per repository.**

**Evidence.** Four files in `omni-schematics`' `src/library/` listed block types by hand. Of 32
names, 21 did not exist. The engine declared 50 signal-flow components and the list offered 19, so
`continuous.pid`, `.state_space`, `.transfer_function`, `source.pulse` and `.sine` were hidden
from users by a stale literal.

**Do.** Before writing a list of blocks, codes, capabilities or parameters, find the source that
declares them and read it. If you must copy, gate the copy. Each repository names its own
declaring source and its own scope, as `omni-schematics` does for `src/library/` ("no file
enumerates block types in an array literal"). A gate too broad fails on legitimate tables and
gets deleted.

## Rule 2 - A copy declares its source, and something fails when they diverge

**Gated:** `scripts/check-skill-copies.sh`, for the files copied from `gsim-core`.

**Evidence.** `omni-schematics`' copy of `gsim-core`'s L4 fixtures went stale within one day of
being made. A third consumer noticed the difference; no check did (omni-schematics#371). The copy's
README recorded the source commit faithfully. That was an accurate record that nothing could
falsify.

**Do.** A copied file set lists its source and a check compares bytes with it. When the source
repository is not checked out in CI, the check fetches it, as `check-skill-copies.sh` does. A
scheduled job is acceptable. A comment in a README is not. The check fails when it cannot fetch,
and when it compared nothing.

## Rule 3 - Every gate a repository advertises exists and runs in a fresh clone

**Gated:** `scripts/check-advertised-gates-tracked.sh`.

**Evidence.** `spice-lsp`'s `.pre-commit-config.yaml` and `README.md` advertised a `style-guard`
hook whose script was gitignored. A September 2026 journal entry recorded it as "Remaining" and
nobody filed it. `gsim-core`'s own `CONTRIBUTING.md` told contributors to run a script that had
been deleted from the repository it named.

**Do.** Every script, hook and make target named by the pre-commit config, a workflow, a Makefile
or a document's code block is tracked in git. The check fails when it found no reference at all.

## Rule 4 - Every publishable package ships the licence it declares

**Gated:** `gsim-core`'s `scripts/check-licences.sh` is the model. Each ecosystem needs its own.

**Evidence.** Fourteen of seventeen crates shipped with no licence file until someone checked,
because cargo never looks above a crate directory.

**Do.** For each publishable member, the packaged file list (`cargo package --list`, or the
ecosystem's equivalent) includes the licence file the manifest names. This needs no network.

## Rule 5 - A gate states its scope, and never relies on a tool default

**Gated** where a repository has cargo gates: `scripts/check-gate-scope.sh` is `gsim-core`'s.

**Evidence.** `cargo fmt --all` in `general-mna` handed rustfmt 102 crate roots, only 10 of them
in that repository, reached through path dependencies. Without `--check` it rewrote other
repositories' files. In a checkout without those siblings it exited 0, having checked a tenth of
what it claimed. One default was wrong in both directions.

**Do.** Every gate invocation names its scope (`-p <package>`, `--workspace`, an explicit path
list), with a comment saying why the broader form is wrong. A check rejects the unscoped form, and
it is a tracked file (rule 3).

## Rule 6 - The documented gate and the green check are the same gate

**Gated:** `scripts/check-documented-gate-is-ci.sh` is `gsim-core`'s.

**Evidence.** `general-mna` documented `make test` as its gate. Its CI ran two cargo-only jobs,
so its Python suite never ran on a pull request (general-mna#107). `gsim-core`'s
`CONTRIBUTING.md` said "CI runs the same thing" over three commands, one of which rewrote files
and one of which could not link `gsim-py`.

**Do.** Make the documented gate one file that CI runs (`scripts/gates.sh` here). Documents name
the file, not a list of commands. A step that cannot run in CI, or cannot run locally, is stated
at both ends, with the reason. A CI job that installs nothing and passes is the failure being
removed.

## For every new check

1. **Watch it fail before you commit it.** Break the thing it guards, run it, and see the failure
   name the file and say what happened. A gate never seen failing is the subject of this skill.
   Where breaking it for real is awkward, a self-test does it in a throwaway copy, as
   `test-check-skill-copies.sh` does.
2. **It cannot pass vacuously.** If it found nothing to check, that is a failure.
3. **The message says what happened, and the advice goes on its own `hint:` line.**
4. **It is a tracked file that the documented gate runs** (rules 3 and 6).

## What NOT to do

- Do not delete or weaken a gate to get a pull request green. A failing gate is the gate working.
- Do not write a list by hand where a declaring source exists.
- Do not copy a file in without listing it for a check.
- Do not let a gate rely on a tool's default scope.
- Do not document a gate command CI does not run.
