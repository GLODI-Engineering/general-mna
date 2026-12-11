---
name: commit
description: Run the complete general-mna quality gate, review and stage the diff deliberately, update the dated journal, and create a Conventional Commit. Use whenever committing changes in this repository.
---

# Commit general-mna changes

1. Read `AGENTS.md`, the newest journal entry, and `docs/gotchas/INDEX.md`.
2. Inspect `git status`, `git diff`, and any already-staged diff. Check for
   secrets, caches, native libraries, transient LaTeX files, debug output, and
   unrelated user changes.
3. Run the standard gate:

   ```bash
   ./scripts/gates.sh
   ```

4. If equations, converter models, Python bindings, notebooks, PDFs, or their
   generators changed, also run:

   ```bash
   make artifacts
   git diff --exit-code -- notebooks artifacts
   ```

   A drift failure means generated outputs must be reviewed and committed with
   their source change; never hide it.

   Both halves of that diff now carry information. The notebooks always did.
   The three PDFs do since #97: `scripts/generate_pdfs.py` compiles them with a
   fixed `SOURCE_DATE_EPOCH`, from the directory holding the `.tex` and with a
   bare file name, so an unchanged model regenerates byte-identical PDFs on any
   machine and at any checkout path. Drift in `artifacts/` is therefore a real
   change to a reported equation, not a rebuild — treat it as one.

   The double run that proves this is a test, not a step here:
   `python/tests/test_pdf_reproducibility.py`, which the gate in step 3
   already ran. It compiles each committed `.tex` in a temporary directory and
   fails if the bytes move. It skips where `pdflatex` is absent, which is why
   step 3 does not replace this step: a skipped test proves nothing, and CI has
   no TeX install at all. If `artifacts/` drifts with no source change behind
   it, that test and
   [GOTCHA-005](../../../docs/gotchas/GOTCHA-005-the-pdf-id-depends-on-the-output-file-name-as-given.md)
   are where to start.
5. Run `pre-commit run --all-files`. Fix the cause of every failure.
6. Obtain the real time with `date '+%Y-%m-%d %H:%M'` and add a newest-first
   entry to `docs/journal/YYYY-MM.md` describing the request, findings, changes,
   verification, and remaining work. Include it in the same changeset so a
   journal-only follow-up does not create an infinite bookkeeping loop.
7. Review the final diff, then stage explicit paths.
8. Commit with `type(scope): imperative summary`. Allowed types are `feat`,
   `fix`, `docs`, `style`, `refactor`, `perf`, `test`, `build`, `ci`, `chore`,
   and `revert`.
9. Confirm `git status --short` is empty. Never use `--no-verify` or `SKIP=`.
