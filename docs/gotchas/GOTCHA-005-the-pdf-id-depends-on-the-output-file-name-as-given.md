---
id: GOTCHA-005
discovered: 2026-12-09
discovered_by: contributor
scope:
  - scripts/generate_pdfs.py
  - artifacts/**
severity: medium
status: fixed
reproducibility: full
tags: [artifacts, pdflatex, reproducibility, gates]
---

# GOTCHA-005 — A PDF's `/ID` follows the output file name as typed, so an absolute path makes a "reproducible" build checkout-dependent

## Symptom

`SOURCE_DATE_EPOCH` is set, `/CreationDate` and `/ModDate` are pinned, two consecutive
`make artifacts` runs are byte-identical — and the same unchanged `.tex` still compiles to a
*different* PDF when the output directory is given under a different parent. The only
differing bytes are the trailer `/ID`:

```text
/ID [<2561662EE371372B0CD3B60E470DF7FC> ...]   -output-directory /tmp/pa/out
/ID [<A95FCFB1F461F75AE778B47A5F68B653> ...]   -output-directory /tmp/pb/out
```

Read without this document, that looks like the timestamp fix having failed. It has not: the
dates are correct in both files. What it means is narrower and worse — the build is
reproducible only at the path it was last run from, so the `git diff --exit-code -- artifacts`
drift gate would report drift for every clone of the repository stored somewhere else.

## Reproduction

pdfTeX 3.141592653-2.6-1.40.28 (TeX Live 2025/Debian), with
`SOURCE_DATE_EPOCH=1785542400` and `FORCE_SOURCE_DATE=1` exported in all four runs, over
`artifacts/buck_converter_state_space.tex`:

| invocation | `/ID` |
|---|---|
| `-output-directory $PWD/pa/out`, absolute `.tex` path | `2561662E…` |
| `-output-directory $PWD/pb/out`, absolute `.tex` path | `A95FCFB1…` |
| `cd c1 && -output-directory out`, bare `.tex` name | `83FE918A…` |
| `cd c2 && -output-directory out`, bare `.tex` name | `83FE918A…` |

So it is the *string* pdftex is given, not the file's location: two unrelated working
directories agree as long as the arguments read the same. Compiling from the directory that
holds the `.tex`, with the bare file name and no `-output-directory` at all, agrees across
unrelated parents (`/tmp/home_a/sub/deep` and `/tmp/home_b/other`, `cmp` silent).

The content plays no part. Two *different* reports compiled to the same output name get the
same `/ID`:

```text
buck  as same_name.pdf: ACA9A4DA4951F0419604DB0F8A6EDA30, 156551 bytes
boost as same_name.pdf: ACA9A4DA4951F0419604DB0F8A6EDA30, 163850 bytes
```

Expected: a document identifier that distinguishes documents. Actual: a digest of the output
file name as given and the (now fixed) creation date, which distinguishes neither this
document from another nor a real change from a rebuild.

## Root cause

pdftex builds the trailer `/ID` from the output file name it was handed together with the
creation date. With the date pinned by `SOURCE_DATE_EPOCH`, the file name is the only
remaining input — and `scripts/generate_pdfs.py` handed it
`-output-directory /home/<whoever>/<wherever>/general-mna/artifacts`, an absolute path built
from `Path(__file__).resolve()`. That path is a property of the machine, not of the model
being reported.

## Fix or workaround

Invoke `pdflatex` from the directory holding the `.tex`, with the bare file name and no
`-output-directory`, so no path string reaches pdftex at all. `compile_tex` in
`scripts/generate_pdfs.py` is the single place this happens:

```python
subprocess.run(
    ["pdflatex", "-interaction=nonstopmode", "-halt-on-error", tex_path.name],
    check=True,
    cwd=tex_path.parent,
    env=pdflatex_environment(),
    ...
)
```

Trade-off: the `.aux`/`.log` land beside the `.tex` rather than in a chosen output directory.
Here that is the same directory either way (`artifacts/`), and `.gitignore` already covers
both.

A relative `-output-directory` would also be stable, but only for callers that happen to use
the same relative string; the bare name has nothing left to get wrong.

## Prevention

`python/tests/test_pdf_reproducibility.py::test_committed_pdfs_are_what_the_committed_tex_compiles_to`
compiles each committed `.tex` in a **temporary directory outside the repository** and
compares the bytes to the committed PDF. A build that is reproducible only in place fails it,
which a test that compiled twice in the same directory would not. It skips where `pdflatex`
is absent.

## References

- #97 — `make artifacts` always reports PDF drift, so the gate cannot show a real one.
- `scripts/generate_pdfs.py` — `SOURCE_DATE_EPOCH`, `FORCE_SOURCE_DATE`, `compile_tex`.

## History

- 2026-12-09: Discovered while making the three generated reports reproducible for #97 —
  the first attempt pinned the dates, passed a two-runs-in-one-directory check, and was
  still checkout-dependent. Fixed in the same change.
