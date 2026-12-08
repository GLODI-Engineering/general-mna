---
id: GOTCHA-003
discovered: 2026-12-08
discovered_by: contributor
scope:
  - src/numeric.rs
  - src/factor.rs
severity: medium
status: open
reproducibility: full
tags: [matrix, floating-point, refactoring, api]
---

# GOTCHA-003 — The public LU is not a bit-identical substitute for this module's Gauss-Jordan

## Symptom

`src/numeric.rs` has a private `solve` — Gauss-Jordan with partial pivoting — and the crate also
exports `factor` / `Factored::solve_matrix`, an LU with partial pivoting. Both are correct, both
pivot the same way, and the existing agreement tests in
`numeric::factorisation_agrees_with_elimination` pass. So swapping one for the other inside a
reduction reads like a pure refactor with a public API as the bonus.

It is not. The two disagree in the last bits of almost every entry they return, silently. A
consumer that had pinned a figure from `to_state_space` saw its measured results move by 2.5e-9
when exactly this substitution was made elsewhere — far too small to fail a `1e-9`-tolerance test
on a single matrix entry, and large enough to change a number someone had written down.

## Reproduction

Full. One $4 \times 4$ coefficient matrix with a zero leading entry, so a row swap is forced, and
ratios that are not representable in binary, so every division is lossy; against a three-column
right-hand side:

$$
A = \begin{bmatrix}
0 & 2 & 1 & -0.3 \\
4 & 1 & -1 & 7 \\
2 & -3 & 5 & 0.1 \\
\tfrac{1}{3} & 0.7 & -2 & 9
\end{bmatrix},
\qquad
R = \begin{bmatrix}
1 & 0 & -\tfrac{1}{9} \\
0 & 1 & 0 \\
\tfrac{1}{7} & -2.5 & 3.5 \\
0 & 11.25 & 0.2
\end{bmatrix}
$$

Both solvers are asked for $X$ in $A X = R$, in the same binary, and the two results are compared
entry by entry on `f64::to_bits`.

Expected (if it were a refactor): all 12 entries identical bit for bit.
Actual: **10 of 12 entries differ**, worst relative difference **2.4e-15**, e.g.

```text
(1,1)  Gauss-Jordan 3.76081825334382e-2   LU 3.760818253343829e-2   rel 2.4e-15
(0,2)  Gauss-Jordan -8.600183582480991e-2 LU -8.600183582480986e-2  rel 6.5e-16
```

Note that the *reverse* substitution is safe and was verified the same way: concatenating several
right-hand-side columns into **one** `solve` call changes nothing at all. Its pivot search reads
only the coefficient block, and each right-hand-side entry is then divided and updated by the same
scalars in the same order whatever its neighbours are. One call over `[X | Y]` returns exactly the
bits two calls over `X` and `Y` return — 8 circuits through `numeric_state_space`, every `A` and
`B` entry dumped as `float.hex()`, byte-identical files.

## Root cause

Gauss-Jordan eliminates above and below each pivot as it goes and normalises the pivot row, so an
entry's final value is the result of one division per pivot column plus one subtraction per row.
LU defers everything above the diagonal to a back substitution, so the same entry is the result of
a different sequence of the same kind of operations: a different number of roundings, applied to
different intermediate magnitudes. Floating-point addition and multiplication are not associative,
so two correct eliminations with different operation orders give different last bits. Partial
pivoting being identical does not help — it fixes *which* rows are combined, not in what order
their contributions are accumulated.

## Fix or workaround

Inside a reduction whose output is pinned — `to_state_space`, whose `A` and `B` reach generated
notebooks and reports — get multi-right-hand-side behaviour by **concatenating columns into the
existing `solve`**, not by routing through `factor` + `solve_matrix`. That is what #80 did, and
`concatenate_columns` / `take_columns` in `src/numeric.rs` exist for it.

`factor` remains the right answer for its own case, which is the opposite one: the same matrix
solved against many right-hand sides that arrive *at different times* (one per timestep), where
keeping the factorisation is the whole point and no previously published number is at stake.

Trade-off: `to_state_space` keeps eliminating from scratch, which costs nothing measurable — it is
a reduction run once per system, never inside the transient loop.

## Prevention

`numeric::concatenating_right_hand_sides_changes_no_bit` asserts the concatenation claim on
`f64::to_bits`, and its module doc says why the LU route was rejected. A tolerance-based test
cannot catch this: `factorisation_agrees_with_elimination` compares the two solvers at `1e-9` and
passes, which is correct for its own purpose — it asks whether they agree, not whether they are
interchangeable in a pinned result. Before any later change to how `to_state_space` solves, dump
`A` and `B` for the converter netlists as hex floats and diff the files; `allclose` will not see
this.

## References

- Issue #80 — `to_state_space` eliminates the same coefficient matrix twice, in each of two pairs.
- Issue #79 — the multi-right-hand-side solve made public (`Factored::solve_matrix`).
- `src/factor.rs`, `Factored::solve_matrix`; `src/numeric.rs`, `solve`.

## History

- 2026-12-08: Discovered while choosing an implementation for #80.
