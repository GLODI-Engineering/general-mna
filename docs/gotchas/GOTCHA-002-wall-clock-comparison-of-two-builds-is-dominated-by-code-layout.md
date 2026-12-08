---
id: GOTCHA-002
discovered: 2026-12-08
discovered_by: contributor
scope:
  - src/numeric.rs
  - src/expression.rs
severity: medium
status: open
reproducibility: full
tags: [performance, measurement, benchmarking]
---

# GOTCHA-002 — Comparing two builds of this crate by wall clock credits the change with code-layout luck

## Symptom

A one-function change in `src/numeric.rs` was benchmarked through the consumer
(`general-simulator`, `benches/three_leg_bridge.cir`, 200 000 fixed 50 ns steps) and looked
worth 5–7% of the whole run. The consumer's own `probe_phases` phase counters, read from the
same runs, showed the gain spread across phases that the change cannot reach:

```text
variant     eval    aeff   factor  lookup    fold    wall
base        0.51    0.67     0.02    0.17    2.23    3.44
changed     0.43    0.59     0.03    0.17    2.08    3.26
```

`aeff` is the elementwise `A + K/dt` fold. It calls nothing in the changed function, holds no
expression tree, and evaluates nothing — and it moved 12%, against 16% for the phase that was
actually changed. Nearly half of the apparent win was not the change.

## Reproduction

Full, on every pair of builds tried during #81:

1. Build the consumer twice against two versions of this crate, keeping both binaries:
   `cargo build --release -p general-simulator-cli --features probe_phases`.
2. Run them **alternately** in one session, ten times each, on
   `benches/three_leg_bridge.cir --mode transient --dt 50e-9 --tfinal 1e-2 --out-every 100`.
3. Compare every `PROBE` field, not just the one expected to move.

Expected: only the phase containing the change moves. Actual: `aeff`, `factor`, `mbuild` and
`lcp` move too, by a similar fraction, consistently per binary and reproducibly across
alternating runs — so it is not run-to-run noise that averaging removes. Taking the minimum of
ten runs does not remove it either; the two binaries have two different stable speeds for
identical machine code.

## Root cause

This crate is a `path` dependency compiled into the consumer's binary, so any edit here
relinks and re-lays-out the whole executable: function addresses, branch-target alignment,
instruction-cache set distribution and loop-head alignment all shift for code that was not
touched. On a hot loop of ~2 µs per iteration run 200 000 times, that is worth several percent
on its own, in either direction. The change under test and the layout change arrive together
and wall clock cannot separate them.

## Fix or workaround

Attribute the gain with a timer **inside** the region that changed, in the same binary, and
quote that number:

- Bracket the function under test with `std::time::Instant` into an `AtomicU64`, exactly as
  `dae-runtime`'s `probe_phases` does, and divide by the call count the same instrumentation
  records. Per-call nanoseconds are robust to layout; whole-run seconds are not.
- Keep an untouched phase (`aeff` is the convenient one) in view as a control. Whatever it
  moved by is the layout component, and the honest claim is the narrow timer's delta, not the
  wall-clock delta.
- Quote wall clock only as a consistency check, with the control's movement stated beside it.

Trade-off: the instrumented binary is 1–2% slower overall and its absolute numbers are not the
shipped ones, so the instrumented and clean measurements must not be mixed into one table.

`perf stat` would also answer this, and is unavailable here: `kernel.perf_event_paranoid = 4`.

## Prevention

`#81`'s own doc comment on `evaluate_matrix` quotes per-call nanoseconds and the call count
rather than a run time, so the next reader inherits the attributable number. Any later
performance claim in this crate should be reported the same way, and
`docs/journal/2026-12.md`'s entry for #81 records the control-phase movement beside the
wall-clock figure rather than the wall-clock figure alone.

## References

- Issue #81 — every matrix entry is re-evaluated each step, including the cells that hold
  `Expression::zero()`.
- `general-simulator`'s `probe_phases` feature (`crates/dae-runtime/src/lib.rs`), the phase
  counters quoted above.

## History

- 2026-12-08: Discovered while measuring #81.
