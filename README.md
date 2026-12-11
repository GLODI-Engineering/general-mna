# general-mna

[![crates.io](https://img.shields.io/crates/v/general-mna.svg)](https://crates.io/crates/general-mna)
[![docs.rs](https://img.shields.io/docsrs/general-mna)](https://docs.rs/general-mna)

`general-mna` converts a SPICE netlist into the modified nodal analysis (MNA)
descriptor equation

```text
A x(t) + K dx(t)/dt = B u(t)
```

and reduces that system, symbolically or numerically, to a state space. It is
the MNA assembler behind the
[general-simulator](https://github.com/GLODI-Engineering/general-simulator)
engine, which calls it to stamp the linear part of a circuit once per solver
mode, and it is used on its own for symbolic converter work -- the averaged
state-space models and the PDFs under `artifacts/` are produced by this crate
and SymPy, not by a simulation.

```toml
[dependencies]
general-mna = "0.6"
```

The API reference is at [docs.rs/general-mna](https://docs.rs/general-mna).

It deliberately separates three jobs:

1. [`general-spice-core`](https://github.com/GLODI-Engineering/spice-lsp/tree/main/servers/core)
   parses ngspice or Xyce text.
2. This crate constructs symbolic MNA matrices and converter phase models.
3. The PyO3 binding under [`python/`](python) hands those expressions to SymPy,
   which is how the verified converter examples below are generated. The same
   DTO is what a `wasm-bindgen` front end would export.

The old Python ElSpice project was used as a behavioral reference. It is not
modified or imported by this repository, and nothing here carries its name.

## Implemented

- Symbolic stamps for `R`, `C`, `L`, `V`, `I`, `G` (VCCS), `E` (VCVS), `F`
  (CCCS), and `H` (CCVS).
- Time-varying `V`/`I` sources — `SIN`/`PULSE`/`EXP`/`PWL`/`SFFM`, the same five forms common to
  both ngspice and Xyce (see
  [`GRAMMAR.md`](https://github.com/GLODI-Engineering/spice-lsp/blob/main/docs/GRAMMAR.md)). This crate has no notion of "now": a
  source using one of these is stamped as a per-instance symbol (`Expression::symbol(name)`,
  the same pattern diode Norton currents already use below) rather than a baked literal, and
  `MnaSystem::transient_sources` exposes the parsed `TransientFunction` for the caller to
  evaluate at its own current `t` and supply via `evaluate()`'s `values` map every step.
- `D` (diode) as a companion-model conductance plus a Norton current source,
  both left as per-instance symbolic parameters (`{name}_G`, `{name}_Ioff`)
  rather than parsed from the netlist — this crate has no diode physics of
  its own; an external caller (e.g. a piecewise-linear or nonlinear circuit
  solver) supplies numeric values for those symbols via `evaluate()`,
  potentially different ones every call. See
  `NumericMnaSystem::input_values`/`::u` below.
- Mutual inductance with the SPICE relation `M = k*sqrt(L1*L2)`.
- `ic=` initial conditions on `C` and `L`, assigned into the starting state vector by
  `MnaSystem::initial_state` — see [Initial conditions](#initial-conditions-ic) below.
- Trailing parameters on a stamped device card are checked, not discarded — both the
  `key=value` fields and the positional ones, each against what that device letter's grammar
  actually permits. A build error names the line and the device, in the same shape as the block
  (`kind=...`) parser's own diagnostics. See
  [Device-card parameter checking](#device-card-parameter-checking) below, including what is
  deliberately left unchecked and why.
- Case-insensitive node, element, and controlling-source lookup.
- **One device per name.** Element names share a single case-insensitive namespace, checked over every device letter before anything is stamped. Two cards of one name are a build error, not a silently merged pair -- see [`docs/gotchas/GOTCHA-001`](docs/gotchas/GOTCHA-001-duplicate-element-name-only-checked-for-unknown-bearing-letters.md) for why the numbers used to come out right anyway. Subcircuit bodies are checked after flattening, so two instances of one `.subckt` are fine.
- SPICE numeric suffixes (`k`, `meg`, `m`, `u`, `n`, `p`, and others).
- **Every netlist number is finite.** `nan`, `inf` and `-inf` are refused wherever a field
  asks for a number -- a device value, a `kind=` block field, a `.param` default, a waveform
  argument -- naming the line, the device and the field. They used to build without a word
  and then poison the solution with nothing pointing at the device that caused it. An open
  branch is written by leaving the device out, not by an infinite value.
- Explicit errors for devices with no linear-or-externally-parameterized
  stamp (e.g. a BJT); they are never silently removed from a circuit.
- Name-based `Ron`/`Roff` switch overrides suitable for converter phases.
- Weighted descriptor averaging for any number of switching phases.
- The two-phase small-signal duty perturbation vector.
- Numeric Schur-complement reduction to `dot(x) = A_s*x + B_s*u` when the
  chosen MNA storage coordinates are independent.
- A string DTO that maps directly to Python dictionaries, JSON objects, or
  TypeScript interfaces without committing the core crate to one binding
  framework.
- `.subckt`/`X`-instance hierarchy (`src/hierarchy.rs`), expanded into one flat statement list
  before either builder sees it: dotted-path-renamed devices/blocks (`X1.R1`, `X1.X2.C3`, so
  repeated instances never collide), and a `.subckt`'s port list carries signal-domain bindings
  as freely as electrical nodes — an internal block's `in=` field bound to an external caller's
  signal, or an internal block whose own name *is* the declared port becoming externally
  addressable under the caller's binding, both fall out of the same node/name substitution with
  no extra machinery. A block-driven `V`/`I` source inside a body (`Vs a b Vs_u` beside
  `Vs_u kind=sig2phys ...`) reads its converter by the converter's flattened name, while a
  value naming a global `.param` is left as written
  (`tests/subckt_signal_sources.rs`).
  <!-- anchored: src/hierarchy.rs :: fn scoped_source_symbol -->
  `parse_and_flatten` is the one entry point that runs
  this before either builder.

Full nonlinear semiconductor device physics, behavioral sources, and symbolic (as opposed to
numeric) Schur-complement reduction are intentionally future work. The builder reports devices
with no stamp at all instead of producing an incomplete matrix.

### Initial conditions (`ic=`)

A storage element may declare the state it starts a transient run in:

```text
C1 b 0 1e-6 ic=5      * 5 V across the capacitor at t = 0
L1 a b 5e-6 ic=12     * 12 A through the inductor at t = 0
```

`MnaBuilder` collects these into `MnaSystem::initial_conditions` without touching `A`/`K`/`B`/`u`
— an initial condition constrains `x` at one instant, it does not change the circuit's
equations. `MnaSystem::initial_state(values, tolerance)` turns them into a starting `x` in
`unknowns` order, returning `None` (not an all-zero vector) for a netlist that declares none, so
a caller keeps its own "start from rest" default untouched.

#### The `.IC` directive

The same state can be declared by a `.IC` line, which is honoured, not accepted-and-dropped:

```text
.IC V(b)=5            * V(b) - V(0) = 5 V at t = 0: identical to ic=5 on a capacitor b-0
.IC V(b,c)=5          * V(b) - V(c) = 5 V: identical to ic=5 on a capacitor b-c
.IC I(L1)=12          * 12 A through L1, first node to second: identical to ic=12 on L1
.IC V(b)=5 I(L1)=12   * several assignments on one line
```

Each assignment becomes the very same `InitialCondition` the `ic=` field produces, so it is
applied by `initial_state`, checked by the same consistency rules below, and a `.IC V(b)=5`
beside `C1 b 0 1e-6 ic=4` is a `ConflictingConditions` error, never resolved in favour of
whichever came last. A `.IC` that names a node no element connects to, ground, an element that
is not an inductor, or anything other than `V(...)`/`I(...)` is a build error naming the line
(`line N: .IC '<target>' ...`). `.NODESET`, a hint to a DC operating-point solve this crate does
not perform, is reported in `warnings` as having no effect.

A `.IC` inside a `.subckt` body is resolved through `parse_and_flatten` exactly like the body's
element cards and `phys2sig` `node=`/`branch=` fields: a declared port names the caller's
connecting node, an internal node or element name gets the instance's dotted prefix
(`.IC V(mid)=5 I(L1)=2` in `X1` becomes `V(X1.mid)`, `I(X1.L1)`), and ground stays ground. Each
instance of the subcircuit gets its own copy, and an unknown target is reported under the
resolved name (`.IC 'V(X1.nowhere)' names node 'X1.nowhere', ...`).

#### Sign conventions

**A capacitor's `ic` is the first node's voltage minus the second's.** `C1 b 0 1e-6 ic=5` means
`V(b) - V(0) = 5 V`; writing `C1 0 b 1e-6 ic=5` declares `-5 V` on node `b` instead.

**An inductor's `ic` is the current flowing from its first node to its second node, through the
inductor.** `L1 a b 5e-6 ic=12` puts 12 A into terminal `a` and out of terminal `b`. This is
exactly the sign of the system's own `I(L1)` unknown, because a branch device's incidence stamp
puts `+1` in its first node's KCL row — a positive branch current leaves that node and enters
the element. Writing `L1 b a 5e-6 ic=12` therefore declares the *opposite* physical current,
which is the mistake worth checking for first when an inductor starts a run backwards.

#### It is an assignment, not a solve

This is what "use initial conditions" means: the operating point is *skipped*. The declared
states are written into `x`, every other unknown starts at rest, and the system that actually
gets solved is not touched at all — no element is swapped for a source, nothing is opened or
shorted, and no auxiliary unknown is introduced, so the `unknowns` ordering (a public contract
of this crate) cannot move.

| unknown | at `t = 0` |
|---|---|
| an `ic`-bearing inductor's `I(<name>)` | the declared current |
| an `ic`-bearing capacitor's node-voltage *difference* | the declared voltage |
| everything else — other node voltages, source branch currents, `ic`-free storage | `0` |

A capacitor's condition is a statement about two unknowns, not one, so the `ic`-bearing
capacitors are treated as a graph over nodes — one edge per condition — and each connected
component's potentials are propagated from a root at `0`: ground when the component touches
ground, otherwise the component's lowest-indexed node, since a floating island's absolute
potential is not something the netlist declared. A series chain and a floating island both come
out right, and the result does not depend on the order the cards appear in.

The returned vector therefore need not satisfy the circuit's algebraic constraints, exactly like
any hand-built starting vector. That is not a defect: a first backward-Euler step re-imposes
them. It is also the visible difference from a constrained operating-point *solve*, which would
let the rest of the circuit move to accommodate a value the netlist only ever declared about one
element, and would hand back an `ic`-free capacitor pre-charged by a circuit that has not run
yet.

#### What is reported rather than silently overridden

- `ic=` values that contradict *each other* — a loop of `ic`-bearing capacitors whose declared
  voltages do not sum to zero — are `InitialStateError::ConflictingConditions`.
- An assignment that violates one of the circuit's own algebraic equations, in which every
  unknown is fixed by an `ic=`, is `InitialStateError::InconsistentWithCircuit`. That covers an
  `ic` on a capacitor wired directly across an ideal voltage source (the source's branch
  equation already fixes that voltage) and two series inductors whose `ic` values declare
  different currents (the shared node's KCL row already fixes them equal). Only equations with
  no `K` row are checked, and only those all of whose unknowns are assigned: an equation with a
  free unknown in it, or with storage in it, is one the circuit can still satisfy on its own,
  and the first solved step is where that happens.

### Device-card parameter checking

`general-spice-core` hands every token after a device card's node list over uninterpreted, so a
token this crate does not read is one it would otherwise drop in silence — leaving a plausible
waveform for a circuit nobody wrote. Every card this crate has a stamp for is therefore held to
its letter's own grammar, before any indexing or stamping:

| letter | positional parameters accepted |
|---|---|
| `R`, `C`, `L` | exactly one value |
| `K` | exactly one value, the coupling coefficient |
| `E`, `G` (classic four-node form) | exactly one value, the gain |
| `F`, `H` | exactly two: a controlling source's name, then a gain |
| `V`, `I` | a bare leading DC value and/or `DC <value>`, an `AC <magnitude> [<phase>]` specification, and at most one `SIN`/`PULSE`/`EXP`/`PWL`/`SFFM` call whose arguments parse as that function's own parameter list |
| `D` | a model name, an optional area factor, an optional `OFF` |

`key=value` fields are checked separately against the (short) list each letter accepts: `ic` on
`C` and `L`, nothing anywhere else. `V1 1 0 10 wibble`, `V1 1 0 SNI(0 10 1000)`,
`V1 1 0 PWL(0 0 1m)`, `R1 a 0 1000 tc1=0.001` and `C1 b 0 1e-6 wibble=5` are all build errors
naming the line and the device.

#### Known limits of that checking

These are the tokens a typo can still hide in. They are listed because the alternative is
pretending the check is total:

- **A diode's model name.** This crate does not stamp a diode from a device model at all (a `D`
  card becomes the symbolic `{name}_G`/`{name}_Ioff` pair above), so there is no parameter set
  to check a name against — and even a crate that had one could not settle the question from the
  netlist alone, because the `.model` card may live behind an `.include` this crate never
  resolves. An unrecognized name would mean "not found here", not "misspelled".
- **A controlled source's controlling-source name** is checked, but later and by a different
  error (`UnknownControllingBranch`), once the branch index exists.
- **A symbol where an `AC` magnitude or phase belongs.** `AC {gain}` is a legitimate
  parameterized magnitude and nothing in the token distinguishes it from a misspelling, so at
  most two value-shaped tokens are consumed after `AC`; a third falls through and is rejected.
- **Every parameter of a device letter this crate has no stamp for** — `M`, `Q`, `J` and the
  rest. An `M` card's `L=1u W=10u` is valid netlist text this crate simply has no model for, and
  those letters are governed by `UnsupportedElementPolicy`: under `Error` the card is already
  rejected outright, and under `IgnoreWithWarning` the caller has explicitly asked for it to be
  tolerated with a warning. Field-checking it would turn that tolerance into a hard error, which
  is a different decision from the one this checking makes.
- **A switch-assigned element's positional parameters.** Its value is replaced wholesale by the
  configured on/off resistance, so its own grammar is not this crate's to enforce; its
  `key=value` fields are still checked.

#### Block (`kind=`) lines

The same rule holds for a block line, with no per-kind table to maintain: the block parser
records every `key=value` field it reads while building the `kind=` at hand, and a field left
over afterwards — one no code path for that kind consulted, present or not — is rejected as
`line N: device '<name>' unknown field '<key>' (kind=<kind> accepts only: ...)`, listing the
keys that kind did consult. `G kind=tf in=U num=[1] den=[1,1] wibble=3` is a build error, not a
transfer function with a comment. Conditionally read fields (`up_down=`/`reset=` on a counter,
`clamp_lo_in=`/`clamp_hi_in=` instead of `clamp_lo=`/`clamp_hi=` on a PID, `ic=`/`y0=`) are
accepted exactly when they are read. No kind is exempt: the `cscript`/`pyblock`/`pyfunc`/
`octfunc`/`octblock` escape hatches take their configuration from the library or script they
name, not from free-form fields on the netlist line.

### Numeric evaluation of source values (`NumericMnaSystem`)

`MnaSystem::evaluate()` numerically evaluates `a`, `k`, `b`, and now also each
input's own value (`input_values`) and the expanded right-hand side (`u`) —
this matters for a source whose numeric value genuinely changes between
`evaluate()` calls (a diode's `{name}_Ioff`, or `{name}_G`, resolved
differently every simulation timestep by an external solver) as opposed to a
netlist-declared `V`/`I` source whose literal value never changes after
parsing. Evaluating an input's value is best-effort: a symbol with no entry
in the `values` map (e.g. a duty ratio a caller only cares about symbolically
while evaluating unrelated matrices) yields `f64::NAN` for that input rather
than failing the whole `evaluate()` call, and contributes `0.0` (not `NAN`)
to every row of `u`.

## Basic use

```rust
use std::collections::BTreeMap;
use general_mna::MnaBuilder;
use general_spice_core::Dialect;

let netlist = "V1 in 0 1\nR1 in out R\nC1 out 0 C";
let mna = MnaBuilder::new(Dialect::Ngspice).build_fragment(netlist)?;

assert_eq!(mna.unknowns(), ["V(in)", "V(out)", "I(V1)"]);

let values = BTreeMap::from([
    ("R".to_string(), 1_000.0),
    ("C".to_string(), 1e-6),
]);
let state_space = mna.evaluate(&values)?.to_state_space(1e-12)?;
// state_space.states == ["V(out)"]
# Ok::<(), Box<dyn std::error::Error>>(())
```

Run the complete example with:

```bash
cargo run --example rc_state_space
```

Use `build_document` instead of `build_fragment` for a normal SPICE file with
a mandatory title line.

## Full system: electrical + block/signal-domain graph (`build_system`)

`MnaBuilder::build_fragment` above only sees electrical elements. A netlist may also declare
`kind=...` block/signal-domain statements (PID compensators, PWM modulators, logic, coordinate
transforms — see
[`GRAMMAR.md`](https://github.com/GLODI-Engineering/spice-lsp/blob/main/docs/GRAMMAR.md) §12) and `.subckt`/`X`-instance hierarchy. For
those, use `build_system` instead — it flattens hierarchy, builds the electrical `MnaSystem`,
and dispatches every block statement, all in one call:

```rust
use general_mna::{build_system};
use general_spice_core::Dialect;

let netlist = "V1 in 0 1\nR1 in out R\nC1 out 0 C\n\
     ERR kind=const value=0\nPID1 kind=pid in=ERR kp=1 ki=0 kd=0 n=1 clamp_lo=-1 clamp_hi=1";
let system = build_system(netlist, Dialect::Ngspice)?;
// system.mna            -> the same MnaSystem build_fragment produces
// system.ideal_diodes   -> named `D` instances (kind=ideal_diode, or no kind= at all)
// system.ideal_switches -> named ideal-switch instances (kind=ideal_switch)
// system.gates          -> each ideal switch's resolved gate-drive signal
// system.blocks         -> every `kind=...` instance, in declaration order
# Ok::<(), Box<dyn std::error::Error>>(())
```

This crate does not evaluate the block graph over time — [`block_graph`] only defines the type
vocabulary (`BlockKind`, `Signal`, `GateBinding`, ...); a sibling `dae-runtime` crate imports
these types to actually step them through a transient simulation alongside the electrical
solve. Every type and field there is documented — `cargo doc --open -p general-mna` and start
at the `block_graph` module.

## Converter averaging

Build each topology from the same parsed netlist and override switch names:

```rust
use general_mna::{
    average, BuildOptions, Expression, MnaBuilder, SwitchState, WeightedPhase,
};
use general_spice_core::Dialect;

let netlist = "V1 in 0 Vin\nS1 in sw ctrl 0 ideal\nL1 sw out L\nC1 out 0 C\nR1 out 0 R";

let mut on_options = BuildOptions::default();
on_options.set_switch("S1", SwitchState::On);
let on = MnaBuilder::with_options(Dialect::Ngspice, on_options)
    .build_fragment(netlist)?;

let mut off_options = BuildOptions::default();
off_options.set_switch("S1", SwitchState::Off);
let off = MnaBuilder::with_options(Dialect::Ngspice, off_options)
    .build_fragment(netlist)?;

let d = Expression::symbol("D");
let one_minus_d = Expression::one() - d.clone();
let averaged = average(&[
    WeightedPhase { system: &on, weight: &d },
    WeightedPhase { system: &off, weight: &one_minus_d },
])?;
# Ok::<(), Box<dyn std::error::Error>>(())
```

The override applies a resistor between the first two terminals of a named
device. This preserves one unknown vector across all phases, which is required
for averaging. It also allows an ideal-switch instance to be treated as an
idealized educational switch without implementing a MOS compact model.

## Python, SymPy, and JavaScript

`MnaSystem::to_string_system()` returns row-major `A`, `K`, `B`, and expanded
`U` arrays plus unknown/input names. The expression syntax (`+`, `*`, `/`, and
`sqrt`) is accepted by SymPy and common JavaScript math-expression libraries.

The DTO a wrapper needs is exactly one call:

```text
build_fragment(source, dialect, switch_states) -> StringMnaSystem
```

That is what the PyO3 binding below exposes, and what a `wasm-bindgen` front
end would export for a browser. Keep symbolic matrix reduction in SymPy; use
this crate's numeric reduction once parameter values are supplied.

### Native Python binding

The PyO3 module -- behind the optional `python` feature -- exposes both
symbolic MNA construction and native numeric state-space reduction:

```bash
./python/build_binding.sh
PYTHONPATH=python python3 -c \
  "from general_mna import build_mna; print(build_mna('R1 1 0 1k'))"
```

For a packaged installation, `python/pyproject.toml` is configured for
Maturin and builds the same `general_mna._native` module -- one name for the
crate, the Rust library, the Python package and the distribution.

## Verified converter examples

The Python layer uses the Rust binding to construct the exact ON and OFF MNA
topologies, reduces each descriptor system symbolically with SymPy, and then
performs state-space averaging. Separate textbook Kirchhoff equations provide
the verification oracle—generated artifacts are rejected if any symbolic
matrix or transfer-function residual is nonzero.

Generated notebooks:

- [`notebooks/buck_state_space_averaging.ipynb`](notebooks/buck_state_space_averaging.ipynb)
- [`notebooks/boost_state_space_averaging.ipynb`](notebooks/boost_state_space_averaging.ipynb)
- [`notebooks/buck_boost_state_space_averaging.ipynb`](notebooks/buck_boost_state_space_averaging.ipynb)

Generated reports:

- [`artifacts/buck_converter_state_space.pdf`](artifacts/buck_converter_state_space.pdf)
- [`artifacts/boost_converter_state_space.pdf`](artifacts/boost_converter_state_space.pdf)
- [`artifacts/buck_boost_converter_state_space.pdf`](artifacts/buck_boost_converter_state_space.pdf)

Regenerate everything with `make artifacts`, then run the gate, `./scripts/gates.sh` (`make test`
runs the same file).

Both the notebooks and the reports are reproducible builds: an unchanged model regenerates
them byte for byte, so `git diff --exit-code -- notebooks artifacts` after `make artifacts`
answers "did my change move a reported equation?" rather than "did I run the generator?".
For the PDFs that needs `pdflatex` to be told a fixed instant instead of reading the clock,
which `scripts/generate_pdfs.py` does with `SOURCE_DATE_EPOCH` — see its comments, the
`pdflatex` invocation beside them, and
[GOTCHA-005](docs/gotchas/GOTCHA-005-the-pdf-id-depends-on-the-output-file-name-as-given.md).
`python/tests/test_pdf_reproducibility.py` keeps that property true; it is skipped where
`pdflatex` is not installed, which includes CI by decision (#107) — run it locally before
pushing a change to a report.

## Development

The parser dependency is currently a sibling path so local parser work is used
immediately without editing either repository:

```toml
general-spice-core = { path = "../spice-lsp/servers/core", version = "0.1.0" }
```

`general-spice-core` is published, so the manifest carries both: the path wins
for a local checkout with the sibling repository beside it, and the `version`
is what a build from crates.io resolves.

The quality gate is one file, [`scripts/gates.sh`](scripts/gates.sh), and CI runs that same file:
read it for the commands, and for what it leaves to other jobs. Every cargo invocation in it names
`-p general-mna`, and never `cargo fmt --all`: `--all` walks the sibling `path`
dependencies above into `general-simulator`'s and `spice-lsp`'s own workspaces
and checks around a hundred files in three other repositories, most of them
crates this one does not depend on. Formatting those is their repositories'
job, and `cargo fmt --all` without `--check` *writes* to them.

### Contributor workflow

Repository guidance is in [`AGENTS.md`](AGENTS.md). Install the file-hygiene,
Rust-formatting, Python-compilation, gotcha-index, gate-guard, and Conventional
Commit hooks once per clone:

```bash
pre-commit install --install-hooks
```

Recurring workflows live in [`.claude/skills`](.claude/skills), and the dated
continuity log lives in [`docs/journal`](docs/journal).
