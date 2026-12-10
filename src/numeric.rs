use std::collections::{BTreeMap, BTreeSet};
use std::fmt;

use crate::expression::{normalize_symbol, resolve_symbol};
use crate::{EvaluationError, InitialCondition, Matrix, MnaSystem};

/// Numerically evaluated descriptor system.
#[derive(Debug, Clone, PartialEq)]
pub struct NumericMnaSystem {
    /// Memoryless matrix.
    pub a: Matrix<f64>,
    /// Storage matrix.
    pub k: Matrix<f64>,
    /// Independent-source incidence matrix.
    pub b: Matrix<f64>,
    /// Unknown names.
    pub unknowns: Vec<String>,
    /// Input names.
    pub inputs: Vec<String>,
    /// Source values in `inputs` order, evaluated the same way `a`/`k`/`b` are. Unlike
    /// [`crate::MnaSystem::u`] (baked once, symbolically, at build time from each netlist
    /// source's literal value), this is recomputed by every [`MnaSystem::evaluate`] call —
    /// which matters for a source whose value genuinely changes between evaluations, such as
    /// a piecewise-linear device's Norton-equivalent current (`{name}_Ioff`), rather than a
    /// netlist-declared `V`/`I` source whose value never changes after parsing.
    ///
    /// Evaluating an input's value is best-effort, not required: a source whose symbol has no
    /// entry in `values` (e.g. a duty ratio or `Vin` a caller only cares about symbolically,
    /// while evaluating unrelated structural matrices) gets `f64::NAN` here rather than
    /// failing the whole [`MnaSystem::evaluate`] call, matching this method's existing
    /// behavior for `a`/`k`/`b` requiring only the symbols the caller actually supplied. `u`
    /// below treats a `NAN` input as contributing `0.0`, not `NAN`, to every row.
    pub input_values: Vec<f64>,
    /// The expanded right-hand side `B * input_values`, in unknown order — the numeric twin
    /// of [`crate::MnaSystem::u`], computed fresh from `input_values` above rather than from
    /// the netlist's original (possibly stale) literal values. Rows depending only on inputs
    /// that evaluated successfully are exact; see `input_values` above for the unresolved case.
    pub u: Vec<f64>,
}

/// Explicit state-space system `dot(x) = A*x + B*u`.
#[derive(Debug, Clone, PartialEq)]
pub struct NumericStateSpace {
    /// Dynamics matrix.
    pub a: Matrix<f64>,
    /// Input matrix.
    pub b: Matrix<f64>,
    /// Dynamic variable names.
    pub states: Vec<String>,
    /// Independent input names.
    pub inputs: Vec<String>,
    /// Indices of the dynamic variables in the original MNA vector.
    pub mna_state_indices: Vec<usize>,
}

impl MnaSystem {
    /// Evaluates component expressions using explicit values plus numeric
    /// `.param` defaults from the netlist.
    pub fn evaluate(
        &self,
        values: &BTreeMap<String, f64>,
    ) -> Result<NumericMnaSystem, EvaluationError> {
        let environment = self.environment(values);
        let Sources { b, input_values, u } = self.evaluate_sources(&environment)?;

        Ok(NumericMnaSystem {
            a: evaluate_matrix(&self.a, &environment)?,
            k: evaluate_matrix(&self.k, &environment)?,
            b,
            unknowns: self.unknowns.clone(),
            inputs: self.inputs.clone(),
            input_values,
            u,
        })
    }

    /// Evaluates the system, reusing `A` and `K` while the symbols they read are unchanged.
    ///
    /// Equal, always, to [`evaluate`](Self::evaluate) -- tested, including across a value that
    /// changes and one that does not.
    ///
    /// `A` and `K` are built from conductances: component values, and a timestep the caller
    /// folds in afterwards. In a transient run those do not move, while the source values and
    /// any externally driven inputs move every step. So re-evaluating `A` and `K` walks two
    /// `order x order` fields of expression trees per step to reproduce, entry for entry, what
    /// the step before produced.
    ///
    /// # Why this is validated rather than keyed
    ///
    /// The cache does not assume which symbols vary. [`EvaluationCache`] asks the two matrices
    /// which symbols they actually read -- transitively through `parameter_defaults`, since a
    /// symbol in `A` may be a parameter whose own default reads something else -- and compares
    /// only those values against the previous call. A symbol `A` does not read cannot
    /// invalidate it, and a symbol it does read cannot fail to. That matters because a wrong
    /// key here produces no error: it returns the conductances of a circuit the caller is no
    /// longer simulating, and the run reports plausible numbers for it.
    ///
    /// The comparison is one pass over that symbol list; the evaluation it skips is every
    /// stamped cell of both matrices -- two `order x order` fields to walk, of which the
    /// stamped cells are what `evaluate_matrix` still evaluates since #81.
    pub fn evaluate_cached(
        &self,
        values: &BTreeMap<String, f64>,
        cache: &mut EvaluationCache,
    ) -> Result<NumericMnaSystem, EvaluationError> {
        let environment = self.environment(values);
        let Sources { b, input_values, u } = self.evaluate_sources(&environment)?;

        let (a, k) = match cache.reusable(&environment, self.unknowns.len()) {
            Some((a, k)) => {
                cache.reuses += 1;
                (a, k)
            }
            None => {
                let a = evaluate_matrix(&self.a, &environment)?;
                let k = evaluate_matrix(&self.k, &environment)?;
                cache.store(&environment, a.clone(), k.clone());
                (a, k)
            }
        };

        Ok(NumericMnaSystem {
            a,
            k,
            b,
            unknowns: self.unknowns.clone(),
            inputs: self.inputs.clone(),
            input_values,
            u,
        })
    }

    /// The symbols `A` and `K` read, transitively through `parameter_defaults`.
    ///
    /// A symbol appearing in `A` may be a parameter name, whose default expression reads further
    /// symbols; those count too, because changing one of them changes `A`.
    pub fn memoryless_symbols(&self) -> BTreeSet<String> {
        let mut pending: Vec<String> = Vec::new();
        for matrix in [&self.a, &self.k] {
            for expression in matrix.iter() {
                pending.extend(expression.symbols());
            }
        }
        let mut seen = BTreeSet::new();
        while let Some(symbol) = pending.pop() {
            if !seen.insert(symbol.clone()) {
                continue;
            }
            // Canonically, because `parameter_defaults` is canonically keyed while a symbol in
            // `A` carries the spelling its device card used. An exact lookup here misses a
            // default whose case differs, and the symbols that default reads then go unwatched
            // -- a stale `A` served for a change that does reach it, which is a wrong answer
            // rather than a slow one.
            if let Some(default) = self.parameter_defaults.get(&normalize_symbol(&symbol)) {
                pending.extend(default.symbols());
            }
        }
        seen
    }

    /// Evaluates **only** the source vector `u`, skipping `A` and `K`.
    ///
    /// Equal, always, to `self.evaluate(values)?.u` -- the two share the code that computes it,
    /// and a test asserts the equality -- but it does not evaluate the two `order x order`
    /// expression matrices whose entries the caller would drop.
    ///
    /// This exists for one caller: a trapezoidal step needs the sources at `t - dt` as well as
    /// at `t`, and asking `evaluate` for them evaluated the whole system twice per timestep to
    /// use `order` numbers of the second one. Measured in `general-simulator`, that second call
    /// was comparable to the first, together about a third of a transient run.
    pub fn evaluate_u(&self, values: &BTreeMap<String, f64>) -> Result<Vec<f64>, EvaluationError> {
        let environment = self.environment(values);
        Ok(self.evaluate_sources(&environment)?.u)
    }

    /// The symbol table an evaluation runs against: the parameter defaults this system carries,
    /// overridden by the caller's values.
    ///
    /// **Keyed canonically**, by [`normalize_symbol`], including the caller's own keys — a
    /// caller keeps its own spelling, this does not ask it to change. One canonically keyed map
    /// is what lets every lookup into it be a lookup rather than a case-insensitive search, and
    /// it is why the evaluator and [`EvaluationCache`] can share one resolution function instead
    /// of each having its own idea of a symbol's name (#82, #88).
    ///
    /// A default is resolved against the values already resolved, repeatedly until a pass adds
    /// nothing, so a `.param` whose value is another `.param` resolves instead of silently
    /// vanishing from the environment. A caller's value for a name wins outright: a default for
    /// a name already supplied is never evaluated.
    fn environment(&self, values: &BTreeMap<String, f64>) -> BTreeMap<String, f64> {
        let mut environment: BTreeMap<String, f64> = values
            .iter()
            .map(|(name, value)| (normalize_symbol(name), *value))
            .collect();
        loop {
            let mut resolved_one = false;
            for (name, expression) in &self.parameter_defaults {
                let key = normalize_symbol(name);
                if environment.contains_key(&key) {
                    continue;
                }
                if let Ok(value) = expression.evaluate(&environment) {
                    environment.insert(key, value);
                    resolved_one = true;
                }
            }
            if !resolved_one {
                break;
            }
        }
        environment
    }

    /// `B`, the input values, and the `u = B * input_values` they imply.
    ///
    /// Shared by `evaluate` and `evaluate_u` so the vector cannot differ between them.
    fn evaluate_sources(
        &self,
        environment: &BTreeMap<String, f64>,
    ) -> Result<Sources, EvaluationError> {
        let b = evaluate_matrix(&self.b, environment)?;
        let input_values: Vec<f64> = self
            .input_values
            .iter()
            .map(|expression| expression.evaluate(environment).unwrap_or(f64::NAN))
            .collect();
        let order = self.unknowns.len();
        let mut u = vec![0.0; order];
        for row in 0..order {
            for (column, input_value) in input_values.iter().enumerate() {
                if !input_value.is_nan() {
                    u[row] += b[(row, column)] * input_value;
                }
            }
        }
        Ok(Sources { b, input_values, u })
    }
}

/// Default residual tolerance for [`MnaSystem::initial_state`]'s consistency check, relative to
/// the magnitude of the constraint row being checked. Matches the magnitude the state-space
/// reduction in this module is normally called with; pass an explicit value for a circuit whose
/// element values span a very different range.
pub const DEFAULT_INITIAL_STATE_TOLERANCE: f64 = 1e-12;

/// Why a netlist's declared `ic=` values could not be turned into a starting state vector.
#[derive(Debug, Clone, PartialEq)]
pub enum InitialStateError {
    /// A component value, or an `ic=` value itself, could not be evaluated numerically.
    Evaluation(EvaluationError),
    /// Two or more `ic=` values on capacitors contradict each other, independently of the rest
    /// of the circuit: they form a loop whose declared voltages do not sum to zero, so no
    /// assignment of node voltages satisfies all of them at once.
    ConflictingConditions {
        /// The element whose condition closed the contradictory loop.
        element: String,
        /// The voltage the other conditions in the loop already imply across it, in the
        /// orientation the loop was walked in — which may be the reverse of the card's own
        /// node order, so compare it with `declared` rather than reading a polarity out of it.
        implied: f64,
        /// The voltage this element declares, in that same orientation.
        declared: f64,
    },
    /// An assignment violates one of the circuit's own algebraic constraints — every unknown in
    /// that constraint is fixed by an `ic=`, and the values they are fixed to do not satisfy it.
    ///
    /// The two textbook cases: an `ic` on a capacitor wired directly across an ideal voltage
    /// source (the source's branch equation already fixes that voltage), and two series
    /// inductors whose `ic` values declare different currents (the shared node's KCL row
    /// already fixes them equal).
    InconsistentWithCircuit {
        /// The unknown whose equation is violated. A node voltage `V(n)` names that node's KCL
        /// equation; a branch current `I(name)` names that device's own branch equation.
        constraint: String,
        /// The constraint's residual at the assigned state — how far from satisfied it is, in
        /// the equation's own units.
        residual: f64,
    },
}

impl fmt::Display for InitialStateError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Evaluation(error) => {
                write!(f, "cannot evaluate the ic= initial state: {error}")
            }
            Self::ConflictingConditions {
                element,
                implied,
                declared,
            } => write!(
                f,
                "contradictory ic= values: '{element}' declares {declared} V across itself, but \
                 the other ic= conditions it forms a loop with already imply {implied} V in the \
                 same orientation"
            ),
            Self::InconsistentWithCircuit {
                constraint,
                residual,
            } => write!(
                f,
                "the declared ic= values do not satisfy the circuit's own equation for \
                 {constraint} (residual {residual}); every unknown in that equation is fixed by \
                 an ic=, so nothing is left free to absorb the difference — check for an ic on a \
                 capacitor across an ideal voltage source, or series inductors declaring \
                 different currents"
            ),
        }
    }
}

impl std::error::Error for InitialStateError {}

impl From<EvaluationError> for InitialStateError {
    fn from(error: EvaluationError) -> Self {
        Self::Evaluation(error)
    }
}

impl MnaSystem {
    /// Turns this netlist's declared `ic=` values into the starting state vector of a transient
    /// run, in `unknowns` order — the `x` at `t = 0`.
    ///
    /// Returns `Ok(None)` when the netlist declares no `ic=` at all, so a caller can keep its
    /// existing "start from rest" default untouched rather than having to special-case an
    /// all-zero vector.
    ///
    /// # It is an assignment, not a solve
    ///
    /// This is what "use initial conditions" means: the operating point is *skipped*. The
    /// declared states are written into `x`, every other unknown starts at rest, and the system
    /// that actually gets solved — `A`, `K`, `B`, `u` — is not touched at all. No element is
    /// swapped for a source, nothing is opened or shorted, and no auxiliary unknown is
    /// introduced, so the `unknowns` ordering (a public contract of this crate) cannot move.
    ///
    /// Concretely, the assigned unknowns are:
    ///
    /// - for an `ic`-bearing inductor, its own branch-current unknown `I(<name>)`, set to `ic`;
    /// - for an `ic`-bearing capacitor, the *difference* between its two node voltages, which
    ///   is not one unknown but two. Those capacitors are treated as a graph over nodes, one
    ///   edge per declared `ic`, and each connected component's potentials are propagated from
    ///   a root at `0`: ground when the component touches ground, otherwise the component's
    ///   lowest-indexed node. A series chain and a floating island therefore both come out
    ///   right, and the result does not depend on the order the cards appear in.
    ///
    /// Everything else — the other node voltages, every source's branch current, every
    /// `ic`-free capacitor's voltage — stays at `0`. That is the visible difference from a
    /// constrained operating-point solve, which would let the rest of the circuit move to
    /// accommodate the declared value and would hand back an `ic`-free capacitor pre-charged by
    /// a circuit that has not run yet.
    ///
    /// The vector this returns therefore need not satisfy the circuit's algebraic constraints,
    /// exactly like any hand-built `x_initial`. That is a consumer's problem to know about, not
    /// a defect: a first backward-Euler step re-imposes them.
    ///
    /// # What is reported rather than silently overridden
    ///
    /// - `ic=` values that contradict *each other* — a loop of `ic`-bearing capacitors whose
    ///   declared voltages do not sum to zero — are [`InitialStateError::ConflictingConditions`].
    /// - An assignment that violates one of the circuit's own algebraic equations, in which
    ///   every unknown is fixed by an `ic=`, is
    ///   [`InitialStateError::InconsistentWithCircuit`]. That covers an `ic` on a capacitor
    ///   directly across an ideal voltage source, and series `ic`-bearing inductors declaring
    ///   different currents. Only equations with no `K` row are checked, and only those all of
    ///   whose unknowns are assigned: any equation with a free unknown in it, or with storage
    ///   in it, is one the circuit can still satisfy and is not this method's business.
    ///
    /// # Sign conventions
    ///
    /// Stated in full on [`InitialCondition`], and worth repeating for the one that is
    /// routinely misremembered: an inductor's `ic` is the current flowing **from its first
    /// node to its second node, through the inductor**. `L1 a b 5e-6 ic=12` puts 12 A into `a`
    /// and out of `b`; `L1 b a 5e-6 ic=12` is the opposite physical current.
    ///
    /// `values` supplies any symbol the netlist left open, exactly as
    /// [`MnaSystem::evaluate`] takes it. `tolerance` is the relative residual threshold of the
    /// consistency check; see [`DEFAULT_INITIAL_STATE_TOLERANCE`].
    pub fn initial_state(
        &self,
        values: &BTreeMap<String, f64>,
        tolerance: f64,
    ) -> Result<Option<Vec<f64>>, InitialStateError> {
        if self.initial_conditions.is_empty() {
            return Ok(None);
        }

        let order = self.unknowns.len();
        // The same symbol table `evaluate` runs against, rather than a second copy of how to
        // build one: an `ic=` value reads parameters exactly as a device value does, so the two
        // cannot be allowed to resolve a name differently.
        let environment = self.environment(values);

        let mut x = vec![0.0; order];
        let mut assigned = vec![false; order];

        for condition in &self.initial_conditions {
            let InitialCondition::InductorCurrent { branch, value, .. } = condition else {
                continue;
            };
            x[*branch] = value.evaluate(&environment)?;
            assigned[*branch] = true;
        }

        assign_capacitor_potentials(
            &self.initial_conditions,
            &environment,
            tolerance,
            &mut x,
            &mut assigned,
        )?;

        let numeric = self.evaluate(values)?;
        check_assignment_against_circuit(&numeric, &x, &assigned, tolerance)?;

        Ok(Some(x))
    }
}

/// Propagates the node potentials implied by every `ic`-bearing capacitor.
///
/// Each condition is an edge `v(positive) - v(negative) = ic` over the node unknowns, with
/// ground as an extra vertex pinned at `0`. Every connected component is walked breadth-first
/// from a root held at `0` — ground when the component contains it, otherwise the component's
/// lowest-indexed node, since a floating island's absolute potential is not something the
/// netlist declared and any choice is as good as another. An edge that closes a loop with a
/// mismatching sum is a contradiction between the conditions themselves and is reported.
/// A vertex of the `ic`-bearing-capacitor graph: an index into `unknowns` for a node voltage, or
/// `None` for ground, which is not an unknown and is always at zero.
type PotentialNode = Option<usize>;

/// One edge of that graph, as stored on the vertex it leaves: the vertex it reaches, the voltage
/// `v(this) - v(that)` the condition declares *in that direction*, and the element that declared
/// it, for diagnostics. Each condition contributes two, one per direction.
type PotentialEdge<'a> = (PotentialNode, f64, &'a str);

fn assign_capacitor_potentials(
    conditions: &[InitialCondition],
    environment: &BTreeMap<String, f64>,
    tolerance: f64,
    x: &mut [f64],
    assigned: &mut [bool],
) -> Result<(), InitialStateError> {
    let mut edges: BTreeMap<PotentialNode, Vec<PotentialEdge<'_>>> = BTreeMap::new();
    for condition in conditions {
        let InitialCondition::CapacitorVoltage {
            element,
            positive,
            negative,
            value,
        } = condition
        else {
            continue;
        };
        let volts = value.evaluate(environment)?;
        edges
            .entry(*positive)
            .or_default()
            .push((*negative, volts, element.as_str()));
        edges
            .entry(*negative)
            .or_default()
            .push((*positive, -volts, element.as_str()));
    }

    let mut potential: BTreeMap<PotentialNode, f64> = BTreeMap::new();
    // `BTreeMap` iteration puts `None` (ground) first and then ascending node indices, which is
    // exactly the root order this method documents.
    let roots: Vec<PotentialNode> = edges.keys().copied().collect();
    for root in roots {
        if potential.contains_key(&root) {
            continue;
        }
        potential.insert(root, 0.0);
        let mut queue = std::collections::VecDeque::from([root]);
        while let Some(node) = queue.pop_front() {
            let here = potential[&node];
            for (neighbor, delta, element) in edges.get(&node).into_iter().flatten() {
                // `delta` is `v(node) - v(neighbor)` as stored above.
                let implied = here - delta;
                match potential.get(neighbor) {
                    Some(known) => {
                        let scale = known.abs().max(implied.abs()).max(1.0);
                        if (known - implied).abs() > tolerance * scale {
                            return Err(InitialStateError::ConflictingConditions {
                                element: (*element).to_string(),
                                implied: here - known,
                                declared: *delta,
                            });
                        }
                    }
                    None => {
                        potential.insert(*neighbor, implied);
                        queue.push_back(*neighbor);
                    }
                }
            }
        }
    }

    for (node, volts) in potential {
        if let Some(index) = node {
            x[index] = volts;
            assigned[index] = true;
        }
    }
    Ok(())
}

/// Reports an assignment that violates one of the circuit's own algebraic equations.
///
/// Only rows with an all-zero `K` row are checked: a row with storage in it describes a
/// derivative this method says nothing about, so its residual at `t = 0` is not a contradiction
/// — it is the current that starts flowing. And within those rows, only the ones every one of
/// whose unknowns is assigned: a row with a free unknown left in it is a row the circuit can
/// still satisfy on its own, and the first solved step is where that happens.
fn check_assignment_against_circuit(
    numeric: &crate::NumericMnaSystem,
    x: &[f64],
    assigned: &[bool],
    tolerance: f64,
) -> Result<(), InitialStateError> {
    let order = x.len();
    for row in 0..order {
        if (0..order).any(|col| numeric.k[(row, col)] != 0.0) {
            continue;
        }
        let contributing: Vec<usize> = (0..order)
            .filter(|col| numeric.a[(row, *col)] != 0.0)
            .collect();
        // A *state* is determined whether or not it carries an `ic`: `initial_state` starts
        // every unknown at zero and only overwrites the ones an `ic` names, so an `ic`-free
        // inductor current is pinned at zero, not free. Nothing re-solves it -- the integrator
        // takes that zero as the initial current -- so a row containing it is fully determined
        // and its residual is a real contradiction. Treating it as free is what let an
        // inductor cut-set with an `ic` on some of its branches and not others be accepted
        // silently, starting 134% away from the requested current.
        //
        // Dynamic variables are the indices whose row in `K` is nonzero, the same test
        // `schur_complement` uses.
        // Restricted to inductor *branch currents*, which are the states nothing re-solves. A
        // capacitor's node voltage is also a state started at zero, but it is shared with the
        // resistive network and the first step genuinely does re-impose it -- treating it as
        // determined rejects `V1 a 0 400` + an `ic`-free capacitor on `a` with residual -400,
        // which is the documented and correct behaviour, not a contradiction. Measured: that
        // over-reach rejected 12 of 40 of this project's own committed decks.
        //
        // An inductor branch current is `I(...)` with storage: a voltage source's branch
        // current is also `I(...)` but has an all-zero `K` row, and a capacitor node voltage
        // has storage but is `V(...)`.
        let determined = |col: usize| {
            assigned[col]
                || (numeric.unknowns[col].starts_with("I(")
                    && (0..order).any(|j| numeric.k[(col, j)] != 0.0))
        };
        if contributing.is_empty() || !contributing.iter().all(|col| determined(*col)) {
            continue;
        }
        let mut residual = -numeric.u[row];
        let mut scale = numeric.u[row].abs();
        for col in contributing {
            let term = numeric.a[(row, col)] * x[col];
            residual += term;
            scale = scale.max(term.abs());
        }
        if residual.abs() > tolerance * scale.max(1.0) {
            return Err(InitialStateError::InconsistentWithCircuit {
                constraint: numeric.unknowns[row].clone(),
                residual,
            });
        }
    }
    Ok(())
}

impl NumericMnaSystem {
    /// Eliminates algebraic variables with a Schur complement.
    ///
    /// Dynamic variables are the MNA indices whose row in `K` is nonzero.
    /// This matches capacitor-node voltages and inductor branch currents for
    /// the linear stamps produced by this crate.
    pub fn to_state_space(&self, tolerance: f64) -> Result<NumericStateSpace, StateSpaceError> {
        let order = self.unknowns.len();
        if self.a.rows() != order
            || self.a.cols() != order
            || self.k.rows() != order
            || self.k.cols() != order
            || self.b.rows() != order
        {
            return Err(StateSpaceError::InconsistentDimensions);
        }

        let state_indices: Vec<usize> = (0..order)
            .filter(|row| (0..order).any(|col| self.k[(*row, col)].abs() > tolerance))
            .collect();
        if state_indices.is_empty() {
            return Err(StateSpaceError::NoDynamicVariables);
        }
        let algebraic_indices: Vec<usize> = (0..order)
            .filter(|index| !state_indices.contains(index))
            .collect();

        let a_ss = extract(&self.a, &state_indices, &state_indices);
        let k_ss = extract(&self.k, &state_indices, &state_indices);
        let b_s = extract_rows(&self.b, &state_indices);

        let (a_reduced, b_reduced) = if algebraic_indices.is_empty() {
            (a_ss, b_s)
        } else {
            let a_sa = extract(&self.a, &state_indices, &algebraic_indices);
            let a_as = extract(&self.a, &algebraic_indices, &state_indices);
            let a_aa = extract(&self.a, &algebraic_indices, &algebraic_indices);
            let b_a = extract_rows(&self.b, &algebraic_indices);
            // One elimination of `a_aa` for both right-hand sides. `solve` eliminates once for
            // every column it is handed, so the state block and the input block ride through
            // together and are split apart again below.
            let state_columns = a_as.cols();
            let solved =
                solve(&a_aa, &concatenate_columns(&a_as, &b_a), tolerance).map_err(|pivot| {
                    StateSpaceError::singular_algebraic(&self.unknowns, &algebraic_indices, pivot)
                })?;
            let solved_as = take_columns(&solved, 0, state_columns);
            let solved_b = take_columns(&solved, state_columns, solved.cols() - state_columns);
            (
                subtract(&a_ss, &multiply(&a_sa, &solved_as)),
                subtract(&b_s, &multiply(&a_sa, &solved_b)),
            )
        };

        let negative_a = a_reduced.map(|value| -*value);
        // One elimination of `k_ss`, for the same reason: `A` and `B` differ only in the
        // right-hand side.
        let state_columns = negative_a.cols();
        let solved = solve(
            &k_ss,
            &concatenate_columns(&negative_a, &b_reduced),
            tolerance,
        )
        .map_err(|pivot| {
            StateSpaceError::singular_storage(&self.unknowns, &state_indices, pivot)
        })?;
        let state_a = take_columns(&solved, 0, state_columns);
        let state_b = take_columns(&solved, state_columns, solved.cols() - state_columns);

        Ok(NumericStateSpace {
            a: state_a,
            b: state_b,
            states: state_indices
                .iter()
                .map(|index| self.unknowns[*index].clone())
                .collect(),
            inputs: self.inputs.clone(),
            mna_state_indices: state_indices,
        })
    }
}

/// The evaluated `A` and `K` held across calls to
/// [`evaluate_cached`](MnaSystem::evaluate_cached), with the values of the symbols they read.
///
/// Build one per system and keep it for the run. It holds no reference to the system, so pairing
/// it with a different one is possible -- and harmless: the held matrices' shape is checked
/// against the system being evaluated, so they are simply rebuilt.
///
/// # Whether it is working
///
/// [`reuses`](Self::reuses) and [`rebuilds`](Self::rebuilds) count the two outcomes. A run whose
/// component values do not move should rebuild once and reuse every step after it; a run that
/// rebuilds every step is paying for the validation and getting nothing back, and before #88
/// nothing said so.
#[derive(Debug, Clone, Default)]
pub struct EvaluationCache {
    /// The symbols `A` and `K` read, spelled as the devices spelled them. Resolved against an
    /// environment by [`resolve_symbol`], the same function [`crate::Expression::evaluate`]
    /// uses, so the two cannot disagree about what a symbol's name is.
    watched: Vec<String>,
    held: Option<Held>,
    reuses: usize,
    rebuilds: usize,
}

/// The matrices a cache holds, and the values the watched symbols had when they were built.
///
/// The snapshot lives *inside* the `Option` on purpose. A cold cache has no snapshot at all,
/// rather than a snapshot of sentinel values: "nothing has been evaluated yet" and "the
/// environment does not define this symbol" used to be the same `f64::NAN`, which is how a
/// permanently absent symbol became a permanent cache miss (#88).
#[derive(Debug, Clone)]
struct Held {
    /// One entry per watched symbol, in `watched` order. `None` is a symbol the environment did
    /// not define -- a value to compare like any other, not a sentinel.
    snapshot: Vec<Option<f64>>,
    a: Matrix<f64>,
    k: Matrix<f64>,
}

impl EvaluationCache {
    /// A cache for `system`, watching the symbols its `A` and `K` read.
    pub fn new(system: &MnaSystem) -> Self {
        Self {
            watched: system.memoryless_symbols().into_iter().collect(),
            held: None,
            reuses: 0,
            rebuilds: 0,
        }
    }

    /// How many [`MnaSystem::evaluate_cached`] calls were answered from the held `A` and `K`.
    ///
    /// The point of the cache, counted. Zero after a transient run of many steps means the
    /// validation found something different every step — a genuinely varying component value,
    /// or a symbol the environment never defines.
    pub fn reuses(&self) -> usize {
        self.reuses
    }

    /// How many [`MnaSystem::evaluate_cached`] calls rebuilt `A` and `K`.
    ///
    /// One is the floor: the first call has nothing to reuse.
    pub fn rebuilds(&self) -> usize {
        self.rebuilds
    }

    /// The held matrices, if they are this system's shape and every watched symbol still has
    /// the value it had when they were built. `None` while the cache is cold, which is a state
    /// of its own rather than a comparison arranged to fail.
    ///
    /// `order` is checked because an absent symbol now compares equal to itself: a cache paired
    /// with a *different* system, which this type's own documentation calls possible, used to be
    /// saved from reuse by the `NAN` that never matched. The shape check replaces that accident
    /// with a reason.
    fn reusable(
        &self,
        environment: &BTreeMap<String, f64>,
        order: usize,
    ) -> Option<(Matrix<f64>, Matrix<f64>)> {
        let held = self.held.as_ref()?;
        if held.a.rows() != order {
            return None;
        }
        let unchanged = self
            .watched
            .iter()
            .zip(&held.snapshot)
            .all(|(symbol, previous)| resolve_symbol(environment, symbol) == *previous);
        unchanged.then(|| (held.a.clone(), held.k.clone()))
    }

    fn store(&mut self, environment: &BTreeMap<String, f64>, a: Matrix<f64>, k: Matrix<f64>) {
        self.held = Some(Held {
            snapshot: self
                .watched
                .iter()
                .map(|symbol| resolve_symbol(environment, symbol))
                .collect(),
            a,
            k,
        });
        self.rebuilds += 1;
    }

    /// Whether anything is held yet. For tests, which is how the reuse is observed at all.
    #[cfg(test)]
    pub fn is_empty(&self) -> bool {
        self.held.is_none()
    }
}

/// What an evaluation of the source side produces: `B`, the input values, and the `u` they
/// imply. Shared by `evaluate` and `evaluate_u` so the vector cannot differ between them.
struct Sources {
    b: Matrix<f64>,
    input_values: Vec<f64>,
    u: Vec<f64>,
}

/// Evaluates every entry of `matrix` that holds something, into a buffer already zero.
///
/// The matrices this crate assembles are dense `order x order` fields with
/// [`Expression::zero`](crate::Expression::zero) in every cell no element stamped into, and most
/// cells are that zero: on the three-leg bridge deck below, 76% of `A`, 98% of `K` and 95% of
/// `B`. Walking a zero cell into `Expression::evaluate` to be told it is zero buys nothing, so
/// the buffer starts at zero and a structurally zero cell is stepped over instead (#81).
///
/// # Which of the three matrices this is actually for
///
/// Not `A` and `K`: [`EvaluationCache`] already answers 99.6% of a transient run's steps for
/// those without evaluating anything at all, and the cold steps that remain measured **0.058% of
/// a run** before this change — an order of magnitude under the 0.4% at which this crate's
/// linear algebra was closed as an optimisation target. `B` is the one of the three that is
/// evaluated on *every* step, by `evaluate_sources`, and it is where this pays.
///
/// Measured in `general-simulator`, `benches/three_leg_bridge.cir`, order 12, fixed 50 ns steps,
/// 10 ms (200 000 steps), `B` evaluated 200 000 times:
///
/// | | ns per `B` evaluation | `B` over the run |
/// |---|---|---|
/// | `.map(evaluate).collect::<Result<Vec<_>, _>>()` | 947 | 0.198 s |
/// | preallocated buffer, every cell still evaluated | 584 | 0.117 s |
/// | preallocated buffer, zero cells stepped over | 242 | 0.048 s |
///
/// So the two halves of the change are worth about the same: a `Result` per cell collected into
/// a fresh `Vec` costs as much as the zeros do. Together, 0.15 s off a 3.45 s run.
///
/// # Why the sign of a zero is checked rather than [`Expression::is_zero`](crate::Expression::is_zero)
///
/// `is_zero` is true of `-0.0` too, `-0.0 == 0.0` holding in IEEE 754. A skipped cell keeps the
/// `+0.0` this buffer was filled with, and `+0.0` where the old walk wrote `-0.0` is not a
/// rounding difference: it is a different number to a reciprocal and to anything that reads a
/// sign. The one case where the two notions of zero differ is therefore evaluated like any other
/// entry, which is what makes this change bit-for-bit rather than within a tolerance.
fn evaluate_matrix(
    matrix: &Matrix<crate::Expression>,
    values: &BTreeMap<String, f64>,
) -> Result<Matrix<f64>, EvaluationError> {
    let mut data = vec![0.0; matrix.rows() * matrix.cols()];
    for (slot, expression) in data.iter_mut().zip(matrix.iter()) {
        if is_filled_zero(expression) {
            continue;
        }
        #[cfg(test)]
        evaluated_cells::record();
        *slot = expression.evaluate(values)?;
    }
    Ok(Matrix::from_vec(matrix.rows(), matrix.cols(), data)
        .expect("mapping a matrix preserves its shape"))
}

/// Whether a cell still holds, bit for bit, the `+0.0` an unstamped cell is filled with.
///
/// Deliberately narrower than [`Expression::is_zero`](crate::Expression::is_zero) — see
/// `evaluate_matrix` for why `-0.0` is not one of these.
fn is_filled_zero(expression: &crate::Expression) -> bool {
    matches!(expression, crate::Expression::Constant(value) if value.to_bits() == 0.0f64.to_bits())
}

/// Counts the cells an evaluation handed to `Expression::evaluate`, so that "no cell holding
/// `Expression::zero()` is evaluated on a step" is asserted by a test rather than argued (#81).
///
/// Thread-local, not a global counter: `cargo test` runs tests in parallel on separate threads,
/// and a shared count would make each assertion depend on which other test happened to be
/// running beside it.
#[cfg(test)]
mod evaluated_cells {
    use std::cell::Cell;

    thread_local! {
        static COUNT: Cell<usize> = const { Cell::new(0) };
    }

    pub fn record() {
        COUNT.with(|count| count.set(count.get() + 1));
    }

    /// The count since the last `take`, and resets it.
    pub fn take() -> usize {
        COUNT.with(|count| count.replace(0))
    }
}

fn extract(matrix: &Matrix<f64>, rows: &[usize], cols: &[usize]) -> Matrix<f64> {
    let mut result = Matrix::filled(rows.len(), cols.len(), 0.0);
    for (target_row, source_row) in rows.iter().enumerate() {
        for (target_col, source_col) in cols.iter().enumerate() {
            result[(target_row, target_col)] = matrix[(*source_row, *source_col)];
        }
    }
    result
}

fn extract_rows(matrix: &Matrix<f64>, rows: &[usize]) -> Matrix<f64> {
    let columns: Vec<usize> = (0..matrix.cols()).collect();
    extract(matrix, rows, &columns)
}

/// Places `right`'s columns after `left`'s, so one [`solve`] covers both right-hand sides.
///
/// The two must have the same number of rows, which they do here: both are extracted with the
/// same index list.
fn concatenate_columns(left: &Matrix<f64>, right: &Matrix<f64>) -> Matrix<f64> {
    assert_eq!(left.rows(), right.rows());
    let mut result = Matrix::filled(left.rows(), left.cols() + right.cols(), 0.0);
    for row in 0..left.rows() {
        for col in 0..left.cols() {
            result[(row, col)] = left[(row, col)];
        }
        for col in 0..right.cols() {
            result[(row, left.cols() + col)] = right[(row, col)];
        }
    }
    result
}

/// `count` columns of `matrix` starting at `first`: the inverse of
/// [`concatenate_columns`], used to split a combined solution back into its blocks.
fn take_columns(matrix: &Matrix<f64>, first: usize, count: usize) -> Matrix<f64> {
    let mut result = Matrix::filled(matrix.rows(), count, 0.0);
    for row in 0..matrix.rows() {
        for col in 0..count {
            result[(row, col)] = matrix[(row, first + col)];
        }
    }
    result
}

fn multiply(lhs: &Matrix<f64>, rhs: &Matrix<f64>) -> Matrix<f64> {
    assert_eq!(lhs.cols(), rhs.rows());
    let mut result = Matrix::filled(lhs.rows(), rhs.cols(), 0.0);
    for row in 0..lhs.rows() {
        for col in 0..rhs.cols() {
            result[(row, col)] = (0..lhs.cols())
                .map(|inner| lhs[(row, inner)] * rhs[(inner, col)])
                .sum();
        }
    }
    result
}

fn subtract(lhs: &Matrix<f64>, rhs: &Matrix<f64>) -> Matrix<f64> {
    assert_eq!((lhs.rows(), lhs.cols()), (rhs.rows(), rhs.cols()));
    Matrix::from_vec(
        lhs.rows(),
        lhs.cols(),
        lhs.iter()
            .zip(rhs.iter())
            .map(|(left, right)| left - right)
            .collect(),
    )
    .expect("zipped equal matrices preserve shape")
}

/// Solves `coefficients * x = rhs` by Gauss-Jordan elimination with partial
/// pivoting. On failure, returns the index (within `coefficients`) of the
/// column that had no usable pivot, so callers can report which unknown the
/// singularity localizes to.
///
/// A `rhs` of several columns is eliminated once, not once per column, and the columns do not
/// interact: the pivot search reads only the coefficient block, and every right-hand-side entry
/// is then divided and updated by the same scalars in the same order whatever its neighbours
/// are. Handing this one `[X | Y]` therefore returns exactly the values -- to the bit -- that
/// two calls over `X` and over `Y` would, which is what lets
/// [`NumericMnaSystem::to_state_space`] eliminate each of its two matrices once (#80).
fn solve(
    coefficients: &Matrix<f64>,
    rhs: &Matrix<f64>,
    tolerance: f64,
) -> Result<Matrix<f64>, usize> {
    let n = coefficients.rows();
    if coefficients.cols() != n || rhs.rows() != n {
        return Err(0);
    }
    let rhs_cols = rhs.cols();
    let mut augmented = Matrix::filled(n, n + rhs_cols, 0.0);
    for row in 0..n {
        for col in 0..n {
            augmented[(row, col)] = coefficients[(row, col)];
        }
        for col in 0..rhs_cols {
            augmented[(row, n + col)] = rhs[(row, col)];
        }
    }

    for pivot_col in 0..n {
        // The same single pass as `factor`'s: a `NaN` or infinite candidate is refused, not
        // ranked (#110), and `>=` keeps the last of equal magnitudes as the `max_by` it
        // replaced did. Only the coefficient columns are searched, so a non-finite right-hand
        // side is never refused here.
        let mut pivot_row = pivot_col;
        let mut largest = f64::NEG_INFINITY;
        for row in pivot_col..n {
            let magnitude = augmented[(row, pivot_col)].abs();
            if !magnitude.is_finite() {
                return Err(pivot_col);
            }
            if magnitude >= largest {
                largest = magnitude;
                pivot_row = row;
            }
        }
        if largest <= tolerance {
            return Err(pivot_col);
        }
        if pivot_row != pivot_col {
            for col in 0..n + rhs_cols {
                let temporary = augmented[(pivot_col, col)];
                augmented[(pivot_col, col)] = augmented[(pivot_row, col)];
                augmented[(pivot_row, col)] = temporary;
            }
        }

        let pivot = augmented[(pivot_col, pivot_col)];
        for col in pivot_col..n + rhs_cols {
            augmented[(pivot_col, col)] /= pivot;
        }
        for row in 0..n {
            if row == pivot_col {
                continue;
            }
            let factor = augmented[(row, pivot_col)];
            for col in pivot_col..n + rhs_cols {
                augmented[(row, col)] -= factor * augmented[(pivot_col, col)];
            }
        }
    }

    let mut result = Matrix::filled(n, rhs_cols, 0.0);
    for row in 0..n {
        for col in 0..rhs_cols {
            result[(row, col)] = augmented[(row, n + col)];
        }
    }
    Ok(result)
}

/// Error returned during descriptor-to-state-space reduction.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum StateSpaceError {
    /// Matrix and name dimensions do not agree.
    InconsistentDimensions,
    /// No row of the storage matrix is dynamic.
    NoDynamicVariables,
    /// Algebraic constraints cannot be uniquely eliminated.
    SingularAlgebraicBlock {
        /// The algebraic unknown whose equation had no usable pivot.
        unknown: String,
        /// All algebraic unknowns considered in the same elimination.
        block: Vec<String>,
    },
    /// The reduced storage (capacitor/inductor) block is singular: the
    /// circuit has fewer independent dynamic states than reactive elements.
    SingularStorageBlock {
        /// The state variable that turned out not to be independent.
        unknown: String,
        /// All capacitor-voltage/inductor-current states in the same block.
        block: Vec<String>,
    },
}

impl StateSpaceError {
    pub(crate) fn singular_algebraic(unknowns: &[String], indices: &[usize], pivot: usize) -> Self {
        Self::SingularAlgebraicBlock {
            unknown: unknowns[indices[pivot]].clone(),
            block: indices
                .iter()
                .map(|index| unknowns[*index].clone())
                .collect(),
        }
    }

    pub(crate) fn singular_storage(unknowns: &[String], indices: &[usize], pivot: usize) -> Self {
        Self::SingularStorageBlock {
            unknown: unknowns[indices[pivot]].clone(),
            block: indices
                .iter()
                .map(|index| unknowns[*index].clone())
                .collect(),
        }
    }
}

impl fmt::Display for StateSpaceError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InconsistentDimensions => f.write_str("inconsistent MNA matrix dimensions"),
            Self::NoDynamicVariables => {
                f.write_str("the circuit has no capacitor or inductor state")
            }
            Self::SingularAlgebraicBlock { unknown, block } => write!(
                f,
                "no unique solution for {unknown}: the algebraic (non-storage) equations for {{{}}} are linearly dependent — check for a loop of ideal voltage sources/VCVS elements or a cut-set of ideal current sources/VCCS elements among them",
                block.join(", "),
            ),
            Self::SingularStorageBlock { unknown, block } => {
                let hint = if unknown.starts_with("V(") {
                    "a capacitor-only loop with no resistive path, so its voltage is not independent of the others — add a series resistor to break the loop"
                } else {
                    "an inductor-only cut-set with no resistive path, so its current is not independent of the others (or a redundant coupled-inductor `K` specification) — add a parallel resistor or check the coupling coefficients"
                };
                write!(
                    f,
                    "{unknown} is not an independent state variable among {{{}}}: likely {hint}",
                    block.join(", "),
                )
            }
        }
    }
}

impl std::error::Error for StateSpaceError {}

#[cfg(test)]
mod factorisation_agrees_with_elimination {
    //! The new factorisation answers what the incumbent elimination answers.
    //!
    //! `solve` is this module's Gauss-Jordan and has been the only answer for the life of the
    //! crate. `factor` is a different elimination with a different arithmetic order, so the
    //! question that matters is not "is it correct against numbers someone typed" but "does it
    //! agree with the solver already in service". These tests ask that, which is why they live
    //! here rather than beside `factor`: `solve` is private to this module.

    use super::solve;
    use crate::factor::{factor, FactorError};
    use crate::matrix::Matrix;

    const TOL: f64 = 1e-12;

    fn matrix(rows: usize, cols: usize, values: &[f64]) -> Matrix<f64> {
        let mut m = Matrix::filled(rows, cols, 0.0);
        for (index, value) in values.iter().enumerate() {
            m[(index / cols, index % cols)] = *value;
        }
        m
    }

    /// A matrix whose leading entry is zero, so any correct factorisation must swap rows.
    fn needs_a_pivot_swap() -> Matrix<f64> {
        matrix(3, 3, &[0.0, 2.0, 1.0, 4.0, 1.0, -1.0, 2.0, -3.0, 5.0])
    }

    #[test]
    fn one_factorisation_answers_every_right_hand_side_the_way_solve_does() {
        // The claim of the whole module: factor once, solve many, and each answer is the one
        // the incumbent gives for that right-hand side. Asserted against `solve` itself rather
        // than against expected numbers, so the new path is pinned to the old one's answers
        // and cannot drift from them quietly.
        let a = needs_a_pivot_swap();
        let factored = factor(&a, TOL).expect("a non-singular matrix factors");
        let right_hand_sides = [
            vec![1.0, 0.0, 0.0],
            vec![0.0, 1.0, 0.0],
            vec![3.5, -2.0, 11.25],
            vec![0.0, 0.0, 0.0],
        ];
        for b in &right_hand_sides {
            let incumbent = solve(&a, &matrix(3, 1, b), TOL).expect("the incumbent solves it");
            let reused = factored.solve(b).expect("the factorisation solves it");
            for row in 0..3 {
                assert!(
                    (incumbent[(row, 0)] - reused[row]).abs() < 1e-9,
                    "row {row} of {b:?}: incumbent {} vs factored {}",
                    incumbent[(row, 0)],
                    reused[row]
                );
            }
        }
    }

    #[test]
    fn the_multi_column_form_answers_the_columns_one_at_a_time_would() {
        // The shape `fold_and_solve` needs: every column against one factorisation.
        let a = needs_a_pivot_swap();
        let factored = factor(&a, TOL).expect("factors");
        let rhs = matrix(3, 3, &[1.0, 0.0, 7.0, 0.0, 1.0, -2.0, 0.0, 0.0, 0.5]);
        let together = factored.solve_matrix(&rhs).expect("solves");
        let incumbent = solve(&a, &rhs, TOL).expect("the incumbent solves it");
        for row in 0..3 {
            for col in 0..3 {
                assert!(
                    (incumbent[(row, col)] - together[(row, col)]).abs() < 1e-9,
                    "({row},{col}): {} vs {}",
                    incumbent[(row, col)],
                    together[(row, col)]
                );
            }
        }
    }

    #[test]
    fn the_two_agree_about_which_systems_are_singular_and_where() {
        // A singular system must be refused, not answered with a plausible vector -- and both
        // must localise it to the same unknown, or a caller's error message changes meaning
        // depending on which solver it happened to reach.
        let singular = matrix(3, 3, &[1.0, 2.0, 3.0, 2.0, 4.0, 6.0, 1.0, 1.0, 1.0]);
        let incumbent = solve(&singular, &matrix(3, 1, &[1.0, 2.0, 3.0]), TOL)
            .expect_err("a rank-deficient system has no unique solution");
        match factor(&singular, TOL) {
            Err(FactorError::Singular { column }) => assert_eq!(
                column, incumbent,
                "the two solvers localise the singularity to different unknowns"
            ),
            other => panic!("expected a singular column, got {other:?}"),
        }
    }

    #[test]
    fn neither_chooses_a_non_finite_pivot_over_a_usable_finite_one() {
        // #110. `2.0` is a perfectly good pivot for column 0, and the `NaN` below it is the only
        // reason this system has no answer. `f64::total_cmp` ranks `NaN` above every number, so
        // a magnitude search built on it *chooses* the `NaN`, and the `<= tolerance` test cannot
        // refuse it because every comparison against `NaN` is false: the elimination completed
        // and handed back `NaN` for every unknown, with no error. Both must refuse instead, at
        // the column the non-finite candidate sits in. An infinite candidate is the same case:
        // it always wins the search, and dividing by it gives multipliers of exactly zero.
        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let a = matrix(2, 2, &[2.0, 1.0, bad, 1.0]);
            assert_eq!(
                solve(&a, &matrix(2, 1, &[1.0, 1.0]), TOL),
                Err(0),
                "the Gauss-Jordan accepted a {bad} pivot candidate"
            );
            match factor(&a, TOL) {
                Err(FactorError::NonFinite { column, row }) => {
                    assert_eq!(
                        (column, row),
                        (0, 1),
                        "a {bad} candidate was located wrongly"
                    )
                }
                other => panic!("a {bad} pivot candidate gave {other:?}"),
            }
        }
    }
}

#[cfg(test)]
mod concatenating_right_hand_sides_changes_no_bit {
    //! One elimination over `[X | Y]` must answer *to the bit* what two over `X` and `Y` do.
    //!
    //! This is the premise of #80's rewrite of `to_state_space`, and the reason that rewrite
    //! concatenates against this module's Gauss-Jordan instead of routing through the public
    //! `factor` + `solve_matrix`: a different elimination order would be just as correct and
    //! would still move the last bits, and `to_state_space` output is consumed by generated
    //! reports. Asserted on `f64::to_bits`, not a tolerance -- a tolerance would pass for the
    //! substitution this test exists to rule out.

    use super::{concatenate_columns, solve, take_columns};
    use crate::matrix::Matrix;

    const TOL: f64 = 1e-12;

    fn matrix(rows: usize, cols: usize, values: &[f64]) -> Matrix<f64> {
        let mut m = Matrix::filled(rows, cols, 0.0);
        for (index, value) in values.iter().enumerate() {
            m[(index / cols, index % cols)] = *value;
        }
        m
    }

    #[test]
    fn the_split_blocks_are_bit_for_bit_the_separate_solutions() {
        // Deliberately awkward arithmetic: a zero leading entry forces a row swap, and values
        // whose ratios are not representable in binary make every division lossy, so an
        // elimination that reordered anything would show up here.
        let rows = [
            [0.0, 2.0, 1.0, -0.3],
            [4.0, 1.0, -1.0, 7.0],
            [2.0, -3.0, 5.0, 0.1],
            [1.0 / 3.0, 0.7, -2.0, 9.0],
        ];
        let a = matrix(4, 4, &rows.concat());
        let left = matrix(4, 2, &[1.0, 0.0, 0.0, 1.0, 1.0 / 7.0, -2.5, 0.0, 11.25]);
        let right = matrix(4, 1, &[-1.0 / 9.0, 0.0, 3.5, 0.2]);

        let separately_left = solve(&a, &left, TOL).expect("non-singular");
        let separately_right = solve(&a, &right, TOL).expect("non-singular");
        let together = solve(&a, &concatenate_columns(&left, &right), TOL).expect("non-singular");

        let split_left = take_columns(&together, 0, left.cols());
        let split_right = take_columns(&together, left.cols(), together.cols() - left.cols());

        assert_eq!(
            (split_left.rows(), split_left.cols()),
            (separately_left.rows(), separately_left.cols())
        );
        assert_eq!(
            (split_right.rows(), split_right.cols()),
            (separately_right.rows(), separately_right.cols())
        );
        for row in 0..a.rows() {
            for col in 0..left.cols() {
                assert_eq!(
                    split_left[(row, col)].to_bits(),
                    separately_left[(row, col)].to_bits(),
                    "left block ({row},{col}): {:?} vs {:?}",
                    split_left[(row, col)],
                    separately_left[(row, col)]
                );
            }
            for col in 0..right.cols() {
                assert_eq!(
                    split_right[(row, col)].to_bits(),
                    separately_right[(row, col)].to_bits(),
                    "right block ({row},{col}): {:?} vs {:?}",
                    split_right[(row, col)],
                    separately_right[(row, col)]
                );
            }
        }
    }

    #[test]
    fn a_singular_coefficient_matrix_still_names_the_same_column() {
        // The concatenated call must fail where the separate ones failed, or `to_state_space`
        // would localise a singularity to a different unknown than it used to.
        let singular = matrix(3, 3, &[1.0, 2.0, 3.0, 2.0, 4.0, 6.0, 1.0, 1.0, 1.0]);
        let left = matrix(3, 2, &[1.0, 0.0, 2.0, 1.0, 3.0, 0.0]);
        let right = matrix(3, 1, &[1.0, 2.0, 3.0]);

        let from_left = solve(&singular, &left, TOL).expect_err("rank deficient");
        let from_right = solve(&singular, &right, TOL).expect_err("rank deficient");
        let from_both =
            solve(&singular, &concatenate_columns(&left, &right), TOL).expect_err("rank deficient");

        assert_eq!(from_both, from_left);
        assert_eq!(from_both, from_right);
    }

    #[test]
    fn an_empty_right_hand_side_block_concatenates_and_splits_back_to_nothing() {
        // A system with no inputs gives `to_state_space` a `B` of zero columns. The combined
        // solve must then be the state block alone, and the input block must come back empty
        // rather than panicking on a zero-width matrix.
        let a = matrix(2, 2, &[2.0, 1.0, 1.0, 3.0]);
        let left = matrix(2, 2, &[1.0, 0.0, 0.0, 1.0]);
        let empty = Matrix::filled(2, 0, 0.0);

        let combined = concatenate_columns(&left, &empty);
        assert_eq!(combined.cols(), left.cols());
        let solved = solve(&a, &combined, TOL).expect("non-singular");
        let split_empty = take_columns(&solved, left.cols(), solved.cols() - left.cols());
        assert_eq!((split_empty.rows(), split_empty.cols()), (2, 0));
    }
}

#[cfg(test)]
mod evaluate_u_agrees_with_evaluate {
    use super::*;
    use crate::{parse_and_flatten, MnaBuilder};
    use general_spice_core::Dialect;

    fn system(source: &str) -> MnaSystem {
        let statements = parse_and_flatten(source, Dialect::Ngspice).unwrap();
        MnaBuilder::new(Dialect::Ngspice)
            .build_statements(&statements)
            .unwrap()
    }

    /// The contract: `evaluate_u` is `evaluate(..).u`, never an approximation of it. The
    /// shortcut exists only because the caller drops `A` and `K`; if the two ever disagreed, a
    /// trapezoidal step would silently integrate against sources the rest of the system does
    /// not have, and no test of either function alone would notice.
    ///
    /// Worth knowing how much each fixture carries: scaling `u[0]` by 1 + 1e-7 inside
    /// `evaluate_u` is caught by the current-source netlist and tolerated by the other three,
    /// whose first unknown is a node no source stamps into, so their `u[0]` is zero. One
    /// failure fails the build, which is why that is acceptable rather than four -- but do not
    /// read a passing single fixture here as coverage of the whole vector.
    fn agrees(source: &str, values: &[(&str, f64)]) {
        let system = system(source);
        let map: BTreeMap<String, f64> = values
            .iter()
            .map(|(name, value)| ((*name).to_string(), *value))
            .collect();
        let full = system.evaluate(&map).unwrap();
        let only_u = system.evaluate_u(&map).unwrap();
        assert_eq!(
            full.u, only_u,
            "evaluate_u disagreed with evaluate for {source}"
        );
        // A fixture whose `u` is zero in the entry a mutation happens to touch agrees with
        // anything. Found the hard way: scaling `u[0]` by 1 + 1e-7 was caught by one of these
        // four netlists and silently tolerated by the other three, whose first unknown is a
        // node no source stamps into. So require every entry to be exercised.
        assert!(!only_u.is_empty(), "empty u proves nothing");
        assert!(
            only_u.iter().any(|value| *value != 0.0),
            "fixture {source} drives nothing into u ({only_u:?}), so it agrees with anything"
        );
    }

    #[test]
    fn for_a_resistive_divider_driven_by_a_source() {
        agrees("V1 in 0 12\nR1 in mid 1k\nR2 mid 0 2k", &[]);
    }

    #[test]
    fn for_a_circuit_with_energy_storage_so_k_is_not_empty() {
        // K non-empty is the case that matters: those are the entries `evaluate_u` skips.
        agrees("V1 in 0 5\nR1 in out 100\nC1 out 0 1u\nL1 out 0 1m", &[]);
    }

    #[test]
    fn when_a_caller_value_overrides_a_parameter_default() {
        agrees(
            ".param rload=1k\nV1 in 0 9\nR1 in out 50\nR2 out 0 {rload}",
            &[("rload", 470.0)],
        );
    }

    #[test]
    fn for_a_current_source_which_stamps_u_without_an_unknown_of_its_own() {
        agrees("I1 0 n1 2m\nR1 n1 0 1k\nC1 n1 0 10n", &[]);
    }
}

#[cfg(test)]
mod evaluate_cached_agrees_with_evaluate {
    use super::*;
    use crate::{parse_and_flatten, MnaBuilder};
    use general_spice_core::Dialect;

    fn system(source: &str) -> MnaSystem {
        let statements = parse_and_flatten(source, Dialect::Ngspice).unwrap();
        MnaBuilder::new(Dialect::Ngspice)
            .build_statements(&statements)
            .unwrap()
    }

    fn values(pairs: &[(&str, f64)]) -> BTreeMap<String, f64> {
        pairs
            .iter()
            .map(|(name, value)| ((*name).to_string(), *value))
            .collect()
    }

    const DIVIDER: &str =
        ".param rload=1k\nV1 in 0 12\nR1 in out 100\nR2 out 0 {rload}\nC1 out 0 1u\nL1 out 0 1m";

    #[test]
    fn the_cached_and_uncached_forms_agree_step_after_step() {
        let system = system(DIVIDER);
        let mut cache = EvaluationCache::new(&system);
        assert!(cache.is_empty());
        for step in 0..5 {
            // Only a source value moves, which is the transient case this exists for.
            let v = values(&[("rload", 470.0), ("vsrc", 12.0 + step as f64)]);
            let plain = system.evaluate(&v).unwrap();
            let cached = system.evaluate_cached(&v, &mut cache).unwrap();
            assert_eq!(plain.a, cached.a, "A disagreed on step {step}");
            assert_eq!(plain.k, cached.k, "K disagreed on step {step}");
            assert_eq!(plain.u, cached.u, "u disagreed on step {step}");
            assert!(!cache.is_empty(), "nothing was held after step {step}");
        }
    }

    #[test]
    fn a_changed_component_value_is_not_answered_from_the_cache() {
        // The failure the validation exists to prevent. `rload` is read by A, so changing it
        // must rebuild; a cache keyed on "only sources vary" would return the old conductance.
        let system = system(DIVIDER);
        let mut cache = EvaluationCache::new(&system);

        let before = system
            .evaluate_cached(&values(&[("rload", 1000.0)]), &mut cache)
            .unwrap();
        let after = system
            .evaluate_cached(&values(&[("rload", 47.0)]), &mut cache)
            .unwrap();
        assert_ne!(
            before.a, after.a,
            "the changed resistance came from the stale cache"
        );
        assert_eq!(
            after.a,
            system.evaluate(&values(&[("rload", 47.0)])).unwrap().a,
            "the rebuilt A is not what a plain evaluate produces"
        );
    }

    #[test]
    fn a_parameter_default_counts_as_read_through_its_own_expression() {
        // `A` reads `rtotal`; `rtotal`'s default reads `rbase`. Changing `rbase` therefore
        // changes `A`, so the closure in memoryless_symbols has to reach it -- watching only
        // the names appearing literally in `A` would serve a stale conductance.
        //
        // The default is inserted by hand rather than written as `.param rtotal={rbase*2}`,
        // because this parser keeps only *constant* parameter defaults: that netlist leaves
        // `rtotal` with no default at all, so it would not exercise the closure. Driving the
        // field directly is the point here -- the closure is what is under test, not the
        // parser.
        let mut system =
            system(".param rbase=100\nV1 in 0 5\nR1 in out {rtotal}\nR2 out 0 1k\nC1 out 0 1u");
        assert!(
            system.memoryless_symbols().contains("rtotal"),
            "A does not read rtotal, so this fixture tests nothing: {:?}",
            system.memoryless_symbols()
        );
        assert!(
            !system.memoryless_symbols().contains("rbase"),
            "rbase is watched before the default exists, so the closure is not what is tested"
        );

        // Keyed canonically, because that is how `parameter_defaults` is keyed now -- the
        // builder normalizes a `.param` name on insertion, so that one spelling decides and
        // every lookup can be a lookup rather than a case-insensitive search (#82, #88).
        system.parameter_defaults.insert(
            "RTOTAL".to_string(),
            crate::Expression::Multiply(vec![
                crate::Expression::Symbol("rbase".to_string()),
                crate::Expression::Constant(2.0),
            ]),
        );
        assert!(
            system.memoryless_symbols().contains("rbase"),
            "rbase is reachable from A through rtotal but is not watched: {:?}",
            system.memoryless_symbols()
        );

        let mut cache = EvaluationCache::new(&system);
        let before = system
            .evaluate_cached(&values(&[("rbase", 100.0)]), &mut cache)
            .unwrap();
        let after = system
            .evaluate_cached(&values(&[("rbase", 10.0)]), &mut cache)
            .unwrap();
        assert_ne!(
            before.a, after.a,
            "a change that reaches A only through a parameter default was served from the cache"
        );
    }
}

/// What #88 was: the cache's lookup and the evaluator's lookup disagreeing about a symbol's
/// name, so that a netlist whose device reference and `.param` differ only in case missed on
/// every step of the whole run.
///
/// These assert the *hit*, not the answer. The answers always agreed -- a miss falls through to
/// a full evaluation -- which is why the tests above passed throughout.
#[cfg(test)]
mod the_cache_hits_when_the_spellings_differ {
    use super::*;
    use crate::{parse_and_flatten, MnaBuilder};
    use general_spice_core::Dialect;

    fn system(source: &str) -> MnaSystem {
        let statements = parse_and_flatten(source, Dialect::Ngspice).unwrap();
        MnaBuilder::new(Dialect::Ngspice)
            .build_statements(&statements)
            .unwrap()
    }

    fn values(pairs: &[(&str, f64)]) -> BTreeMap<String, f64> {
        pairs
            .iter()
            .map(|(name, value)| ((*name).to_string(), *value))
            .collect()
    }

    /// Steps a transient-shaped run: only the source value moves, component values do not.
    fn run(system: &MnaSystem, steps: usize, extra: &[(&str, f64)]) -> EvaluationCache {
        let mut cache = EvaluationCache::new(system);
        for step in 0..steps {
            let mut v = values(extra);
            v.insert("V1".to_string(), 12.0 + step as f64);
            let cached = system.evaluate_cached(&v, &mut cache).unwrap();
            assert_eq!(
                cached.a,
                system.evaluate(&v).unwrap().a,
                "A disagreed with a plain evaluate on step {step}"
            );
        }
        cache
    }

    #[test]
    fn a_param_declared_upper_case_and_read_lower_case() {
        // The exact spelling `tests/mna.rs` has called supported since the evaluator grew its
        // case-insensitive lookup. Before the fix this rebuilt A and K on all five steps.
        let system =
            system(".param RLOAD=2k\nV1 in 0 12\nR1 in out 100\nR2 out 0 rload\nC1 out 0 1u");
        assert!(
            system.memoryless_symbols().contains("rload"),
            "the fixture does not watch the mismatched spelling: {:?}",
            system.memoryless_symbols()
        );

        let cache = run(&system, 5, &[]);
        assert_eq!(
            (cache.rebuilds(), cache.reuses()),
            (1, 4),
            "the cache did not hit on a case-mismatched .param"
        );
    }

    #[test]
    fn a_param_declared_lower_case_and_read_upper_case() {
        // The other direction, which a netlist reaches just as easily.
        let system =
            system(".param rload=2k\nV1 in 0 12\nR1 in out 100\nR2 out 0 RLOAD\nC1 out 0 1u");
        let cache = run(&system, 5, &[]);
        assert_eq!((cache.rebuilds(), cache.reuses()), (1, 4));
    }

    #[test]
    fn a_caller_value_whose_case_differs_from_the_device_it_feeds() {
        // The caller keeps its own spelling; the environment canonicalizes its keys. A caller
        // that supplied `rload` for a device written `{RLOAD}` used to miss every step, and
        // would also have read the stale `.param` default rather than its own override.
        let system =
            system(".param RLOAD=2k\nV1 in 0 12\nR1 in out 100\nR2 out 0 RLOAD\nC1 out 0 1u");
        let cache = run(&system, 5, &[("rload", 470.0)]);
        assert_eq!((cache.rebuilds(), cache.reuses()), (1, 4));

        // `out`'s own KCL row carries 1/100 + 1/R2, so the override is visible there: the
        // default's 2k would make it 0.0105 instead.
        let overridden = system
            .evaluate(&values(&[("rload", 470.0), ("V1", 12.0)]))
            .unwrap();
        let default = system.evaluate(&values(&[("V1", 12.0)])).unwrap();
        let out = system
            .unknowns
            .iter()
            .position(|name| name == "V(out)")
            .unwrap_or_else(|| panic!("no V(out) among {:?}", system.unknowns));
        assert!(
            (overridden.a[(out, out)] - (1.0 / 100.0 + 1.0 / 470.0)).abs() < 1e-15,
            "the caller's 470 did not reach A, so the default won: {}",
            overridden.a[(out, out)]
        );
        assert!(
            (default.a[(out, out)] - (1.0 / 100.0 + 1.0 / 2000.0)).abs() < 1e-15,
            "the fixture's own default is not what it claims: {}",
            default.a[(out, out)]
        );
    }

    #[test]
    fn a_param_whose_value_is_another_param_resolves_rather_than_vanishing() {
        // `.param` defaults used to be evaluated against the caller's values alone, so a
        // default naming another default resolved against nothing, was dropped by an
        // `if let Ok`, and reappeared later as a missing symbol somewhere else (#82).
        let system = system(
            ".param RBASE=250\n.param RTOTAL=rbase\nV1 in 0 12\nR1 in out {rtotal}\nC1 out 0 1u",
        );
        let evaluated = system.evaluate(&values(&[("V1", 12.0)])).unwrap();
        assert!(
            evaluated
                .a
                .iter()
                .any(|entry| (entry - 1.0 / 250.0).abs() < 1e-15),
            "rtotal did not resolve through rbase: {:?}",
            evaluated.a
        );
    }

    #[test]
    fn a_default_reached_through_a_case_mismatched_name_is_still_watched() {
        // The correctness half. `A` reads `rtotal`; `.param RTOTAL=rbase` means a change to
        // `rbase` changes `A`. An exact lookup into the canonically keyed `parameter_defaults`
        // would miss `RTOTAL`, leave `rbase` unwatched, and serve a stale conductance for a
        // change that does reach the matrix.
        let system = system(
            ".param RBASE=250\n.param RTOTAL=rbase\nV1 in 0 12\nR1 in out {rtotal}\nC1 out 0 1u",
        );
        let watched = system.memoryless_symbols();
        assert!(
            watched.contains("rbase"),
            "rbase reaches A through RTOTAL but is not watched: {watched:?}"
        );

        let mut cache = EvaluationCache::new(&system);
        let before = system
            .evaluate_cached(&values(&[("rbase", 250.0), ("V1", 12.0)]), &mut cache)
            .unwrap();
        let after = system
            .evaluate_cached(&values(&[("rbase", 25.0), ("V1", 12.0)]), &mut cache)
            .unwrap();
        assert_ne!(
            before.a, after.a,
            "a change reaching A through a case-mismatched default came from the cache"
        );
    }

    #[test]
    fn a_watched_symbol_the_environment_never_defines_does_not_force_a_rebuild() {
        // The `NAN` sentinel's own failure, isolated. `rbase` is watched because `RTOTAL`'s
        // default names it, but the caller supplies `rtotal` directly and never `rbase`, so
        // the environment has no value for it on any step. Absent is a value the snapshot can
        // hold; `NAN` was not, because it never equalled itself.
        let system =
            system(".param RTOTAL=rbase\nV1 in 0 12\nR1 in out {rtotal}\nR2 out 0 1k\nC1 out 0 1u");
        let watched = system.memoryless_symbols();
        assert!(
            watched.contains("rbase"),
            "the fixture does not watch an absent symbol: {watched:?}"
        );

        let cache = run(&system, 5, &[("rtotal", 330.0)]);
        assert_eq!(
            (cache.rebuilds(), cache.reuses()),
            (1, 4),
            "an absent watched symbol was read as a change on every step"
        );
    }

    #[test]
    fn the_counters_say_which_outcome_happened() {
        // The signal #88 asked for: nothing used to report that the optimisation was off.
        let system =
            system(".param RLOAD=2k\nV1 in 0 12\nR1 in out 100\nR2 out 0 rload\nC1 out 0 1u");
        let mut cache = EvaluationCache::new(&system);
        assert_eq!((cache.rebuilds(), cache.reuses()), (0, 0));

        system
            .evaluate_cached(&values(&[("V1", 12.0)]), &mut cache)
            .unwrap();
        assert_eq!((cache.rebuilds(), cache.reuses()), (1, 0));

        system
            .evaluate_cached(&values(&[("V1", 12.0)]), &mut cache)
            .unwrap();
        assert_eq!((cache.rebuilds(), cache.reuses()), (1, 1));

        // A watched component value moving is a rebuild, not a hit.
        system
            .evaluate_cached(&values(&[("V1", 12.0), ("rload", 47.0)]), &mut cache)
            .unwrap();
        assert_eq!((cache.rebuilds(), cache.reuses()), (2, 1));
    }
}

#[cfg(test)]
mod no_cell_holding_zero_is_evaluated {
    use super::*;
    use crate::{parse_and_flatten, Expression, MnaBuilder};
    use general_spice_core::Dialect;

    fn system(source: &str) -> MnaSystem {
        let statements = parse_and_flatten(source, Dialect::Ngspice).unwrap();
        MnaBuilder::new(Dialect::Ngspice)
            .build_statements(&statements)
            .unwrap()
    }

    fn values(pairs: &[(&str, f64)]) -> BTreeMap<String, f64> {
        pairs
            .iter()
            .map(|(name, value)| ((*name).to_string(), *value))
            .collect()
    }

    fn stamped(matrix: &Matrix<Expression>) -> usize {
        matrix.iter().filter(|cell| !is_filled_zero(cell)).count()
    }

    fn cells(matrix: &Matrix<Expression>) -> usize {
        matrix.rows() * matrix.cols()
    }

    const DIVIDER: &str =
        ".param rload=1k\nV1 in 0 12\nR1 in out 100\nR2 out 0 {rload}\nC1 out 0 1u\nL1 out 0 1m";

    #[test]
    fn a_step_evaluates_the_stamped_cells_and_no_others() {
        // #81's third done-when item, asserted rather than argued: the count of cells handed to
        // `Expression::evaluate` is the number of cells an element stamped into, not the number
        // of cells the dense matrices hold.
        let system = system(DIVIDER);
        let (a, k, b) = (stamped(&system.a), stamped(&system.k), stamped(&system.b));
        let total = cells(&system.a) + cells(&system.k) + cells(&system.b);
        assert!(
            a + k + b < total,
            "this fixture has nothing to skip: {} stamped cells of {total}",
            a + k + b
        );

        let mut cache = EvaluationCache::new(&system);
        let supplied = values(&[("rload", 470.0), ("V1", 12.0)]);

        evaluated_cells::take();
        system.evaluate_cached(&supplied, &mut cache).unwrap();
        assert_eq!(
            evaluated_cells::take(),
            a + k + b,
            "a cold step evaluated something other than the stamped cells of A, K and B"
        );

        // And on a step the cache answers, only `B` is walked at all: `A` and `K` come back
        // whole, so the count is `B`'s stamped cells and nothing else.
        system.evaluate_cached(&supplied, &mut cache).unwrap();
        assert_eq!(
            evaluated_cells::take(),
            b,
            "a cached step evaluated more than B's own stamped cells"
        );
        assert_eq!((cache.rebuilds(), cache.reuses()), (1, 1));
    }

    #[test]
    fn the_uncached_form_skips_the_zeros_too() {
        // `evaluate` is the educational entry point and shares `evaluate_matrix`; the skip is
        // not something only the cached path gets.
        let system = system(DIVIDER);
        let expected = stamped(&system.a) + stamped(&system.k) + stamped(&system.b);

        evaluated_cells::take();
        system
            .evaluate(&values(&[("rload", 470.0), ("V1", 12.0)]))
            .unwrap();
        assert_eq!(evaluated_cells::take(), expected);
    }

    #[test]
    fn a_cell_holding_negative_zero_is_evaluated_so_it_keeps_its_sign() {
        // The one case where "is this zero?" and "is this the +0.0 the buffer holds?" disagree.
        // Skipping a `-0.0` cell would write `+0.0` over it, which is a different number to a
        // reciprocal and to anything that reads a sign -- so it is evaluated like any other.
        let matrix = Matrix::from_vec(
            1,
            3,
            vec![
                Expression::zero(),
                Expression::Constant(-0.0),
                Expression::Constant(2.5),
            ],
        )
        .unwrap();

        evaluated_cells::take();
        let evaluated = evaluate_matrix(&matrix, &BTreeMap::new()).unwrap();
        assert_eq!(
            evaluated_cells::take(),
            2,
            "the -0.0 cell was skipped, or the +0.0 cell was not"
        );
        assert!(
            evaluated[(0, 0)].is_sign_positive(),
            "a skipped cell must read as +0.0"
        );
        assert!(
            evaluated[(0, 1)].is_sign_negative(),
            "-0.0 lost its sign: {}",
            evaluated[(0, 1)]
        );
        assert_eq!(evaluated[(0, 2)], 2.5);
    }

    #[test]
    fn a_stamped_cell_that_cannot_be_evaluated_still_fails_the_whole_matrix() {
        // The skip must not turn a missing symbol into a silent zero: a cell holding something
        // is evaluated, and its failure is still the call's failure.
        let matrix = Matrix::from_vec(
            1,
            2,
            vec![Expression::zero(), Expression::symbol("missing")],
        )
        .unwrap();
        assert_eq!(
            evaluate_matrix(&matrix, &BTreeMap::new()),
            Err(EvaluationError::MissingSymbol("missing".to_string()))
        );
    }
}
