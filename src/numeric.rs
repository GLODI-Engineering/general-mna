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

/// An empty system — every matrix `0 x 0`, every vector empty — to hand to
/// [`MnaSystem::evaluate_into`] or [`MnaSystem::evaluate_cached_into`] the first time.
///
/// Those methods size the buffers to the system on the first call and write into them in place
/// on every call after it, so an empty one is the natural starting point. It holds nothing
/// that is meaningful until it has been evaluated into.
impl Default for NumericMnaSystem {
    fn default() -> Self {
        Self {
            a: Matrix::filled(0, 0, 0.0),
            k: Matrix::filled(0, 0, 0.0),
            b: Matrix::filled(0, 0, 0.0),
            unknowns: Vec::new(),
            inputs: Vec::new(),
            input_values: Vec::new(),
            u: Vec::new(),
        }
    }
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
        let mut system = NumericMnaSystem::default();
        self.evaluate_into(values, &mut system)?;
        Ok(system)
    }

    /// [`evaluate`](Self::evaluate), written into `out` instead of returned.
    ///
    /// Every matrix and vector of `out` is overwritten in place when it already has this
    /// system's shape, and resized once when it does not, so a caller evaluating the same system
    /// repeatedly allocates nothing for the results after the first call. `unknowns` and `inputs`
    /// are compared first and only written when they differ. Start from
    /// [`NumericMnaSystem::default`] or from any earlier result.
    ///
    /// Equal, bit for bit, to what [`evaluate`](Self::evaluate) returns -- `evaluate` *is* this
    /// method writing into an empty system, so the two cannot drift apart. On an `Err`, `out`
    /// holds a partially written evaluation and must not be read.
    ///
    /// The symbol table is still rebuilt from `values` on every call; a caller stepping the same
    /// system wants [`evaluate_cached_into`](Self::evaluate_cached_into), whose cache holds it.
    pub fn evaluate_into(
        &self,
        values: &BTreeMap<String, f64>,
        out: &mut NumericMnaSystem,
    ) -> Result<(), EvaluationError> {
        let environment = self.environment(values);
        let explain = |error| self.explain(error, values);
        self.evaluate_sources_into(&environment, &mut out.b, &mut out.input_values, &mut out.u)
            .map_err(explain)?;
        evaluate_matrix_into(&self.a, &environment, &mut out.a).map_err(explain)?;
        evaluate_matrix_into(&self.k, &environment, &mut out.k).map_err(explain)?;
        self.write_names(out);
        Ok(())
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
    /// stamped cells are what `evaluate_matrix_into` still evaluates since #81.
    pub fn evaluate_cached(
        &self,
        values: &BTreeMap<String, f64>,
        cache: &mut EvaluationCache,
    ) -> Result<NumericMnaSystem, EvaluationError> {
        let mut system = NumericMnaSystem::default();
        self.evaluate_cached_into(values, cache, &mut system)?;
        Ok(system)
    }

    /// [`evaluate_cached`](Self::evaluate_cached), written into `out` instead of returned: the
    /// form for a caller stepping one system many times (#94).
    ///
    /// On a step the cache answers -- `A` and `K` unchanged, the caller's values the same as on
    /// the previous call -- this allocates nothing. Specifically:
    ///
    /// - **`A` and `K`** are copied from the cache into `out`'s existing buffers, rather than
    ///   cloned into new ones.
    /// - **`unknowns` and `inputs`** are left untouched when they already match this system,
    ///   which after the first call they do.
    /// - **The symbol table** -- the caller's values canonically keyed, plus every resolved
    ///   `.param` default -- is rebuilt only when the caller's values differ from the previous
    ///   call's, or this is not the system, unedited, that it was built for.
    /// - **`B`** is held by the cache like `A` and `K`, validated against the symbols it reads,
    ///   and copied into `out.b` (#93). It is evaluated again only when one of those symbols
    ///   moves, or the system is a different one.
    /// - **`input_values` and `u`** are evaluated into `out`'s buffers in place.
    ///
    /// A test in `tests/evaluate_into_allocations.rs` counts the allocations of such a step
    /// with a counting global allocator and asserts there are none.
    ///
    /// # Why the symbol table is compared rather than keyed
    ///
    /// For the reason [`evaluate_cached`](Self::evaluate_cached) gives for `A` and `K`: a wrong
    /// key returns no error, it returns a symbol table for a circuit the caller is no longer
    /// simulating. So nothing here asks the caller to say "the values did not change". The
    /// cache keeps a copy of the previous call's values and compares every entry, name and bit
    /// pattern, against the ones passed in -- bit pattern rather than `==`, so `-0.0` against
    /// `0.0` is a change, as it is to anything downstream that reads a sign, and `NaN` against
    /// the same `NaN` is not. The table is built from the system's `.param` defaults too, and
    /// a cache can be handed a different system, so the cache also records which system built
    /// it: its id and edit count, as for `A` and `K` (#118, #122). A different system, or this
    /// one edited since, is a change even when its defaults are equal. Either check failing
    /// rebuilds the table exactly as [`evaluate`](Self::evaluate) does.
    ///
    /// The comparison costs one pass over the caller's map. The rebuild it skips is a fresh
    /// `BTreeMap` with one canonicalized `String` per entry, plus a pass over the defaults --
    /// measured at 0.127 s of a 3.45 s run before this existed.
    ///
    /// Equal, bit for bit, to [`evaluate`](Self::evaluate) -- tested across a stepped run that
    /// includes a parameter change and a change of system. On an `Err`, `out` holds a partially
    /// written evaluation and must not be read; the cache is left consistent.
    pub fn evaluate_cached_into(
        &self,
        values: &BTreeMap<String, f64>,
        cache: &mut EvaluationCache,
        out: &mut NumericMnaSystem,
    ) -> Result<(), EvaluationError> {
        let EvaluationCache {
            watched,
            held,
            reuses,
            rebuilds,
            environment,
            sources,
            view: _,
        } = cache;
        let environment = environment.refresh(self, values);
        let explain = |error| self.explain(error, values);
        sources.refresh_b(self, environment).map_err(explain)?;
        copy_matrix(&sources.b, &mut out.b);
        self.inputs_into(environment, &out.b, &mut out.input_values, &mut out.u)
            .map_err(explain)?;

        let same_system = held.as_ref().is_some_and(|held| held.was_filled_from(self));
        match held {
            Some(held) if same_system && held.answers(watched, environment) => {
                copy_matrix(&held.a, &mut out.a);
                copy_matrix(&held.k, &mut out.k);
                *reuses += 1;
            }
            _ => {
                evaluate_matrix_into(&self.a, environment, &mut out.a).map_err(explain)?;
                evaluate_matrix_into(&self.k, environment, &mut out.k).map_err(explain)?;
                if !same_system {
                    // Another system, or the first call: what to watch is this system's
                    // question, not the one the cache was built or last filled for (#118).
                    *watched = self.memoryless_symbols().into_iter().collect();
                }
                Held::store(held, self, watched, environment, &out.a, &out.k);
                *rebuilds += 1;
            }
        }

        self.write_names(out);
        Ok(())
    }

    /// [`evaluate_cached_into`](Self::evaluate_cached_into), answered as borrows rather than
    /// written into the caller's buffers (#117).
    ///
    /// On a step the cache answers, `evaluate_cached_into` still copies the held `A` and `K`
    /// into `out` and compares `out`'s names with this system's. This copies and compares
    /// nothing: the returned [`NumericView`] points at the cache's held `A` and `K`, at `B`,
    /// `input_values` and `u` evaluated into buffers the cache keeps, and at this system's own
    /// names. Measured through general-simulator's `benches/three_leg_bridge.cir`, that is
    /// about 94 ns of a 968 ns cached call, against a control timed in the same run.
    ///
    /// # What it costs the caller
    ///
    /// The view borrows `cache` for as long as it lives, so no other call can use that cache
    /// meanwhile -- an [`evaluate_u_cached_into`](Self::evaluate_u_cached_into) for the previous
    /// step's sources has to come first, or use another cache. A caller that needs to keep the
    /// result past the next call converts it with [`NumericMnaSystem::from`], which is what
    /// `evaluate_cached_into` was saving them.
    ///
    /// Validated exactly as `evaluate_cached_into` is, and equal to [`evaluate`](Self::evaluate)
    /// bit for bit -- tested across the same stepped run, with a parameter change and changes of
    /// system. A hit allocates nothing.
    pub fn evaluate_cached_view<'a>(
        &'a self,
        values: &BTreeMap<String, f64>,
        cache: &'a mut EvaluationCache,
    ) -> Result<NumericView<'a>, EvaluationError> {
        let EvaluationCache {
            watched,
            held,
            reuses,
            rebuilds,
            environment,
            sources,
            view,
        } = cache;
        let environment = environment.refresh(self, values);
        let explain = |error| self.explain(error, values);
        sources.refresh_b(self, environment).map_err(explain)?;
        let b = &sources.b;
        self.inputs_into(environment, b, &mut view.input_values, &mut view.u)
            .map_err(explain)?;

        let same_system = held.as_ref().is_some_and(|held| held.was_filled_from(self));
        let hit = matches!(held, Some(h) if same_system && h.answers(watched, environment));
        if hit {
            *reuses += 1;
        } else {
            evaluate_matrix_into(&self.a, environment, &mut view.a).map_err(explain)?;
            evaluate_matrix_into(&self.k, environment, &mut view.k).map_err(explain)?;
            if !same_system {
                *watched = self.memoryless_symbols().into_iter().collect();
            }
            Held::store(held, self, watched, environment, &view.a, &view.k);
            *rebuilds += 1;
        }
        let held = held.as_ref().expect("held on every path above");
        Ok(NumericView {
            a: &held.a,
            k: &held.k,
            b,
            unknowns: &self.unknowns,
            inputs: &self.inputs,
            input_values: &view.input_values,
            u: &view.u,
        })
    }

    /// The symbols `A` and `K` read, transitively through `parameter_defaults`.
    ///
    /// A symbol appearing in `A` may be a parameter name, whose default expression reads further
    /// symbols; those count too, because changing one of them changes `A`.
    pub fn memoryless_symbols(&self) -> BTreeSet<String> {
        self.symbols_read_by(&[&self.a, &self.k])
    }

    /// The symbols `B` reads, transitively through `parameter_defaults`: what the cache's held
    /// `B` is validated against (#93). Watched apart from `A` and `K`'s, so that a symbol only
    /// one side reads cannot invalidate the other.
    fn source_symbols(&self) -> BTreeSet<String> {
        self.symbols_read_by(&[&self.b])
    }

    /// The symbols `matrices` read, and everything the `.param` defaults they name read in
    /// turn.
    fn symbols_read_by(&self, matrices: &[&Matrix<crate::Expression>]) -> BTreeSet<String> {
        let mut pending: Vec<String> = Vec::new();
        for matrix in matrices {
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

    /// `A`, `K` and `B` for a caller that does not need the sources' values: a state-space
    /// reduction, an averaged model, a look at the matrices of a circuit whose inputs are left
    /// symbolic on purpose (#135).
    ///
    /// Equal to [`evaluate`](Self::evaluate) wherever `evaluate` succeeds. Where a source's
    /// value does not evaluate, `evaluate` fails; this sets that entry of `input_values` to
    /// NaN, and NaN propagates into every row of `u` that source drives. A row it does not
    /// drive keeps its value. So `u` is never silently short of a source: a row with a missing
    /// input reads NaN, not the sum of the inputs that happened to evaluate.
    ///
    /// `A`, `K` and `B` must still evaluate: a value they read that is missing is an error here
    /// as everywhere.
    pub fn evaluate_structure(
        &self,
        values: &BTreeMap<String, f64>,
    ) -> Result<NumericMnaSystem, EvaluationError> {
        let explain = |error| self.explain(error, values);
        let environment = self.environment(values);
        let mut out = NumericMnaSystem::default();
        evaluate_matrix_into(&self.b, &environment, &mut out.b).map_err(explain)?;
        out.input_values = self
            .input_values
            .iter()
            .map(|expression| expression.evaluate(&environment).unwrap_or(f64::NAN))
            .collect();
        sum_inputs(&out.b, &out.input_values, self.unknowns.len(), &mut out.u);
        evaluate_matrix_into(&self.a, &environment, &mut out.a).map_err(explain)?;
        evaluate_matrix_into(&self.k, &environment, &mut out.k).map_err(explain)?;
        self.write_names(&mut out);
        Ok(out)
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
        let mut b = Matrix::filled(0, 0, 0.0);
        let mut input_values = Vec::new();
        let mut u = Vec::new();
        self.evaluate_sources_into(&environment, &mut b, &mut input_values, &mut u)
            .map_err(|error| self.explain(error, values))?;
        Ok(u)
    }

    /// [`evaluate_u`](Self::evaluate_u), written into `u`, with the symbol table and the scratch
    /// `B` held in `cache`.
    ///
    /// The sibling of [`evaluate_cached_into`](Self::evaluate_cached_into) for the second
    /// evaluation a trapezoidal step makes, of the sources at $t - \Delta t$. It takes the cache
    /// because the cache is where the things it would otherwise allocate live: the symbol table,
    /// compared and rebuilt exactly as `evaluate_cached_into` does it, and the `B` and
    /// `input_values` that `u` is computed from but that this call does not return. It never
    /// reads or writes the held `A` and `K`, and does not move [`EvaluationCache::reuses`] or
    /// [`EvaluationCache::rebuilds`].
    ///
    /// Both methods share the cache's one held symbol table. A caller alternating them with
    /// values that differ rebuilds it on each call -- which is what `evaluate_u` does every call
    /// -- and one alternating them with equal values, as a trapezoidal step with no
    /// time-varying source does, rebuilds it on neither.
    ///
    /// Equal, bit for bit, to `self.evaluate_u(values)`: the two share the code that computes
    /// `u`. On an `Err`, `u` must not be read.
    pub fn evaluate_u_cached_into(
        &self,
        values: &BTreeMap<String, f64>,
        cache: &mut EvaluationCache,
        u: &mut Vec<f64>,
    ) -> Result<(), EvaluationError> {
        let EvaluationCache {
            environment,
            sources,
            ..
        } = cache;
        let environment = environment.refresh(self, values);
        sources.refresh_b(self, environment)?;
        self.inputs_into(environment, &sources.b, &mut sources.input_values, u)
            .map_err(|error| self.explain(error, values))
    }

    /// Writes this system's `unknowns` and `inputs` into `out` only where they differ, so a
    /// caller evaluating into the same `out` step after step copies no names after the first.
    fn write_names(&self, out: &mut NumericMnaSystem) {
        if out.unknowns != self.unknowns {
            out.unknowns.clone_from(&self.unknowns);
        }
        if out.inputs != self.inputs {
            out.inputs.clone_from(&self.inputs);
        }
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
    pub(crate) fn environment(&self, values: &BTreeMap<String, f64>) -> BTreeMap<String, f64> {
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

    /// `error`, re-pointed at the name the netlist author has to fix (#90).
    ///
    /// [`environment`](Self::environment) leaves out a `.param` whose default does not
    /// evaluate, because a caller evaluating with a partial value map on purpose must not fail
    /// over a default it never reads. So when something *does* read it, the evaluation fails
    /// with `MissingSymbol` naming the parameter -- declared, and not the problem. This asks the
    /// default why, and follows a chain of such parameters to the end.
    ///
    /// Only an error's path pays for it: the symbol table is rebuilt once, cold, from the same
    /// `values`, so it is the table the failed evaluation ran against.
    pub(crate) fn explain(
        &self,
        error: EvaluationError,
        values: &BTreeMap<String, f64>,
    ) -> EvaluationError {
        let EvaluationError::MissingSymbol(name) = &error else {
            return error;
        };
        let environment = self.environment(values);
        self.why_unresolved(name, &environment, &mut BTreeSet::new())
            .unwrap_or(error)
    }

    /// Why the `.param` called `name` is not in `environment`, or `None` when no default of
    /// that name exists, when it evaluates after all, or when following the chain returned to
    /// a parameter already visited.
    fn why_unresolved(
        &self,
        name: &str,
        environment: &BTreeMap<String, f64>,
        visited: &mut BTreeSet<String>,
    ) -> Option<EvaluationError> {
        let key = normalize_symbol(name);
        if environment.contains_key(&key) || !visited.insert(key.clone()) {
            return None;
        }
        let (parameter, expression) = self
            .parameter_defaults
            .iter()
            .find(|(declared, _)| normalize_symbol(declared) == key)?;
        let cause = expression.evaluate(environment).err()?;
        let cause = match &cause {
            EvaluationError::MissingSymbol(inner) => self
                .why_unresolved(inner, environment, visited)
                .unwrap_or(cause),
            _ => cause,
        };
        Some(EvaluationError::UnresolvedParameter {
            parameter: parameter.clone(),
            cause: Box::new(cause),
        })
    }

    /// `B`, the input values, and the `u = B * input_values` they imply, written into the
    /// buffers given -- in place when they already have the right length, so a caller reusing
    /// them allocates nothing.
    ///
    /// Shared by every `evaluate*` method so the vector cannot differ between them. A source
    /// value that does not evaluate is an error (#135): before, it became NaN and was skipped
    /// when `u` was summed, so the source drove the circuit with 0 and the call succeeded.
    fn evaluate_sources_into(
        &self,
        environment: &BTreeMap<String, f64>,
        b: &mut Matrix<f64>,
        input_values: &mut Vec<f64>,
        u: &mut Vec<f64>,
    ) -> Result<(), EvaluationError> {
        evaluate_matrix_into(&self.b, environment, b)?;
        self.inputs_into(environment, b, input_values, u)
    }

    /// The input values, and `u = B * input_values` from an already evaluated `b`: the half of
    /// [`evaluate_sources_into`](Self::evaluate_sources_into) that moves every step, which the
    /// cached paths run against a held `B` (#93).
    fn inputs_into(
        &self,
        environment: &BTreeMap<String, f64>,
        b: &Matrix<f64>,
        input_values: &mut Vec<f64>,
        u: &mut Vec<f64>,
    ) -> Result<(), EvaluationError> {
        input_values.clear();
        for expression in &self.input_values {
            input_values.push(expression.evaluate(environment)?);
        }
        sum_inputs(b, input_values, self.unknowns.len(), u);
        Ok(())
    }
}

/// `u = B * input_values`, written into `u`. A zero entry of `B` contributes nothing even when
/// its input is NaN, so a NaN input reaches exactly the rows its source drives, which is what
/// [`MnaSystem::evaluate_structure`] promises.
fn sum_inputs(b: &Matrix<f64>, input_values: &[f64], order: usize, u: &mut Vec<f64>) {
    u.clear();
    u.resize(order, 0.0);
    for (row, slot) in u.iter_mut().enumerate() {
        for (column, input_value) in input_values.iter().enumerate() {
            let entry = b[(row, column)];
            if entry != 0.0 {
                *slot += entry * input_value;
            }
        }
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
            x[*branch] = value
                .evaluate(&environment)
                .map_err(|error| self.explain(error, values))?;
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
/// it with a different one is possible, and since #118 it is harmless. The cache records the
/// identity of the system it was filled from: an id no other system ever has, a clone included,
/// plus that system's edit count, which every `_mut` accessor moves. Each call compares that
/// record with the system it is handed. A different system, or the same one edited since, is
/// refilled from scratch, watched symbols included, rather than served the matrices it was
/// filled with. The check is two integer comparisons; see `Held::was_filled_from`. A caller
/// alternating two systems on one cache refills on every change of system, so one cache per
/// system is still the fast arrangement. It is no longer the only correct one.
///
/// Since #94 it also holds the symbol table the last call built, and is what
/// [`MnaSystem::evaluate_cached_into`] and [`MnaSystem::evaluate_u_cached_into`] keep their
/// scratch in. That table, unlike the matrices, is validated against the system too: see
/// [`evaluate_cached_into`](MnaSystem::evaluate_cached_into).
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
    /// The symbol table the last call built, and what it was built from (#94).
    environment: EnvironmentMemo,
    /// The held `B` every cached call computes `u` from (#93), and the input values
    /// [`MnaSystem::evaluate_u_cached_into`] computes `u` from and does not return.
    sources: SourceScratch,
    /// Where [`MnaSystem::evaluate_cached_view`] evaluates `input_values`, `u`, and a
    /// missed `A` and `K`, so that the view it returns can borrow them (#117).
    view: ViewScratch,
}

/// An evaluated system as borrows of an [`EvaluationCache`] and the [`MnaSystem`] it was
/// evaluated from, returned by [`MnaSystem::evaluate_cached_view`] (#117).
///
/// The fields are those of [`NumericMnaSystem`], with the same meanings and the same
/// conventions, borrowed instead of owned. [`NumericMnaSystem::from`] makes the owned copy.
#[derive(Debug, Clone, Copy)]
pub struct NumericView<'a> {
    /// Memoryless matrix, the cache's held one.
    pub a: &'a Matrix<f64>,
    /// Storage matrix, the cache's held one.
    pub k: &'a Matrix<f64>,
    /// Independent-source incidence matrix.
    pub b: &'a Matrix<f64>,
    /// Unknown names, the system's own.
    pub unknowns: &'a [String],
    /// Input names, the system's own.
    pub inputs: &'a [String],
    /// Source values in `inputs` order.
    pub input_values: &'a [f64],
    /// `B * input_values`.
    pub u: &'a [f64],
}

impl From<NumericView<'_>> for NumericMnaSystem {
    fn from(view: NumericView<'_>) -> Self {
        Self {
            a: view.a.clone(),
            k: view.k.clone(),
            b: view.b.clone(),
            unknowns: view.unknowns.to_vec(),
            inputs: view.inputs.to_vec(),
            input_values: view.input_values.to_vec(),
            u: view.u.to_vec(),
        }
    }
}

#[derive(Debug, Clone)]
struct ViewScratch {
    a: Matrix<f64>,
    k: Matrix<f64>,
    input_values: Vec<f64>,
    u: Vec<f64>,
}

impl Default for ViewScratch {
    fn default() -> Self {
        Self {
            a: Matrix::filled(0, 0, 0.0),
            k: Matrix::filled(0, 0, 0.0),
            input_values: Vec::new(),
            u: Vec::new(),
        }
    }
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
    /// The identity and edit count of the system `a` and `k` were evaluated from (#118): see
    /// [`was_filled_from`](Self::was_filled_from).
    system: (u64, u64),
}

impl EvaluationCache {
    /// An empty cache, to be filled by the first call that uses it.
    ///
    /// `system` is no longer read (#118): the cache learns the system it serves, and the symbols
    /// that system's `A` and `K` read, from the first call that fills it, and again from any
    /// later call handed a different system. Kept as the constructor every caller already uses;
    /// [`EvaluationCache::default`] is the same thing.
    pub fn new(_system: &MnaSystem) -> Self {
        Self::default()
    }

    /// How many calls rebuilt the symbol table, of every call that used this cache:
    /// [`MnaSystem::evaluate_cached`], [`MnaSystem::evaluate_cached_into`] and
    /// [`MnaSystem::evaluate_u_cached_into`] alike.
    ///
    /// One is the floor, as for [`rebuilds`](Self::rebuilds). A run whose values map is the
    /// same from one step to the next should stay near it; one that rebuilds on every call is
    /// handing in a map that changes every call -- a time-varying source's value, typically --
    /// and is paying the comparison for nothing.
    pub fn environment_rebuilds(&self) -> usize {
        self.environment.rebuilds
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

    /// How many cached calls evaluated `B`, of every call that used this cache (#93).
    ///
    /// One is the floor. `B` is validated apart from `A` and `K`, against the symbols it reads
    /// and nothing else, so a run whose component values move every step can still evaluate `B`
    /// once.
    pub fn source_rebuilds(&self) -> usize {
        self.sources.b_rebuilds
    }

    /// Whether anything is held yet. For tests, which is how the reuse is observed at all.
    #[cfg(test)]
    pub fn is_empty(&self) -> bool {
        self.held.is_none()
    }
}

impl Held {
    /// Whether these matrices were evaluated from `system`, unedited since: the same identity
    /// and the same edit count.
    ///
    /// Two integer comparisons, which is the point. Before #118 nothing told the cache which
    /// system it was handed, so a different system of the same order was served the first
    /// one's `A` and `K`. Comparing the symbolic matrices by content fixed that and cost a quarter
    /// to a third of a cached call on an order-12 deck. An address could not replace it: the next
    /// system can land at a dropped one's address, and an edit in place moves none. So the
    /// system carries an id that is never reused, a clone gets a new one, and every `_mut`
    /// accessor counts an edit -- see [`MnaSystem`]'s "Why the fields are private".
    fn was_filled_from(&self, system: &MnaSystem) -> bool {
        self.system == system.identity()
    }

    /// Whether these matrices answer for `environment`: every watched symbol still has the value
    /// it had when they were built. Whether they are this system's at all is
    /// [`was_filled_from`](Self::was_filled_from)'s question, asked first.
    fn answers(&self, watched: &[String], environment: &BTreeMap<String, f64>) -> bool {
        watched
            .iter()
            .zip(&self.snapshot)
            .all(|(symbol, previous)| resolve_symbol(environment, symbol) == *previous)
    }

    /// Holds `a` and `k`, evaluated from `system`, and the watched symbols' values in
    /// `environment`, in `slot` -- overwriting the matrices already held there when they are the
    /// same shape, so that a rebuild on a value change does not allocate either.
    fn store(
        slot: &mut Option<Held>,
        system: &MnaSystem,
        watched: &[String],
        environment: &BTreeMap<String, f64>,
        a: &Matrix<f64>,
        k: &Matrix<f64>,
    ) {
        let snapshot = watched
            .iter()
            .map(|symbol| resolve_symbol(environment, symbol));
        match slot {
            Some(held) => {
                held.snapshot.clear();
                held.snapshot.extend(snapshot);
                copy_matrix(a, &mut held.a);
                copy_matrix(k, &mut held.k);
                held.system = system.identity();
            }
            None => {
                *slot = Some(Held {
                    snapshot: snapshot.collect(),
                    a: a.clone(),
                    k: k.clone(),
                    system: system.identity(),
                })
            }
        }
    }
}

/// The symbol table the last cached call built, with the two things it was built from, so the
/// next call can tell whether it would build the same one (#94).
///
/// The table is a function of exactly two inputs -- the caller's values map and the system's
/// `.param` defaults (see [`MnaSystem::environment`]) -- so holding both and checking both is
/// what makes reuse safe, not a statement from anyone that they did not change.
///
/// The values map is compared by content: it is the caller's, and nothing records its edits.
/// The defaults are not (#122). They belong to the system, which since #118 carries an id no
/// other system has and an edit count that `parameter_defaults_mut` moves, so "the same defaults
/// as last time" is answered by the same two integer comparisons
/// [`Held::was_filled_from`] makes, instead of a walk of every default's expression tree on
/// every call. A different system, or an edited one, rebuilds the table even when its defaults
/// happen to be equal: one rebuild per change of system, which is what the matrices cost too.
#[derive(Debug, Clone, Default)]
struct EnvironmentMemo {
    held: Option<HeldEnvironment>,
    rebuilds: usize,
}

#[derive(Debug, Clone)]
struct HeldEnvironment {
    values: BTreeMap<String, f64>,
    /// The identity and edit count of the system whose defaults built `environment`.
    system: (u64, u64),
    environment: BTreeMap<String, f64>,
}

impl EnvironmentMemo {
    /// The symbol table for `system` and `values`: the held one when it was built from this
    /// system, unedited since, and from a values map equal to `values`; a freshly built one
    /// otherwise.
    fn refresh(
        &mut self,
        system: &MnaSystem,
        values: &BTreeMap<String, f64>,
    ) -> &BTreeMap<String, f64> {
        let identity = system.identity();
        let (same_values, same_system) = match &self.held {
            Some(held) => (
                same_value_map(&held.values, values),
                held.system == identity,
            ),
            None => (false, false),
        };
        if !(same_values && same_system) {
            let environment = system.environment(values);
            match &mut self.held {
                Some(held) => {
                    if !same_values {
                        overwrite_value_map(&mut held.values, values);
                    }
                    held.system = identity;
                    held.environment = environment;
                }
                None => {
                    self.held = Some(HeldEnvironment {
                        values: values.clone(),
                        system: identity,
                        environment,
                    });
                }
            }
            self.rebuilds += 1;
        }
        &self
            .held
            .as_ref()
            .expect("held on every path above")
            .environment
    }
}

/// Whether two values maps hold the same names with the same bit patterns.
///
/// Bits, not `==`: the symbol table is built from these values and every evaluation reads them,
/// so the question is whether it would be built *identically*. `-0.0` and `0.0` are `==` and
/// still evaluate differently under a reciprocal; `NaN` is not `==` to itself and still builds
/// the same table.
fn same_value_map(held: &BTreeMap<String, f64>, values: &BTreeMap<String, f64>) -> bool {
    held.len() == values.len()
        && held
            .iter()
            .zip(values)
            .all(|((held_name, held_value), (name, value))| {
                held_value.to_bits() == value.to_bits() && held_name == name
            })
}

/// Makes `held` equal to `values`, overwriting the numbers in place when the names are the same
/// -- which they are on a run whose map has the same entries every step and different values in
/// them -- and copying the whole map only when they are not.
fn overwrite_value_map(held: &mut BTreeMap<String, f64>, values: &BTreeMap<String, f64>) {
    let same_names = held.len() == values.len() && held.keys().eq(values.keys());
    if same_names {
        for (slot, value) in held.values_mut().zip(values.values()) {
            *slot = *value;
        }
    } else {
        held.clone_from(values);
    }
}

/// The evaluated `B` every cached call computes `u` from, held across calls (#93), and the
/// input values, allocated once rather than per call.
///
/// `B` is validated exactly as `A` and `K` are ([`Held`]): against the identity and edit count
/// of the system it was evaluated from, and against the values of the symbols `B` reads,
/// transitively through the `.param` defaults. Those symbols are watched apart from `A` and
/// `K`'s, so a time-varying symbol only one side reads does not invalidate the other. On a
/// switched-converter deck `B` reads no symbol at all: its entries are the `+1`/`-1` stamps of
/// each source's incidence, so after the first call it is never evaluated again.
#[derive(Debug, Clone)]
struct SourceScratch {
    b: Matrix<f64>,
    input_values: Vec<f64>,
    /// The symbols `B` reads, for the system in `b_from`.
    b_watched: Vec<String>,
    /// `b_watched`'s values when `b` was evaluated.
    b_snapshot: Vec<Option<f64>>,
    /// The identity and edit count of the system `b` was evaluated from; `None` before the
    /// first call, and after a failed evaluation left `b` half written.
    b_from: Option<(u64, u64)>,
    b_rebuilds: usize,
}

impl SourceScratch {
    /// `system`'s `B` under `environment`: the held one when it was evaluated from this system,
    /// unedited since, and every symbol `B` reads still has its value; evaluated afresh, into
    /// the same buffer, otherwise.
    fn refresh_b(
        &mut self,
        system: &MnaSystem,
        environment: &BTreeMap<String, f64>,
    ) -> Result<(), EvaluationError> {
        let identity = system.identity();
        if self.b_from != Some(identity) {
            self.b_watched = system.source_symbols().into_iter().collect();
            self.b_from = None;
        } else if self
            .b_watched
            .iter()
            .zip(&self.b_snapshot)
            .all(|(symbol, previous)| resolve_symbol(environment, symbol) == *previous)
        {
            return Ok(());
        }
        self.b_from = None;
        self.b_rebuilds += 1;
        evaluate_matrix_into(&system.b, environment, &mut self.b)?;
        self.b_snapshot.clear();
        self.b_snapshot.extend(
            self.b_watched
                .iter()
                .map(|symbol| resolve_symbol(environment, symbol)),
        );
        self.b_from = Some(identity);
        Ok(())
    }
}

impl Default for SourceScratch {
    fn default() -> Self {
        Self {
            b: Matrix::filled(0, 0, 0.0),
            input_values: Vec::new(),
            b_watched: Vec::new(),
            b_snapshot: Vec::new(),
            b_from: None,
            b_rebuilds: 0,
        }
    }
}

/// Copies `source` into `target`, in place when the shapes agree.
fn copy_matrix(source: &Matrix<f64>, target: &mut Matrix<f64>) {
    if target.rows() == source.rows() && target.cols() == source.cols() {
        target.as_mut_slice().copy_from_slice(source.as_slice());
    } else {
        *target = source.clone();
    }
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
/// linear algebra was closed as an optimisation target. `B` was the one of the three that was
/// evaluated on *every* step, by `evaluate_sources_into`, and it is where this paid. Since #93
/// the cached paths hold `B` too, so the table below is what an uncached evaluation of `B`
/// costs, and what a cached run paid per step before #93.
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
///
/// # Into a buffer the caller keeps
///
/// `target` is zeroed in place when it already has `matrix`'s shape and replaced by a zeroed
/// matrix of that shape when it does not, then written cell by cell. Every evaluation in this
/// crate goes through here, so "a buffer of `+0.0` with the stamped cells written over it" is
/// one piece of code whether the buffer is fresh or reused (#94).
fn evaluate_matrix_into(
    matrix: &Matrix<crate::Expression>,
    values: &BTreeMap<String, f64>,
    target: &mut Matrix<f64>,
) -> Result<(), EvaluationError> {
    if target.rows() == matrix.rows() && target.cols() == matrix.cols() {
        target.as_mut_slice().fill(0.0);
    } else {
        *target = Matrix::filled(matrix.rows(), matrix.cols(), 0.0);
    }
    for (slot, expression) in target.as_mut_slice().iter_mut().zip(matrix.iter()) {
        if is_filled_zero(expression) {
            continue;
        }
        #[cfg(test)]
        evaluated_cells::record();
        *slot = expression.evaluate(values)?;
    }
    Ok(())
}

/// [`evaluate_matrix_into`] a fresh matrix, for the tests that look at one matrix alone.
#[cfg(test)]
fn evaluate_matrix(
    matrix: &Matrix<crate::Expression>,
    values: &BTreeMap<String, f64>,
) -> Result<Matrix<f64>, EvaluationError> {
    let mut evaluated = Matrix::filled(0, 0, 0.0);
    evaluate_matrix_into(matrix, values, &mut evaluated)?;
    Ok(evaluated)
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
        // The default is inserted by hand rather than written as `.param rtotal={rbase*2}`.
        // Until #125 that netlist left `rtotal` with no default at all; the parser reads it
        // now, but driving the field directly keeps the closure, not the parser, under test.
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
        system.parameter_defaults_mut().insert(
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

        // And on a step the cache answers, nothing is walked at all: `A` and `K` come back
        // whole, and since #93 so does `B`.
        system.evaluate_cached(&supplied, &mut cache).unwrap();
        assert_eq!(
            evaluated_cells::take(),
            0,
            "a cached step evaluated a matrix cell"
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

/// #94: the `_into` forms write the same numbers `evaluate` returns, bit for bit, into buffers
/// the caller keeps -- across value changes, a parameter change, and a change of system.
#[cfg(test)]
mod the_into_forms_agree_with_evaluate_bit_for_bit {
    use super::*;
    use crate::{parse_and_flatten, MnaBuilder};
    use general_spice_core::Dialect;

    fn system(source: &str) -> MnaSystem {
        let statements = parse_and_flatten(source, Dialect::Ngspice).unwrap();
        MnaBuilder::new(Dialect::Ngspice)
            .build_statements(&statements)
            .unwrap()
    }

    fn bits(values: &[f64]) -> Vec<u64> {
        values.iter().map(|value| value.to_bits()).collect()
    }

    /// Equality of every number by bit pattern -- `==` would pass `-0.0` for `0.0` and fail a
    /// `NaN` input value against itself -- and of the names.
    fn assert_identical(expected: &NumericMnaSystem, actual: &NumericMnaSystem, what: &str) {
        for (name, left, right) in [
            ("A", &expected.a, &actual.a),
            ("K", &expected.k, &actual.k),
            ("B", &expected.b, &actual.b),
        ] {
            assert_eq!(
                (left.rows(), left.cols()),
                (right.rows(), right.cols()),
                "{what}: {name} has another shape"
            );
            assert_eq!(
                bits(left.as_slice()),
                bits(right.as_slice()),
                "{what}: {name} differs"
            );
        }
        assert_eq!(
            bits(&expected.input_values),
            bits(&actual.input_values),
            "{what}: input_values differ"
        );
        assert_eq!(bits(&expected.u), bits(&actual.u), "{what}: u differs");
        assert_eq!(
            expected.unknowns, actual.unknowns,
            "{what}: unknowns differ"
        );
        assert_eq!(expected.inputs, actual.inputs, "{what}: inputs differ");
    }

    /// One switch, as a converter has: closed, it is a zero-volt source and adds a branch
    /// unknown; open, it is a large resistor. So the two configurations differ in order, which
    /// is what a gate change does to the system a stepping caller evaluates.
    fn configuration(closed: bool) -> MnaSystem {
        let switch = if closed {
            "VSW in sw 0"
        } else {
            "RSW in sw 1e9"
        };
        system(&format!(
            ".param rload=1k\nV1 in 0 SIN(0 10 50)\n{switch}\nD1 sw mid dmodel\n\
             L1 mid out 1m\nR2 out 0 {{rload}}\nC1 out 0 1u\nD2 0 mid dmodel"
        ))
    }

    /// Step `step`'s values: the source and the diodes' Norton currents move every step,
    /// `rload` moves once, at step 6, and one value is `-0.0` on the steps where it is zero so
    /// the sign is exercised too.
    fn values(step: usize) -> BTreeMap<String, f64> {
        let t = step as f64 * 1e-4;
        let mut values = BTreeMap::new();
        values.insert(
            "V1".to_string(),
            10.0 * (2.0 * std::f64::consts::PI * 50.0 * t).sin(),
        );
        values.insert("D1_G".to_string(), 1e-9);
        values.insert("D2_G".to_string(), 100.0);
        values.insert(
            "D1_Ioff".to_string(),
            if step.is_multiple_of(3) {
                -0.0
            } else {
                0.1 * step as f64
            },
        );
        values.insert("D2_Ioff".to_string(), 0.0);
        if step >= 6 {
            values.insert("rload".to_string(), 47.0);
        }
        values
    }

    #[test]
    fn across_a_stepped_run_with_a_parameter_change_and_a_switch_configuration_change() {
        let closed = configuration(true);
        let open = configuration(false);
        assert_ne!(
            closed.unknowns.len(),
            open.unknowns.len(),
            "the two configurations have one order, so a change of shape is not exercised"
        );

        // One `out` per form for the whole run, as a stepping caller keeps them; the cache is
        // carried across configurations as well, the harder case, which the shape check and
        // the value comparison have to catch.
        let mut into = NumericMnaSystem::default();
        let mut cached_into = NumericMnaSystem::default();
        let mut u_into = Vec::new();
        let mut cache = EvaluationCache::new(&closed);
        let mut fresh_cache = EvaluationCache::new(&closed);
        let mut view_cache = EvaluationCache::new(&closed);

        for step in 0..24 {
            // Closed for 8 steps, open for 8, closed again: two changes of configuration.
            let system = if (8..16).contains(&step) {
                &open
            } else {
                &closed
            };
            if step == 8 || step == 16 {
                // And the consumer's own pattern: a new cache per configuration.
                fresh_cache = EvaluationCache::new(system);
            }
            // Each step evaluates twice with the same values, the second time the cached forms'
            // reuse path.
            for repeat in 0..2 {
                let what = format!("step {step}, call {repeat}");
                let v = values(step);
                let expected = system.evaluate(&v).unwrap();

                system.evaluate_into(&v, &mut into).unwrap();
                assert_identical(&expected, &into, &format!("evaluate_into, {what}"));

                system
                    .evaluate_cached_into(&v, &mut cache, &mut cached_into)
                    .unwrap();
                assert_identical(
                    &expected,
                    &cached_into,
                    &format!("evaluate_cached_into, {what}"),
                );

                let owned = system.evaluate_cached(&v, &mut fresh_cache).unwrap();
                assert_identical(&expected, &owned, &format!("evaluate_cached, {what}"));

                // The borrowed form, on a cache of its own carried across configurations, and
                // with the previous step's sources asked for first, as its caller must (#117).
                let previous = values(step.saturating_sub(1));
                let mut u_view = Vec::new();
                system
                    .evaluate_u_cached_into(&previous, &mut view_cache, &mut u_view)
                    .unwrap();
                let view = system.evaluate_cached_view(&v, &mut view_cache).unwrap();
                assert_identical(
                    &expected,
                    &NumericMnaSystem::from(view),
                    &format!("evaluate_cached_view, {what}"),
                );

                // The previous step's values, as a trapezoidal step asks for them, through the
                // same cache as the step's own evaluation.
                let previous = values(step.saturating_sub(1));
                system
                    .evaluate_u_cached_into(&previous, &mut cache, &mut u_into)
                    .unwrap();
                assert_eq!(
                    bits(&system.evaluate_u(&previous).unwrap()),
                    bits(&u_into),
                    "evaluate_u_cached_into, {what}"
                );
            }
        }
        for (what, cache) in [("into", &cache), ("view", &view_cache)] {
            assert!(
                cache.reuses() > 0 && cache.rebuilds() > 1,
                "{what}: the run did not exercise both the reuse and the rebuild path: {} \
                 reuses, {} rebuilds",
                cache.reuses(),
                cache.rebuilds()
            );
        }
    }

    #[test]
    fn the_symbol_table_is_rebuilt_only_when_the_values_change() {
        let system = configuration(true);
        let mut cache = EvaluationCache::new(&system);
        let mut out = NumericMnaSystem::default();
        let mut u = Vec::new();

        system
            .evaluate_cached_into(&values(1), &mut cache, &mut out)
            .unwrap();
        assert_eq!(cache.environment_rebuilds(), 1);

        // Same values, by `evaluate_cached_into` and by `evaluate_u_cached_into`: no rebuild.
        system
            .evaluate_cached_into(&values(1), &mut cache, &mut out)
            .unwrap();
        system
            .evaluate_u_cached_into(&values(1), &mut cache, &mut u)
            .unwrap();
        assert_eq!(cache.environment_rebuilds(), 1);

        // A different value: rebuilt once, then held again.
        system
            .evaluate_cached_into(&values(2), &mut cache, &mut out)
            .unwrap();
        system
            .evaluate_cached_into(&values(2), &mut cache, &mut out)
            .unwrap();
        assert_eq!(cache.environment_rebuilds(), 2);

        // `0.0` to `-0.0` is a change: `==` says otherwise, and the comparison must not.
        let mut positive = values(1);
        positive.insert("D1_Ioff".to_string(), 0.0);
        let mut negative = values(1);
        negative.insert("D1_Ioff".to_string(), -0.0);
        system
            .evaluate_cached_into(&positive, &mut cache, &mut out)
            .unwrap();
        let before = cache.environment_rebuilds();
        system
            .evaluate_cached_into(&negative, &mut cache, &mut out)
            .unwrap();
        assert_eq!(cache.environment_rebuilds(), before + 1);
        assert!(
            out.input_values
                .iter()
                .any(|value| value.to_bits() == (-0.0f64).to_bits()),
            "the -0.0 Norton current did not reach the input values"
        );

        // A new name with the same values is a change too.
        let mut extra = negative.clone();
        extra.insert("unrelated".to_string(), 1.0);
        system
            .evaluate_cached_into(&extra, &mut cache, &mut out)
            .unwrap();
        assert_eq!(cache.environment_rebuilds(), before + 2);
    }

    #[test]
    fn a_cache_handed_a_system_with_other_parameter_defaults_does_not_serve_its_symbol_table() {
        // The same values map, the same order, a different `.param` default: the symbol table
        // a keyed cache would reuse holds `rload = 1000` for a system whose `rload` is 2000.
        let first = system(".param rload=1k\nV1 in 0 12\nR1 in out 100\nR2 out 0 {rload}");
        let second = system(".param rload=2k\nV1 in 0 12\nR1 in out 100\nR2 out 0 {rload}");
        let v = BTreeMap::new();
        let mut cache = EvaluationCache::new(&first);
        let mut out = NumericMnaSystem::default();

        first
            .evaluate_cached_into(&v, &mut cache, &mut out)
            .unwrap();
        assert_identical(&first.evaluate(&v).unwrap(), &out, "first system");

        second
            .evaluate_cached_into(&v, &mut cache, &mut out)
            .unwrap();
        assert_identical(&second.evaluate(&v).unwrap(), &out, "second system");
        assert_eq!(cache.environment_rebuilds(), 2);
    }

    #[test]
    fn the_symbol_table_follows_the_system_it_was_built_for() {
        // #122: the defaults are recognised by the system's identity and edit count, not read.
        let mut edited = system(".param rload=1k\nV1 in 0 12\nR1 in out 100\nR2 out 0 {rload}");
        let v = BTreeMap::new();
        let mut cache = EvaluationCache::new(&edited);
        let mut out = NumericMnaSystem::default();
        let mut u = Vec::new();

        // An unedited system is answered from the held table, by both cached forms.
        edited
            .evaluate_cached_into(&v, &mut cache, &mut out)
            .unwrap();
        edited
            .evaluate_cached_into(&v, &mut cache, &mut out)
            .unwrap();
        edited
            .evaluate_u_cached_into(&v, &mut cache, &mut u)
            .unwrap();
        assert_eq!(cache.environment_rebuilds(), 1);

        // An edited default rebuilds it, and the new value is what is evaluated.
        edited
            .parameter_defaults_mut()
            .insert("rload".to_string(), crate::Expression::Constant(2000.0));
        edited
            .evaluate_cached_into(&v, &mut cache, &mut out)
            .unwrap();
        assert_eq!(cache.environment_rebuilds(), 2);
        assert_identical(&edited.evaluate(&v).unwrap(), &out, "edited system");
        let rebuilt = cache.environment_rebuilds();
        edited
            .evaluate_cached_into(&v, &mut cache, &mut out)
            .unwrap();
        assert_eq!(
            cache.environment_rebuilds(),
            rebuilt,
            "held again after the edit"
        );

        // A clone is another system, with defaults equal to these: it rebuilds, once.
        let clone = edited.clone();
        clone
            .evaluate_cached_into(&v, &mut cache, &mut out)
            .unwrap();
        clone
            .evaluate_cached_into(&v, &mut cache, &mut out)
            .unwrap();
        assert_eq!(cache.environment_rebuilds(), rebuilt + 1);
        assert_identical(&clone.evaluate(&v).unwrap(), &out, "clone");

        // A different system with different defaults rebuilds, and is served its own.
        let other = system(".param rload=5k\nV1 in 0 12\nR1 in out 100\nR2 out 0 {rload}");
        other
            .evaluate_cached_into(&v, &mut cache, &mut out)
            .unwrap();
        assert_eq!(cache.environment_rebuilds(), rebuilt + 2);
        assert_identical(&other.evaluate(&v).unwrap(), &out, "other system");
    }

    #[test]
    fn a_cached_step_writes_into_the_buffers_it_was_given() {
        // Not the allocation count -- `tests/evaluate_into_allocations.rs` has that -- but the
        // visible half of it: the same storage, and names left alone.
        let system = configuration(true);
        let mut cache = EvaluationCache::new(&system);
        let mut out = NumericMnaSystem::default();
        system
            .evaluate_cached_into(&values(1), &mut cache, &mut out)
            .unwrap();
        let storage = (
            out.a.as_slice().as_ptr(),
            out.k.as_slice().as_ptr(),
            out.b.as_slice().as_ptr(),
            out.u.as_ptr(),
            out.input_values.as_ptr(),
            out.unknowns.as_ptr(),
            out.inputs.as_ptr(),
        );
        system
            .evaluate_cached_into(&values(1), &mut cache, &mut out)
            .unwrap();
        assert_eq!((cache.rebuilds(), cache.reuses()), (1, 1));
        assert_eq!(
            storage,
            (
                out.a.as_slice().as_ptr(),
                out.k.as_slice().as_ptr(),
                out.b.as_slice().as_ptr(),
                out.u.as_ptr(),
                out.input_values.as_ptr(),
                out.unknowns.as_ptr(),
                out.inputs.as_ptr(),
            ),
            "a cached step replaced a buffer instead of writing into it"
        );
    }

    /// #118: two systems of the same order, one cache. Every call -- the owned and the `_into`
    /// form alike -- must equal `evaluate` of the system it was handed, bit for bit, whichever
    /// system the cache was last filled from.
    fn assert_one_cache_serves_each_system(first: &MnaSystem, second: &MnaSystem) {
        assert_eq!(
            first.order(),
            second.order(),
            "the fixture must keep the order"
        );
        let v = BTreeMap::new();
        let mut cache = EvaluationCache::new(first);
        let mut out = NumericMnaSystem::default();
        for (round, system) in [first, second, second, first, first, second]
            .into_iter()
            .enumerate()
        {
            let expected = system.evaluate(&v).unwrap();
            system
                .evaluate_cached_into(&v, &mut cache, &mut out)
                .unwrap();
            assert_identical(&expected, &out, &format!("call {round}, into"));
            let owned = system.evaluate_cached(&v, &mut cache).unwrap();
            assert_identical(&expected, &owned, &format!("call {round}, owned"));
        }
        // Four changes of system, so four fills; every other call is answered.
        assert_eq!((cache.rebuilds(), cache.reuses()), (4, 8));
    }

    #[test]
    fn a_cache_handed_another_system_of_the_same_order_does_not_serve_its_a() {
        // The issue's reproduction: the same symbols (none) and values, `R1` a different
        // constant, so the snapshot of watched values cannot tell the two apart.
        assert_one_cache_serves_each_system(
            &system("V1 in 0 12\nR1 in out 100\nR2 out 0 1k"),
            &system("V1 in 0 12\nR1 in out 200\nR2 out 0 1k"),
        );
    }

    #[test]
    fn a_cache_handed_another_system_of_the_same_order_does_not_serve_its_k() {
        assert_one_cache_serves_each_system(
            &system("V1 in 0 12\nR1 in out 100\nC1 out 0 1u"),
            &system("V1 in 0 12\nR1 in out 100\nC1 out 0 2u"),
        );
    }

    #[test]
    fn a_cache_handed_a_system_reading_a_symbol_the_first_does_not_watches_that_symbol() {
        // The second system's `A` reads `rload`, which the first one's does not: a cache still
        // watching the first system's symbols would never see `rload` move.
        let first = system(".param rload=1k\nV1 in 0 12\nR1 in out 100\nR2 out 0 1k");
        let second = system(".param rload=1k\nV1 in 0 12\nR1 in out 100\nR2 out 0 {rload}");
        assert_one_cache_serves_each_system(&first, &second);

        let mut cache = EvaluationCache::new(&first);
        let mut out = NumericMnaSystem::default();
        first
            .evaluate_cached_into(&BTreeMap::new(), &mut cache, &mut out)
            .unwrap();
        for rload in [1e3, 2e3, 3e3] {
            let v: BTreeMap<String, f64> = [("rload".to_string(), rload)].into();
            second
                .evaluate_cached_into(&v, &mut cache, &mut out)
                .unwrap();
            assert_identical(
                &second.evaluate(&v).unwrap(),
                &out,
                &format!("rload={rload}"),
            );
        }
    }

    #[test]
    fn a_system_edited_in_place_is_a_different_system() {
        // The same object, the same buffers, one cell rewritten: nothing an address could tell
        // apart, which is why `a_mut` counts an edit.
        let mut system = system("V1 in 0 12\nR1 in out 100\nR2 out 0 1k");
        let v = BTreeMap::new();
        let mut cache = EvaluationCache::new(&system);
        let mut out = NumericMnaSystem::default();
        system
            .evaluate_cached_into(&v, &mut cache, &mut out)
            .unwrap();
        let cell = system
            .a_mut()
            .as_mut_slice()
            .iter_mut()
            .find(|cell| !matches!(cell, crate::Expression::Constant(value) if *value == 0.0))
            .unwrap();
        *cell = crate::Expression::Constant(-0.0);
        system
            .evaluate_cached_into(&v, &mut cache, &mut out)
            .unwrap();
        assert_identical(&system.evaluate(&v).unwrap(), &out, "edited in place");
        assert_eq!(cache.rebuilds(), 2);
    }

    #[test]
    fn a_new_system_at_a_dropped_systems_address_is_refilled() {
        // One binding, assigned twice: the second system is moved into the very slot the first
        // one occupied, so an address-keyed cache would take it for the first.
        let v = BTreeMap::new();
        let mut cache = EvaluationCache::new(&system("V1 in 0 12\nR1 in out 100\nR2 out 0 1k"));
        let mut out = NumericMnaSystem::default();
        let mut slot = system("V1 in 0 12\nR1 in out 100\nR2 out 0 1k");
        slot.evaluate_cached_into(&v, &mut cache, &mut out).unwrap();
        let address = std::ptr::addr_of!(slot);

        slot = system("V1 in 0 12\nR1 in out 200\nR2 out 0 1k");
        assert_eq!(
            address,
            std::ptr::addr_of!(slot),
            "the fixture must reuse the address"
        );
        slot.evaluate_cached_into(&v, &mut cache, &mut out).unwrap();
        assert_identical(
            &slot.evaluate(&v).unwrap(),
            &out,
            "second system, same address",
        );
        assert_eq!((cache.rebuilds(), cache.reuses()), (2, 0));
    }

    #[test]
    fn a_clone_is_another_system_to_the_cache() {
        let original = system("V1 in 0 12\nR1 in out 100\nR2 out 0 1k");
        let v = BTreeMap::new();
        let mut cache = EvaluationCache::new(&original);
        let mut out = NumericMnaSystem::default();
        original
            .evaluate_cached_into(&v, &mut cache, &mut out)
            .unwrap();

        // Equal as equations, and still not the system the cache was filled from: the clone can
        // be edited apart from the original, and is here, after the cache has seen it.
        let mut copy = original.clone();
        assert_eq!(copy, original);
        assert_ne!(copy.identity().0, original.identity().0);
        copy.evaluate_cached_into(&v, &mut cache, &mut out).unwrap();
        assert_eq!(cache.rebuilds(), 2, "a clone was answered as its original");

        copy.a_mut().as_mut_slice()[0] = crate::Expression::Constant(1.0);
        copy.evaluate_cached_into(&v, &mut cache, &mut out).unwrap();
        assert_identical(&copy.evaluate(&v).unwrap(), &out, "edited clone");
        original
            .evaluate_cached_into(&v, &mut cache, &mut out)
            .unwrap();
        assert_identical(
            &original.evaluate(&v).unwrap(),
            &out,
            "original after the clone",
        );
        assert_eq!((cache.rebuilds(), cache.reuses()), (4, 0));
    }

    #[test]
    fn an_unedited_system_is_answered_from_the_cache() {
        // The identity check must not refill when nothing changed, nor on a read accessor.
        let system = system("V1 in 0 12\nR1 in out 100\nR2 out 0 1k");
        let v = BTreeMap::new();
        let mut cache = EvaluationCache::new(&system);
        let mut out = NumericMnaSystem::default();
        for _ in 0..3 {
            let _ = (system.a(), system.k(), system.unknowns());
            system
                .evaluate_cached_into(&v, &mut cache, &mut out)
                .unwrap();
        }
        assert_eq!((cache.rebuilds(), cache.reuses()), (1, 2));
    }
}

#[cfg(test)]
mod the_cache_holds_b {
    //! #93: `B` is held by the cache and validated against the symbols it reads. These pin both
    //! halves: a step that moves nothing `B` reads evaluates no cell of it, and a step that
    //! does is served the new `B`, never the held one.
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

    /// Every cached path's answer, each against a fresh uncached [`MnaSystem::evaluate`], bit
    /// for bit.
    fn assert_every_path_agrees(
        system: &MnaSystem,
        values: &BTreeMap<String, f64>,
        cache: &mut EvaluationCache,
    ) {
        let expected = system.evaluate(values).unwrap();
        let bits = |m: &Matrix<f64>| m.iter().map(|x| x.to_bits()).collect::<Vec<_>>();
        let vbits = |v: &[f64]| v.iter().map(|x| x.to_bits()).collect::<Vec<_>>();

        let cached = system.evaluate_cached(values, cache).unwrap();
        assert_eq!(bits(&cached.b), bits(&expected.b), "evaluate_cached's B");
        assert_eq!(vbits(&cached.u), vbits(&expected.u), "evaluate_cached's u");

        let view = system.evaluate_cached_view(values, cache).unwrap();
        assert_eq!(bits(view.b), bits(&expected.b), "evaluate_cached_view's B");
        assert_eq!(
            vbits(view.u),
            vbits(&expected.u),
            "evaluate_cached_view's u"
        );

        let mut u = Vec::new();
        system
            .evaluate_u_cached_into(values, cache, &mut u)
            .unwrap();
        assert_eq!(vbits(&u), vbits(&expected.u), "evaluate_u_cached_into's u");
    }

    /// The case #93 is for: a source's value moves every step, `B` reads nothing, and after
    /// the first call no cell of `B` -- nor of `A` or `K` -- is evaluated again.
    #[test]
    fn a_moving_source_evaluates_no_cell() {
        let system = system("V1 in 0 12\nR1 in out 100\nR2 out 0 2k\nC1 out 0 1u");
        let mut cache = EvaluationCache::default();
        let mut u = Vec::new();
        system
            .evaluate_u_cached_into(&values(&[("V1", 12.0)]), &mut cache, &mut u)
            .unwrap();
        assert_eq!(cache.source_rebuilds(), 1);

        for step in 0..50 {
            let values = values(&[("V1", 12.0 + f64::from(step))]);
            evaluated_cells::take();
            system
                .evaluate_u_cached_into(&values, &mut cache, &mut u)
                .unwrap();
            assert_eq!(
                evaluated_cells::take(),
                0,
                "a cell evaluated at step {step}"
            );
            assert_eq!(u, system.evaluate(&values).unwrap().u, "step {step}");
        }
        assert_eq!(cache.source_rebuilds(), 1);
    }

    /// A component value `A` reads moving is a rebuild of `A` and not of `B`: the two are
    /// watched apart.
    #[test]
    fn a_moving_resistance_does_not_evaluate_b() {
        let system = system(".param RLOAD=2k\nV1 in 0 12\nR1 in out 100\nR2 out 0 rload");
        let mut cache = EvaluationCache::default();
        for rload in [2e3, 47.0, 1e3, 5.0] {
            assert_every_path_agrees(&system, &values(&[("rload", rload)]), &mut cache);
        }
        assert_eq!(cache.source_rebuilds(), 1);
        assert!(cache.rebuilds() >= 4, "{}", cache.rebuilds());
    }

    /// A `B` that reads a symbol -- not something the builder stamps, but `b_mut` allows it --
    /// is evaluated again when that symbol moves, through a `.param` default too, and the
    /// answer is the new one.
    #[test]
    fn a_b_that_reads_a_symbol_follows_it() {
        let mut system = system(".param GAIN={2*k}\nV1 in 0 1\nR1 in 0 1k");
        let row = system.b().rows() - 1;
        system.b_mut()[(row, 0)] = Expression::symbol("gain");
        let mut cache = EvaluationCache::default();
        for k in [1.0, 1.0, 3.0, 3.0, -0.5] {
            assert_every_path_agrees(&system, &values(&[("k", k)]), &mut cache);
        }
        assert_eq!(cache.source_rebuilds(), 3, "one per distinct value of k");
    }

    /// Editing `B` in place is a different system to the cache: the next call evaluates it.
    #[test]
    fn an_edited_b_is_evaluated_again() {
        let mut system = system("V1 in 0 12\nR1 in 0 1k");
        let mut cache = EvaluationCache::default();
        let values = values(&[]);
        assert_every_path_agrees(&system, &values, &mut cache);
        let row = system.b().rows() - 1;
        system.b_mut()[(row, 0)] = Expression::Constant(2.0);
        assert_every_path_agrees(&system, &values, &mut cache);
        assert_eq!(system.evaluate(&values).unwrap().u[row], 24.0);
        assert_eq!(cache.source_rebuilds(), 2);
    }

    /// A `B` whose evaluation failed is not held: once the symbol is given, the answer is
    /// evaluated, not a half-written buffer served.
    #[test]
    fn a_failed_evaluation_holds_nothing() {
        let mut system = system("V1 in 0 12\nR1 in 0 1k");
        let row = system.b().rows() - 1;
        system.b_mut()[(row, 0)] = Expression::symbol("undefined_gain");
        let mut cache = EvaluationCache::default();
        let mut u = Vec::new();
        assert!(system
            .evaluate_u_cached_into(&values(&[]), &mut cache, &mut u)
            .is_err());
        assert_every_path_agrees(&system, &values(&[("undefined_gain", 0.25)]), &mut cache);
    }
}
