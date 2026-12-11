use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::fmt;

use general_spice_core::ast::{ElementInstance, Statement};
use general_spice_core::{lexer, parser, Dialect};

use crate::{DeviceAnnotation, Expression, InitialCondition, Matrix, MnaSystem, TransientFunction};

/// Treatment of parsed devices for which this linear MNA crate has no stamp.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum UnsupportedElementPolicy {
    /// Stop and report the unsupported element.
    Error,
    /// Skip it and append a warning to the result.
    IgnoreWithWarning,
}

/// State assigned to an idealized converter switch.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SwitchState {
    /// Use [`BuildOptions::on_resistance`].
    On,
    /// Use [`BuildOptions::off_resistance`].
    Off,
}

/// Options controlling matrix construction.
#[derive(Debug, Clone, PartialEq)]
pub struct BuildOptions {
    /// Handling of nonlinear or otherwise unstamped devices.
    pub unsupported_elements: UnsupportedElementPolicy,
    /// Case-insensitive element-name to switch state mapping.
    pub switch_states: BTreeMap<String, SwitchState>,
    /// Resistance used for switches in the on state.
    pub on_resistance: Expression,
    /// Resistance used for switches in the off state.
    pub off_resistance: Expression,
    /// Field names the caller owns, accepted on any device card, carried through to
    /// [`MnaSystem::annotations`] verbatim and never stamped.
    ///
    /// Empty by default, which is exactly today's behaviour: an unregistered `key=value`
    /// token is still rejected by `validate_trailing_fields` (private, in `src/builder.rs`),
    /// with the same message. A registered name is accepted on *every* device letter, because
    /// the thing being annotated is the component, not a particular stamp.
    ///
    /// Registration rather than a list of known rating names: `i_max` is a current limit to
    /// a converter simulator and would be something else to the next consumer, so a name
    /// baked in here would make a stamping library the owner of someone else's vocabulary,
    /// and every new annotation would need a release of this crate before a netlist could
    /// use it. Names are compared case-insensitively, like every other field.
    pub annotation_fields: BTreeSet<String>,
}

impl Default for BuildOptions {
    fn default() -> Self {
        Self {
            unsupported_elements: UnsupportedElementPolicy::Error,
            switch_states: BTreeMap::new(),
            on_resistance: Expression::symbol("Ron"),
            off_resistance: Expression::symbol("Roff"),
            annotation_fields: BTreeSet::new(),
        }
    }
}

impl BuildOptions {
    /// Adds or replaces a case-insensitive switch-state override.
    pub fn set_switch(&mut self, element_name: impl Into<String>, state: SwitchState) {
        self.switch_states
            .insert(normalize(&element_name.into()), state);
    }

    /// Registers a field name this crate will accept on any device card and hand back
    /// through [`MnaSystem::annotations`] without interpreting it.
    pub fn annotate(&mut self, field: impl AsRef<str>) {
        self.annotation_fields
            .insert(field.as_ref().to_ascii_lowercase());
    }
}

/// Builds MNA systems from `general-spice-core` statements or netlist text.
#[derive(Debug, Clone)]
pub struct MnaBuilder {
    dialect: Dialect,
    options: BuildOptions,
}

impl MnaBuilder {
    /// Creates a builder for a SPICE dialect.
    pub fn new(dialect: Dialect) -> Self {
        Self {
            dialect,
            options: BuildOptions::default(),
        }
    }

    /// Creates a builder with explicit options.
    pub fn with_options(dialect: Dialect, options: BuildOptions) -> Self {
        Self { dialect, options }
    }

    /// Returns the build options.
    pub fn options(&self) -> &BuildOptions {
        &self.options
    }

    /// Returns mutable build options.
    pub fn options_mut(&mut self) -> &mut BuildOptions {
        &mut self.options
    }

    /// Parses a title-less netlist fragment and builds its MNA system.
    pub fn build_fragment(&self, source: &str) -> Result<MnaSystem, BuildError> {
        let lines = lexer::preprocess(source, self.dialect);
        let parsed = parser::parse(&lines, self.dialect);
        self.finish_parse(parsed)
    }

    /// Parses a complete SPICE document, whose first line is the title.
    pub fn build_document(&self, source: &str) -> Result<MnaSystem, BuildError> {
        let lines = lexer::preprocess(source, self.dialect);
        let parsed = parser::parse_document(&lines, self.dialect);
        self.finish_parse(parsed)
    }

    fn finish_parse(&self, parsed: Vec<parser::ParseResult>) -> Result<MnaSystem, BuildError> {
        let mut statements = Vec::with_capacity(parsed.len());
        for result in parsed {
            match result {
                Ok(statement) => statements.push(statement),
                Err(error) => {
                    return Err(BuildError::Parse {
                        message: error.message,
                        line_start: error.span.start,
                        line_end: error.span.end,
                    })
                }
            }
        }
        self.build_statements(&statements)
    }

    /// Builds an MNA system from an already parsed AST.
    pub fn build_statements(&self, statements: &[Statement]) -> Result<MnaSystem, BuildError> {
        let elements: Vec<&ElementInstance> = statements
            .iter()
            .filter_map(|statement| match statement {
                Statement::ElementInstance(element) => Some(element),
                _ => None,
            })
            .collect();

        // Every element name is unique, case-insensitively, whatever the device letter.
        //
        // Checked here, once, for all of them -- not as a side effect of building something
        // keyed by name. Doing it the second way is how this escaped for so long: a duplicate
        // `V`, `I`, `L`, `E`, `H` or `D` name collided in `inputs`/`branches` and was rejected,
        // because those letters own an entry there, while two resistors or two capacitors
        // stamped on top of each other in silence and produced a system that solves. The
        // numbers that came out were even right, since stamping is positional and never looks
        // a name up -- but every *reference* by name (a `kind=rule` card's `target=`, a
        // `kind=measure`, a controlling branch, a `.IC`, a caller's `switch_states`, a GUI's
        // highlight) then resolves to one of the two arbitrarily, and the author is never told
        // that the other one exists.
        let mut seen: HashMap<String, &str> = HashMap::new();
        for element in &elements {
            if seen
                .insert(normalize(&element.name), element.name.as_str())
                .is_some()
            {
                return Err(BuildError::DuplicateElement(element.name.clone()));
            }
        }

        for element in &elements {
            // A switch-assigned element is stamped as a plain on/off admittance whatever its
            // device letter, so its own positional grammar is not this crate's to enforce --
            // only its `key=value` tokens, which would still be silently dropped.
            let grammar = match self.switch_state(element) {
                Some(_) => Some(PositionalGrammar::Unchecked),
                None if is_stamped_letter(element.device_letter) => positional_grammar(element),
                None => None,
            };
            if let Some(grammar) = grammar {
                validate_trailing_fields(element, grammar, &self.options.annotation_fields)?;
            }
        }

        let mut index = UnknownIndex::default();
        for element in &elements {
            if element.device_letter == 'K' {
                continue;
            }
            let node_count = if self.switch_state(element).is_some() {
                element.nodes.len().min(2)
            } else {
                element.nodes.len()
            };
            for node in &element.nodes[..node_count] {
                index.add_node(node);
            }
        }
        index.finish_nodes();

        for element in &elements {
            if self.is_branch_device(element) {
                index.add_branch(&element.name)?;
            }
        }

        let mut inputs = Vec::new();
        let mut input_values = Vec::new();
        let mut input_by_element = HashMap::new();
        let mut transient_sources = BTreeMap::new();
        for element in &elements {
            if matches!(element.device_letter, 'V' | 'I') {
                let column = inputs.len();
                // Unique by the pass above, so this never overwrites a column.
                input_by_element.insert(normalize(&element.name), column);
                inputs.push(element.name.clone());
                if let Some(transient_fn) = TransientFunction::parse_params(&element.raw_params) {
                    // A time-varying source is stamped as a named symbol, not a baked
                    // literal, exactly like a PWL diode's own `{name}_Ioff` just below --
                    // the caller supplies its numeric value fresh at every step via
                    // `evaluate`'s `values` map, using `transient_sources` to know it needs
                    // to (see this type's own doc comment for the full contract).
                    transient_sources.insert(element.name.clone(), transient_fn);
                    input_values.push(Expression::symbol(element.name.clone()));
                } else {
                    input_values.push(source_value(element)?);
                }
            } else if element.device_letter == 'D' {
                // A piecewise-linear (or otherwise externally companion-modeled) diode is
                // stamped as a conductance (see the 'D' arm below) plus a Norton current
                // source of value `{name}_Ioff`. Both are per-instance symbolic parameters —
                // not parsed from the netlist, since which segment (and therefore which
                // numeric G/Ioff) is active is decided per timestep by the caller's own
                // piecewise-linear mode-selection, not by this crate. See `elspice-pwl`'s
                // `docs/architecture.md` for why this is the right split of responsibility.
                let column = inputs.len();
                // Unique by the pass above, so this never overwrites a column.
                input_by_element.insert(normalize(&element.name), column);
                inputs.push(element.name.clone());
                if self.switch_state(element).is_some() {
                    // A switched diode is stamped as a plain resistance below, with no Norton
                    // source: its `B` column is zero, and so is the current it injects. Said as
                    // the constant it is, rather than as `{name}_Ioff`, a symbol no caller
                    // supplies for a switch, which only evaluated because a source value that
                    // did not evaluate used to count as 0 (#135).
                    input_values.push(Expression::zero());
                } else {
                    input_values.push(Expression::symbol(format!("{}_Ioff", element.name)));
                }
            }
        }

        // `ic=` initial conditions, resolved against the unknown ordering now that `index` is
        // final. Deliberately collected *after* stamping and kept out of `a`/`k`/`b`/`u`: an
        // initial condition constrains `x` at one instant, it does not change the circuit's
        // equations. `MnaSystem::initial_state` turns these into a consistent starting vector.
        let mut initial_conditions = Vec::new();
        for element in &elements {
            if self.switch_state(element).is_some() {
                continue;
            }
            let Some(raw) = initial_condition_field(element) else {
                continue;
            };
            let value = Expression::parse_scalar(raw).map_err(|message| {
                BuildError::InvalidElementField {
                    line: element.span.start,
                    name: element.name.clone(),
                    message: format!("field 'ic' is not a value: {message}"),
                }
            })?;
            match element.device_letter {
                'C' => {
                    let (positive, negative) = two_nodes(element)?;
                    initial_conditions.push(InitialCondition::CapacitorVoltage {
                        element: element.name.clone(),
                        positive: index.node(positive),
                        negative: index.node(negative),
                        value,
                    });
                }
                'L' => initial_conditions.push(InitialCondition::InductorCurrent {
                    element: element.name.clone(),
                    branch: index.branch(&element.name)?,
                    value,
                }),
                // Unreachable: `accepted_fields` only offers `ic` on `C`/`L`, so any other
                // letter carrying one was already rejected by `validate_trailing_fields`.
                _ => unreachable!("ic= accepted only on C and L"),
            }
        }

        // Registered annotations, collected for every element whatever its letter and
        // whatever its grammar, and deliberately independent of stamping: nothing below
        // reads `annotations`, and no annotation reaches `a`/`k`/`b`/`u`. Netlist order,
        // and card order within a line, so a report can point at them in the order a
        // reader wrote them.
        let mut annotations = Vec::new();
        if !self.options.annotation_fields.is_empty() {
            for element in &elements {
                for token in &element.raw_params {
                    let Some((key, value)) = as_field(token) else {
                        continue;
                    };
                    if !self.options.annotation_fields.contains(&key) {
                        continue;
                    }
                    // A field this crate stamps is never an annotation, even when the caller
                    // registered its name. `validate_trailing_fields` checks `accepted` first
                    // for the same reason, and the two must agree: without this, a registered
                    // `ic` became an initial condition *and* an annotation, and a consumer
                    // reading the annotations would have seen a rating that was really a
                    // starting value.
                    if accepted_fields(element.device_letter)
                        .iter()
                        .any(|stamped| *stamped == key)
                    {
                        continue;
                    }
                    annotations.push(DeviceAnnotation {
                        element: element.name.clone(),
                        device_letter: element.device_letter,
                        key,
                        value: value.to_string(),
                        line: element.span.start,
                    });
                }
            }
        }

        let mut warnings = Vec::new();

        // `.IC V(node)=value` / `.IC I(inductor)=value` lines (already dotted-path-resolved by
        // `hierarchy::flatten` when written inside a `.subckt` body). `general-spice-core`
        // parses the directive into `Statement::Ic`; until now nothing here read it, so a
        // deck's `.IC` line was accepted and its run started from rest anyway -- the one
        // outcome an initial condition must never have. Each assignment becomes the very same
        // `InitialCondition` an `ic=` field produces (a node voltage is a "capacitor voltage"
        // whose second terminal is ground), so `MnaSystem::initial_state` applies it, and
        // checks it against every `ic=`, with no separate code path. `.NODESET` is a hint to
        // an operating-point solve this crate does not perform, so it is reported as a
        // warning rather than dropped without a trace.
        for statement in statements {
            match statement {
                Statement::Ic(assignments, span) => {
                    for (target, raw) in assignments {
                        initial_conditions.push(dot_ic_condition(
                            target, raw, span.start, &elements, &index,
                        )?);
                    }
                }
                Statement::Nodeset(_, span) | Statement::NodesetAll(_, span) => {
                    warnings.push(format!(
                        "line {}: .NODESET is a hint for a DC operating-point solve, which \
                         this crate does not perform -- it has no effect here; use .IC or ic= \
                         to declare a starting state",
                        span.start
                    ));
                }
                _ => {}
            }
        }

        let order = index.names.len();
        let mut a = Matrix::filled(order, order, Expression::zero());
        let mut k = Matrix::filled(order, order, Expression::zero());
        let mut b = Matrix::filled(order, inputs.len(), Expression::zero());

        let inductances = elements
            .iter()
            .filter(|element| element.device_letter == 'L')
            .map(|element| Ok((normalize(&element.name), scalar_value(element)?)))
            .collect::<Result<HashMap<_, _>, BuildError>>()?;

        for element in elements {
            if let Some(state) = self.switch_state(element) {
                let resistance = match state {
                    SwitchState::On => self.options.on_resistance.clone(),
                    SwitchState::Off => self.options.off_resistance.clone(),
                };
                stamp_admittance(&mut a, &index, element, resistance.reciprocal())?;
                continue;
            }

            match element.device_letter {
                'R' => {
                    stamp_admittance(&mut a, &index, element, scalar_value(element)?.reciprocal())?
                }
                'C' => stamp_admittance(&mut k, &index, element, scalar_value(element)?)?,
                'L' => stamp_inductor(&mut a, &mut k, &index, element)?,
                'V' => stamp_voltage_source(
                    &mut a,
                    &mut b,
                    &index,
                    element,
                    input_by_element[&normalize(&element.name)],
                )?,
                'I' => stamp_current_source(
                    &mut b,
                    &index,
                    element,
                    input_by_element[&normalize(&element.name)],
                )?,
                'G' => stamp_vccs(&mut a, &index, element)?,
                'E' => stamp_vcvs(&mut a, &index, element)?,
                'F' => stamp_cccs(&mut a, &index, element)?,
                'H' => stamp_ccvs(&mut a, &index, element)?,
                'K' => stamp_mutual_inductance(&mut k, &index, element, &inductances)?,
                'D' => {
                    let conductance = Expression::symbol(format!("{}_G", element.name));
                    stamp_admittance(&mut a, &index, element, conductance)?;
                    stamp_current_source(
                        &mut b,
                        &index,
                        element,
                        input_by_element[&normalize(&element.name)],
                    )?;
                }
                _ => self.unsupported(element, &mut warnings)?,
            }
        }

        let mut u = vec![Expression::zero(); order];
        for row in 0..order {
            for column in 0..inputs.len() {
                u[row] = u[row].clone() + b[(row, column)].clone() * input_values[column].clone();
            }
        }

        let mut parameter_defaults = BTreeMap::new();
        // `.param`s whose value this crate cannot read, keyed canonically: refused below if
        // anything in the system reads one (#125).
        let mut unreadable: BTreeMap<String, BuildError> = BTreeMap::new();
        for statement in statements {
            if let Statement::Param(param) | Statement::GlobalParam(param) = statement {
                for (name, raw_value) in &param.assignments {
                    let parsed = Expression::parse_scalar(raw_value);
                    if let Ok(value) = parsed {
                        // Keyed canonically, like every other name-keyed map this builder
                        // makes. `.param RLOAD=2k` read by a device written `rload` is
                        // supported behaviour, and the two sides can only meet if one of them
                        // decides the spelling; the alternative -- each lookup searching
                        // case-insensitively -- is what let the evaluator and the evaluation
                        // cache disagree about this symbol's name (#82, #88).
                        parameter_defaults.insert(normalize(name), value);
                    } else if crate::expression::is_non_finite_number(raw_value) {
                        // A hard error rather than the warning below, because the warning
                        // drops the default and every device written `{name}` then reads as an
                        // undeclared symbol -- reported much later, somewhere else, as a
                        // missing symbol. A non-finite default is the one case here that is
                        // certainly wrong rather than merely unsupported (#54).
                        return Err(BuildError::InvalidParam {
                            line: param.span.start,
                            name: name.clone(),
                            message: format!(
                                "value '{raw_value}' is not a finite number; a netlist value \
                                 must be finite"
                            ),
                        });
                    } else if let Err(message) = parsed {
                        // Not dropped silently (#125): a parameter nothing in the circuit reads
                        // -- one a deck shares with another simulator's directives, say -- is a
                        // warning, and one the circuit does read is a build error, below.
                        warnings.push(format!(
                            "parameter '{name}' is not used by the circuit and was not read: {message}"
                        ));
                        unreadable.insert(
                            normalize(name),
                            BuildError::InvalidParam {
                                line: param.span.start,
                                name: name.clone(),
                                message: format!("cannot be read: {message}"),
                            },
                        );
                    }
                }
            }
        }
        if !unreadable.is_empty() {
            let read = symbols_read_through_defaults(
                [&a, &k, &b]
                    .into_iter()
                    .flat_map(|matrix| matrix.iter())
                    .chain(&input_values),
                &parameter_defaults,
            );
            if let Some(error) = read.iter().find_map(|symbol| unreadable.remove(symbol)) {
                return Err(error);
            }
        }

        Ok(MnaSystem {
            a,
            k,
            b,
            u,
            unknowns: index.names,
            inputs,
            input_values,
            transient_sources,
            initial_conditions,
            parameter_defaults,
            warnings,
            identity: crate::system::SystemIdentity::new(),
            annotations,
        })
    }

    fn is_branch_device(&self, element: &ElementInstance) -> bool {
        self.switch_state(element).is_none()
            && matches!(element.device_letter, 'V' | 'L' | 'E' | 'H')
    }

    fn switch_state(&self, element: &ElementInstance) -> Option<SwitchState> {
        self.options
            .switch_states
            .get(&normalize(&element.name))
            .copied()
    }

    fn unsupported(
        &self,
        element: &ElementInstance,
        warnings: &mut Vec<String>,
    ) -> Result<(), BuildError> {
        let message = format!(
            "element '{}' (device {}) has no linear MNA stamp",
            element.name, element.device_letter
        );
        match self.options.unsupported_elements {
            UnsupportedElementPolicy::Error => Err(BuildError::UnsupportedElement(message)),
            UnsupportedElementPolicy::IgnoreWithWarning => {
                warnings.push(message);
                Ok(())
            }
        }
    }
}

#[derive(Debug, Default)]
struct UnknownIndex {
    names: Vec<String>,
    nodes: HashMap<String, usize>,
    branches: HashMap<String, usize>,
    nodes_finished: bool,
}

impl UnknownIndex {
    fn add_node(&mut self, name: &str) {
        if is_ground(name) {
            return;
        }
        let key = normalize(name);
        if !self.nodes.contains_key(&key) {
            let index = self.names.len();
            self.nodes.insert(key, index);
            self.names.push(format!("V({name})"));
        }
    }

    fn finish_nodes(&mut self) {
        self.nodes_finished = true;
    }

    fn add_branch(&mut self, name: &str) -> Result<(), BuildError> {
        debug_assert!(self.nodes_finished);
        let key = normalize(name);
        if self.branches.contains_key(&key) {
            return Err(BuildError::DuplicateElement(name.to_string()));
        }
        let index = self.names.len();
        self.branches.insert(key, index);
        self.names.push(format!("I({name})"));
        Ok(())
    }

    fn node(&self, name: &str) -> Option<usize> {
        if is_ground(name) {
            None
        } else {
            self.nodes.get(&normalize(name)).copied()
        }
    }

    fn branch(&self, name: &str) -> Result<usize, BuildError> {
        self.branches
            .get(&normalize(name))
            .copied()
            .ok_or_else(|| BuildError::UnknownControllingBranch(name.to_string()))
    }
}

fn stamp(
    matrix: &mut Matrix<Expression>,
    row: Option<usize>,
    col: Option<usize>,
    value: Expression,
) {
    if let (Some(row), Some(col)) = (row, col) {
        matrix[(row, col)] = matrix[(row, col)].clone() + value;
    }
}

fn stamp_input(matrix: &mut Matrix<Expression>, row: Option<usize>, col: usize, value: Expression) {
    if let Some(row) = row {
        matrix[(row, col)] = matrix[(row, col)].clone() + value;
    }
}

fn two_nodes(element: &ElementInstance) -> Result<(&str, &str), BuildError> {
    match element.nodes.as_slice() {
        [positive, negative, ..] => Ok((positive, negative)),
        _ => Err(BuildError::InvalidElement {
            name: element.name.clone(),
            message: "requires two terminals".into(),
        }),
    }
}

fn four_nodes(element: &ElementInstance) -> Result<(&str, &str, &str, &str), BuildError> {
    match element.nodes.as_slice() {
        [out_positive, out_negative, ctrl_positive, ctrl_negative] => {
            Ok((out_positive, out_negative, ctrl_positive, ctrl_negative))
        }
        _ => Err(BuildError::InvalidElement {
            name: element.name.clone(),
            message: "requires the classic four-node linear form".into(),
        }),
    }
}

fn stamp_admittance(
    matrix: &mut Matrix<Expression>,
    index: &UnknownIndex,
    element: &ElementInstance,
    admittance: Expression,
) -> Result<(), BuildError> {
    let (positive, negative) = two_nodes(element)?;
    let p = index.node(positive);
    let n = index.node(negative);
    stamp(matrix, p, p, admittance.clone());
    stamp(matrix, n, n, admittance.clone());
    stamp(matrix, p, n, -admittance.clone());
    stamp(matrix, n, p, -admittance);
    Ok(())
}

fn stamp_branch_incidence(
    matrix: &mut Matrix<Expression>,
    index: &UnknownIndex,
    element: &ElementInstance,
) -> Result<usize, BuildError> {
    let (positive, negative) = two_nodes(element)?;
    let branch = index.branch(&element.name)?;
    let p = index.node(positive);
    let n = index.node(negative);
    stamp(matrix, p, Some(branch), Expression::one());
    stamp(matrix, n, Some(branch), -Expression::one());
    stamp(matrix, Some(branch), p, Expression::one());
    stamp(matrix, Some(branch), n, -Expression::one());
    Ok(branch)
}

fn stamp_inductor(
    a: &mut Matrix<Expression>,
    k: &mut Matrix<Expression>,
    index: &UnknownIndex,
    element: &ElementInstance,
) -> Result<(), BuildError> {
    let branch = stamp_branch_incidence(a, index, element)?;
    stamp(k, Some(branch), Some(branch), -scalar_value(element)?);
    Ok(())
}

fn stamp_voltage_source(
    a: &mut Matrix<Expression>,
    b: &mut Matrix<Expression>,
    index: &UnknownIndex,
    element: &ElementInstance,
    input: usize,
) -> Result<(), BuildError> {
    let branch = stamp_branch_incidence(a, index, element)?;
    stamp_input(b, Some(branch), input, Expression::one());
    Ok(())
}

fn stamp_current_source(
    b: &mut Matrix<Expression>,
    index: &UnknownIndex,
    element: &ElementInstance,
    input: usize,
) -> Result<(), BuildError> {
    let (positive, negative) = two_nodes(element)?;
    stamp_input(b, index.node(positive), input, -Expression::one());
    stamp_input(b, index.node(negative), input, Expression::one());
    Ok(())
}

fn stamp_vccs(
    a: &mut Matrix<Expression>,
    index: &UnknownIndex,
    element: &ElementInstance,
) -> Result<(), BuildError> {
    let (op, on, cp, cn) = four_nodes(element)?;
    let gain = scalar_value(element)?;
    stamp(a, index.node(op), index.node(cp), gain.clone());
    stamp(a, index.node(op), index.node(cn), -gain.clone());
    stamp(a, index.node(on), index.node(cp), -gain.clone());
    stamp(a, index.node(on), index.node(cn), gain);
    Ok(())
}

fn stamp_vcvs(
    a: &mut Matrix<Expression>,
    index: &UnknownIndex,
    element: &ElementInstance,
) -> Result<(), BuildError> {
    let (_, _, cp, cn) = four_nodes(element)?;
    let branch = stamp_branch_incidence(a, index, element)?;
    let gain = scalar_value(element)?;
    stamp(a, Some(branch), index.node(cp), -gain.clone());
    stamp(a, Some(branch), index.node(cn), gain);
    Ok(())
}

fn stamp_cccs(
    a: &mut Matrix<Expression>,
    index: &UnknownIndex,
    element: &ElementInstance,
) -> Result<(), BuildError> {
    let (positive, negative) = two_nodes(element)?;
    let (control, gain) = control_and_gain(element)?;
    let control = index.branch(control)?;
    stamp(a, index.node(positive), Some(control), gain.clone());
    stamp(a, index.node(negative), Some(control), -gain);
    Ok(())
}

fn stamp_ccvs(
    a: &mut Matrix<Expression>,
    index: &UnknownIndex,
    element: &ElementInstance,
) -> Result<(), BuildError> {
    let branch = stamp_branch_incidence(a, index, element)?;
    let (control, gain) = control_and_gain(element)?;
    let control = index.branch(control)?;
    stamp(a, Some(branch), Some(control), -gain);
    Ok(())
}

fn stamp_mutual_inductance(
    k_matrix: &mut Matrix<Expression>,
    index: &UnknownIndex,
    element: &ElementInstance,
    inductances: &HashMap<String, Expression>,
) -> Result<(), BuildError> {
    if element.nodes.len() < 2 {
        return Err(BuildError::InvalidElement {
            name: element.name.clone(),
            message: "requires at least two inductor names".into(),
        });
    }
    let coefficient = scalar_value(element)?;
    for first in 0..element.nodes.len() {
        for second in first + 1..element.nodes.len() {
            let first_name = &element.nodes[first];
            let second_name = &element.nodes[second];
            let first_l = inductances
                .get(&normalize(first_name))
                .ok_or_else(|| BuildError::UnknownInductor(first_name.clone()))?;
            let second_l = inductances
                .get(&normalize(second_name))
                .ok_or_else(|| BuildError::UnknownInductor(second_name.clone()))?;
            let mutual = coefficient.clone() * (first_l.clone() * second_l.clone()).sqrt();
            let first_branch = index.branch(first_name)?;
            let second_branch = index.branch(second_name)?;
            stamp(
                k_matrix,
                Some(first_branch),
                Some(second_branch),
                -mutual.clone(),
            );
            stamp(k_matrix, Some(second_branch), Some(first_branch), -mutual);
        }
    }
    Ok(())
}

/// Device letters this crate has a linear stamp for, and therefore holds to a known parameter
/// grammar. Anything else is `UnsupportedElementPolicy`'s business (error, or skip with a
/// warning) and is deliberately *not* field-checked here: a `M`/`Q`/`J` card's own `L=1u W=10u`
/// is perfectly valid netlist text this crate simply has no model for, and rejecting its fields
/// would turn `IgnoreWithWarning` into a hard error.
fn is_stamped_letter(device_letter: char) -> bool {
    matches!(
        device_letter,
        'R' | 'C' | 'L' | 'K' | 'V' | 'I' | 'E' | 'F' | 'G' | 'H' | 'D'
    )
}

/// The trailing `key=value` fields this crate understands on a device card it stamps, keyed by
/// device letter and compared case-insensitively.
///
/// `general-spice-core` deliberately hands every token after the node list over uninterpreted,
/// in [`ElementInstance::raw_params`]; deciding what they mean is this crate's job. Any key not
/// listed here is rejected rather than dropped, because dropping it is not a harmless no-op —
/// a silently ignored `tc1=`/`temp=`/`m=`, or a misspelled `ic=`, produces a plausible-looking
/// waveform for a *different* circuit than the one the author wrote, with nothing on screen to
/// say so.
fn accepted_fields(device_letter: char) -> &'static [&'static str] {
    match device_letter {
        // See `MnaSystem::initial_conditions` for what `ic=` means on each, sign included.
        'C' | 'L' => &["ic"],
        _ => &[],
    }
}

/// What a stamped device letter's *positional* (non-`key=value`) parameter list may contain.
///
/// `general-spice-core` hands every token after the node list over uninterpreted, so a
/// positional token this crate does not read is dropped exactly as silently as an unknown
/// field was before — `V1 1 0 10 wibble` and `V1 1 0 SNI(0 1 1k)` both used to simulate a
/// plain 10 V / 0 V source and say nothing. These are the shapes each letter actually permits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum PositionalGrammar {
    /// Exactly one token, the element's own value. `R`/`C`/`L` (resistance, capacitance,
    /// inductance), `K` (coupling coefficient — `general-spice-core` puts every earlier token
    /// in `nodes` as an inductor name), and `E`/`G` in the classic four-node form, whose single
    /// parameter is the gain.
    OneValue,
    /// Exactly two tokens: a controlling source's name, then a gain — `F`/`H`. The name itself
    /// is checked later, by `UnknownControllingBranch`.
    ControlAndGain,
    /// An independent source's clause list — `V`/`I`. See [`validate_source_positional`].
    SourceClauses,
    /// A diode's model name, optional area factor and optional `OFF` — `D`. See
    /// [`validate_diode_positional`], including what about it is deliberately not checked.
    DiodeModel,
    /// Positional tokens this crate deliberately does not check, while still checking the
    /// card's `key=value` fields. Used for a switch-assigned element, whose parameters are
    /// replaced wholesale by the on/off resistance.
    Unchecked,
}

/// The positional grammar to hold `element` to, or `None` to skip validating the card entirely.
///
/// `None` is only ever returned for the two-node behavioral form of `E`/`G`
/// (`E1 out 0 VALUE={...}` / `TABLE` / `POLY`), which this crate does not stamp at all: its
/// tokens are neither a gain nor `key=value` fields, and `four_nodes` already rejects the card
/// with a message that says exactly what is missing ("requires the classic four-node linear
/// form"). Field-checking it first would replace that with a misleading `unknown field 'value'`.
fn positional_grammar(element: &ElementInstance) -> Option<PositionalGrammar> {
    match element.device_letter {
        'R' | 'C' | 'L' | 'K' => Some(PositionalGrammar::OneValue),
        'E' | 'G' if element.nodes.len() == 4 => Some(PositionalGrammar::OneValue),
        'E' | 'G' => None,
        'F' | 'H' => Some(PositionalGrammar::ControlAndGain),
        'V' | 'I' => Some(PositionalGrammar::SourceClauses),
        'D' => Some(PositionalGrammar::DiodeModel),
        _ => Some(PositionalGrammar::Unchecked),
    }
}

/// Splits a raw trailing token into `(key, value)` if it has the `key=value` shape, with the key
/// lowercased for the case-insensitive comparison every SPICE dialect expects. A token with no
/// `=`, or with an empty key (`=5`), is positional, not a field.
fn as_field(token: &str) -> Option<(String, &str)> {
    let (key, value) = token.split_once('=')?;
    let key = key.trim();
    if key.is_empty() {
        return None;
    }
    Some((key.to_ascii_lowercase(), value))
}

/// Rejects a trailing token this crate would otherwise silently discard.
///
/// Mirrors the block (`kind=...`) parser's own diagnostics in
/// [`crate::system_builder`] — same `line N: device '<name>' ...` shape — so a device card and a
/// block line report a bad field the same way.
///
/// Two passes, because they fail for different reasons: every `key=value` token is checked
/// against [`accepted_fields`], and whatever is left over — the positional tokens, in order —
/// is checked against the letter's own [`PositionalGrammar`].
fn validate_trailing_fields(
    element: &ElementInstance,
    grammar: PositionalGrammar,
    annotation_fields: &BTreeSet<String>,
) -> Result<(), BuildError> {
    let letter = element.device_letter;
    let accepted = accepted_fields(letter);
    let mut positional: Vec<&str> = Vec::new();

    for token in &element.raw_params {
        let Some((key, _)) = as_field(token) else {
            positional.push(token.as_str());
            continue;
        };
        if accepted.iter().any(|allowed| *allowed == key) {
            continue;
        }
        // A field the caller registered through `BuildOptions::annotate`. Accepted on any
        // device letter and collected into `MnaSystem::annotations`; this crate never reads
        // its value. Checked after `accepted` so a stamped field can never be shadowed by a
        // registration — `ic` on a capacitor stays an initial condition.
        if annotation_fields.contains(&key) {
            continue;
        }
        return Err(BuildError::InvalidElementField {
            line: element.span.start,
            name: element.name.clone(),
            message: match accepted {
                [] => {
                    format!("unknown field '{key}' (device {letter} accepts no key=value fields)")
                }
                _ => format!(
                    "unknown field '{key}' (device {letter} accepts only: {})",
                    accepted.join(", ")
                ),
            },
        });
    }

    match grammar {
        PositionalGrammar::OneValue if positional.len() > 1 => Err(field_error(
            element,
            format!(
                "unexpected extra parameter '{}' (device {letter} takes exactly one value{})",
                positional[1],
                accepted_suffix(accepted)
            ),
        )),
        PositionalGrammar::ControlAndGain if positional.len() > 2 => Err(field_error(
            element,
            format!(
                "unexpected extra parameter '{}' (device {letter} takes exactly two values, a \
                 controlling source name and a gain)",
                positional[2]
            ),
        )),
        PositionalGrammar::SourceClauses => validate_source_positional(element, &positional),
        PositionalGrammar::DiodeModel => validate_diode_positional(element, &positional),
        _ => Ok(()),
    }
}

/// Every symbol `expressions` read, canonically spelled, followed through `defaults`: a
/// symbol naming a `.param` counts the symbols its default reads too.
fn symbols_read_through_defaults<'e>(
    expressions: impl Iterator<Item = &'e Expression>,
    defaults: &BTreeMap<String, Expression>,
) -> BTreeSet<String> {
    let mut pending: Vec<String> = Vec::new();
    for expression in expressions {
        pending.extend(expression.symbols());
    }
    let mut seen = BTreeSet::new();
    while let Some(symbol) = pending.pop() {
        let symbol = normalize(&symbol);
        if let Some(default) = defaults.get(&symbol) {
            if !seen.contains(&symbol) {
                pending.extend(default.symbols());
            }
        }
        seen.insert(symbol);
    }
    seen
}

/// A positional-token diagnostic on `element`, in the same shape as the field diagnostics above.
fn field_error(element: &ElementInstance, message: String) -> BuildError {
    BuildError::InvalidElementField {
        line: element.span.start,
        name: element.name.clone(),
        message,
    }
}

/// Whether `token` is a value this crate can read — a SPICE number with or without a suffix, a
/// symbol resolved later from `.param`, or a braced expression. Not a judgement about physical
/// units, only about shape.
fn is_value_token(token: &str) -> bool {
    Expression::parse_scalar(token).is_ok() || crate::expression::is_non_finite_number(token)
}

/// Validates the positional parameters of an independent source card (`V`/`I`).
///
/// The grammar is a sequence of clauses, in any order, each of which this crate either reads or
/// knowingly ignores:
///
/// - a bare value as the very first token — the implicit DC value (`V1 1 0 10`);
/// - `DC <value>` — the explicit spelling of the same thing;
/// - `AC <magnitude> [<phase>]` — read by no analysis this crate implements yet, but valid, and
///   so accepted rather than rejected;
/// - one call to one of [`TransientFunction::FUNCTION_NAMES`], whose arguments must actually
///   parse as that function's parameter list.
///
/// Anything else is a typo. A second bare value (`V1 1 0 10 20`), a trailing word
/// (`V1 1 0 10 wibble`), a misspelled function (`SNI(0 1 1k)`), a `DC` with nothing after it,
/// and an unterminated argument list are all rejected here instead of being dropped.
///
/// Deliberately not checked: a symbol where an `AC` magnitude or phase belongs. `AC {gain}` is
/// a legitimate parameterized magnitude, and nothing in the token itself distinguishes it from
/// a misspelling, so at most two value-shaped tokens are consumed after `AC` and a third one
/// falls through to the "unexpected extra value" arm.
fn validate_source_positional(
    element: &ElementInstance,
    positional: &[&str],
) -> Result<(), BuildError> {
    let letter = element.device_letter;
    let mut index = 0usize;
    let mut seen_dc = false;
    let mut seen_ac = false;
    let mut seen_function = false;

    while index < positional.len() {
        let token = positional[index];
        if token.eq_ignore_ascii_case("dc") {
            if seen_dc {
                return Err(field_error(
                    element,
                    format!("device {letter} declares a DC value more than once"),
                ));
            }
            seen_dc = true;
            match positional.get(index + 1) {
                Some(value) if is_value_token(value) => index += 2,
                Some(value) => {
                    return Err(field_error(
                        element,
                        format!("'dc' is followed by '{value}', which is not a value"),
                    ))
                }
                None => {
                    return Err(field_error(
                        element,
                        "'dc' is not followed by a value".to_string(),
                    ))
                }
            }
        } else if token.eq_ignore_ascii_case("ac") {
            if seen_ac {
                return Err(field_error(
                    element,
                    format!("device {letter} declares an AC specification more than once"),
                ));
            }
            seen_ac = true;
            let mut consumed = 0usize;
            while consumed < 2 {
                match positional.get(index + 1 + consumed) {
                    Some(next)
                        if !next.eq_ignore_ascii_case("dc")
                            && !next.eq_ignore_ascii_case("ac")
                            && !next.contains('(')
                            && is_value_token(next) =>
                    {
                        consumed += 1
                    }
                    _ => break,
                }
            }
            if consumed == 0 {
                return Err(field_error(
                    element,
                    "'ac' is not followed by a magnitude".to_string(),
                ));
            }
            index += 1 + consumed;
        } else if let Some(paren) = token.find('(') {
            let name = &token[..paren];
            if !TransientFunction::is_function_name(name) {
                return Err(field_error(
                    element,
                    format!(
                        "unknown source function '{name}' (device {letter} accepts {})",
                        TransientFunction::FUNCTION_NAMES.join("/")
                    ),
                ));
            }
            if seen_function {
                return Err(field_error(
                    element,
                    format!("device {letter} declares more than one transient function"),
                ));
            }
            seen_function = true;
            let Some(end) = positional[index..]
                .iter()
                .position(|token| token.contains(')'))
                .map(|offset| offset + index)
            else {
                return Err(field_error(
                    element,
                    format!("'{name}(' is never closed by a ')'"),
                ));
            };
            let call: Vec<String> = positional[index..=end]
                .iter()
                .map(|token| (*token).to_string())
                .collect();
            if TransientFunction::parse(&call).is_none() {
                return Err(field_error(
                    element,
                    format!("'{}' is not a valid {name} parameter list", call.join(" ")),
                ));
            }
            index = end + 1;
        } else if index == 0 && is_value_token(token) {
            // The implicit DC value, which SPICE allows only in first position.
            seen_dc = true;
            index += 1;
        } else {
            return Err(field_error(
                element,
                format!(
                    "unexpected extra parameter '{token}' (device {letter} takes a DC value, an \
                     'ac' specification, and/or one of {}{})",
                    TransientFunction::FUNCTION_NAMES.join("/"),
                    accepted_suffix(accepted_fields(letter))
                ),
            ));
        }
    }
    Ok(())
}

/// Validates the positional parameters of a diode card (`D`).
///
/// SPICE's grammar here is a model name, an optional area factor and an optional `OFF` hint, so
/// at most one non-`OFF` token beyond the model name is permitted, it has to be value-shaped,
/// and `OFF` may not be repeated.
///
/// **The model name itself is deliberately not checked, and cannot be.** This crate does not
/// stamp a diode from a device model at all — a `D` card becomes a symbolic conductance
/// `{name}_G` plus a Norton current `{name}_Ioff` that the caller resolves per timestep (see
/// the `'D'` arm of `build_statements`), so there is no model parameter set here to check a
/// name against. Even a crate that did have one could not decide the question from the netlist
/// alone: the `.model` card may live behind an `.include` this crate never resolves, so an
/// unrecognized name means "not found here", not "misspelled". A misspelled diode model name
/// is therefore a known, documented limit of this validation, recorded in the README.
fn validate_diode_positional(
    element: &ElementInstance,
    positional: &[&str],
) -> Result<(), BuildError> {
    let mut off = 0usize;
    let mut values: Vec<&str> = Vec::new();
    for token in positional {
        if token.eq_ignore_ascii_case("off") {
            off += 1;
        } else {
            values.push(token);
        }
    }
    if off > 1 {
        return Err(field_error(
            element,
            "'off' is given more than once".to_string(),
        ));
    }
    if let Some(area) = values.get(1) {
        if !is_value_token(area) {
            return Err(field_error(
                element,
                format!("'{area}' is not a value (device D's second parameter is its area factor)"),
            ));
        }
    }
    if let Some(extra) = values.get(2) {
        return Err(field_error(
            element,
            format!(
                "unexpected extra parameter '{extra}' (device D takes a model name, an optional \
                 area factor and an optional 'off')"
            ),
        ));
    }
    Ok(())
}

/// The ", plus ..." tail of the extra-positional message, so a resistor (no fields at all) does
/// not advertise an empty list.
fn accepted_suffix(accepted: &'static [&'static str]) -> String {
    match accepted {
        [] => String::new(),
        _ => format!(", plus optional {}", accepted.join("/")),
    }
}

/// The raw text of a device card's `ic=` field, if it declares one. Already validated as an
/// accepted key by [`validate_trailing_fields`], so reaching this on anything but `C`/`L` is a
/// bug, not bad input.
/// Resolves one `.IC` assignment into the [`InitialCondition`] an `ic=` field would have
/// produced, against the finished unknown index.
///
/// Accepted targets, case-insensitively: `V(<node>)`, the node's voltage above ground (a
/// [`InitialCondition::CapacitorVoltage`] with a ground second terminal); `V(<n1>,<n2>)`, the
/// difference `V(n1) - V(n2)` (both terminals as written); `I(<inductor>)`, the current through
/// that inductor from its first node to its second, the same sign as `ic=` on the card itself.
/// `I(...)` of anything but an inductor (a voltage source has a branch current too, but no state
/// to start) is rejected: an initial *state* is what `.IC` declares.
///
/// Every value flows into `MnaSystem::initial_state` exactly like an `ic=`, so a `.IC V(b)=5`
/// next to `C1 b 0 1e-6 ic=4` is reported by the same `ConflictingConditions` check as two
/// disagreeing `ic=` capacitors, not resolved in favour of whichever came last.
///
/// Targets arrive here already flat: a `.IC` written inside a `.subckt` body has had its node
/// and element names resolved by `hierarchy::flatten` (port -> caller's node, internal name ->
/// `X1.`-prefixed, ground unchanged) before `build_statements` runs, so the unknown index is
/// the only namespace this function ever looks names up in.
fn dot_ic_condition(
    target: &str,
    raw_value: &str,
    line: usize,
    elements: &[&ElementInstance],
    index: &UnknownIndex,
) -> Result<InitialCondition, BuildError> {
    let error = |message: String| BuildError::InvalidInitialConditionDirective {
        line,
        target: target.to_string(),
        message,
    };
    let target_trimmed = target.trim();
    let Some((kind, inner)) = target_trimmed
        .strip_suffix(')')
        .and_then(|without_close| without_close.split_once('('))
    else {
        return Err(error(
            "is not of the form V(<node>), V(<node>,<node>) or I(<inductor>)".into(),
        ));
    };
    let value = Expression::parse_scalar(raw_value)
        .map_err(|message| error(format!("value '{raw_value}' is not a value: {message}")))?;
    let element_label = format!(".IC {target_trimmed}");

    let node_index = |name: &str| -> Result<Option<usize>, BuildError> {
        let name = name.trim();
        if is_ground(name) {
            return Ok(None);
        }
        index
            .node(name)
            .map(Some)
            .ok_or_else(|| error(format!("names node '{name}', which no element connects to")))
    };

    match kind.trim().to_ascii_uppercase().as_str() {
        "V" => {
            let (positive, negative) = match inner.split_once(',') {
                Some((first, second)) => (node_index(first)?, node_index(second)?),
                None => (node_index(inner)?, None),
            };
            if positive.is_none() && negative.is_none() {
                return Err(error(
                    "assigns a voltage to ground, which is the reference and is always 0".into(),
                ));
            }
            Ok(InitialCondition::CapacitorVoltage {
                element: element_label,
                positive,
                negative,
                value,
            })
        }
        "I" => {
            let name = inner.trim();
            let Some(element) = elements
                .iter()
                .find(|element| element.name.eq_ignore_ascii_case(name))
            else {
                return Err(error(format!(
                    "names element '{name}', which this netlist does not declare"
                )));
            };
            if element.device_letter != 'L' {
                return Err(error(format!(
                    "names '{name}', which is not an inductor -- I(...) declares an inductor's \
                     initial current; a node voltage is V(<node>)"
                )));
            }
            Ok(InitialCondition::InductorCurrent {
                element: element_label,
                branch: index.branch(name).map_err(|_| {
                    error(format!(
                        "names '{name}', which has no branch current in this system (a \
                         switch-assigned element is stamped as a plain resistance)"
                    ))
                })?,
                value,
            })
        }
        other => Err(error(format!(
            "'{other}(...)' is not a state -- only V(<node>), V(<node>,<node>) and I(<inductor>) \
             can be assigned"
        ))),
    }
}

fn initial_condition_field(element: &ElementInstance) -> Option<&str> {
    element
        .raw_params
        .iter()
        .find_map(|token| match as_field(token) {
            Some((key, value)) if key == "ic" => Some(value),
            _ => None,
        })
}

fn scalar_value(element: &ElementInstance) -> Result<Expression, BuildError> {
    let raw = element
        .raw_params
        .first()
        .ok_or_else(|| BuildError::InvalidElement {
            name: element.name.clone(),
            message: "has no scalar value".into(),
        })?;
    Expression::parse_scalar(raw).map_err(|message| BuildError::InvalidElement {
        name: element.name.clone(),
        message,
    })
}

/// The DC value an independent source card declares, for a card
/// [`TransientFunction::parse_params`] found no waveform in.
///
/// Only the DC clause is read: an explicit `DC <value>`, or a bare leading value, which SPICE
/// allows as the implicit spelling of the same thing. A card that declares neither -- one
/// carrying only an `AC` specification, say -- has a DC value of zero, SPICE's own default,
/// rather than whatever `AC` happens to tokenize into. (It used to be read as `params.first()`
/// unconditionally, which turned `V1 1 0 AC 1` into a source whose value was a symbol named
/// `AC`.) `key=value` tokens are skipped: they are fields, already validated, never the value.
fn source_value(element: &ElementInstance) -> Result<Expression, BuildError> {
    let params: Vec<&str> = element
        .raw_params
        .iter()
        .filter(|token| as_field(token).is_none())
        .map(|token| token.as_str())
        .collect();
    let raw = match params
        .iter()
        .position(|token| token.eq_ignore_ascii_case("dc"))
        .and_then(|index| params.get(index + 1))
    {
        Some(value) => *value,
        None => match params.first() {
            Some(first) if !first.eq_ignore_ascii_case("ac") && !first.contains('(') => *first,
            Some(_) => return Ok(Expression::zero()),
            None => {
                return Err(BuildError::InvalidElement {
                    name: element.name.clone(),
                    message: "has no source value".into(),
                })
            }
        },
    };
    Expression::parse_scalar(raw).map_err(|message| BuildError::InvalidElement {
        name: element.name.clone(),
        message,
    })
}

fn control_and_gain(element: &ElementInstance) -> Result<(&str, Expression), BuildError> {
    match element.raw_params.as_slice() {
        [control, gain, ..] => Expression::parse_scalar(gain)
            .map(|gain| (control.as_str(), gain))
            .map_err(|message| BuildError::InvalidElement {
                name: element.name.clone(),
                message,
            }),
        _ => Err(BuildError::InvalidElement {
            name: element.name.clone(),
            message: "requires a controlling source and gain".into(),
        }),
    }
}

fn normalize(value: &str) -> String {
    crate::expression::normalize_symbol(value)
}

fn is_ground(value: &str) -> bool {
    value == "0" || value.eq_ignore_ascii_case("gnd")
}

/// Error returned while parsing or stamping a netlist.
#[derive(Debug, Clone, PartialEq)]
pub enum BuildError {
    /// `general-spice-core` rejected a statement.
    Parse {
        /// Parser message.
        message: String,
        /// First physical line.
        line_start: usize,
        /// Exclusive final physical line.
        line_end: usize,
    },
    /// A device does not have a linear stamp.
    UnsupportedElement(String),
    /// An element was syntactically parsed but cannot be stamped.
    InvalidElement {
        /// Element name.
        name: String,
        /// Explanation.
        message: String,
    },
    /// A device card carries a trailing parameter this crate does not recognize. Reported
    /// rather than silently discarded — see `validate_trailing_fields` in `src/builder.rs`.
    InvalidElementField {
        /// 1-based physical line the device card was parsed from.
        line: usize,
        /// Element name.
        name: String,
        /// Explanation, already phrased to follow `device '<name>' `.
        message: String,
    },
    /// A `.param`/`.global_param` assignment this crate cannot start from. Only used where
    /// the value is certainly wrong rather than merely beyond this crate's expression
    /// support: a value that is not finite (see `parse_spice_number` in `src/expression.rs`),
    /// which would otherwise reach the matrix through every device that names the parameter.
    InvalidParam {
        /// 1-based physical line of the `.param` statement.
        line: usize,
        /// The parameter's name.
        name: String,
        /// Explanation, already phrased to follow `parameter '<name>' `.
        message: String,
    },
    /// Two branch devices have the same case-insensitive name.
    DuplicateElement(String),
    /// A current-controlled source refers to a device without a branch current.
    UnknownControllingBranch(String),
    /// A mutual-inductance element refers to an unknown inductor.
    UnknownInductor(String),
    /// A `.IC` line assigns something this crate cannot start from: a target that is not
    /// `V(<node>)`, `V(<node>,<node>)` or `I(<inductor>)`, a node or element the netlist does
    /// not have, ground, or a value that does not parse. Reported rather than dropped, for the
    /// same reason as [`InvalidElementField`](Self::InvalidElementField) — see
    /// `dot_ic_condition` in `src/builder.rs`.
    InvalidInitialConditionDirective {
        /// 1-based physical line of the `.IC` statement.
        line: usize,
        /// The assignment's left-hand side as written.
        target: String,
        /// Explanation, already phrased to follow `.IC '<target>' `.
        message: String,
    },
}

impl fmt::Display for BuildError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Parse {
                message,
                line_start,
                line_end,
            } => write!(
                f,
                "parse error at lines {line_start}..{line_end}: {message}"
            ),
            Self::UnsupportedElement(message) => f.write_str(message),
            Self::InvalidElement { name, message } => {
                write!(f, "cannot stamp element '{name}': {message}")
            }
            Self::InvalidElementField {
                line,
                name,
                message,
            } => write!(f, "line {line}: device '{name}' {message}"),
            Self::InvalidParam {
                line,
                name,
                message,
            } => write!(f, "line {line}: parameter '{name}' {message}"),
            Self::DuplicateElement(name) => {
                write!(f, "duplicate case-insensitive element name '{name}'")
            }
            Self::UnknownControllingBranch(name) => {
                write!(f, "unknown controlling branch '{name}'")
            }
            Self::UnknownInductor(name) => write!(f, "unknown coupled inductor '{name}'"),
            Self::InvalidInitialConditionDirective {
                line,
                target,
                message,
            } => write!(f, "line {line}: .IC '{target}' {message}"),
        }
    }
}

impl std::error::Error for BuildError {}
