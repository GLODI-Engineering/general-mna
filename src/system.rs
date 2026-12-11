use std::collections::BTreeMap;

use crate::{Expression, Matrix, TransientFunction};

/// One `ic=` (or `.IC`) initial condition, already resolved against this system's own unknown
/// ordering.
///
/// **Sign conventions, stated once, explicitly** — these are the half that gets misremembered:
///
/// - A capacitor's `ic` is the voltage of its **first** node minus its **second**:
///   `C1 b 0 1e-6 ic=5` means `V(b) - V(0) = 5 V` at `t = 0`.
/// - An inductor's `ic` is the current flowing **from its first node to its second node,
///   through the inductor**: `L1 a b 5e-6 ic=12` means 12 A enter the inductor at `a` and
///   leave it at `b` at `t = 0`. This is exactly the sign of the system's own `I(L1)` unknown,
///   because `stamp_branch_incidence` puts `+1` in the first node's KCL row — so a positive
///   branch current leaves that node and enters the element. Writing `L1 b a 5e-6 ic=12`
///   instead declares the opposite physical current.
#[derive(Debug, Clone, PartialEq)]
pub enum InitialCondition {
    /// `ic=` on a `C` card: the voltage across the capacitor at `t = 0`.
    CapacitorVoltage {
        /// The capacitor's element name, for diagnostics.
        element: String,
        /// Index into `unknowns` of the first node's voltage, `None` when it is ground.
        positive: Option<usize>,
        /// Index into `unknowns` of the second node's voltage, `None` when it is ground.
        negative: Option<usize>,
        /// The declared value, in volts.
        value: Expression,
    },
    /// `ic=` on an `L` card: the current through the inductor at `t = 0`.
    InductorCurrent {
        /// The inductor's element name, for diagnostics.
        element: String,
        /// Index into `unknowns` of this inductor's own branch-current unknown.
        branch: usize,
        /// The declared value, in amperes, first node -> second node.
        value: Expression,
    },
}

impl InitialCondition {
    /// The element the condition was declared on.
    pub fn element(&self) -> &str {
        match self {
            Self::CapacitorVoltage { element, .. } | Self::InductorCurrent { element, .. } => {
                element
            }
        }
    }

    /// The declared value, still symbolic.
    pub fn value(&self) -> &Expression {
        match self {
            Self::CapacitorVoltage { value, .. } | Self::InductorCurrent { value, .. } => value,
        }
    }
}

/// A symbolic MNA descriptor system.
///
/// # Why the fields are private
///
/// Until #118 every field was public. An [`EvaluationCache`](crate::EvaluationCache) then had no
/// cheap way to know which system it was handed: an address is reused once a system is dropped,
/// and an edit made in place moves no address at all. It had to compare the matrices' content
/// on every call, which on an order-12 deck cost a quarter to a third of the call. Behind accessors, every
/// system gets an identity no other system ever has (a [`Clone`] gets a fresh one), and every
/// `_mut` accessor counts an edit, so the cache can tell "the system I was filled from, unedited"
/// with two integer comparisons.
///
/// Read a field with its accessor (`system.a()`), change one with its `_mut` accessor
/// (`system.a_mut()`). The edit counter moves when the `_mut` accessor is *called*, before the
/// borrow it returns is used, so every edit made through that borrow is seen by the next cached
/// evaluation.
#[derive(Debug, Clone, PartialEq)]
pub struct MnaSystem {
    /// See [`MnaSystem::a`].
    pub(crate) a: Matrix<Expression>,
    /// See [`MnaSystem::k`].
    pub(crate) k: Matrix<Expression>,
    /// See [`MnaSystem::b`].
    pub(crate) b: Matrix<Expression>,
    /// See [`MnaSystem::u`].
    pub(crate) u: Vec<Expression>,
    /// See [`MnaSystem::unknowns`].
    pub(crate) unknowns: Vec<String>,
    /// See [`MnaSystem::inputs`].
    pub(crate) inputs: Vec<String>,
    /// See [`MnaSystem::input_values`].
    pub(crate) input_values: Vec<Expression>,
    /// See [`MnaSystem::transient_sources`].
    pub(crate) transient_sources: BTreeMap<String, TransientFunction>,
    /// See [`MnaSystem::initial_conditions`].
    pub(crate) initial_conditions: Vec<InitialCondition>,
    /// See [`MnaSystem::parameter_defaults`].
    pub(crate) parameter_defaults: BTreeMap<String, Expression>,
    /// See [`MnaSystem::warnings`].
    pub(crate) warnings: Vec<String>,
    /// See [`MnaSystem::annotations`].
    pub(crate) annotations: Vec<DeviceAnnotation>,
    /// Which system this is, and how many times it has been edited: see [`SystemIdentity`].
    pub(crate) identity: SystemIdentity,
}

/// A per-system id no other system ever carries, plus an edit counter (#118).
///
/// Not part of what a system *is*: two systems with the same equations are equal whatever
/// their identities ([`PartialEq`] here always answers `true`), and a clone is the same
/// equations under a new id ([`Clone`] here allocates a fresh one). It answers only the
/// question an [`EvaluationCache`](crate::EvaluationCache) asks -- "is this the system I was
/// filled from, and has it been edited since" -- which equality cannot answer cheaply.
#[derive(Debug)]
pub(crate) struct SystemIdentity {
    /// Taken from a process-wide counter, so never reused while the process lives -- unlike an
    /// address, which the next system can land at once this one is dropped.
    pub(crate) id: u64,
    /// Bumped by every `_mut` accessor of [`MnaSystem`].
    pub(crate) generation: u64,
}

impl SystemIdentity {
    /// A fresh identity: an id no system has had before, and no edits.
    pub(crate) fn new() -> Self {
        use std::sync::atomic::{AtomicU64, Ordering};
        static NEXT: AtomicU64 = AtomicU64::new(1);
        Self {
            // `Relaxed` is enough: uniqueness needs only the atomicity of the increment, not an
            // ordering with any other memory. A `u64` counted once per system does not wrap.
            id: NEXT.fetch_add(1, Ordering::Relaxed),
            generation: 0,
        }
    }
}

impl Clone for SystemIdentity {
    /// A clone is another system, and can be edited apart from the original: a cache filled
    /// from one must not answer for the other.
    fn clone(&self) -> Self {
        Self::new()
    }
}

impl PartialEq for SystemIdentity {
    fn eq(&self, _: &Self) -> bool {
        true
    }
}

/// A read accessor and a `_mut` accessor per field; the `_mut` one counts the edit.
macro_rules! accessors {
    ($($(#[$doc:meta])* $name:ident, $name_mut:ident: $ty:ty => $get:ty;)*) => {
        impl MnaSystem {
            $(
                $(#[$doc])*
                pub fn $name(&self) -> &$get {
                    &self.$name
                }

                #[doc = concat!("[`", stringify!($name), "`](Self::", stringify!($name), "), for editing.")]
                ///
                /// Counts as an edit whether or not the borrow is written through: an
                /// [`EvaluationCache`](crate::EvaluationCache) filled from this system refills on
                /// its next call.
                pub fn $name_mut(&mut self) -> &mut $ty {
                    self.identity.generation += 1;
                    &mut self.$name
                }
            )*
        }
    };
}

accessors! {
    /// Memoryless matrix in `A*x + K*dot(x) = B*u`.
    a, a_mut: Matrix<Expression> => Matrix<Expression>;
    /// Storage matrix in `A*x + K*dot(x) = B*u`.
    k, k_mut: Matrix<Expression> => Matrix<Expression>;
    /// Independent-source incidence matrix.
    b, b_mut: Matrix<Expression> => Matrix<Expression>;
    /// Expanded right-hand-side vector using the source values from the netlist.
    u, u_mut: Vec<Expression> => [Expression];
    /// MNA unknown names in matrix order.
    unknowns, unknowns_mut: Vec<String> => [String];
    /// Independent source names in `B` column order.
    inputs, inputs_mut: Vec<String> => [String];
    /// Source values in `inputs` order.
    input_values, input_values_mut: Vec<Expression> => [Expression];
    /// Every `V`/`I` source declared with a `SIN`/`PULSE`/`EXP`/`PWL`/`SFFM` transient
    /// function, keyed by source name — such a source's own `input_values` entry is
    /// `Expression::symbol(name)` (not a baked literal), so the caller must supply
    /// `values.insert(name, transient_sources[name].value_at(t))` before every
    /// [`MnaSystem::evaluate`] call, exactly the way a PWL diode's `{name}_Ioff` symbol
    /// already has to be supplied per step — see `transient_source`'s own module doc comment.
    /// A value not supplied is an error naming it, not a 0 V source (#135);
    /// [`MnaSystem::evaluate_structure`] is the evaluation for a caller that wants only the
    /// matrices. Empty for a netlist with no such sources (every existing caller is unaffected).
    transient_sources, transient_sources_mut: BTreeMap<String, TransientFunction> => BTreeMap<String, TransientFunction>;
    /// Every `ic=` initial condition declared on a storage element, in netlist order, followed
    /// by every `.IC V(node)=` / `.IC V(n1,n2)=` / `.IC I(inductor)=` assignment, in netlist
    /// order (a `.IC` node voltage is a [`InitialCondition::CapacitorVoltage`] whose second
    /// terminal is ground, labelled `.IC V(node)`). Empty for a netlist that declares none,
    /// which is every netlist that predates the feature.
    ///
    /// These are *not* folded into `a`/`k`/`b`/`u` — the descriptor system is the circuit's
    /// equations, and an initial condition is a statement about `x` at one instant, not about
    /// the equations. Turn them into a consistent starting `x` with
    /// [`MnaSystem::initial_state`], which is what a transient run actually needs.
    initial_conditions, initial_conditions_mut: Vec<InitialCondition> => [InitialCondition];
    /// Defaults collected from `.param` statements.
    parameter_defaults, parameter_defaults_mut: BTreeMap<String, Expression> => BTreeMap<String, Expression>;
    /// Non-fatal build messages, primarily for deliberately ignored elements.
    warnings, warnings_mut: Vec<String> => [String];
    /// Every `key=value` field on a device card whose name the caller registered through
    /// [`BuildOptions::annotate`](crate::BuildOptions::annotate), in netlist order.
    ///
    /// Like [`Self::initial_conditions`] these are *not* folded into `a`/`k`/`b`/`u`, and for
    /// a stronger reason: an initial condition at least constrains `x`, whereas an annotation
    /// says nothing about the circuit at all. It is a statement about the component — a
    /// current rating, a part number, what to do when a limit is exceeded — carried from the
    /// netlist to whoever asked for it.
    ///
    /// This crate does not interpret a single one of them. Values stay as written, because a
    /// rating may be a number, an enum or a name, and parsing it belongs to the caller that
    /// registered the field. Empty for a netlist that declares none, which is every netlist
    /// built by a caller that registered nothing.
    annotations, annotations_mut: Vec<DeviceAnnotation> => [DeviceAnnotation];
}

/// One registered `key=value` field read off a device card and carried through unexamined.
///
/// See [`MnaSystem::annotations`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DeviceAnnotation {
    /// The annotated element's name, as the netlist spells it (dotted-path-resolved when the
    /// card came from inside a `.subckt`, like every other name this crate reports).
    pub element: String,
    /// Its SPICE device letter, so a consumer can tell an inductor's rating from a switch's
    /// without re-parsing the deck.
    pub device_letter: char,
    /// The field name, lowercased — fields are case-insensitive in every SPICE dialect.
    pub key: String,
    /// The value exactly as written, including its suffix: `60`, `36u`, `console`.
    pub value: String,
    /// Line the card starts on, for a diagnostic that points at the netlist.
    pub line: usize,
}

impl MnaSystem {
    /// The system's identity and edit count, as an [`EvaluationCache`](crate::EvaluationCache)
    /// compares them.
    pub(crate) fn identity(&self) -> (u64, u64) {
        (self.identity.id, self.identity.generation)
    }

    /// Number of MNA unknowns.
    pub fn order(&self) -> usize {
        self.unknowns.len()
    }

    /// Converts the system into strings suitable for a thin Python or WASM DTO.
    pub fn to_string_system(&self) -> StringMnaSystem {
        StringMnaSystem {
            rows: self.order(),
            inputs_count: self.inputs.len(),
            a: self.a.iter().map(ToString::to_string).collect(),
            k: self.k.iter().map(ToString::to_string).collect(),
            b: self.b.iter().map(ToString::to_string).collect(),
            u: self.u.iter().map(ToString::to_string).collect(),
            unknowns: self.unknowns.clone(),
            inputs: self.inputs.clone(),
            input_values: self.input_values.iter().map(ToString::to_string).collect(),
            parameter_defaults: self
                .parameter_defaults
                .iter()
                .map(|(name, value)| (name.clone(), value.to_string()))
                .collect(),
            warnings: self.warnings.clone(),
        }
    }
}

/// Serialization-neutral string representation for language bindings.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct StringMnaSystem {
    /// Number of rows and columns in `a` and `k`.
    pub rows: usize,
    /// Number of columns in `b`.
    pub inputs_count: usize,
    /// Row-major memoryless matrix.
    pub a: Vec<String>,
    /// Row-major storage matrix.
    pub k: Vec<String>,
    /// Row-major input-incidence matrix.
    pub b: Vec<String>,
    /// Expanded source vector.
    pub u: Vec<String>,
    /// Unknown names.
    pub unknowns: Vec<String>,
    /// Input names.
    pub inputs: Vec<String>,
    /// Netlist source values.
    pub input_values: Vec<String>,
    /// Netlist parameter defaults.
    pub parameter_defaults: BTreeMap<String, String>,
    /// Build warnings.
    pub warnings: Vec<String>,
}
