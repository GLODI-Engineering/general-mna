//! Builds a unified [`System`] (electrical MNA matrices + block/signal-domain graph) from one
//! source text, via `general-spice-core`'s grammar — both the electrical `ElementInstance`
//! lines (fed to the existing [`crate::MnaBuilder`], unchanged) and the new first-class
//! `BlockInstance` lines (see `general-spice-core`'s own `docs/GRAMMAR.md` §12). Replaces the
//! hand-rolled ~700-line parser that used to live in `general-simulator-cli`'s `main.rs`, which
//! worked directly off `*`-disguised comment lines instead of real grammar.

use std::cell::RefCell;
use std::collections::{BTreeMap, BTreeSet};

use continuous_blocks::{
    CoordinateTransform, DiscreteIntegrationMethod, DiscretePid, FlipFlopKind, Hysteresis,
    LatchPriority, LogicOp, Pid, SettledStateError, StateSpace, TransferFunction, Vco,
};
use general_spice_core::ast::Statement;
use general_spice_core::dialect::Dialect;
use general_spice_core::{lexer, parser};
use pwl_devices::{IdealDiode, IdealSwitch};

use crate::block_graph::{
    BlockInstance, BlockKind, ConstValue, GainValue, GateBinding, Phys2SigTarget, PhysicalDomain,
    PidClamp, SampleTimeSpec, Signal,
};
use crate::hierarchy;
use crate::{MnaBuilder, MnaSystem, TransientFunction};

/// The result of [`build_system`]: everything a simulator needs, already split into its own
/// electrical (`mna`/`ideal_diodes`/`ideal_switches`/`gates`) and signal-domain (`blocks`)
/// halves.
#[derive(Debug)]
pub struct System {
    /// The electrical MNA system, built by [`crate::MnaBuilder`] from the netlist's element lines.
    pub mna: MnaSystem,
    /// Every `D` instance, keyed by name, as a companion ideal-diode model.
    pub ideal_diodes: BTreeMap<String, IdealDiode>,
    /// Every ideal-switch instance, keyed by name.
    pub ideal_switches: BTreeMap<String, IdealSwitch>,
    /// Each ideal switch's resolved gate-drive signal, keyed by the same name as
    /// `ideal_switches`.
    pub gates: BTreeMap<String, GateBinding>,
    /// Every block/signal-domain (`kind=...`) instance, in source declaration order.
    pub blocks: Vec<BlockInstance>,
    /// Every ideal switch's shared on-resistance (`dae-runtime`'s switch model uses one shared
    /// value per call) — `0.0` if there are no ideal switches at all. `build_system` already
    /// enforces every declared ideal switch agrees on this value.
    pub shared_r_on: f64,
}

enum Kind {
    IdealDiode(IdealDiode),
    IdealSwitch {
        ideal_switch: IdealSwitch,
        r_on: f64,
        gate: GateBinding,
    },
    Block(BlockInstance),
}

/// Why [`parse_and_flatten`] refused a netlist: the sentence, and the line it is about when
/// there is one (general-simulator#194).
///
/// Before this the error was the formatted `String` `"line 7: <message>"`, and a consumer that
/// wanted the `7` -- to put a marker in an editor's gutter, or to fill an L4 record's
/// `where.netlist_line` -- had to scrape it back out of the sentence. [`Display`] still writes
/// exactly that string, so a person reads what they read before.
///
/// `line` is 1-based, the first physical line of the statement that failed to parse. It is
/// `None` for a failure of the hierarchy flattening (an unterminated `.subckt`, an unknown
/// subcircuit), which is not reported against a line today.
///
/// [`Display`]: std::fmt::Display
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct NetlistError {
    /// The 1-based line the failure is about, when it is about one.
    pub line: Option<usize>,
    /// The sentence, without the `line N: ` prefix [`Display`](std::fmt::Display) adds.
    pub message: String,
}

impl std::fmt::Display for NetlistError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self.line {
            Some(line) => write!(f, "line {line}: {}", self.message),
            None => f.write_str(&self.message),
        }
    }
}

impl std::error::Error for NetlistError {}

/// The sentence, for a caller whose own error is a `String`: what [`parse_and_flatten`]
/// returns, so `?` into such a function works.
impl From<NetlistError> for String {
    fn from(error: NetlistError) -> String {
        error.to_string()
    }
}

/// A failure with no line, for a caller that builds one from a sentence of its own.
impl From<String> for NetlistError {
    fn from(message: String) -> NetlistError {
        NetlistError {
            line: None,
            message,
        }
    }
}

/// Parses `source` under `dialect` and flattens every `.subckt`/`X`-instance into one flat,
/// dotted-path-named statement list (see `hierarchy::flatten`) — the shared first step behind
/// [`build_system`] and behind any downstream consumer (e.g. `dae-runtime`) that needs to build
/// its own `MnaSystem` from the same, already-hierarchy-resolved statements rather than
/// re-parsing raw text (and silently losing hierarchy) itself.
///
/// **`source` is parsed as a fragment, not a full document** (`general_spice_core::parser::parse`,
/// not `parse_document`) — unlike the `MnaBuilder::build_document`/`build_fragment` distinction
/// in this same crate's own README, there is no mandatory title line here: the *first* line of
/// `source` is a real element/block statement, not skipped. A `general-simulator` netlist that
/// leads with a title line (the normal SPICE-file convention) will have that line parsed as an
/// element/block declaration and almost always fail — verified directly: an otherwise-correct
/// netlist with a leading `"<title>"` text line failed with `UnsupportedElement`, naming a
/// device letter taken from the title's own first word, not from anything the netlist author
/// wrote as a device.
///
/// The error is the sentence, `"line N: ..."` for a syntax error. [`parse_and_flatten_typed`]
/// is the same function with the line as a number beside the sentence, for a consumer that
/// reports it somewhere other than in prose.
pub fn parse_and_flatten(source: &str, dialect: Dialect) -> Result<Vec<Statement>, String> {
    parse_and_flatten_typed(source, dialect).map_err(String::from)
}

/// [`parse_and_flatten`], with the refusal as a [`NetlistError`] rather than its sentence
/// (general-simulator#194).
///
/// A separate function rather than a change of `parse_and_flatten`'s error type, so that no
/// caller of that one has to change in the same release as this crate: a consumer moves to
/// this one when it wants the line.
///
/// # Errors
///
/// A [`NetlistError`] whose `line` is the statement's first line for a syntax error, and `None`
/// for a hierarchy error. Its `Display` is exactly `parse_and_flatten`'s error.
pub fn parse_and_flatten_typed(
    source: &str,
    dialect: Dialect,
) -> Result<Vec<Statement>, NetlistError> {
    let processed = lexer::preprocess(source, dialect);
    let statements: Vec<Statement> = parser::parse(&processed, dialect)
        .into_iter()
        .collect::<Result<_, _>>()
        .map_err(|e: parser::ParseError| NetlistError {
            line: Some(e.span.start),
            message: e.message,
        })?;
    hierarchy::flatten(&statements).map_err(NetlistError::from)
}

/// Parses `source` under `dialect` and builds the complete [`System`] — the one entry point a
/// simulator needs; no parsing code of its own required downstream. Electrical statements go
/// through the existing [`MnaBuilder`] machinery unchanged; block/signal-domain statements
/// (`Statement::BlockInstance`) are dispatched by `build_kind` into an `ideal_diode`/
/// `ideal_switch`/block entry, keyed by the statement's own name.
///
/// **No mandatory title line** — see [`parse_and_flatten`]'s own doc comment, which this
/// function calls first.
pub fn build_system(source: &str, dialect: Dialect) -> Result<System, String> {
    let statements = parse_and_flatten(source, dialect)?;

    let mna = MnaBuilder::new(dialect)
        .build_statements(&statements)
        // `Display`, not `Debug`: every `BuildError` variant formats itself as a readable
        // sentence (and `InvalidElementField` as a `line N: device '<name>' ...` diagnostic
        // matching this module's own block-field errors), which a struct dump would bury.
        .map_err(|e| e.to_string())?;

    let mut ideal_diodes = BTreeMap::new();
    let mut ideal_switches = BTreeMap::new();
    let mut gates = BTreeMap::new();
    let mut blocks = Vec::new();
    let mut shared_r_on: Option<f64> = None;
    // (phys2sig name, branch=<name>, 1-based line number) for every `kind=phys2sig
    // branch=<name>` block -- checked below, once `mna.unknowns` (and every element's own name)
    // is fully known, against the classic MNA footgun: `branch=` naming an element with no
    // current unknown at all (only V/L/E/H sources get one -- see
    // `MnaBuilder::is_branch_device`), which used to silently read back 0.0 forever instead of
    // erroring.
    let mut phys2sig_branch_checks: Vec<(String, String, usize)> = Vec::new();

    // Every `.param`, resolved to a number once: what a braced block field is evaluated
    // against (#148). The same environment the electrical system's own evaluation uses, so a
    // `.param` means one value whether a resistor or a block reads it.
    let parameters = mna.environment(&BTreeMap::new());

    for stmt in &statements {
        let Statement::BlockInstance(bi) = stmt else {
            continue;
        };
        let bi = &evaluate_field_expressions(bi, &parameters)?;
        match build_kind(bi)? {
            Kind::IdealDiode(d) => {
                ideal_diodes.insert(bi.name.clone(), d);
            }
            Kind::IdealSwitch {
                ideal_switch,
                r_on,
                gate,
            } => {
                match shared_r_on {
                    None => shared_r_on = Some(r_on),
                    Some(existing) if (existing - r_on).abs() > 1e-15 => {
                        return Err(format!(
                            "all ideal switches must share the same r_on (dae-runtime's switch \
                             model uses one shared on-resistance per call); got {existing} and \
                             {r_on}"
                        ));
                    }
                    Some(_) => {}
                }
                gates.insert(bi.name.clone(), gate);
                ideal_switches.insert(bi.name.clone(), ideal_switch);
            }
            Kind::Block(instance) => {
                if let BlockKind::Phys2Sig(Phys2SigTarget::Current(branch)) = &instance.kind {
                    let line_number = bi.span.start.saturating_sub(1);
                    phys2sig_branch_checks.push((
                        instance.name.clone(),
                        branch.clone(),
                        line_number,
                    ));
                }
                blocks.push(instance);
            }
        }
    }

    for (phys2sig_name, branch, line_number) in &phys2sig_branch_checks {
        let unknown = format!("I({branch})");
        if mna.unknowns.iter().any(|u| u == &unknown) {
            continue;
        }
        let element_exists = statements.iter().any(|s| {
            matches!(
                s,
                Statement::ElementInstance(e) if e.name.eq_ignore_ascii_case(branch)
            )
        });
        if element_exists {
            return Err(format!(
                "line {}: device '{phys2sig_name}' kind='phys2sig' branch='{branch}' has no \
                 current unknown available (only V/L/E/H sources carry a branch-current \
                 unknown) -- insert a 0V voltage source in series in the branch you want to \
                 measure and probe its current instead",
                line_number + 1
            ));
        }
        return Err(format!(
            "line {}: device '{phys2sig_name}' kind='phys2sig' branch='{branch}' names no such \
             element",
            line_number + 1
        ));
    }

    Ok(System {
        mna,
        ideal_diodes,
        ideal_switches,
        gates,
        blocks,
        shared_r_on: shared_r_on.unwrap_or(0.0),
    })
}

fn parse_signal(text: &str) -> Signal {
    match text.strip_prefix("prev:") {
        Some(name) => Signal::BlockPrev(name.to_string()),
        None => Signal::Block(text.to_string()),
    }
}

/// Splits `text` on top-level commas only — one inside a nested `[...]` (bracket depth > 0)
/// doesn't count — so `"[1,2],[3,4]"` splits into `["[1,2]", "[3,4]"]`, not four pieces. The
/// one primitive every Python-list-literal field below (`num=`/`den=`/`a=`/`b=`/`c=`/`points=`)
/// is built from, so a matrix's row separator and a vector's entry separator are the same
/// operation applied at a different nesting depth, not two different parsers.
fn split_top_level(text: &str) -> Vec<&str> {
    let mut depth = 0i32;
    let mut start = 0usize;
    let mut parts = Vec::new();
    for (i, c) in text.char_indices() {
        match c {
            '[' => depth += 1,
            ']' => depth -= 1,
            ',' if depth == 0 => {
                parts.push(text[start..i].trim());
                start = i + c.len_utf8();
            }
            _ => {}
        }
    }
    parts.push(text[start..].trim());
    parts
}

/// Strips a field's required outer `[...]` — every list-valued field here is a real Python list
/// literal (`num=[1,2,3]`, `a=[[1,2],[3,4]]`), never the bare comma/semicolon/colon delimiters
/// an earlier version of this grammar used, so a Python list built from the same numbers can be
/// pasted into a `.cir` file (spaces after commas included: [`split_top_level`]/the `f64` parse
/// below both trim) without reformatting.
fn strip_brackets<'a>(
    text: &'a str,
    name: &str,
    field: &str,
    line_number: usize,
) -> Result<&'a str, String> {
    let trimmed = text.trim();
    trimmed
        .strip_prefix('[')
        .and_then(|s| s.strip_suffix(']'))
        .ok_or_else(|| {
            format!(
                "line {}: device '{name}' field '{field}' must be a Python-style list, e.g. \
                 '[1,2,3]' or '[[1,2],[3,4]]' (got '{text}')",
                line_number + 1
            )
        })
}

/// Parses a `[[<x>,<y>],[<x>,<y>],...]` point list (a `kind=pwc`/`kind=pwl` reference schedule,
/// or a `kind=table` lookup table) — a Python list of 2-element `[x, y]` lists, exactly the
/// shape `numpy.array(points)` would expect for an `Nx2` table. Sorted ascending by `x` on
/// return.
fn parse_xy_points(
    text: &str,
    name: &str,
    field: &str,
    line_number: usize,
) -> Result<Vec<(f64, f64)>, String> {
    let rows = parse_matrix_rows(text, name, field, line_number)?;
    let mut points = Vec::with_capacity(rows.len());
    for row in rows {
        let [x, y] = row.as_slice() else {
            return Err(format!(
                "line {}: device '{name}' field '{field}': each entry must be a 2-element \
                 '[x,y]' list (got '{row:?}')",
                line_number + 1
            ));
        };
        points.push((*x, *y));
    }
    points.sort_by(|a, b| a.0.total_cmp(&b.0));
    Ok(points)
}

/// The `key=value` fields of one block line, remembering every key any parser asks about.
///
/// [`build_kind`]'s per-`kind` arms read only the keys they need and never look at what is
/// left over, so a misspelled or misplaced field (`G kind=tf ... wibble=3`) used to parse and
/// run as if it had never been written — a block-side twin of the device-card silent drop
/// `validate_trailing_fields` closes in [`crate::builder`]. Rather than hand-maintaining an
/// accepted-key list per arm (and keeping it in step with every conditional field: `clamp_lo`
/// vs `clamp_lo_in`, `reset`, `up_down`, `outputs`, the `ic=`/`y0=` that
/// [`parse_block_initial_condition`] reads after the arm), every [`get`](Self::get) /
/// [`contains_key`](Self::contains_key) records its key, and [`unread`](Self::unread) reports
/// what nobody asked for once the block has been built. A key is "accepted" exactly when
/// some code path looked it up, present or not — which is the same thing as "would have had
/// an effect".
struct Fields {
    map: BTreeMap<String, String>,
    looked_up: RefCell<BTreeSet<String>>,
}

impl Fields {
    fn new(map: BTreeMap<String, String>) -> Self {
        Self {
            map,
            looked_up: RefCell::new(BTreeSet::new()),
        }
    }

    fn get(&self, key: &str) -> Option<&String> {
        self.looked_up.borrow_mut().insert(key.to_string());
        self.map.get(key)
    }

    fn contains_key(&self, key: &str) -> bool {
        self.get(key).is_some()
    }

    /// Whether `key` is present, **without** marking it as a field this kind accepts.
    ///
    /// Needed only for the renamed-field checks. Those have to ask "did the deck use the old
    /// spelling?", and asking through [`Self::get`] marks the old name as looked up -- which put
    /// `v_th` into the "accepts only: ..." list of the very error that rejects it. A rejected
    /// name must not appear in the list of names a kind accepts.
    fn present_unread(&self, key: &str) -> bool {
        self.map.contains_key(key)
    }

    /// The first field (in key order) present on the line that no parser ever looked up, and
    /// the sorted list of every key that was looked up (the line's own `kind=` excluded from
    /// both) for the error message.
    fn unread(&self) -> Option<(&str, Vec<String>)> {
        let looked_up = self.looked_up.borrow();
        let stray = self
            .map
            .keys()
            .find(|key| key.as_str() != "kind" && !looked_up.contains(key.as_str()))?;
        let accepted = looked_up
            .iter()
            .filter(|key| key.as_str() != "kind")
            .cloned()
            .collect();
        Some((stray.as_str(), accepted))
    }
}

/// Parses the `ts=`/`freq=`/`to=` fields shared by
/// `kind=cscript`/`kind=pyblock`/`kind=pyfunc`/`kind=octfunc` into a [`SampleTimeSpec`] —
/// `ts=variable` (only when `allow_variable`, i.e. never for `pyfunc`/`octfunc`, both
/// stateless) selects [`SampleTimeSpec::Variable`]; a numeric `ts=`/`freq=` selects
/// [`SampleTimeSpec::Periodic`], with `to=` giving its own explicit `offset` (defaulting to
/// `0.0` when omitted — see [`SampleTimeSpec`]'s own doc comment for why `0.0`, not `period`, is
/// what actually preserves this project's pre-existing behavior for every netlist that never
/// used `to=` at all). `to=`, when given, must satisfy `0.0 <= to < period`. `kind_str` (the
/// netlist's own `kind=` token, e.g. `"pyfunc"`/`"octfunc"`) names the specific block kind in
/// the `ts=variable`-rejected error message when `!allow_variable`; unused otherwise.
fn parse_sample_time(
    fields: &Fields,
    name: &str,
    line_number: usize,
    allow_variable: bool,
    kind_str: &str,
) -> Result<Option<SampleTimeSpec>, String> {
    let get = |key: &str| -> Result<f64, String> {
        let raw = fields
            .get(key)
            .ok_or_else(|| {
                format!(
                    "line {}: device '{name}' missing field '{key}'",
                    line_number + 1
                )
            })?
            .as_str();
        crate::expression::parse_spice_number(raw).ok_or_else(|| {
            format!(
                "line {}: device '{name}' field '{key}' is not a number",
                line_number + 1
            )
        })
    };

    if fields.get("ts").map(String::as_str) == Some("variable") {
        if !allow_variable {
            // pyfunc keeps its own pre-existing exact wording (including the "use kind=pyblock
            // instead" suggestion -- a real, stateful alternative exists for it); octfunc has no
            // stateful counterpart in this workspace to suggest switching to, so its own message
            // simply omits that clause rather than suggesting something that doesn't exist.
            let suggestion = if kind_str == "pyfunc" {
                " -- use kind=pyblock instead"
            } else {
                ""
            };
            return Err(format!(
                "line {}: device '{name}': ts=variable is not available for kind={kind_str} (a \
                 stateless function call has no instance to remember a requested next-hit \
                 time against){suggestion}",
                line_number + 1
            ));
        }
        if fields.contains_key("freq") || fields.contains_key("to") {
            return Err(format!(
                "line {}: device '{name}': ts=variable is exclusive with 'freq'/'to' (the \
                 block computes its own schedule; there's no fixed period/offset to combine \
                 it with)",
                line_number + 1
            ));
        }
        return Ok(Some(SampleTimeSpec::Variable));
    }

    let period = match (fields.get("ts"), fields.get("freq")) {
        (Some(_), Some(_)) => {
            return Err(format!(
                "line {}: device '{name}': 'ts' and 'freq' are mutually exclusive (both set \
                 this block's sample time)",
                line_number + 1
            ))
        }
        (Some(_), None) => Some(get("ts")?),
        (None, Some(_)) => Some(1.0 / get("freq")?),
        (None, None) => None,
    };

    match (period, fields.get("to")) {
        (None, Some(_)) => Err(format!(
            "line {}: device '{name}': 'to' requires 'ts' or 'freq' (a phase offset has \
             nothing to offset without a period)",
            line_number + 1
        )),
        (None, None) => Ok(None),
        (Some(period), None) => Ok(Some(SampleTimeSpec::Periodic {
            period,
            offset: 0.0,
        })),
        (Some(period), Some(_)) => {
            let offset = get("to")?;
            if !(0.0..period).contains(&offset) {
                return Err(format!(
                    "line {}: device '{name}': 'to' ({offset}) must satisfy 0 <= to < ts \
                     ({period})",
                    line_number + 1
                ));
            }
            Ok(Some(SampleTimeSpec::Periodic { period, offset }))
        }
    }
}

/// Parses the same `ts=`/`freq=`/`to=` fields as [`parse_sample_time`], but for the three
/// discrete-time blocks (`kind=discretestatespace`/`discretetf`/`discretepid`) where a sample
/// time isn't optional the way it is for `cscript`/`pyblock`/`pyfunc` -- a discrete system's own
/// dynamics *are* its sample period, so there's no "continuous" fallback for an omitted `ts=`/
/// `freq=` to mean, and `ts=variable` doesn't compose with a fixed-period recursion at all (its
/// own coefficients are baked in at that one period). See `discrete-time-blocks.md`.
fn parse_required_periodic_sample_time(
    fields: &Fields,
    name: &str,
    line_number: usize,
) -> Result<SampleTimeSpec, String> {
    match parse_sample_time(fields, name, line_number, true, "")? {
        Some(SampleTimeSpec::Periodic { period, offset }) => {
            Ok(SampleTimeSpec::Periodic { period, offset })
        }
        Some(SampleTimeSpec::Variable) => Err(format!(
            "line {}: device '{name}': ts=variable is not available here -- a discrete block's \
             own recursion has its coefficients baked in at one fixed sample period, which \
             'the block decides its own next execution time' doesn't compose with",
            line_number + 1
        )),
        None => Err(format!(
            "line {}: device '{name}': missing 'ts=' or 'freq=' -- a discrete-time block's own \
             sample period is not optional (its dynamics *are* that period), unlike the \
             optional 'ts='/'freq=' on kind=cscript/pyblock/pyfunc",
            line_number + 1
        )),
    }
}

/// Parses a `kind=const` block's `value=` field: a bare scalar (`value=5`, unchanged from
/// before vector signals existed) or a Python-style flat list (`value=[1,2,3]`), a fixed
/// constant vector.
fn parse_const_value(
    text: &str,
    name: &str,
    field: &str,
    line_number: usize,
) -> Result<ConstValue, String> {
    if text.trim().starts_with('[') {
        Ok(ConstValue::Vector(parse_vector(
            text,
            name,
            field,
            line_number,
        )?))
    } else {
        crate::expression::parse_spice_number(text.trim())
            .map(ConstValue::Scalar)
            .ok_or_else(|| {
                format!(
                    "line {}: device '{name}' field '{field}' is not a number",
                    line_number + 1
                )
            })
    }
}

/// Parses a `kind=gain` block's `k=` field: a bare scalar (`k=2.0`, unchanged from before
/// vector signals existed) or a Python-style *nested* list (`k=[[1,0],[0,1]]`), a fixed `M x N`
/// matrix for a genuine matrix-vector product. A flat list (`k=[1,2,3]`) is not a valid `Gain`
/// shape at all -- unlike `Const`, `Gain`'s own value is never itself a vector -- so it's
/// rejected here with a clear error rather than silently guessed at.
fn parse_gain_value(
    text: &str,
    name: &str,
    field: &str,
    line_number: usize,
) -> Result<GainValue, String> {
    let trimmed = text.trim();
    if trimmed.starts_with('[') {
        let inner = strip_brackets(text, name, field, line_number)?;
        if inner.trim_start().starts_with('[') {
            return Ok(GainValue::Matrix(parse_matrix_rows(
                text,
                name,
                field,
                line_number,
            )?));
        }
        return Err(format!(
            "line {}: device '{name}' field '{field}' must be a scalar (e.g. '2.0') or a \
             matrix (e.g. '[[1,0],[0,1]]') -- got a flat list '{text}', which is not a valid \
             Gain shape",
            line_number + 1
        ));
    }
    crate::expression::parse_spice_number(trimmed)
        .map(GainValue::Scalar)
        .ok_or_else(|| {
            format!(
                "line {}: device '{name}' field '{field}' is not a number",
                line_number + 1
            )
        })
}

/// Parses a `kind=statespace` block's `b=`/`c=` field: a flat list (`b=[1,0]`, `c=[1,0]` — the
/// original SISO shorthand, unchanged) or a genuine matrix (`b=[[1,0],[0,1]]`,
/// `c=[[1,0],[0,1]]`, for real MIMO). `as_column`: `true` wraps a flat-list result as an `n x 1`
/// column matrix (`b`'s own shorthand meaning "exactly one input"); `false` wraps it as a `1 x
/// n` row matrix (`c`'s own shorthand meaning "exactly one output").
fn parse_matrix_or_vector_shorthand(
    text: &str,
    name: &str,
    field: &str,
    line_number: usize,
    as_column: bool,
) -> Result<Vec<Vec<f64>>, String> {
    let inner = strip_brackets(text, name, field, line_number)?;
    if inner.trim_start().starts_with('[') {
        return parse_matrix_rows(text, name, field, line_number);
    }
    let v = parse_vector(text, name, field, line_number)?;
    Ok(if as_column {
        v.into_iter().map(|x| vec![x]).collect()
    } else {
        vec![v]
    })
}

/// Parses a Python-style list of numbers, e.g. a `kind=statespace` block's `b=[1,2]`/`c=[1,0]`
/// vector or a `kind=tf` block's `num=[1,2]`/`den=[1,3,2]` coefficients.
fn parse_vector(
    text: &str,
    name: &str,
    field: &str,
    line_number: usize,
) -> Result<Vec<f64>, String> {
    let inner = strip_brackets(text, name, field, line_number)?;
    if inner.is_empty() {
        return Ok(Vec::new());
    }
    split_top_level(inner)
        .into_iter()
        .map(|v| {
            let parsed: f64 = v.parse().map_err(|_| {
                format!(
                    "line {}: device '{name}' field '{field}' entry '{v}' is not a number",
                    line_number + 1
                )
            })?;
            // `f64::from_str` accepts "nan"/"inf"/"-inf" as valid floats, but a NaN or
            // infinity here would otherwise silently reach a downstream `partial_cmp().unwrap()`
            // (this file's own `points` sort, or `lcp-solver`'s pivot selection) and panic the
            // whole process instead of failing this one netlist line cleanly.
            if !parsed.is_finite() {
                return Err(format!(
                    "line {}: device '{name}' field '{field}' entry '{v}' must be a finite \
                     number (got {parsed})",
                    line_number + 1
                ));
            }
            Ok(parsed)
        })
        .collect()
}

/// Parses a `kind=statespace` block's `a` matrix: a Python-style list of row lists, e.g.
/// `a=[[1,2],[3,4]]` — exactly `numpy.array([[1,2],[3,4]])`'s own literal shape.
fn parse_matrix_rows(
    text: &str,
    name: &str,
    field: &str,
    line_number: usize,
) -> Result<Vec<Vec<f64>>, String> {
    let inner = strip_brackets(text, name, field, line_number)?;
    if inner.is_empty() {
        return Ok(Vec::new());
    }
    split_top_level(inner)
        .into_iter()
        .map(|row| parse_vector(row, name, field, line_number))
        .collect()
}

/// A block statement with every field written as a parameter expression -- `va={A}`,
/// `k='2*Kp'` -- replaced by the number it evaluates to, against the deck's `.param` values
/// (#148).
///
/// Block fields are read as literal numbers by [`build_kind`], so without this `va={A}` was
/// refused as "not a number" even when `.param A=5` was right there. This is also what makes
/// a subcircuit's formal reach a block: `hierarchy::flatten` substitutes the instance's value
/// into the body's `{AMP}`, leaving `{5}` (or `{(3+1)*2}`), and that is evaluated here like
/// any other expression.
///
/// Only a field that is an expression **as a whole** is evaluated: one wrapped in `{...}` or
/// `'...'`, the delimiters the grammar gives an expression (docs/GRAMMAR.md section 5). A bare
/// token is left alone, since in a field it can be a signal name, a keyword or a path. The
/// value replaces the text in Rust's shortest round-trip spelling, so the field's own reader
/// sees exactly the number the expression produced.
fn evaluate_field_expressions(
    stmt: &general_spice_core::ast::BlockInstance,
    parameters: &BTreeMap<String, f64>,
) -> Result<general_spice_core::ast::BlockInstance, String> {
    let mut resolved = stmt.clone();
    for (key, value) in &mut resolved.fields {
        let trimmed = value.trim();
        let is_expression = trimmed.len() >= 2
            && ((trimmed.starts_with('{') && trimmed.ends_with('}'))
                || (trimmed.starts_with('\'') && trimmed.ends_with('\'')));
        if !is_expression {
            continue;
        }
        let line = stmt.span.start;
        let name = &stmt.name;
        let number = crate::Expression::parse_scalar(trimmed)
            .map_err(|message| {
                format!("line {line}: device '{name}' field '{key}' = {trimmed}: {message}")
            })?
            .evaluate(parameters)
            .map_err(|error| {
                format!(
                    "line {line}: device '{name}' field '{key}' = {trimmed} does not evaluate: \
                     {error} -- a block field's expression reads the deck's .param values and, \
                     inside a .subckt, that body's formal parameters"
                )
            })?;
        if !number.is_finite() {
            return Err(format!(
                "line {line}: device '{name}' field '{key}' = {trimmed} evaluates to {number}, \
                 and a field value must be finite"
            ));
        }
        *value = number.to_string();
    }
    Ok(resolved)
}

fn build_kind(stmt: &general_spice_core::ast::BlockInstance) -> Result<Kind, String> {
    let name = &stmt.name;
    let line_number = stmt.span.start.saturating_sub(1);
    let fields = Fields::new(stmt.fields.iter().cloned().collect());

    let get = |key: &str| -> Result<f64, String> {
        let raw = fields
            .get(key)
            .ok_or_else(|| {
                format!(
                    "line {}: device '{name}' missing field '{key}'",
                    line_number + 1
                )
            })?
            .as_str();
        crate::expression::parse_spice_number(raw).ok_or_else(|| {
            format!(
                "line {}: device '{name}' field '{key}' is not a number",
                line_number + 1
            )
        })
    };

    let get_str = |key: &str| -> Result<String, String> {
        fields.get(key).cloned().ok_or_else(|| {
            format!(
                "line {}: device '{name}' missing field '{key}'",
                line_number + 1
            )
        })
    };

    // Field names a reader could take two ways are refused rather than reinterpreted. The
    // vocabulary rule is that a name says which device owns the parameter and uses that device's
    // own datasheet word for the quantity -- so a diode's forward threshold is `v_f` ($V_F$), and
    // on a switch every body-diode field carries `body_`. `v_th` is gone from the language in
    // both places, because in power electronics it means the MOSFET gate threshold
    // ($V_{GS(th)}$) and nothing else, and on a `kind=ideal_switch` line it used to mean the body
    // diode's forward drop. Writing `v_th=5` for a 5 V gate produced a switch that still turned
    // on at 0.5 *and* a body diode with a 5 V forward drop: a valid deck, a completed run, and a
    // converter whose freewheeling path had silently changed.
    //
    // Hard errors, never accepted aliases: an alias is how a double meaning survives a rename.
    // `present_unread` rather than `get`: a rejected spelling must not end up in the
    // "accepts only: ..." list of the error that rejects it, which is what happened first time.
    let renamed = |old: &str, replacement: &str, why: &str| -> Option<String> {
        fields.present_unread(old).then(|| {
            format!(
                "line {}: device '{name}' field '{old}' no longer exists -- write \
                 '{replacement}'. {why}",
                line_number + 1
            )
        })
    };

    let kind = fields
        .get("kind")
        .map(String::as_str)
        .unwrap_or("ideal_diode");
    let entry = match kind {
        "ideal_diode" => {
            if let Some(message) = renamed(
                "v_th",
                "v_f",
                "A diode's forward threshold is $V_F$ on every datasheet; `v_th` means the \
                 MOSFET gate threshold and belongs to no diode.",
            ) {
                return Err(message);
            }
            Kind::IdealDiode(IdealDiode::new(
                get("g_breakdown")?,
                get("v_breakdown")?,
                get("g_off")?,
                get("v_f")?,
                get("g_on")?,
            ))
        }
        "ideal_switch" => {
            if let Some(message) = renamed(
                "v_th",
                "body_v_f",
                "On a switch this field was never the gate threshold: it is the body diode's \
                 forward voltage, and the gate path never read it. If you meant the gate \
                 threshold, that is 'v_gs_th' and it defaults to 0.5.",
            ) {
                return Err(message);
            }
            // The other four body-diode fields, which were spelled exactly as a standalone
            // diode's. Prefixed now so that reading a switch line says which of its two devices
            // each number describes.
            for (old, replacement) in [
                ("g_on", "body_g_on"),
                ("g_off", "body_g_off"),
                ("v_breakdown", "body_v_breakdown"),
                ("g_breakdown", "body_g_breakdown"),
            ] {
                if let Some(message) = renamed(
                    old,
                    replacement,
                    "On a switch, every field describing the body diode carries the `body_` \
                     prefix; `r_on` stays bare because it is the channel, which is the switch's \
                     own.",
                ) {
                    return Err(message);
                }
            }
            let body_diode = IdealDiode::new(
                get("body_g_breakdown")?,
                get("body_v_breakdown")?,
                get("body_g_off")?,
                get("body_v_f")?,
                get("body_g_on")?,
            );
            let r_on = get("r_on")?;
            // Every gate is block-driven -- gate=block ctrl=<name>, reading that block's
            // current output (>= 0.5 means on). No other gate= spelling exists: a
            // permanently-off gate is an explicit `Const(0.0)` wired through
            // `kind=sig2phys domain=voltage` (an ideal switch's gate is itself a voltage, the
            // same Signal-to-PS boundary a V-source's own magnitude uses -- no dedicated
            // gate-only converter).
            // Optional, defaulting to the 0.5 this was hard-coded to before the field existed,
            // so every deck written against the old language keeps its exact behaviour.
            let v_gs_th = match fields.get("v_gs_th") {
                None => 0.5,
                Some(_) => get("v_gs_th")?,
            };
            let gate = match fields.get("gate").map(String::as_str) {
                Some("block") => GateBinding::Block {
                    ctrl: get_str("ctrl")?,
                    v_gs_th,
                },
                Some(other) => {
                    return Err(format!(
                        "line {}: unknown gate spec '{other}' (only gate=block ctrl=<name> \
                             exists -- every gate is block-driven)",
                        line_number + 1
                    ))
                }
                None => {
                    return Err(format!(
                        "line {}: device '{name}' missing field 'gate' (gate=block \
                             ctrl=<name> -- every gate is block-driven, see this file's own \
                             module doc comment)",
                        line_number + 1
                    ))
                }
            };
            Kind::IdealSwitch {
                ideal_switch: IdealSwitch::new(r_on, body_diode),
                r_on,
                gate,
            }
        }
        "const" => Kind::Block(BlockInstance {
            name: name.to_string(),
            kind: BlockKind::Const(parse_const_value(
                &get_str("value")?,
                name,
                "value",
                line_number,
            )?),
            inputs: Vec::new(),
            ic: None,
        }),
        "time" => Kind::Block(BlockInstance {
            name: name.to_string(),
            kind: BlockKind::Time,
            inputs: Vec::new(),
            ic: None,
        }),
        // "repeat=true" is optional on both "pwc" and "pwl" (default false, unchanged
        // hold-flat-past-the-end behavior) -- wraps time into the breakpoint list's own
        // [first, last) span once past the last point, making it periodic. See
        // `dae_runtime::block_graph`'s own doc comment on `BlockKind::Pwc`/`BlockKind::Pwl`
        // for why these are two distinct block kinds (interpolation style) rather than one
        // with a flag, and why "pwl" here means real piecewise-*linear* SPICE PWL semantics
        // while the older piecewise-*constant* block was renamed to "pwc" to free that name
        // up.
        "pwc" => {
            let points = parse_xy_points(&get_str("points")?, name, "points", line_number)?;
            let repeat = fields.get("repeat").map(|s| s == "true").unwrap_or(false);
            Kind::Block(BlockInstance {
                name: name.to_string(),
                kind: BlockKind::Pwc { points, repeat },
                inputs: Vec::new(),
                ic: None,
            })
        }
        "pwl" => {
            let points = parse_xy_points(&get_str("points")?, name, "points", line_number)?;
            let repeat = fields.get("repeat").map(|s| s == "true").unwrap_or(false);
            Kind::Block(BlockInstance {
                name: name.to_string(),
                kind: BlockKind::Pwl { points, repeat },
                inputs: Vec::new(),
                ic: None,
            })
        }
        // "filewave": a measured waveform off disk -- see `BlockKind::FileWave`'s own doc
        // comment for the whole contract. Loaded here, at parse time, rather than lazily at
        // first evaluation: a netlist that names a file that is not there, or a column that is
        // not in it, should fail before a single step is taken, not ten seconds into a run.
        //
        // The file becomes `(t, v)` breakpoints and nothing more. Between samples this block is
        // `Pwl` or `Pwc`, whose interpolation is already implemented and tested, so a capture
        // and a hand-written `points=` list of the same numbers are the same waveform.
        "filewave" => {
            let path = std::path::PathBuf::from(get_str("path")?);
            let column_ref = |raw: &str| -> crate::wave_file::ColumnRef {
                // A bare number is a 1-based position, as a user counting columns in a
                // spreadsheet would say it; anything else is a header name. One-based because
                // every other column a user ever names -- in a spreadsheet, in an editor's
                // gutter, in this crate's own error messages -- is.
                match raw.trim().parse::<usize>() {
                    Ok(position) if position >= 1 => {
                        crate::wave_file::ColumnRef::Index(position - 1)
                    }
                    _ => crate::wave_file::ColumnRef::Name(raw.trim().to_string()),
                }
            };
            let interp = match fields.get("interp").map(String::as_str) {
                None | Some("linear") => crate::block_graph::WaveInterp::Linear,
                Some("hold") => crate::block_graph::WaveInterp::Hold,
                Some(other) => {
                    return Err(format!(
                        "line {}: device '{name}': unknown interp '{other}' -- one of linear, \
                         hold",
                        line_number + 1
                    ))
                }
            };
            let after = match fields.get("after").map(String::as_str) {
                None | Some("hold") => crate::block_graph::WaveAfter::Hold,
                Some("repeat") => crate::block_graph::WaveAfter::Repeat,
                Some("zero") => crate::block_graph::WaveAfter::Zero,
                Some("error") => crate::block_graph::WaveAfter::Error,
                Some(other) => {
                    return Err(format!(
                        "line {}: device '{name}': unknown after '{other}' -- one of hold, \
                         repeat, zero, error",
                        line_number + 1
                    ))
                }
            };
            let time_shift = match fields.get("tshift").map(String::as_str) {
                None | Some("auto") => crate::wave_file::TimeShift::Auto,
                Some("none") => crate::wave_file::TimeShift::None,
                Some(other) => match crate::expression::parse_spice_number(other) {
                    Some(seconds) => crate::wave_file::TimeShift::By(seconds),
                    None => {
                        return Err(format!(
                            "line {}: device '{name}': tshift '{other}' is neither auto, none, \
                             nor a number of seconds",
                            line_number + 1
                        ))
                    }
                },
            };
            let number = |key: &str, default: f64| -> Result<f64, String> {
                match fields.get(key) {
                    None => Ok(default),
                    Some(raw) => crate::expression::parse_spice_number(raw).ok_or_else(|| {
                        format!(
                            "line {}: device '{name}': field '{key}' is not a number: '{raw}'",
                            line_number + 1
                        )
                    }),
                }
            };
            // The fields that configured the tolerant loader this one replaced (general-mna#149).
            // Each is refused by name rather than as an unknown field, because a deck that
            // carries one was written against the old contract, and the user needs to be told
            // what replaced it: a file that is classic CSV, so there is nothing left to set.
            for (field, replaced_by) in [
                ("skip", "line 1 is always the column header"),
                ("delim", "the separator is always a comma"),
                ("tstep", "the time column is always read, in seconds"),
                ("tstart", "the time column is always read, in seconds"),
            ] {
                if fields.get(field).is_some() {
                    return Err(format!(
                        "line {}: device '{name}': field '{field}' was removed -- a capture \
                         must be classic CSV, so {replaced_by}. Delete the field, and convert \
                         the file to classic CSV (values separated by commas, a decimal point \
                         in every number, the column names on line 1, one sample per line \
                         after it) if it is not",
                        line_number + 1
                    ));
                }
            }
            let time = match fields.get("time") {
                Some(raw) if raw.trim().eq_ignore_ascii_case("none") => {
                    return Err(format!(
                        "line {}: device '{name}': time=none was removed -- a capture must have \
                         a time column, in seconds. Add one to the file and delete time=none",
                        line_number + 1
                    ))
                }
                Some(raw) => column_ref(raw),
                None => crate::wave_file::ColumnRef::Index(0),
            };
            let options = crate::wave_file::LoadOptions {
                time,
                columns: fields
                    .get("cols")
                    .map(|raw| raw.split(',').map(column_ref).collect()),
                names: fields
                    .get("outputs")
                    .map(|raw| raw.split(',').map(|part| part.trim().to_string()).collect()),
                time_shift,
                scale: number("scale", 1.0)?,
                offset: number("offset", 0.0)?,
            };
            // The loader's own message already names the file, the line and the problem, so it
            // is prefixed with the netlist position and passed through rather than summarised:
            // a user whose capture will not load needs the file's own diagnosis, not this
            // crate's paraphrase of it.
            let table = crate::wave_file::load(&path, &options)
                .map_err(|error| format!("line {}: device '{name}': {error}", line_number + 1))?;
            let mut output_names = table.names;
            // `output_names[0]` aliases the block's own name, as it does for every other
            // multi-output kind -- otherwise `SCOPE` would name nothing at all while its first
            // channel answered to the header's name, and a single-column capture could not be
            // referred to by the name its own netlist line gave it.
            if let Some(first) = output_names.first_mut() {
                *first = name.to_string();
            }
            Kind::Block(BlockInstance {
                name: name.to_string(),
                kind: BlockKind::FileWave {
                    columns: table.columns,
                    output_names,
                    interp,
                    after,
                    source: path,
                },
                inputs: Vec::new(),
                ic: None,
            })
        }
        // "sinwave"/"pulsewave"/"expwave"/"sffmwave": the electrical domain's other four
        // time-varying source forms (see `general_mna::TransientFunction`'s own doc comment
        // for the exact formula each implements), reused directly rather than
        // reimplemented, with the same field names/order/defaults as ngspice/Xyce's own
        // SIN()/PULSE()/EXP()/SFFM() -- so a `kind=sinwave ...` reference schedule and a
        // `V1 a 0 SIN(...)` source built from the same numbers are bit-for-bit the same
        // waveform. Named "...wave" rather than the bare SPICE keyword specifically to
        // avoid colliding with the pre-existing `kind=sin`/`kind=exp` waveform-arithmetic
        // *functions* (`sin(x)`/`exp(x)` of an input signal, see the `MathFn1` fallback
        // dispatch below) -- "pulse"/"sffm" have no such collision today, but are named the
        // same way for consistency across the family rather than only where forced to.
        "sinwave" => {
            let get_opt = |key: &str, default: f64| -> f64 {
                fields
                    .get(key)
                    .and_then(|s| crate::expression::parse_spice_number(s))
                    .unwrap_or(default)
            };
            Kind::Block(BlockInstance {
                name: name.to_string(),
                kind: BlockKind::Waveform(TransientFunction::Sin {
                    v0: get_opt("v0", 0.0),
                    va: get("va")?,
                    freq: get("freq")?,
                    td: get_opt("td", 0.0),
                    theta: get_opt("theta", 0.0),
                    phase: get_opt("phase", 0.0),
                }),
                inputs: Vec::new(),
                ic: None,
            })
        }
        "pulsewave" => {
            let get_opt = |key: &str, default: f64| -> f64 {
                fields
                    .get(key)
                    .and_then(|s| crate::expression::parse_spice_number(s))
                    .unwrap_or(default)
            };
            Kind::Block(BlockInstance {
                name: name.to_string(),
                kind: BlockKind::Waveform(TransientFunction::Pulse {
                    v1: get("v1")?,
                    v2: get("v2")?,
                    td: get_opt("td", 0.0),
                    tr: get_opt("tr", 0.0),
                    tf: get_opt("tf", 0.0),
                    pw: get_opt("pw", f64::MAX / 4.0),
                    per: get_opt("per", f64::MAX / 4.0),
                }),
                inputs: Vec::new(),
                ic: None,
            })
        }
        "expwave" => {
            let get_opt = |key: &str, default: f64| -> f64 {
                fields
                    .get(key)
                    .and_then(|s| crate::expression::parse_spice_number(s))
                    .unwrap_or(default)
            };
            let td1 = get_opt("td1", 0.0);
            // td2 defaults to "effectively never" (matching pulsewave's own pw/per
            // defaults just above), NOT td1 -- TransientFunction::Exp treats `t < td2` as
            // "still in the rise phase," so a naive td1 default would make every omitted-
            // td2 call fall straight into the *fall* phase at t=0 instead of never falling
            // at all (a real bug caught by this file's own dae-runtime-level test).
            Kind::Block(BlockInstance {
                name: name.to_string(),
                kind: BlockKind::Waveform(TransientFunction::Exp {
                    v1: get("v1")?,
                    v2: get("v2")?,
                    td1,
                    tau1: get_opt("tau1", 1.0),
                    td2: get_opt("td2", f64::MAX / 4.0),
                    tau2: get_opt("tau2", 1.0),
                }),
                inputs: Vec::new(),
                ic: None,
            })
        }
        "sffmwave" => {
            let get_opt = |key: &str, default: f64| -> f64 {
                fields
                    .get(key)
                    .and_then(|s| crate::expression::parse_spice_number(s))
                    .unwrap_or(default)
            };
            Kind::Block(BlockInstance {
                name: name.to_string(),
                kind: BlockKind::Waveform(TransientFunction::Sffm {
                    v0: get_opt("v0", 0.0),
                    va: get("va")?,
                    fc: get("fc")?,
                    mdi: get_opt("mdi", 0.0),
                    fs: get("fs")?,
                }),
                inputs: Vec::new(),
                ic: None,
            })
        }
        "sum" => {
            let inputs: Vec<Signal> = get_str("inputs")?.split(',').map(parse_signal).collect();
            let signs: Vec<f64> = get_str("signs")?
                .split(',')
                .map(|s| {
                    crate::expression::parse_spice_number(s).ok_or_else(|| {
                        format!(
                            "line {}: device '{name}' field 'signs' entry '{s}' is not a \
                                 number",
                            line_number + 1
                        )
                    })
                })
                .collect::<Result<_, _>>()?;
            if inputs.len() != signs.len() {
                return Err(format!(
                    "line {}: device '{name}': 'inputs' has {} entries but 'signs' has {} \
                         (need one sign per input)",
                    line_number + 1,
                    inputs.len(),
                    signs.len()
                ));
            }
            Kind::Block(BlockInstance {
                name: name.to_string(),
                kind: BlockKind::Sum(signs),
                inputs,
                ic: None,
            })
        }
        "gain" => Kind::Block(BlockInstance {
            name: name.to_string(),
            kind: BlockKind::Gain(parse_gain_value(&get_str("k")?, name, "k", line_number)?),
            inputs: vec![parse_signal(&get_str("in")?)],
            ic: None,
        }),
        "pid" => {
            let pid = Pid::new(get("kp")?, get("ki")?, get("kd")?, get("n")?).map_err(|e| {
                format!(
                    "line {}: device '{name}': invalid PID ({e:?})",
                    line_number + 1
                )
            })?;
            let error_input = parse_signal(&get_str("in")?);
            let (clamp, inputs) = match (fields.get("clamp_lo_in"), fields.get("clamp_hi_in")) {
                (Some(lo), Some(hi)) => (
                    PidClamp::Dynamic,
                    vec![error_input, parse_signal(lo), parse_signal(hi)],
                ),
                (None, None) => (
                    PidClamp::Fixed(get("clamp_lo")?, get("clamp_hi")?),
                    vec![error_input],
                ),
                _ => {
                    return Err(format!(
                        "line {}: device '{name}': 'clamp_lo_in'/'clamp_hi_in' must both be \
                             given together (dynamic clamp) or both omitted (fixed clamp= \
                             clamp_lo/clamp_hi)",
                        line_number + 1
                    ))
                }
            };
            Kind::Block(BlockInstance {
                name: name.to_string(),
                kind: BlockKind::Pid { pid, clamp },
                inputs,
                ic: None,
            })
        }
        "vco" => {
            let vco = Vco::new(get("f_min")?, get("f_max")?).map_err(|e| {
                format!(
                    "line {}: device '{name}': invalid vco ({e:?})",
                    line_number + 1
                )
            })?;
            Kind::Block(BlockInstance {
                name: name.to_string(),
                kind: BlockKind::Vco(vco),
                inputs: vec![parse_signal(&get_str("in")?)],
                ic: None,
            })
        }
        // "pwm"/"pspwm": fixed-frequency and frequency+phase+duty active-high-complementary
        // PWM modulators (see `dae_runtime::BlockKind::Pwm`/`PhaseShiftPwm`'s own doc
        // comments for the full design) -- both default `red`/`fed` (dead time, seconds) to
        // 0.0, the ideal gap-free/overlap-free complementary pair.
        "pwm" => {
            let output_names = match fields.get("outputs") {
                Some(names) => {
                    let names: Vec<String> = names.split(',').map(str::to_string).collect();
                    if names.len() != 2 {
                        return Err(format!(
                            "line {}: device '{name}': 'outputs' needs exactly 2 entries \
                                 (main, complement; got {})",
                            line_number + 1,
                            names.len()
                        ));
                    }
                    names
                }
                None => vec![name.to_string(), format!("{name}_comp")],
            };
            Kind::Block(BlockInstance {
                name: name.to_string(),
                kind: BlockKind::Pwm {
                    freq_hz: get("freq")?,
                    red: fields
                        .get("red")
                        .map(|s| {
                            crate::expression::parse_spice_number(s).ok_or_else(|| {
                                format!(
                                    "line {}: device '{name}' field 'red' is not a number",
                                    line_number + 1
                                )
                            })
                        })
                        .transpose()?
                        .unwrap_or(0.0),
                    fed: fields
                        .get("fed")
                        .map(|s| {
                            crate::expression::parse_spice_number(s).ok_or_else(|| {
                                format!(
                                    "line {}: device '{name}' field 'fed' is not a number",
                                    line_number + 1
                                )
                            })
                        })
                        .transpose()?
                        .unwrap_or(0.0),
                    output_names,
                },
                inputs: vec![parse_signal(&get_str("in")?)],
                ic: None,
            })
        }
        "pspwm" => {
            let osc = Vco::new(get("f_min")?, get("f_max")?).map_err(|e| {
                format!(
                    "line {}: device '{name}': invalid pspwm oscillator ({e:?})",
                    line_number + 1
                )
            })?;
            let inputs: Vec<Signal> = get_str("inputs")?.split(',').map(parse_signal).collect();
            if inputs.len() != 3 {
                return Err(format!(
                    "line {}: device '{name}' kind='pspwm' needs 3 inputs \
                         (freq,phase,duty; got {})",
                    line_number + 1,
                    inputs.len()
                ));
            }
            let output_names = match fields.get("outputs") {
                Some(names) => {
                    let names: Vec<String> = names.split(',').map(str::to_string).collect();
                    if names.len() != 2 {
                        return Err(format!(
                            "line {}: device '{name}': 'outputs' needs exactly 2 entries \
                                 (main, complement; got {})",
                            line_number + 1,
                            names.len()
                        ));
                    }
                    names
                }
                None => vec![name.to_string(), format!("{name}_comp")],
            };
            let get_opt = |key: &str| -> Result<f64, String> {
                fields
                    .get(key)
                    .map(|s| {
                        crate::expression::parse_spice_number(s).ok_or_else(|| {
                            format!(
                                "line {}: device '{name}' field '{key}' is not a number",
                                line_number + 1
                            )
                        })
                    })
                    .transpose()
                    .map(|v| v.unwrap_or(0.0))
            };
            Kind::Block(BlockInstance {
                name: name.to_string(),
                kind: BlockKind::PhaseShiftPwm {
                    osc,
                    red: get_opt("red")?,
                    fed: get_opt("fed")?,
                    output_names,
                },
                inputs,
                ic: None,
            })
        }
        "hysteresis" => {
            let hysteresis = Hysteresis::new(get("high")?, get("low")?).map_err(|e| {
                format!(
                    "line {}: device '{name}': invalid hysteresis ({e:?})",
                    line_number + 1
                )
            })?;
            Kind::Block(BlockInstance {
                name: name.to_string(),
                kind: BlockKind::Hysteresis(hysteresis),
                inputs: vec![parse_signal(&get_str("in")?)],
                ic: None,
            })
        }
        "srlatch" => {
            let priority = match fields.get("priority") {
                Some(s) => LatchPriority::from_name(s).ok_or_else(|| {
                    format!(
                        "line {}: device '{name}' field 'priority' must be 'set' or 'reset' \
                         (got '{s}')",
                        line_number + 1
                    )
                })?,
                None => LatchPriority::Set,
            };
            Kind::Block(BlockInstance {
                name: name.to_string(),
                kind: BlockKind::SrLatch { priority },
                inputs: vec![
                    parse_signal(&get_str("set")?),
                    parse_signal(&get_str("reset")?),
                ],
                ic: None,
            })
        }
        "counter" => {
            let modulus = match fields.get("modulus") {
                Some(s) => Some(s.parse::<u32>().map_err(|_| {
                    format!(
                        "line {}: device '{name}' field 'modulus' is not a non-negative integer",
                        line_number + 1
                    )
                })?),
                None => None,
            };
            let mut inputs = vec![parse_signal(&get_str("clk")?)];
            let up_down = fields.contains_key("up_down");
            if up_down {
                inputs.push(parse_signal(&get_str("up_down")?));
            }
            let reset = fields.contains_key("reset");
            if reset {
                inputs.push(parse_signal(&get_str("reset")?));
            }
            Kind::Block(BlockInstance {
                name: name.to_string(),
                kind: BlockKind::Counter {
                    up_down,
                    modulus,
                    reset,
                },
                inputs,
                ic: None,
            })
        }
        "cscript" => {
            let lib = std::path::PathBuf::from(get_str("lib")?);
            let output_names = match fields.get("outputs") {
                Some(names) => names.split(',').map(str::to_string).collect(),
                None => vec![name.to_string()],
            };
            let inputs = match fields.get("inputs") {
                Some(list) => list.split(',').map(parse_signal).collect(),
                None => vec![parse_signal(&get_str("in")?)],
            };
            let sample_time = parse_sample_time(&fields, name, line_number, true, "cscript")?;
            let xc_count = match fields.get("xc_count") {
                Some(s) => s.parse::<usize>().map_err(|_| {
                    format!(
                        "line {}: device '{name}' field 'xc_count' is not a non-negative \
                         integer",
                        line_number + 1
                    )
                })?,
                None => 0,
            };
            Kind::Block(BlockInstance {
                name: name.to_string(),
                kind: BlockKind::CScript {
                    lib,
                    output_names,
                    sample_time,
                    xc_count,
                },
                inputs,
                ic: None,
            })
        }
        "pyblock" => {
            // Same field set as "cscript" above (output_names/inputs/sample_time/xc_count
            // parsing all identical), except `path=` names a `.py` source file instead of a
            // precompiled `.so` -- see BlockKind::PyBlock's own doc comment.
            let path = std::path::PathBuf::from(get_str("path")?);
            let output_names = match fields.get("outputs") {
                Some(names) => names.split(',').map(str::to_string).collect(),
                None => vec![name.to_string()],
            };
            let inputs = match fields.get("inputs") {
                Some(list) => list.split(',').map(parse_signal).collect(),
                None => vec![parse_signal(&get_str("in")?)],
            };
            let sample_time = parse_sample_time(&fields, name, line_number, true, "pyblock")?;
            let xc_count = match fields.get("xc_count") {
                Some(s) => s.parse::<usize>().map_err(|_| {
                    format!(
                        "line {}: device '{name}' field 'xc_count' is not a non-negative \
                         integer",
                        line_number + 1
                    )
                })?,
                None => 0,
            };
            Kind::Block(BlockInstance {
                name: name.to_string(),
                kind: BlockKind::PyBlock {
                    path,
                    output_names,
                    sample_time,
                    xc_count,
                },
                inputs,
                ic: None,
            })
        }
        "pyfunc" => {
            // A genuinely separate contract from "pyblock" above (not a mode of it) -- see
            // BlockKind::PyFunction's own doc comment. `function=` is required (no default):
            // this contract exists specifically for a descriptively-named plain function, not
            // a fixed `output` entry point.
            let path = std::path::PathBuf::from(get_str("path")?);
            let function = get_str("function")?;
            let output_names = match fields.get("outputs") {
                Some(names) => names.split(',').map(str::to_string).collect(),
                None => vec![name.to_string()],
            };
            let inputs = match fields.get("inputs") {
                Some(list) => list.split(',').map(parse_signal).collect(),
                None => vec![parse_signal(&get_str("in")?)],
            };
            let sample_time = parse_sample_time(&fields, name, line_number, false, "pyfunc")?;
            Kind::Block(BlockInstance {
                name: name.to_string(),
                kind: BlockKind::PyFunction {
                    path,
                    function,
                    output_names,
                    sample_time,
                },
                inputs,
                ic: None,
            })
        }
        "octfunc" => {
            // The .m-file counterpart to "pyfunc" above -- identical field set/parsing (see
            // BlockKind::OctFunc's own doc comment): `function=` required, no default,
            // ts=variable rejected the same way and with the same wording (a stateless function
            // call has no instance to remember a next-hit time against).
            let path = std::path::PathBuf::from(get_str("path")?);
            let function = get_str("function")?;
            let output_names = match fields.get("outputs") {
                Some(names) => names.split(',').map(str::to_string).collect(),
                None => vec![name.to_string()],
            };
            let inputs = match fields.get("inputs") {
                Some(list) => list.split(',').map(parse_signal).collect(),
                None => vec![parse_signal(&get_str("in")?)],
            };
            let sample_time = parse_sample_time(&fields, name, line_number, false, "octfunc")?;
            Kind::Block(BlockInstance {
                name: name.to_string(),
                kind: BlockKind::OctFunc {
                    path,
                    function,
                    output_names,
                    sample_time,
                },
                inputs,
                ic: None,
            })
        }
        "octblock" => {
            // The stateful sibling of "octfunc" above (not a mode of it -- see
            // BlockKind::OctBlock's own doc comment): same output_names/inputs/sample_time/
            // xc_count field shape "pyblock" uses (ts=variable allowed), plus `function=`
            // required the way "octfunc"/"pyfunc" both require it -- `path=` here names a
            // *directory* (the file-per-function contract), not a single `.m` file.
            let path = std::path::PathBuf::from(get_str("path")?);
            let function = get_str("function")?;
            let output_names = match fields.get("outputs") {
                Some(names) => names.split(',').map(str::to_string).collect(),
                None => vec![name.to_string()],
            };
            let inputs = match fields.get("inputs") {
                Some(list) => list.split(',').map(parse_signal).collect(),
                None => vec![parse_signal(&get_str("in")?)],
            };
            let sample_time = parse_sample_time(&fields, name, line_number, true, "octblock")?;
            let xc_count = match fields.get("xc_count") {
                Some(s) => s.parse::<usize>().map_err(|_| {
                    format!(
                        "line {}: device '{name}' field 'xc_count' is not a non-negative \
                         integer",
                        line_number + 1
                    )
                })?,
                None => 0,
            };
            Kind::Block(BlockInstance {
                name: name.to_string(),
                kind: BlockKind::OctBlock {
                    path,
                    function,
                    output_names,
                    sample_time,
                    xc_count,
                },
                inputs,
                ic: None,
            })
        }
        "statespace" => {
            let a = parse_matrix_rows(&get_str("a")?, name, "a", line_number)?;
            // `b=`/`c=` accept either their original SISO shorthand (a flat list -- `b=[1,0]`
            // means "one input," `c=[1,0]` means "one output," exactly as before vector
            // signals existed) or a genuine matrix (`b=[[1,0],[0,1]]`, n x p for p inputs;
            // `c=[[1,0]]`, q x n for q outputs) for a real MIMO declaration. Detected the same
            // way `parse_gain_value` detects a matrix: does the field, after stripping its own
            // outer brackets, immediately start with another `[`.
            let b = parse_matrix_or_vector_shorthand(&get_str("b")?, name, "b", line_number, true)?;
            let c =
                parse_matrix_or_vector_shorthand(&get_str("c")?, name, "c", line_number, false)?;
            let p = b.first().map_or(0, |row| row.len());
            let q = c.len();
            // `d=` defaults to an all-zero q x p matrix when omitted (generalizing the old
            // default of 0.0 cleanly); given as a matrix (`d=[[..],..]`) for MIMO, or a bare
            // scalar only when the system is genuinely 1x1 (SISO) -- a lone scalar has no
            // unambiguous placement in a larger D matrix, so it's rejected rather than guessed
            // at once q>1 or p>1.
            let d = match fields.get("d") {
                None => vec![vec![0.0; p]; q],
                Some(text) if text.trim().starts_with('[') => {
                    parse_matrix_rows(text, name, "d", line_number)?
                }
                Some(text) => {
                    if q != 1 || p != 1 {
                        return Err(format!(
                            "line {}: device '{name}' field 'd' is a bare scalar, but this \
                             system has {q} output(s) and {p} input(s) -- declare \
                             'd=[[...],...]' ({q}x{p}) for a MIMO system, a bare scalar is only \
                             valid for a 1x1 (SISO) one",
                            line_number + 1
                        ));
                    }
                    let v: f64 = text.trim().parse().map_err(|_| {
                        format!(
                            "line {}: device '{name}' field 'd' is not a number",
                            line_number + 1
                        )
                    })?;
                    vec![vec![v]]
                }
            };
            // No `e=` field exposed at the CLI level yet, so this is always the trivial
            // (always-valid) e=None case -- StateSpace::new still runs the same check every
            // other block-kind constructor here does, so a future `e=` field only has to
            // add parsing, not a new validation path.
            let ss = StateSpace::new(a, b, c, d, None).map_err(|e| {
                format!(
                    "line {}: device '{name}': invalid statespace ({e:?})",
                    line_number + 1
                )
            })?;
            // `in=<signal>` (SISO shorthand, p must be 1) or `inputs=<signal>,<signal>,...`
            // (exactly p entries, each independently scalar or vector -- flattened by
            // `dae-runtime`'s own evaluate_blocks into the u vector `StateSpace::rk4_step`
            // expects; the *total* flattened length must equal p, checked there, not here,
            // since arity from a vector-valued upstream signal isn't knowable from netlist text
            // alone).
            let inputs = match fields.get("inputs") {
                Some(list) => list.split(',').map(parse_signal).collect(),
                None => vec![parse_signal(&get_str("in")?)],
            };
            Kind::Block(BlockInstance {
                name: name.to_string(),
                kind: BlockKind::StateSpace(ss),
                inputs,
                ic: None,
            })
        }
        "tf" => {
            let num = parse_vector(&get_str("num")?, name, "num", line_number)?;
            let den = parse_vector(&get_str("den")?, name, "den", line_number)?;
            let tf = TransferFunction::new(num, den).map_err(|e| {
                format!(
                    "line {}: device '{name}': invalid transfer function ({e:?})",
                    line_number + 1
                )
            })?;
            Kind::Block(BlockInstance {
                name: name.to_string(),
                kind: BlockKind::TransferFunction(tf),
                inputs: vec![parse_signal(&get_str("in")?)],
                ic: None,
            })
        }
        "discretestatespace" => {
            let a = parse_matrix_rows(&get_str("a")?, name, "a", line_number)?;
            let b = parse_matrix_or_vector_shorthand(&get_str("b")?, name, "b", line_number, true)?;
            let c =
                parse_matrix_or_vector_shorthand(&get_str("c")?, name, "c", line_number, false)?;
            let p = b.first().map_or(0, |row| row.len());
            let q = c.len();
            let d = match fields.get("d") {
                None => vec![vec![0.0; p]; q],
                Some(text) if text.trim().starts_with('[') => {
                    parse_matrix_rows(text, name, "d", line_number)?
                }
                Some(text) => {
                    if q != 1 || p != 1 {
                        return Err(format!(
                            "line {}: device '{name}' field 'd' is a bare scalar, but this \
                             system has {q} output(s) and {p} input(s) -- declare \
                             'd=[[...],...]' ({q}x{p}) for a MIMO system, a bare scalar is only \
                             valid for a 1x1 (SISO) one",
                            line_number + 1
                        ));
                    }
                    let v: f64 = text.trim().parse().map_err(|_| {
                        format!(
                            "line {}: device '{name}' field 'd' is not a number",
                            line_number + 1
                        )
                    })?;
                    vec![vec![v]]
                }
            };
            let ss = StateSpace::new(a, b, c, d, None).map_err(|e| {
                format!(
                    "line {}: device '{name}': invalid discrete statespace ({e:?})",
                    line_number + 1
                )
            })?;
            let sample_time = parse_required_periodic_sample_time(&fields, name, line_number)?;
            let inputs = match fields.get("inputs") {
                Some(list) => list.split(',').map(parse_signal).collect(),
                None => vec![parse_signal(&get_str("in")?)],
            };
            Kind::Block(BlockInstance {
                name: name.to_string(),
                kind: BlockKind::DiscreteStateSpace { ss, sample_time },
                inputs,
                ic: None,
            })
        }
        "discretetf" => {
            let num = parse_vector(&get_str("num")?, name, "num", line_number)?;
            let den = parse_vector(&get_str("den")?, name, "den", line_number)?;
            let tf = TransferFunction::new(num, den).map_err(|e| {
                format!(
                    "line {}: device '{name}': invalid discrete transfer function ({e:?})",
                    line_number + 1
                )
            })?;
            let sample_time = parse_required_periodic_sample_time(&fields, name, line_number)?;
            Kind::Block(BlockInstance {
                name: name.to_string(),
                kind: BlockKind::DiscreteTransferFunction { tf, sample_time },
                inputs: vec![parse_signal(&get_str("in")?)],
                ic: None,
            })
        }
        "discretepid" => {
            let sample_time = parse_required_periodic_sample_time(&fields, name, line_number)?;
            let period = match sample_time {
                SampleTimeSpec::Periodic { period, .. } => period,
                SampleTimeSpec::Variable => {
                    unreachable!("parse_required_periodic_sample_time already rejected ts=variable")
                }
            };
            let method_name = fields
                .get("integration_method")
                .map(String::as_str)
                .unwrap_or("forward");
            let method = DiscreteIntegrationMethod::from_name(method_name).ok_or_else(|| {
                format!(
                    "line {}: device '{name}': unknown integration_method '{method_name}' \
                     (expected 'forward', 'backward', or 'trapezoidal')",
                    line_number + 1
                )
            })?;
            let pid = DiscretePid {
                kp: get("kp")?,
                ki: get("ki")?,
                kd: get("kd")?,
                n: get("n")?,
                period,
                method,
            };
            let error_input = parse_signal(&get_str("in")?);
            let (clamp, inputs) = match (fields.get("clamp_lo_in"), fields.get("clamp_hi_in")) {
                (Some(lo), Some(hi)) => (
                    PidClamp::Dynamic,
                    vec![error_input, parse_signal(lo), parse_signal(hi)],
                ),
                (None, None) => (
                    PidClamp::Fixed(get("clamp_lo")?, get("clamp_hi")?),
                    vec![error_input],
                ),
                _ => {
                    return Err(format!(
                        "line {}: device '{name}': 'clamp_lo_in'/'clamp_hi_in' must both be \
                             given together (dynamic clamp) or both omitted (fixed clamp= \
                             clamp_lo/clamp_hi)",
                        line_number + 1
                    ))
                }
            };
            Kind::Block(BlockInstance {
                name: name.to_string(),
                kind: BlockKind::DiscretePid {
                    pid,
                    clamp,
                    sample_time,
                },
                inputs,
                ic: None,
            })
        }
        "product" => Kind::Block(BlockInstance {
            name: name.to_string(),
            kind: BlockKind::Product,
            inputs: get_str("inputs")?.split(',').map(parse_signal).collect(),
            ic: None,
        }),
        "saturation" => Kind::Block(BlockInstance {
            name: name.to_string(),
            kind: BlockKind::Saturation(get("limit")?),
            inputs: vec![parse_signal(&get_str("in")?)],
            ic: None,
        }),
        "table" => {
            let points = parse_xy_points(&get_str("points")?, name, "points", line_number)?;
            Kind::Block(BlockInstance {
                name: name.to_string(),
                kind: BlockKind::Table(points),
                inputs: vec![parse_signal(&get_str("in")?)],
                ic: None,
            })
        }
        "phys2sig" => {
            let target = match (fields.get("node"), fields.get("branch")) {
                (Some(node), None) => Phys2SigTarget::Voltage(node.clone()),
                (None, Some(branch)) => Phys2SigTarget::Current(branch.clone()),
                (Some(_), Some(_)) => {
                    return Err(format!(
                        "line {}: device '{name}': 'node' and 'branch' are mutually \
                             exclusive (a phys2sig reads either a node voltage or a branch \
                             current, never both)",
                        line_number + 1
                    ))
                }
                (None, None) => {
                    return Err(format!(
                        "line {}: device '{name}' kind='phys2sig' needs 'node=<name>' (reads \
                             V(node)) or 'branch=<name>' (reads I(branch))",
                        line_number + 1
                    ))
                }
            };
            Kind::Block(BlockInstance {
                name: name.to_string(),
                kind: BlockKind::Phys2Sig(target),
                inputs: Vec::new(),
                ic: None,
            })
        }
        "sig2phys" => {
            let domain = match get_str("domain")?.as_str() {
                "voltage" => PhysicalDomain::Voltage,
                "current" => PhysicalDomain::Current,
                other => {
                    return Err(format!(
                        "line {}: device '{name}' field 'domain' must be 'voltage' or \
                             'current' (got '{other}')",
                        line_number + 1
                    ))
                }
            };
            Kind::Block(BlockInstance {
                name: name.to_string(),
                kind: BlockKind::Sig2Phys { domain },
                inputs: vec![parse_signal(&get_str("in")?)],
                ic: None,
            })
        }
        "clarke" | "clarkeinv" | "park" | "parkinv" | "clarkepark" | "clarkeparkinv" => {
            let ct = match kind {
                "clarke" => CoordinateTransform::Clarke,
                "clarkeinv" => CoordinateTransform::ClarkeInv,
                "park" => CoordinateTransform::Park,
                "parkinv" => CoordinateTransform::ParkInv,
                "clarkepark" => CoordinateTransform::ClarkePark,
                "clarkeparkinv" => CoordinateTransform::ClarkeParkInv,
                _ => unreachable!("matched above"),
            };
            let inputs: Vec<Signal> = get_str("inputs")?.split(',').map(parse_signal).collect();
            if inputs.len() != ct.input_count() {
                return Err(format!(
                    "line {}: device '{name}' kind='{kind}' needs {} inputs (got {})",
                    line_number + 1,
                    ct.input_count(),
                    inputs.len()
                ));
            }
            let output_names = match fields.get("outputs") {
                Some(names) => {
                    let names: Vec<String> = names.split(',').map(str::to_string).collect();
                    if names.len() != 3 {
                        return Err(format!(
                            "line {}: device '{name}': 'outputs' needs exactly 3 entries \
                                 (got {})",
                            line_number + 1,
                            names.len()
                        ));
                    }
                    names
                }
                // Default: block's own name aliases the first (primary) output, same as
                // `kind=cscript`'s default; the other two get readable auto-generated names
                // from this transform's own conventional output names (e.g. `<name>_beta`).
                None => {
                    let suffixes = ct.output_names();
                    std::iter::once(name.to_string())
                        .chain(suffixes[1..].iter().map(|s| format!("{name}_{s}")))
                        .collect()
                }
            };
            Kind::Block(BlockInstance {
                name: name.to_string(),
                kind: BlockKind::CoordinateTransform {
                    kind: ct,
                    output_names,
                },
                inputs,
                ic: None,
            })
        }
        "pmsm" => {
            let pmsm = continuous_blocks::Pmsm::new(
                get("r_s")?,
                get("l_d")?,
                get("l_q")?,
                get("lambda_pm")?,
                get("pole_pairs")?,
                get("inertia")?,
                get("friction")?,
            )
            .map_err(|e| {
                format!(
                    "line {}: device '{name}': invalid pmsm ({e:?})",
                    line_number + 1
                )
            })?;
            let inputs: Vec<Signal> = get_str("inputs")?.split(',').map(parse_signal).collect();
            if inputs.len() != 3 {
                return Err(format!(
                    "line {}: device '{name}' kind='pmsm' needs 3 inputs (vd,vq,t_load; \
                         got {})",
                    line_number + 1,
                    inputs.len()
                ));
            }
            let output_names = match fields.get("outputs") {
                Some(names) => {
                    let names: Vec<String> = names.split(',').map(str::to_string).collect();
                    if names.len() != 4 {
                        return Err(format!(
                            "line {}: device '{name}': 'outputs' needs exactly 4 entries \
                                 (got {})",
                            line_number + 1,
                            names.len()
                        ));
                    }
                    names
                }
                // Default: block's own name aliases the first (primary) output (`id`), same
                // convention as `kind=cscript`/`kind=clarke`; the other three get readable
                // auto-generated names.
                None => {
                    let suffixes = ["id", "iq", "omega_m", "theta_e"];
                    std::iter::once(name.to_string())
                        .chain(suffixes[1..].iter().map(|s| format!("{name}_{s}")))
                        .collect()
                }
            };
            Kind::Block(BlockInstance {
                name: name.to_string(),
                kind: BlockKind::Pmsm { pmsm, output_names },
                inputs,
                ic: None,
            })
        }
        other => {
            // Not one of the block kinds above: try the real-valued waveform-arithmetic
            // function library (cos, sin, exp, sqrt, atan2, hypot, if, limit, ...) before
            // giving up — see `continuous_blocks::waveform_arithmetic` for the full list.
            if let Some(f) = continuous_blocks::MathFn1::from_name(other) {
                Kind::Block(BlockInstance {
                    name: name.to_string(),
                    kind: BlockKind::MathFn1(f),
                    inputs: vec![parse_signal(&get_str("in")?)],
                    ic: None,
                })
            } else if let Some(f) = continuous_blocks::MathFn2::from_name(other) {
                Kind::Block(BlockInstance {
                    name: name.to_string(),
                    kind: BlockKind::MathFn2(f),
                    inputs: vec![
                        parse_signal(&get_str("in1")?),
                        parse_signal(&get_str("in2")?),
                    ],
                    ic: None,
                })
            } else if let Some(f) = continuous_blocks::MathFn3::from_name(other) {
                Kind::Block(BlockInstance {
                    name: name.to_string(),
                    kind: BlockKind::MathFn3(f),
                    inputs: vec![
                        parse_signal(&get_str("in1")?),
                        parse_signal(&get_str("in2")?),
                        parse_signal(&get_str("in3")?),
                    ],
                    ic: None,
                })
            } else if let Some(op) = LogicOp::from_name(other) {
                let inputs = if op.is_unary() {
                    vec![parse_signal(&get_str("in")?)]
                } else {
                    let list = get_str("inputs")?;
                    let parsed: Vec<Signal> = list.split(',').map(parse_signal).collect();
                    if parsed.len() < 2 {
                        return Err(format!(
                            "line {}: device '{name}': kind={other} needs at least 2 \
                             comma-separated inputs= entries (got {})",
                            line_number + 1,
                            parsed.len()
                        ));
                    }
                    parsed
                };
                Kind::Block(BlockInstance {
                    name: name.to_string(),
                    kind: BlockKind::LogicGate(op),
                    inputs,
                    ic: None,
                })
            } else if let Some(kind) = FlipFlopKind::from_name(other) {
                let mut inputs = vec![parse_signal(&get_str("clk")?)];
                match kind {
                    FlipFlopKind::D => inputs.push(parse_signal(&get_str("d")?)),
                    FlipFlopKind::T => inputs.push(parse_signal(&get_str("t")?)),
                    FlipFlopKind::Jk => {
                        inputs.push(parse_signal(&get_str("j")?));
                        inputs.push(parse_signal(&get_str("k")?));
                    }
                }
                let reset = fields.contains_key("reset");
                if reset {
                    inputs.push(parse_signal(&get_str("reset")?));
                }
                Kind::Block(BlockInstance {
                    name: name.to_string(),
                    kind: BlockKind::FlipFlop { kind, reset },
                    inputs,
                    ic: None,
                })
            } else {
                return Err(format!(
                    "line {}: unknown device kind '{other}'",
                    line_number + 1
                ));
            }
        }
    };

    let entry = match entry {
        Kind::Block(mut block) => {
            block.ic = parse_block_initial_condition(&block.kind, &fields, name, line_number)?;
            Kind::Block(block)
        }
        other => other,
    };

    // Only now, with every conditional lookup done, is a field nobody asked for a field this
    // line would have silently dropped. The same `line N: device '<name>' unknown field` shape
    // as the device-card check in `builder.rs`, so a bad field reads the same on either kind
    // of line. No block kind forwards open-ended user parameters through its fields (the
    // `cscript`/`pyblock`/`octblock` escape hatches take theirs from their own library or
    // script, not the netlist line), so no kind is exempt.
    if let Some((stray, accepted)) = fields.unread() {
        return Err(format!(
            "line {}: device '{name}' unknown field '{stray}' (kind={kind} accepts only: {})",
            line_number + 1,
            accepted.join(", ")
        ));
    }
    Ok(entry)
}

/// Resolves a block's `ic=` (and, for `kind=tf`/`kind=discretetf`, `y0=`) into
/// [`BlockInstance::ic`]'s already-validated state vector — see that field's own doc comment
/// for the per-kind layout. Runs once, after the block's own `kind=` arm has built it, so every
/// check below has the finished block (its state count, its `ki`, its `modulus`) to check
/// against, and so no individual arm has to know initial conditions exist.
///
/// An `ic=` on a kind with no state of its own to start is rejected rather than dropped: a
/// silently ignored initial condition is a run that starts somewhere other than where its
/// author believes, with nothing in the output to say so.
fn parse_block_initial_condition(
    kind: &BlockKind,
    fields: &Fields,
    name: &str,
    line_number: usize,
) -> Result<Option<Vec<f64>>, String> {
    let line = line_number + 1;
    let ic_text = fields.get("ic");
    let y0_text = fields.get("y0");
    let accepts_y0 = matches!(
        kind,
        BlockKind::TransferFunction(_) | BlockKind::DiscreteTransferFunction { .. }
    );
    if y0_text.is_some() && !accepts_y0 {
        return Err(format!(
            "line {line}: device '{name}' field 'y0' is only valid on kind=tf/kind=discretetf \
             (a settled output to start from) -- use 'ic' for this kind's initial condition"
        ));
    }
    if ic_text.is_some() && y0_text.is_some() {
        return Err(format!(
            "line {line}: device '{name}': 'ic' (the state vector) and 'y0' (the settled \
             output) both set an initial condition -- give one or the other"
        ));
    }

    let finite = |values: Vec<f64>| -> Result<Vec<f64>, String> {
        match values.iter().find(|v| !v.is_finite()) {
            Some(v) => Err(format!(
                "line {line}: device '{name}' initial condition must be finite (got {v})"
            )),
            None => Ok(values),
        }
    };
    // `ic=` as a state vector: a Python-style list, or a bare number for a one-state block.
    let state_vector = |text: &str, states: usize| -> Result<Vec<f64>, String> {
        let values = if text.trim().starts_with('[') {
            parse_vector(text, name, "ic", line_number)?
        } else {
            vec![
                crate::expression::parse_spice_number(text.trim()).ok_or_else(|| {
                    format!("line {line}: device '{name}' field 'ic' is not a number")
                })?,
            ]
        };
        if values.len() != states {
            return Err(format!(
                "line {line}: device '{name}' field 'ic' has {} value(s), but this block has \
                 {states} state(s)",
                values.len()
            ));
        }
        finite(values)
    };
    let scalar = |text: &str, key: &str| -> Result<f64, String> {
        let v = crate::expression::parse_spice_number(text.trim())
            .ok_or_else(|| format!("line {line}: device '{name}' field '{key}' is not a number"))?;
        finite(vec![v]).map(|v| v[0])
    };
    let settled = |result: Result<Vec<f64>, SettledStateError>, key: &str, what: &str| {
        result.map_err(|e| match e {
            SettledStateError::NoStates => format!(
                "line {line}: device '{name}' field '{key}': this {what} has no state to \
                 initialize (its denominator is a constant)"
            ),
            SettledStateError::ZeroDcNumerator => format!(
                "line {line}: device '{name}' field '{key}': this {what}'s numerator is zero \
                 at DC, so its settled output is always 0 and no state holds the requested one"
            ),
        })
    };

    let Some(ic_text) = ic_text else {
        return match (kind, y0_text) {
            (BlockKind::TransferFunction(tf), Some(y0)) => settled(
                tf.settled_state(scalar(y0, "y0")?),
                "y0",
                "transfer function",
            )
            .map(Some),
            (BlockKind::DiscreteTransferFunction { tf, .. }, Some(y0)) => settled(
                tf.settled_state_discrete(scalar(y0, "y0")?),
                "y0",
                "transfer function",
            )
            .map(Some),
            _ => Ok(None),
        };
    };

    let ic = match kind {
        BlockKind::StateSpace(ss) | BlockKind::DiscreteStateSpace { ss, .. } => {
            state_vector(ic_text, ss.states())?
        }
        BlockKind::TransferFunction(tf) | BlockKind::DiscreteTransferFunction { tf, .. } => {
            state_vector(ic_text, tf.den.len() - 1)?
        }
        BlockKind::Pid { pid, .. } => {
            if pid.ki == 0.0 {
                return Err(format!(
                    "line {line}: device '{name}' field 'ic' pre-loads the integrator, but this \
                     PID has ki=0 -- there is no integrator to hold it"
                ));
            }
            settled(
                pid.to_transfer_function()
                    .settled_state(scalar(ic_text, "ic")?),
                "ic",
                "PID",
            )?
        }
        BlockKind::DiscretePid { pid, .. } => {
            if pid.ki == 0.0 {
                return Err(format!(
                    "line {line}: device '{name}' field 'ic' pre-loads the integrator, but this \
                     PID has ki=0 -- there is no integrator to hold it"
                ));
            }
            vec![scalar(ic_text, "ic")? / pid.ki]
        }
        BlockKind::Vco(_) | BlockKind::PhaseShiftPwm { .. } => {
            let phase = scalar(ic_text, "ic")?;
            if !(0.0..1.0).contains(&phase) {
                return Err(format!(
                    "line {line}: device '{name}' field 'ic' is the initial phase in cycles and \
                     must satisfy 0 <= ic < 1 (got {phase})"
                ));
            }
            vec![phase]
        }
        BlockKind::Pmsm { .. } => state_vector(ic_text, 4)?,
        BlockKind::Hysteresis(_) | BlockKind::SrLatch { .. } | BlockKind::FlipFlop { .. } => {
            match ic_text.trim() {
                "0" => vec![0.0],
                "1" => vec![1.0],
                other => {
                    return Err(format!(
                        "line {line}: device '{name}' field 'ic' is the initial logic output \
                         and must be 0 or 1 (got '{other}')"
                    ))
                }
            }
        }
        BlockKind::Counter { modulus, .. } => {
            let count = ic_text.trim().parse::<i64>().map_err(|_| {
                format!("line {line}: device '{name}' field 'ic' is not an integer")
            })?;
            if let Some(m) = modulus {
                if count < 0 || count >= i64::from(*m) {
                    return Err(format!(
                        "line {line}: device '{name}' field 'ic' must satisfy 0 <= ic < \
                         modulus ({m}) (got {count})"
                    ));
                }
            }
            vec![count as f64]
        }
        _ => {
            return Err(format!(
                "line {line}: device '{name}' field 'ic': this kind has no state to \
                 initialize -- 'ic' is accepted on statespace, tf, pid, discretestatespace, \
                 discretetf, discretepid, vco, pspwm, pmsm, hysteresis, srlatch, the \
                 flip-flops, and counter"
            ))
        }
    };
    Ok(Some(ic))
}
