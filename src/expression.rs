use std::collections::{BTreeMap, BTreeSet};
use std::fmt;
use std::ops::{Add, Mul, Neg, Sub};

/// A small symbolic expression tree used in MNA stamps.
#[derive(Debug, Clone, PartialEq)]
pub enum Expression {
    /// A numeric constant.
    Constant(f64),
    /// A named component, parameter, source value, or duty ratio.
    Symbol(String),
    /// A sum.
    Add(Vec<Expression>),
    /// A product.
    Multiply(Vec<Expression>),
    /// A reciprocal.
    Reciprocal(Box<Expression>),
    /// A square root.
    Sqrt(Box<Expression>),
}

/// The canonical spelling of a symbol, element, or node name: ASCII upper case.
///
/// SPICE names are case-insensitive, so two spellings that differ only in case name the same
/// thing. This is the single place that decides what "the same thing" means, so that every map
/// keyed by a name agrees with every lookup into it.
pub(crate) fn normalize_symbol(name: &str) -> String {
    name.to_ascii_uppercase()
}

/// Resolves a symbol name against a value map, case-insensitively, without iterating it.
///
/// **The one symbol lookup in this crate.** [`Expression::evaluate`] and
/// [`crate::EvaluationCache`] both call it, which is the point: when they resolved symbols
/// separately they disagreed, the evaluator reading a symbol case-insensitively while the cache
/// compared it exactly — so for a netlist whose device reference and `.param` differed only in
/// case, the cache missed on every step of the whole run and reported nothing (#88).
///
/// `None` means the map does not define the symbol. That is an answer, not a sentinel: the cache
/// stores it and compares it like any other, because "the environment has no value for this
/// symbol" is a stable state a run can legitimately sit in, and it has to stay distinguishable
/// from "nothing has been evaluated yet".
///
/// The exact `get` comes first so a map already keyed as the symbol is spelled costs one lookup;
/// otherwise one more lookup on the canonical spelling finds it in a canonically keyed map, which
/// is what [`crate::MnaSystem::evaluate`] builds. Neither path walks the map, which is what #82
/// asked for: the previous fallback was a linear scan with `eq_ignore_ascii_case` on the normal
/// resolving path, unbounded in the size of the map.
///
/// The canonical spelling is built on the stack for any name up to
/// `INLINE_SYMBOL_BYTES` bytes, rather than as a `String`. This runs for every symbol of every
/// evaluated cell on every step, and a name spelled other than canonically -- a device's
/// `{name}_Ioff`, say, which no netlist spells in capitals -- allocated a `String` here each
/// time, which made a step the cache answers allocate in proportion to the number of devices
/// (#94). A longer name still takes the allocating path; it finds the same entry.
pub(crate) fn resolve_symbol(values: &BTreeMap<String, f64>, name: &str) -> Option<f64> {
    if let Some(value) = values.get(name) {
        return Some(*value);
    }
    // `normalize_symbol(name) == name` exactly when nothing in it is ASCII lower case.
    if !name.bytes().any(|byte| byte.is_ascii_lowercase()) {
        return None;
    }
    if name.len() <= INLINE_SYMBOL_BYTES {
        let mut buffer = [0u8; INLINE_SYMBOL_BYTES];
        let canonical = &mut buffer[..name.len()];
        canonical.copy_from_slice(name.as_bytes());
        // The same mapping `normalize_symbol` applies, and it changes only ASCII bytes, so the
        // bytes stay valid UTF-8.
        canonical.make_ascii_uppercase();
        let canonical = std::str::from_utf8(canonical).expect("ASCII case mapping keeps UTF-8");
        return values.get(canonical).copied();
    }
    values.get(&normalize_symbol(name)).copied()
}

/// The longest symbol name [`resolve_symbol`] canonicalizes without allocating. Generous for a
/// SPICE name: device names with their `_Ioff` suffix are a dozen bytes.
const INLINE_SYMBOL_BYTES: usize = 64;

impl Expression {
    /// Additive identity.
    pub const fn zero() -> Self {
        Self::Constant(0.0)
    }

    /// Multiplicative identity.
    pub const fn one() -> Self {
        Self::Constant(1.0)
    }

    /// Creates a symbol.
    pub fn symbol(name: impl Into<String>) -> Self {
        Self::Symbol(name.into())
    }

    /// Creates `1 / self`.
    pub fn reciprocal(self) -> Self {
        match self {
            Self::Constant(value) => Self::Constant(1.0 / value),
            // 1/(1/x) = x. Without this, repeated symbolic elimination (each
            // pivot normalizes a row by its own reciprocal) builds deeply
            // nested reciprocal chains that never combine with the plain
            // occurrences of the same sub-expression elsewhere, which in turn
            // defeats the like-term cancellation in `Add`/`Mul` below.
            Self::Reciprocal(inner) => *inner,
            other => Self::Reciprocal(Box::new(other)),
        }
    }

    /// Creates `sqrt(self)`.
    pub fn sqrt(self) -> Self {
        match self {
            Self::Constant(value) if value >= 0.0 => Self::Constant(value.sqrt()),
            other => Self::Sqrt(Box::new(other)),
        }
    }

    /// Returns true for an exact zero constant.
    pub fn is_zero(&self) -> bool {
        matches!(self, Self::Constant(value) if *value == 0.0)
    }

    /// Evaluates the expression using symbol values.
    ///
    /// Symbols resolve through this module's `resolve_symbol`, which is also what
    /// [`crate::EvaluationCache`] uses — see that function for why there is only one of it.
    pub fn evaluate(&self, values: &BTreeMap<String, f64>) -> Result<f64, EvaluationError> {
        match self {
            Self::Constant(value) => Ok(*value),
            Self::Symbol(name) => resolve_symbol(values, name)
                .ok_or_else(|| EvaluationError::MissingSymbol(name.clone())),
            Self::Add(terms) => terms
                .iter()
                .try_fold(0.0, |sum, term| Ok(sum + term.evaluate(values)?)),
            Self::Multiply(factors) => factors.iter().try_fold(1.0, |product, factor| {
                Ok(product * factor.evaluate(values)?)
            }),
            Self::Reciprocal(value) => {
                let denominator = value.evaluate(values)?;
                if denominator == 0.0 {
                    Err(EvaluationError::DivisionByZero)
                } else {
                    Ok(1.0 / denominator)
                }
            }
            Self::Sqrt(value) => {
                let radicand = value.evaluate(values)?;
                if radicand < 0.0 {
                    Err(EvaluationError::NegativeSquareRoot(radicand))
                } else {
                    Ok(radicand.sqrt())
                }
            }
        }
    }

    /// Collects all symbol names used by the expression.
    pub fn symbols(&self) -> BTreeSet<String> {
        let mut result = BTreeSet::new();
        self.collect_symbols(&mut result);
        result
    }

    fn collect_symbols(&self, result: &mut BTreeSet<String>) {
        match self {
            Self::Symbol(name) => {
                result.insert(name.clone());
            }
            Self::Add(values) | Self::Multiply(values) => {
                for value in values {
                    value.collect_symbols(result);
                }
            }
            Self::Reciprocal(value) | Self::Sqrt(value) => value.collect_symbols(result),
            Self::Constant(_) => {}
        }
    }

    pub(crate) fn parse_scalar(raw: &str) -> Result<Self, String> {
        let trimmed = raw
            .trim()
            .trim_matches(|c| matches!(c, '{' | '}' | '\'' | '"'));
        if trimmed.is_empty() {
            return Err("empty scalar value".into());
        }
        // Arithmetic first when an operator is present: the number grammar ignores whatever
        // follows a magnitude suffix (`10kOhm` is `10k`), so it would read `1k*rbase` as `1000`
        // and drop the rest without a word (#125).
        if has_operator(trimmed) {
            return Arithmetic::parse(trimmed).map_err(|message| arithmetic_error(raw, &message));
        }
        match parse_spice_number(trimmed) {
            Some(value) => Ok(Self::Constant(value)),
            // Before the symbol fallback: `nan` and `inf` are simple symbols by spelling, so
            // without this they would be read as the names of parameters nothing declares and
            // reported, much later and somewhere else, as a missing symbol called `nan`.
            None if is_non_finite_number(trimmed) => Err(format!(
                "value '{trimmed}' is not a finite number; a netlist value must be finite (an \
                 open branch is written by leaving the device out, not by an infinite value)"
            )),
            // The symbol keeps the spelling the card was written with, deliberately: a
            // `Expression::Symbol` name is rendered into the equations this crate publishes
            // (`to_string_system`, the generated notebooks and reports) and is matched by name
            // against block names by a consumer, so canonicalizing it here would rewrite
            // readable output and a cross-crate contract. The case-insensitivity a netlist
            // needs lives in `resolve_symbol` instead, which canonicalizes the *lookup*.
            None if is_simple_symbol(trimmed) => Ok(Self::Symbol(trimmed.to_string())),
            // Arithmetic, as `.param pw={duty*tper-2*td}` writes it (#125). Tried last, so
            // nothing the two arms above accepted is read any differently.
            None => Arithmetic::parse(trimmed).map_err(|message| arithmetic_error(raw, &message)),
        }
    }
}

fn arithmetic_error(raw: &str, message: &str) -> String {
    format!(
        "unsupported scalar expression '{raw}': {message}; a value is a number, a symbol, or \
         arithmetic over them with + - * / ( ) and sqrt()"
    )
}

/// Whether `value` holds an operator, as opposed to only a number's own sign characters: a
/// leading sign, or the sign of an exponent (`1e-3`, `2.5E+6`).
fn has_operator(value: &str) -> bool {
    let bytes = value.as_bytes();
    bytes.iter().enumerate().any(|(index, byte)| match byte {
        b'*' | b'/' | b'(' | b')' | b'^' => true,
        b'+' | b'-' if index > 0 => {
            let exponent_sign = matches!(bytes[index - 1], b'e' | b'E')
                && index >= 2
                && (bytes[index - 2].is_ascii_digit() || bytes[index - 2] == b'.');
            !exponent_sign
        }
        _ => false,
    })
}

/// The arithmetic a netlist value may be written in: `+ - * /`, parentheses, a sign, and
/// `sqrt()`, over SPICE numbers and symbols (#125).
///
/// The result is the same symbolic [`Expression`] the stamps build, made with its own
/// operators, so a `.param` written `{rbase*2}` reaches the equations as `2*rbase` rather than
/// as a number folded at parse time. Constants meeting constants do fold, as they do anywhere
/// in this crate. Anything else -- `**`, `^`, another function, a comparison -- is refused
/// with the position it was found at, never dropped.
struct Arithmetic<'a> {
    source: &'a str,
    position: usize,
}

impl<'a> Arithmetic<'a> {
    fn parse(source: &'a str) -> Result<Expression, String> {
        let mut parser = Self {
            source,
            position: 0,
        };
        let expression = parser.sum()?;
        parser.skip_space();
        match parser.peek() {
            // Folding constants can overflow where no single number did: `1e308*10`.
            None if matches!(expression, Expression::Constant(value) if !value.is_finite()) => {
                Err("the value is not a finite number".into())
            }
            None => Ok(expression),
            Some(character) => Err(parser.unexpected(character)),
        }
    }

    fn peek(&self) -> Option<char> {
        self.source[self.position..].chars().next()
    }

    fn skip_space(&mut self) {
        while self.peek().is_some_and(char::is_whitespace) {
            self.position += 1;
        }
    }

    fn unexpected(&self, character: char) -> String {
        let rest = &self.source[self.position..];
        if rest.starts_with("**") || character == '^' {
            return "exponentiation is not supported".into();
        }
        format!("unexpected '{character}' at column {}", self.position + 1)
    }

    /// `term (('+' | '-') term)*`
    fn sum(&mut self) -> Result<Expression, String> {
        let mut value = self.product()?;
        loop {
            self.skip_space();
            match self.peek() {
                Some('+') => {
                    self.position += 1;
                    value = value + self.product()?;
                }
                Some('-') => {
                    self.position += 1;
                    value = value - self.product()?;
                }
                _ => return Ok(value),
            }
        }
    }

    /// `factor (('*' | '/') factor)*`
    fn product(&mut self) -> Result<Expression, String> {
        let mut value = self.signed()?;
        loop {
            self.skip_space();
            match self.peek() {
                Some('*') if !self.source[self.position..].starts_with("**") => {
                    self.position += 1;
                    value = value * self.signed()?;
                }
                Some('/') => {
                    self.position += 1;
                    let divisor = self.signed()?;
                    value = match (value, divisor) {
                        (_, divisor) if divisor.is_zero() => return Err("division by zero".into()),
                        // Divided, not multiplied by a reciprocal: `6/3` is `2` exactly.
                        (Expression::Constant(left), Expression::Constant(right)) => {
                            Expression::Constant(left / right)
                        }
                        (value, divisor) => value * divisor.reciprocal(),
                    };
                }
                _ => return Ok(value),
            }
        }
    }

    /// `('-' | '+') signed | atom`
    fn signed(&mut self) -> Result<Expression, String> {
        self.skip_space();
        match self.peek() {
            Some('-') => {
                self.position += 1;
                Ok(-self.signed()?)
            }
            Some('+') => {
                self.position += 1;
                self.signed()
            }
            _ => self.atom(),
        }
    }

    /// A number, a symbol, `sqrt(sum)`, or `(sum)`.
    fn atom(&mut self) -> Result<Expression, String> {
        self.skip_space();
        let start = self.position;
        match self.peek() {
            Some('(') => {
                self.position += 1;
                let inner = self.sum()?;
                self.close()?;
                Ok(inner)
            }
            Some(c) if c.is_ascii_digit() || c == '.' => {
                self.number_token();
                let token = &self.source[start..self.position];
                parse_spice_number(token)
                    .map(Expression::Constant)
                    .ok_or_else(|| format!("'{token}' is not a finite number"))
            }
            Some(c) if c.is_ascii_alphabetic() || c == '_' => {
                while self
                    .peek()
                    .is_some_and(|c| c.is_ascii_alphanumeric() || matches!(c, '_' | '$' | '.'))
                {
                    self.position += 1;
                }
                let name = &self.source[start..self.position];
                self.skip_space();
                if self.peek() == Some('(') {
                    if !name.eq_ignore_ascii_case("sqrt") {
                        return Err(format!("function '{name}' is not supported"));
                    }
                    self.position += 1;
                    let inner = self.sum()?;
                    self.close()?;
                    if let Expression::Constant(value) = inner {
                        if value < 0.0 {
                            return Err(format!("sqrt of a negative number ({value})"));
                        }
                    }
                    return Ok(inner.sqrt());
                }
                if is_non_finite_number(name) {
                    return Err(format!("'{name}' is not a finite number"));
                }
                Ok(Expression::Symbol(name.to_string()))
            }
            Some(character) => Err(self.unexpected(character)),
            None => Err("the expression ends where a value was expected".into()),
        }
    }

    fn close(&mut self) -> Result<(), String> {
        self.skip_space();
        match self.peek() {
            Some(')') => {
                self.position += 1;
                Ok(())
            }
            Some(character) => Err(self.unexpected(character)),
            None => Err("a '(' is never closed".into()),
        }
    }

    /// Digits and points, an exponent if one follows, then a magnitude suffix's letters.
    fn number_token(&mut self) {
        while self.peek().is_some_and(|c| c.is_ascii_digit() || c == '.') {
            self.position += 1;
        }
        let rest = &self.source.as_bytes()[self.position..];
        if matches!(rest.first(), Some(b'e' | b'E')) {
            let digits_at = if matches!(rest.get(1), Some(b'+' | b'-')) {
                2
            } else {
                1
            };
            if rest.get(digits_at).is_some_and(u8::is_ascii_digit) {
                self.position += digits_at;
                while self.peek().is_some_and(|c| c.is_ascii_digit()) {
                    self.position += 1;
                }
            }
        }
        while self.peek().is_some_and(|c| c.is_ascii_alphabetic()) {
            self.position += 1;
        }
    }
}

impl Add for Expression {
    type Output = Self;

    fn add(self, rhs: Self) -> Self::Output {
        if self.is_zero() {
            return rhs;
        }
        if rhs.is_zero() {
            return self;
        }
        match (self, rhs) {
            (Self::Constant(a), Self::Constant(b)) => Self::Constant(a + b),
            (Self::Add(mut lhs), Self::Add(rhs)) => {
                lhs.extend(rhs);
                combine_terms(lhs)
            }
            (Self::Add(mut lhs), rhs) => {
                lhs.push(rhs);
                combine_terms(lhs)
            }
            (lhs, Self::Add(mut rhs)) => {
                rhs.insert(0, lhs);
                combine_terms(rhs)
            }
            (lhs, rhs) => combine_terms(vec![lhs, rhs]),
        }
    }
}

/// Splits a term into `(coefficient, base)` so that e.g. `x` and `-1 * x`
/// (built by [`Neg`]) are recognized as the same base with opposite sign.
fn coefficient_and_base(expr: &Expression) -> (f64, Expression) {
    if let Expression::Multiply(factors) = expr {
        if let Some(Expression::Constant(value)) = factors.first() {
            let rest = &factors[1..];
            let base = if rest.len() == 1 {
                rest[0].clone()
            } else {
                Expression::Multiply(rest.to_vec())
            };
            return (*value, base);
        }
    }
    (1.0, expr.clone())
}

/// Combines a flat list of addends, folding constants together and summing
/// the coefficients of any terms that share the same base (e.g. `x + (-x)`
/// cancels to `0`, `2*x + 3*x` combines to `5*x`). This is what lets
/// structural (exact-zero) singularity detection actually see a
/// mathematically-zero combination that Gaussian elimination produced from
/// otherwise-distinct-looking sub-expressions.
fn combine_terms(terms: Vec<Expression>) -> Expression {
    let mut constant_sum = 0.0;
    let mut combined: Vec<(f64, Expression)> = Vec::new();
    for term in terms {
        if let Expression::Constant(value) = term {
            constant_sum += value;
            continue;
        }
        let (coefficient, base) = coefficient_and_base(&term);
        if let Some(existing) = combined.iter_mut().find(|(_, other)| *other == base) {
            existing.0 += coefficient;
        } else {
            combined.push((coefficient, base));
        }
    }

    let mut result_terms = Vec::new();
    if constant_sum != 0.0 {
        result_terms.push(Expression::Constant(constant_sum));
    }
    for (coefficient, base) in combined {
        if coefficient == 0.0 {
            continue;
        } else if coefficient == 1.0 {
            result_terms.push(base);
        } else if coefficient == -1.0 {
            result_terms.push(Expression::Multiply(vec![Expression::Constant(-1.0), base]));
        } else {
            result_terms.push(Expression::Multiply(vec![
                Expression::Constant(coefficient),
                base,
            ]));
        }
    }

    match result_terms.len() {
        0 => Expression::zero(),
        1 => result_terms.into_iter().next().expect("length checked"),
        _ => Expression::Add(result_terms),
    }
}

impl Neg for Expression {
    type Output = Self;

    fn neg(self) -> Self::Output {
        match self {
            Self::Constant(value) => Self::Constant(-value),
            Self::Multiply(mut factors) if matches!(factors.first(), Some(Self::Constant(_))) => {
                if let Self::Constant(value) = &mut factors[0] {
                    *value = -*value;
                }
                Self::Multiply(factors)
            }
            other => Self::Multiply(vec![Self::Constant(-1.0), other]),
        }
    }
}

impl Sub for Expression {
    type Output = Self;

    fn sub(self, rhs: Self) -> Self::Output {
        self + (-rhs)
    }
}

impl Mul for Expression {
    type Output = Self;

    fn mul(self, rhs: Self) -> Self::Output {
        if self.is_zero() || rhs.is_zero() {
            return Self::zero();
        }
        if self == Self::one() {
            return rhs;
        }
        if rhs == Self::one() {
            return self;
        }
        match (self, rhs) {
            (Self::Constant(a), Self::Constant(b)) => Self::Constant(a * b),
            (Self::Multiply(mut lhs), Self::Multiply(rhs)) => {
                lhs.extend(rhs);
                combine_factors(lhs)
            }
            (Self::Multiply(mut lhs), rhs) => {
                lhs.push(rhs);
                combine_factors(lhs)
            }
            (lhs, Self::Multiply(mut rhs)) => {
                rhs.insert(0, lhs);
                combine_factors(rhs)
            }
            (lhs, rhs) => combine_factors(vec![lhs, rhs]),
        }
    }
}

/// Combines a flat list of factors: folds constants together and cancels any
/// base expression that appears with a net multiplicative power of zero
/// (e.g. `x * (1/x)`, or `x * (1/(-1 * x))` which nets to `-1`, since the `x`
/// inside the reciprocal's product also cancels). This is what breaks
/// otherwise-unrecognizable "divide by a pivot, then multiply back related
/// factors" patterns that Gaussian elimination produces, letting them
/// collapse into a small literal result instead of staying as an opaque
/// product that `combine_terms` above can't see through.
fn combine_factors(factors: Vec<Expression>) -> Expression {
    let mut constant_product = 1.0;
    let mut atoms: Vec<(Expression, i32)> = Vec::new();
    for factor in factors {
        absorb_factor(factor, 1, &mut constant_product, &mut atoms);
    }

    if constant_product == 0.0 {
        return Expression::zero();
    }

    let mut result_factors = Vec::new();
    if constant_product != 1.0 {
        result_factors.push(Expression::Constant(constant_product));
    }

    let mut denominator_factors = Vec::new();
    for (atom, power) in atoms {
        if power > 0 {
            for _ in 0..power {
                result_factors.push(atom.clone());
            }
        } else {
            for _ in 0..power.abs() {
                denominator_factors.push(atom.clone());
            }
        }
    }
    // Group every negative-power atom into a single reciprocal of their
    // product (e.g. `1/R * 1/C` -> `1 / (R * C)`) rather than one Reciprocal
    // node per atom.
    match denominator_factors.len() {
        0 => {}
        1 => result_factors.push(Expression::Reciprocal(Box::new(
            denominator_factors
                .into_iter()
                .next()
                .expect("length checked"),
        ))),
        _ => result_factors.push(Expression::Reciprocal(Box::new(Expression::Multiply(
            denominator_factors,
        )))),
    }

    match result_factors.len() {
        0 => Expression::one(),
        1 => result_factors.into_iter().next().expect("length checked"),
        _ => Expression::Multiply(result_factors),
    }
}

/// Recursively decomposes `factor` (contributing `power`, `+1` or `-1`) into
/// a running constant product and a list of `(base, net power)` atoms.
/// Descends into `Reciprocal` (flipping the sign of `power`) and `Multiply`
/// (distributing `power` over every inner factor), so a base expression that
/// occurs both directly and inside an unrelated-looking reciprocal product
/// still nets out and cancels.
fn absorb_factor(
    factor: Expression,
    power: i32,
    constant_product: &mut f64,
    atoms: &mut Vec<(Expression, i32)>,
) {
    match factor {
        Expression::Constant(value) => {
            if power > 0 {
                for _ in 0..power {
                    *constant_product *= value;
                }
            } else {
                for _ in 0..power.abs() {
                    *constant_product /= value;
                }
            }
        }
        Expression::Reciprocal(inner) => {
            absorb_factor(*inner, -power, constant_product, atoms);
        }
        Expression::Multiply(inner_factors) => {
            for inner in inner_factors {
                absorb_factor(inner, power, constant_product, atoms);
            }
        }
        other => {
            if let Some(existing) = atoms.iter_mut().find(|(base, _)| *base == other) {
                existing.1 += power;
            } else {
                atoms.push((other, power));
            }
        }
    }
}

impl fmt::Display for Expression {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        self.fmt_with_precedence(f, 0)
    }
}

impl Expression {
    fn fmt_with_precedence(&self, f: &mut fmt::Formatter<'_>, parent: u8) -> fmt::Result {
        match self {
            Self::Constant(value) => {
                if value.fract() == 0.0 {
                    write!(f, "{value:.0}")
                } else {
                    write!(f, "{value}")
                }
            }
            Self::Symbol(name) => f.write_str(name),
            Self::Add(terms) => {
                let wrap = parent > 1;
                if wrap {
                    f.write_str("(")?;
                }
                for (index, term) in terms.iter().enumerate() {
                    if index > 0 {
                        f.write_str(" + ")?;
                    }
                    term.fmt_with_precedence(f, 1)?;
                }
                if wrap {
                    f.write_str(")")?;
                }
                Ok(())
            }
            Self::Multiply(factors) => {
                let wrap = parent > 2;
                if wrap {
                    f.write_str("(")?;
                }
                for (index, factor) in factors.iter().enumerate() {
                    if index > 0 {
                        f.write_str(" * ")?;
                    }
                    factor.fmt_with_precedence(f, 2)?;
                }
                if wrap {
                    f.write_str(")")?;
                }
                Ok(())
            }
            Self::Reciprocal(value) => {
                f.write_str("1 / ")?;
                value.fmt_with_precedence(f, 3)
            }
            Self::Sqrt(value) => write!(f, "sqrt({value})"),
        }
    }
}

/// Error returned while numerically evaluating an expression.
#[derive(Debug, Clone, PartialEq)]
pub enum EvaluationError {
    /// No value was supplied for a symbol.
    MissingSymbol(String),
    /// A reciprocal evaluated to division by zero.
    DivisionByZero,
    /// A square root received a negative value.
    NegativeSquareRoot(f64),
    /// A value read a `.param` whose own default could not be resolved, and `cause` says why
    /// (#90).
    ///
    /// Without this the evaluation failed with [`MissingSymbol`](Self::MissingSymbol) naming
    /// the **parameter**, which the netlist does declare, rather than what its default reads
    /// and nothing declares. `cause` is itself an `UnresolvedParameter` when that default reads
    /// another parameter that could not be resolved either, so the chain ends at the name the
    /// author actually has to fix.
    UnresolvedParameter {
        /// The parameter as the netlist declared it.
        parameter: String,
        /// Why its default could not be evaluated.
        cause: Box<EvaluationError>,
    },
}

impl fmt::Display for EvaluationError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::MissingSymbol(name) => write!(f, "missing value for symbol '{name}'"),
            Self::DivisionByZero => f.write_str("division by zero"),
            Self::NegativeSquareRoot(value) => {
                write!(f, "cannot take the real square root of {value}")
            }
            Self::UnresolvedParameter { parameter, cause } => {
                write!(f, "parameter '{parameter}' could not be resolved: {cause}")
            }
        }
    }
}

impl std::error::Error for EvaluationError {}

fn is_simple_symbol(value: &str) -> bool {
    let mut chars = value.chars();
    matches!(chars.next(), Some(first) if first.is_ascii_alphabetic() || first == '_')
        && chars.all(|c| c.is_ascii_alphanumeric() || matches!(c, '_' | '$' | '.'))
}

/// The netlist's number grammar: a SPICE number with or without a magnitude suffix, and
/// nothing that is not finite.
///
/// Rust's own float parser accepts `nan`, `inf` and `-inf`, and #43 made this function the
/// single grammar for every number a netlist carries — device values, `kind=` block fields,
/// `kind=rule` fields — so that acceptance was uniform and silent. What it cost is recorded on
/// #54 and measured in `tests/non_finite_numbers.rs`: a NaN conductance reaches the matrix and
/// the solve then returns NaN for *every* unknown, including branches the offending device is
/// not in, with nothing in the output naming it; a NaN source value is dropped by
/// `MnaSystem::evaluate` and the deck quietly simulates as though the source were $0$; and
/// `inf`, which looks the most deliberate of the three, stamps a conductance of exactly $0$ —
/// a silent open circuit, and a singular system rather than the open branch intended. An open
/// branch is written by leaving the device out.
///
/// Refusing it here rather than at each field reader makes every caller finite-only at once
/// and leaves each one's own message — which names the line, the device and the field — to do
/// the reporting. No field wants an infinity today; `pw`/`per`/`td2` spell "effectively
/// unbounded" as `f64::MAX / 4.0` rather than as an infinity, deliberately. A caller that one
/// day genuinely wants one asks [`parse_spice_number_allowing_non_finite`], as the capture
/// loader does so that it can name the file, line and column itself.
pub(crate) fn parse_spice_number(raw: &str) -> Option<f64> {
    parse_spice_number_allowing_non_finite(raw).filter(|value| value.is_finite())
}

/// True when `raw` is shaped like this grammar's number but is refused by
/// [`parse_spice_number`] only for not being finite.
///
/// For a caller that asks about *shape* alone — `builder::is_value_token`, deciding whether a
/// token is in the position of a value at all — so that `V1 in 0 nan` is reported by the
/// reader of that value, which can say what is wrong with it, rather than as a card whose
/// third token is in an unexpected position.
pub(crate) fn is_non_finite_number(raw: &str) -> bool {
    let trimmed = raw
        .trim()
        .trim_matches(|c| matches!(c, '{' | '}' | '\'' | '"'));
    parse_spice_number_allowing_non_finite(trimmed).is_some_and(|value| !value.is_finite())
}

/// [`parse_spice_number`] without its finiteness refusal. Only for a caller that needs to
/// *see* a non-finite value in order to name it where it was written.
pub(crate) fn parse_spice_number_allowing_non_finite(raw: &str) -> Option<f64> {
    if let Ok(value) = raw.parse::<f64>() {
        return Some(value);
    }
    let split = raw
        .char_indices()
        .find(|(_, character)| character.is_ascii_alphabetic())
        .map(|(index, _)| index)?;
    let base = raw[..split].trim();
    // Reject the suffix before building anything, and keep the base parseable on its own so a
    // malformed value is still refused rather than concatenated into something that parses.
    let suffix = raw[split..].to_ascii_lowercase();
    let exponent = if suffix.starts_with("meg") {
        6
    } else {
        match suffix.chars().next()? {
            't' => 12,
            'g' => 9,
            'k' => 3,
            'm' => -3,
            'u' => -6,
            'n' => -9,
            'p' => -12,
            'f' => -15,
            _ => return None,
        }
    };
    let scaled = base.parse::<f64>().ok()?;
    // Appended as an exponent rather than applied as a multiplication, so a suffixed value and
    // its exponent spelling are the *same* f64 rather than one ULP apart. `300n` used to come
    // out as 3.0000000000000004e-7 while `300e-9` is exactly 3e-7, because `300.0 * 1e-9`
    // rounds and `3e-7` does not. The difference never mattered to a result, but two spellings
    // of one value reading differently is the kind of thing that costs an afternoon when it
    // finally does.
    //
    // The multiplication stays as the fallback for a base the concatenation cannot express --
    // `300.` is a valid f64 and `300.e-9` is not.
    match format!("{base}e{exponent}").parse::<f64>() {
        Ok(value) => Some(value),
        Err(_) => Some(scaled * 10f64.powi(exponent)),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_suffixed_number_is_the_same_f64_as_its_exponent_spelling() {
        // Not merely close: the same bits. `300n` used to be 3.0000000000000004e-7, because
        // `300.0 * 1e-9` rounds, while `300e-9` is exactly 3e-7. Two spellings of one value
        // have to be one value.
        for (suffixed, exponent) in [
            ("300n", "300e-9"),
            ("1.5u", "1.5e-6"),
            ("47p", "47e-12"),
            ("100k", "100e3"),
            ("2meg", "2e6"),
            ("7f", "7e-15"),
            ("3m", "3e-3"),
        ] {
            let a = parse_spice_number(suffixed).expect(suffixed);
            let b = exponent.parse::<f64>().expect(exponent);
            assert_eq!(
                a.to_bits(),
                b.to_bits(),
                "{suffixed} = {a:e} but {exponent} = {b:e}"
            );
        }
    }

    #[test]
    fn a_base_the_concatenation_cannot_express_still_parses() {
        // `300.` is a valid f64 and `300.e-9` is not, so that base falls back to the
        // multiplication. Within one ULP of the exact value, which is what the fallback costs.
        let value = parse_spice_number("300.n").expect("300.n");
        assert!((value - 3e-7).abs() <= f64::EPSILON * 3e-7);
    }

    #[test]
    fn parses_arithmetic_over_numbers_and_symbols() {
        // #125: these were dropped from `.param` before, and refused as device values.
        let x = || Expression::symbol("rbase");
        let parse = |raw| Expression::parse_scalar(raw).unwrap();
        assert_eq!(parse("{rbase*2}"), x() * Expression::Constant(2.0));
        assert_eq!(parse("{rbase+0}"), x());
        assert_eq!(parse("{ 1/FS }"), Expression::symbol("FS").reciprocal());
        assert_eq!(
            parse("{DUTY*TPER-2*TD}"),
            Expression::symbol("DUTY") * Expression::symbol("TPER")
                - Expression::Constant(2.0) * Expression::symbol("TD")
        );
        assert_eq!(
            parse("{sqrt(2)*VAC}"),
            Expression::Constant(2f64.sqrt()) * Expression::symbol("VAC")
        );
        assert_eq!(parse("{-rbase}"), -x());
        assert_eq!(parse("{(1k+1k)/2}"), Expression::Constant(1000.0));
        assert_eq!(parse("{2e-3*rbase}"), Expression::Constant(2e-3) * x());
        assert_eq!(parse("{1k*rbase}"), Expression::Constant(1e3) * x());
        assert_eq!(parse("{2m+rbase}"), Expression::Constant(2e-3) + x());
        assert_eq!(
            parse("{1meg/rbase}"),
            Expression::Constant(1e6) * x().reciprocal()
        );
        // Divided, not multiplied by a reciprocal: the same bits as the literal.
        assert_eq!(parse("{6/3}"), Expression::Constant(2.0));
        assert_eq!(parse("{1/3}"), Expression::Constant(1.0 / 3.0));
    }

    #[test]
    fn refuses_arithmetic_it_cannot_represent_and_says_why() {
        for (raw, reason) in [
            ("{a**2}", "exponentiation"),
            ("{a^2}", "exponentiation"),
            ("{pow(a,2)}", "function 'pow'"),
            ("{1/0}", "division by zero"),
            ("{a/(b-b)}", "division by zero"),
            ("{a+}", "ends where a value was expected"),
            ("{(a+b}", "never closed"),
            ("{inf*2}", "'inf' is not a finite number"),
            ("{1e308*10}", "not a finite number"),
            ("{sqrt(-4)}", "sqrt of a negative"),
            ("{a>b}", "unexpected '>'"),
        ] {
            let message = Expression::parse_scalar(raw).unwrap_err();
            assert!(message.contains(reason), "{raw}: {message}");
        }
    }

    #[test]
    fn parses_spice_suffixes() {
        assert_eq!(
            Expression::parse_scalar("1meg"),
            Ok(Expression::Constant(1e6))
        );
        assert_eq!(
            Expression::parse_scalar("2k"),
            Ok(Expression::Constant(2e3))
        );
        assert_eq!(
            Expression::parse_scalar("47u"),
            Ok(Expression::Constant(47e-6))
        );
        assert_eq!(
            Expression::parse_scalar("10M"),
            Ok(Expression::Constant(10e-3))
        );
    }

    #[test]
    fn add_cancels_a_term_with_its_negation() {
        let x = Expression::symbol("x");
        let sum = x.clone() + (-x);
        assert_eq!(sum, Expression::zero());
    }

    #[test]
    fn add_combines_matching_bases_into_a_single_scaled_term() {
        let x = Expression::symbol("x");
        let sum = x.clone() + x.clone() + x;
        assert_eq!(
            sum,
            Expression::Multiply(vec![Expression::Constant(3.0), Expression::symbol("x")])
        );
    }

    #[test]
    fn mul_cancels_a_factor_with_its_reciprocal() {
        let x = Expression::symbol("x");
        let product = x.clone() * x.reciprocal();
        assert_eq!(product, Expression::one());
    }

    #[test]
    fn reciprocal_of_reciprocal_collapses() {
        let x = Expression::symbol("x");
        assert_eq!(x.clone().reciprocal().reciprocal(), x);
    }

    #[test]
    fn mul_cancels_a_factor_against_a_reciprocal_of_a_compound_product() {
        // x * (1/(-1 * x)) = 1 / -1 = -1, since the `x` inside the
        // reciprocal's own product also nets against the plain `x` factor.
        // This is the exact shape Gaussian elimination produces when it
        // divides by a pivot and later multiplies back a related factor.
        let x = Expression::symbol("x");
        let denominator = Expression::Multiply(vec![Expression::Constant(-1.0), x.clone()]);
        let product = x * denominator.reciprocal();
        assert_eq!(product, Expression::Constant(-1.0));
    }

    #[test]
    fn mul_groups_separate_reciprocals_into_one() {
        // 1/R * 1/C -> 1 / (R * C), not two separate Reciprocal factors.
        let r = Expression::symbol("R");
        let c = Expression::symbol("C");
        let product = r.clone().reciprocal() * c.clone().reciprocal();
        assert_eq!(
            product,
            Expression::Reciprocal(Box::new(Expression::Multiply(vec![r, c])))
        );
        assert_eq!(product.to_string(), "1 / (R * C)");
    }
}

#[cfg(test)]
mod frontend_parity_tests {
    use super::parse_spice_number;

    /// The editor mirrors this grammar so it can show the user what the
    /// solver will read. These are the exact cases its own tests assert, so
    /// the two cannot drift apart silently — and the one that matters is
    /// `M`, which is milli here and is routinely written meaning mega.
    #[test]
    fn matches_the_editor_table() {
        let cases: &[(&str, Option<f64>)] = &[
            ("1000", Some(1000.0)),
            ("-2.5", Some(-2.5)),
            ("1e3", Some(1000.0)),
            ("1t", Some(1e12)),
            ("1g", Some(1e9)),
            ("2k", Some(2e3)),
            ("1M", Some(1e-3)),
            ("1m", Some(1e-3)),
            ("10M", Some(1e-2)),
            ("1MEG", Some(1e6)),
            ("1meg", Some(1e6)),
            ("1u", Some(1e-6)),
            ("1n", Some(1e-9)),
            ("1p", Some(1e-12)),
            ("1f", Some(1e-15)),
            ("1kohm", Some(1000.0)),
            ("10uF", Some(1e-5)),
            ("1MEGohm", Some(1e6)),
            ("1x", None),
            ("abc", None),
            ("k10", None),
        ];
        for (raw, want) in cases {
            let got = parse_spice_number(raw);
            match want {
                Some(expected) => {
                    let value = got.unwrap_or_else(|| panic!("{raw} did not parse"));
                    assert!(
                        (value - expected).abs() <= expected.abs() * 1e-12,
                        "{raw}: got {value}, want {expected}"
                    );
                }
                None => assert!(got.is_none(), "{raw}: expected a refusal, got {got:?}"),
            }
        }
    }
}

#[cfg(test)]
mod symbol_resolution {
    use super::*;

    fn map(pairs: &[(&str, f64)]) -> BTreeMap<String, f64> {
        pairs
            .iter()
            .map(|(name, value)| ((*name).to_string(), *value))
            .collect()
    }

    #[test]
    fn an_exactly_spelled_key_resolves() {
        assert_eq!(resolve_symbol(&map(&[("RLOAD", 2e3)]), "RLOAD"), Some(2e3));
    }

    #[test]
    fn a_canonically_keyed_map_resolves_whatever_case_the_device_wrote() {
        // The netlist case: `.param RLOAD=2k` read by `R1 1 0 rload`. The environment
        // `MnaSystem::evaluate` builds is canonically keyed, so every spelling of the symbol
        // reaches the one key -- with a lookup, not a search.
        let values = map(&[("RLOAD", 2e3)]);
        for spelling in ["rload", "RLOAD", "RLoad", "rLOAD"] {
            assert_eq!(
                resolve_symbol(&values, spelling),
                Some(2e3),
                "{spelling} did not resolve"
            );
        }
    }

    #[test]
    fn an_absent_symbol_is_none_rather_than_a_sentinel_value() {
        // The distinction #88 was about: an answer the caller can compare and store, not a
        // `NAN` that silently compares unequal to itself forever.
        assert_eq!(resolve_symbol(&map(&[("RLOAD", 2e3)]), "RSERIES"), None);
        assert_eq!(resolve_symbol(&map(&[]), "RLOAD"), None);
    }

    #[test]
    fn resolution_is_exact_or_canonical_and_never_searches_the_map() {
        // The deliberate narrowing. A map that is *not* canonically keyed resolves only the
        // spelling it holds; the old behaviour found the key by walking the map with
        // `eq_ignore_ascii_case`, which is the unbounded scan #82 is about. Nothing in this
        // crate relies on it: the one map symbols are resolved against is built by
        // `MnaSystem::evaluate`, canonically keyed, and the test above covers it.
        assert_eq!(resolve_symbol(&map(&[("rload", 2e3)]), "rload"), Some(2e3));
        assert_eq!(resolve_symbol(&map(&[("rload", 2e3)]), "RLOAD"), None);
    }

    #[test]
    fn a_missing_symbol_error_names_the_spelling_the_card_used() {
        // Canonicalizing happens in the lookup, not in the expression, so a diagnostic still
        // quotes what the netlist author actually wrote.
        let error = Expression::symbol("rload").evaluate(&map(&[])).unwrap_err();
        assert_eq!(error, EvaluationError::MissingSymbol("rload".to_string()));
    }
}
