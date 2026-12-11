//! Reading a measured waveform off disk: the loader behind `kind=filewave`.
//!
//! # Why this exists
//!
//! Nothing in this crate could read a data file. A user who measures a real waveform on a board
//! — with an oscilloscope, or printed over a serial link by the microcontroller driving it —
//! had no way to feed it into a simulation, so the two things worth doing with a capture were
//! both out of reach: **driving** the circuit with the measured input, and **grading** the
//! simulated output against the measured one (`kind=measure type=error`, whose `ref=` had
//! nothing but the simulation's own signals to point at).
//!
//! # What this module is, and is not
//!
//! It is a loader and a validator. It is **not** an interpolator: a column of `(t, v)` samples
//! evaluated over time is exactly [`crate::block_graph::BlockKind::Pwl`] (linear) or
//! [`crate::block_graph::BlockKind::Pwc`] (sample-and-hold) semantics, both of which are
//! already implemented and tested. So the file becomes breakpoints here, once, and the existing
//! evaluation answers every question about what the waveform is between samples.
//!
//! # The contract: classic CSV, and nothing else
//!
//! A capture is read only as **classic CSV** (general-mna#149):
//!
//! 1. **Values are separated by commas**, and every number is written with a decimal point.
//! 2. **Line 1 is the column header**: one name per column. The names become the outputs'
//!    names, so a measurement reads `ref=CH2` rather than `ref=c3`.
//! 3. **Every line after it is one sample**: the same number of fields as the header, each a
//!    number. The time column (the first, unless `time=` says otherwise) is in seconds.
//!
//! Line endings may be `LF` or `CRLF`, blank lines at the very end are ignored, and a leading
//! UTF-8 byte-order mark is ignored. Each of these changes the bytes but not the format.
//!
//! Anything else is refused, never guessed at. The refusal ([`WaveFileError::NotClassicCsv`])
//! says what classic CSV is, names what was found and on which line ([`CsvDeviation`]: a
//! semicolon, tab or whitespace separator, a decimal comma, a missing header line, text such as
//! an instrument's metadata preamble or a units row between the header and the first sample, a
//! blank or comment line), and tells the user to convert the file. An earlier version of this
//! loader detected separators and skipped preambles by their shape. It was replaced because
//! every shape it tolerated was an option, a document and a way to load a file wrongly, and
//! converting a file once is cheaper than all three.
//!
//! **The time base is shifted to zero by default.** A scope export is centred on the trigger,
//! so its time column starts negative, commonly at `-5 ms` for a 10 ms window. A capture that
//! silently began before `t = 0` would put an entire comparison half a window out of phase. The
//! shift is applied and [`WaveTable::applied_shift`] reports it, so the run can say so.
//!
//! # What is refused in a file that is classic CSV
//!
//! **A time column that is a sample index.** A time column of consecutive integers from zero,
//! read as seconds, spreads a 10 ms capture over 20 s. Every value is plausible, the column is
//! monotonic and there is nothing to notice. So it is refused by name, and the message says to
//! convert the column to seconds. `looks_like_a_sample_index` states what that costs when it is
//! wrong.
//!
//! **Two outputs under one name.** Output names are top-level signal names, so a `ref=` naming
//! the pair could not say which channel it meant ([`WaveFileError::DuplicateOutputName`]).
//!
//! **A non-finite sample.** `nan`, `inf` and `-inf` all parse, because Rust's own float parser
//! accepts them, and none of them is a thing a real signal does. A NaN value would become a
//! breakpoint and take the rest of the run with it. A NaN *timestamp* would pass the
//! monotonicity check below, since `time < previous` is false when either side is NaN, and leave
//! the breakpoint list with no total order for its binary search to rely on. Both are refused at
//! the field, naming the line and the column.
//!
//! **A ragged row, a non-numeric field, a time column that goes backwards, a file with one
//! column.** Each names the file, the line and the problem.

use std::collections::BTreeSet;
use std::fmt;
use std::path::{Path, PathBuf};

use crate::expression::parse_spice_number_allowing_non_finite;

/// What every format refusal tells the user the file has to be. One sentence, used by every
/// such message, so the contract is stated identically wherever a file is refused.
const CLASSIC_CSV: &str = "A capture must be classic CSV: values separated by commas, a decimal \
                           point in every number, the column names on line 1, and one sample \
                           per line after it, with no other lines";

/// Which column, by position or by the name its header gave it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ColumnRef {
    /// Zero-based position in the file.
    Index(usize),
    /// A name from the header line, compared case-insensitively.
    Name(String),
}

impl fmt::Display for ColumnRef {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            ColumnRef::Index(index) => write!(f, "column {}", index + 1),
            ColumnRef::Name(name) => write!(f, "column '{name}'"),
        }
    }
}

/// What to do with the capture's own time base.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum TimeShift {
    /// Subtract the first sample's time, so the capture starts at `t = 0`. The default, because
    /// a scope export is centred on its trigger and starts negative.
    Auto,
    /// Use the file's times as they are, negative ones included.
    None,
    /// Add this many seconds to every sample time.
    By(f64),
}

/// How a column's samples are read.
#[derive(Debug, Clone, PartialEq)]
pub struct LoadOptions {
    /// Which column holds time, in seconds. Defaults to the first.
    pub time: ColumnRef,
    /// Which columns become outputs, in order. `None` means every column but the time column.
    pub columns: Option<Vec<ColumnRef>>,
    /// Output names, overriding the header's. Must match the column count when given.
    pub names: Option<Vec<String>>,
    /// What to do with the capture's own time base — see [`TimeShift`].
    pub time_shift: TimeShift,
    /// Applied to every value as `scale * v + offset` — a ×10 probe, or a removed DC offset.
    pub scale: f64,
    /// The additive half of the same transform.
    pub offset: f64,
}

impl Default for LoadOptions {
    fn default() -> Self {
        LoadOptions {
            time: ColumnRef::Index(0),
            columns: None,
            names: None,
            time_shift: TimeShift::Auto,
            scale: 1.0,
            offset: 0.0,
        }
    }
}

/// One loaded capture: a named `(time, value)` series per output.
#[derive(Debug, Clone, PartialEq)]
pub struct WaveTable {
    /// Output names, in order. `names[0]` aliases the block's own name, following the
    /// `output_names` convention every other multi-output block kind uses.
    pub names: Vec<String>,
    /// Breakpoints per output, each already shifted, scaled and offset — ready to be a
    /// `BlockKind::Pwl`/`Pwc` `points` list with no further work.
    pub columns: Vec<Vec<(f64, f64)>>,
    /// The seconds added to every sample time, so a caller can report it. `0.0` when the file's
    /// own time base was used unchanged.
    pub applied_shift: f64,
    /// Samples read, before any of them became breakpoints — for a log line that says how big
    /// the capture was.
    pub samples: usize,
}

/// How a file departs from classic CSV — what [`WaveFileError::NotClassicCsv`] found.
#[derive(Debug, Clone, PartialEq)]
pub enum CsvDeviation {
    /// Line 1 separates its fields with semicolons: what an instrument set to a European locale
    /// writes. `decimal_comma` is the first number in the file written with a decimal comma, as
    /// `(line, field)`, when there is one, since that is the usual reason for the semicolon.
    SemicolonSeparated {
        /// The first decimal-comma number, with its line.
        decimal_comma: Option<(usize, String)>,
    },
    /// Line 1 separates its fields with tabs.
    TabSeparated,
    /// Line 1 separates its fields with spaces: aligned columns, as a logger or a serial print
    /// writes them.
    WhitespaceSeparated,
    /// Line 1 is a sample, not a header: the file has no column names.
    NoHeader,
    /// The line after the header is text rather than a sample: an instrument's metadata
    /// preamble, a units row, or a second header. `first_sample` is the first line that does
    /// begin with a number, when one does.
    TextAfterHeader {
        /// The first line that begins with a number, if any.
        first_sample: Option<usize>,
    },
    /// A blank line before the end of the file.
    BlankLine,
    /// A comment line (`#` or `%`), which CSV does not have.
    CommentLine,
}

impl fmt::Display for CsvDeviation {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            CsvDeviation::SemicolonSeparated { decimal_comma } => {
                write!(f, "it is semicolon-separated")?;
                if let Some((line, field)) = decimal_comma {
                    write!(f, ", with decimal commas ('{field}' at line {line})")?;
                }
                Ok(())
            }
            CsvDeviation::TabSeparated => write!(f, "it is tab-separated"),
            CsvDeviation::WhitespaceSeparated => {
                write!(f, "it is separated by spaces, not commas")
            }
            CsvDeviation::NoHeader => write!(
                f,
                "line 1 is a sample, not a header -- the file has no column names"
            ),
            CsvDeviation::TextAfterHeader {
                first_sample: Some(3),
            } => write!(
                f,
                "line 2 is text, not a sample (a units row or a second header), and the first \
                 sample is at line 3"
            ),
            CsvDeviation::TextAfterHeader {
                first_sample: Some(first),
            } => write!(
                f,
                "lines 2 to {} are text, not samples (a metadata preamble, a units row or a \
                 second header), and the first sample is at line {first}",
                first - 1
            ),
            CsvDeviation::TextAfterHeader { first_sample: None } => write!(
                f,
                "line 2 is text, not a sample, and no line after the header begins with a \
                 number"
            ),
            CsvDeviation::BlankLine => write!(f, "it has a blank line before its last sample"),
            CsvDeviation::CommentLine => write!(f, "it has a comment line"),
        }
    }
}

/// Why a capture could not be read. Every variant names the file, and every variant that can
/// name a line does.
#[derive(Debug, Clone, PartialEq)]
pub enum WaveFileError {
    /// The file could not be opened or read at all.
    Unreadable {
        /// The path as the netlist spelled it.
        path: PathBuf,
        /// The operating system's own account.
        reason: String,
    },
    /// The file is not classic CSV — see the module doc's contract and [`CsvDeviation`].
    NotClassicCsv {
        /// The file.
        path: PathBuf,
        /// The line the deviation was found on, counted as an editor counts them.
        line: usize,
        /// What was found there.
        found: CsvDeviation,
    },
    /// The file is empty, or holds a header and no sample.
    NoData {
        /// The file.
        path: PathBuf,
    },
    /// A row has a different field count from the header.
    RaggedRow {
        /// The file.
        path: PathBuf,
        /// The offending line, counted as an editor counts them.
        line: usize,
        /// Fields in the header.
        expected: usize,
        /// Fields in this row.
        found: usize,
    },
    /// A field that has to be a number is not one.
    NotANumber {
        /// The file.
        path: PathBuf,
        /// The line it is on.
        line: usize,
        /// Its one-based column.
        column: usize,
        /// The field itself, so the message can quote it.
        field: String,
    },
    /// A field that parses as a number, but not as a finite one: `nan`, `inf`, `-inf`.
    NotFinite {
        /// The file.
        path: PathBuf,
        /// The line it is on.
        line: usize,
        /// Its one-based column.
        column: usize,
        /// The field itself, so the message can quote it.
        field: String,
    },
    /// Time went backwards between two rows.
    TimeNotMonotonic {
        /// The file.
        path: PathBuf,
        /// The line whose time is lower than the one before it.
        line: usize,
        /// The time on the previous row.
        previous: f64,
        /// The time on this one.
        found: f64,
    },
    /// The header has one column, so there is a time column and nothing to read.
    OneColumn {
        /// The file.
        path: PathBuf,
    },
    /// A requested column is not in the file.
    NoSuchColumn {
        /// The file.
        path: PathBuf,
        /// What was asked for.
        column: ColumnRef,
        /// How many columns the file has.
        available: usize,
        /// The names the header gives them.
        names: Vec<String>,
    },
    /// `outputs=` named a different number of outputs than there are columns.
    NameCountMismatch {
        /// The file.
        path: PathBuf,
        /// Names given.
        names: usize,
        /// Columns selected.
        columns: usize,
    },
    /// Two outputs of one capture ended up with the same name.
    ///
    /// These are top-level signal names — `names[0]` aliases the block's own name and the rest
    /// stand on their own — so a measurement points at one with `ref=`. Two outputs under one
    /// name make that `ref=` unanswerable, and a block that registers two signals under one
    /// name is broken whatever produced it: a header naming two channels the same, or an
    /// `outputs=` list that repeats itself.
    DuplicateOutputName {
        /// The file.
        path: PathBuf,
        /// The name claimed twice, as it would have been registered.
        name: String,
        /// The one-based columns of the file that both claimed it.
        columns: (usize, usize),
        /// Whether the names came from the file's header (`true`) or from `outputs=` (`false`).
        /// The remedy differs: a header needs renaming, an `outputs=` list needs correcting.
        from_header: bool,
    },
    /// The time column is a run of consecutive integers from zero — a sample index, not
    /// seconds. See `looks_like_a_sample_index` for what the rule assumes.
    TimeLooksLikeASampleIndex {
        /// The file.
        path: PathBuf,
        /// How many samples the run covers, so the message can say what the capture would
        /// otherwise have spanned.
        samples: usize,
    },
}

impl fmt::Display for WaveFileError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            WaveFileError::Unreadable { path, reason } => {
                write!(f, "cannot read '{}': {reason}", path.display())
            }
            WaveFileError::NotClassicCsv { path, line, found } => write!(
                f,
                "'{}' line {line}: not classic CSV: {found}. {CLASSIC_CSV}. Convert the \
                 file",
                path.display()
            ),
            WaveFileError::NoData { path } => write!(
                f,
                "'{}' holds no samples: nothing follows its header line. {CLASSIC_CSV}. \
                 Convert the file",
                path.display()
            ),
            WaveFileError::RaggedRow {
                path,
                line,
                expected,
                found,
            } => write!(
                f,
                "'{}' line {line}: {found} fields, but the header on line 1 has {expected} -- \
                 every sample must have one field per column. {CLASSIC_CSV}. Convert the \
                 file",
                path.display()
            ),
            WaveFileError::NotANumber {
                path,
                line,
                column,
                field,
            } if field.is_empty() => write!(
                f,
                "'{}' line {line} column {column} is empty, and every field of a sample has to \
                 be a number. {CLASSIC_CSV}. Convert the file",
                path.display()
            ),
            WaveFileError::NotANumber {
                path,
                line,
                column,
                field,
            } => write!(
                f,
                "'{}' line {line} column {column}: '{field}' is not a number. The \
                 {CLASSIC_CSV}. Convert the file",
                path.display()
            ),
            WaveFileError::NotFinite {
                path,
                line,
                column,
                field,
            } => write!(
                f,
                "'{}' line {line} column {column}: '{field}' is a number but not a finite one \
                 -- a capture records a real signal, and no sample of one is nan or inf. An \
                 overrange or dropped sample has to be removed or replaced before the file can \
                 drive a simulation",
                path.display()
            ),
            WaveFileError::TimeNotMonotonic {
                path,
                line,
                previous,
                found,
            } => write!(
                f,
                "'{}' line {line}: time went backwards, from {previous} to {found} -- a \
                 waveform needs a time column that never decreases (is the time column the one \
                 this file puts first?)",
                path.display()
            ),
            WaveFileError::OneColumn { path } => write!(
                f,
                "'{}' line 1: the header names one column, and a waveform needs a time column \
                 in seconds and at least one value column. {CLASSIC_CSV}. Convert the file",
                path.display()
            ),
            WaveFileError::NoSuchColumn {
                path,
                column,
                available,
                names,
            } => {
                write!(
                    f,
                    "'{}' has no {column}; it has {available}",
                    path.display()
                )?;
                if !names.is_empty() {
                    write!(f, ", named {}", names.join(", "))?;
                }
                Ok(())
            }
            WaveFileError::NameCountMismatch {
                path,
                names,
                columns,
            } => write!(
                f,
                "outputs= names {names} output(s) but {columns} column(s) of '{}' were \
                 selected",
                path.display()
            ),
            WaveFileError::DuplicateOutputName {
                path,
                name,
                columns: (first, second),
                from_header,
            } => {
                write!(
                    f,
                    "'{}' columns {first} and {second} claim the same output name, \
                     '{name}': two outputs of one capture cannot share a name, because each is \
                     a top-level signal that a measurement's ref= points at, and ref={name} \
                     could not say which channel it meant",
                    path.display()
                )?;
                if *from_header {
                    write!(
                        f,
                        " -- rename one of them on the header line, or give \
                         outputs=<n1,n2,...>, which names the outputs itself and overrides the \
                         header"
                    )
                } else {
                    write!(
                        f,
                        " -- outputs= gives that name twice (two spellings differing only in \
                         case are one name here, as everywhere else a name is resolved)"
                    )
                }
            }
            WaveFileError::TimeLooksLikeASampleIndex { path, samples } => write!(
                f,
                "'{}' has a time column of consecutive integers from zero, 0 to {last}: that is \
                 a sample index, not a time in seconds, and reading it as seconds would stretch \
                 the capture over {last} s. Convert the time column to seconds (each index \
                 times the sample interval) and load the file again. A capture really sampled \
                 one second apart can number its time column from 1 instead: tshift=auto still \
                 starts it at t = 0",
                path.display(),
                last = samples.saturating_sub(1)
            ),
        }
    }
}

impl std::error::Error for WaveFileError {}

/// Reads `path` under `options`.
///
/// A relative path resolves against the process's working directory, **not** the netlist's
/// directory — the same rule `kind=cscript`'s `lib=` and `kind=pyblock`'s `path=` already
/// follow, and already documented in the engine's own `cscript.md`. One rule for every file a
/// netlist names is worth more than a more convenient rule that only some of them obey.
pub fn load(path: &Path, options: &LoadOptions) -> Result<WaveTable, WaveFileError> {
    let text = std::fs::read_to_string(path).map_err(|error| WaveFileError::Unreadable {
        path: path.to_path_buf(),
        reason: error.to_string(),
    })?;
    load_str(&text, path, options)
}

/// [`load`], for text already in hand. `path` is used only in messages, so a caller can report
/// a name for data that never was a file.
pub fn load_str(
    text: &str,
    path: &Path,
    options: &LoadOptions,
) -> Result<WaveTable, WaveFileError> {
    let not_classic = |line: usize, found: CsvDeviation| WaveFileError::NotClassicCsv {
        path: path.to_path_buf(),
        line,
        found,
    };

    // A byte-order mark is an encoding marker a spreadsheet's "CSV UTF-8" export writes, not a
    // different format; left in, it would become part of the first column's name.
    let text = text.strip_prefix('\u{feff}').unwrap_or(text);
    // `lines` takes `LF` and `CRLF` alike. Blank lines at the very end are what a file whose
    // last line ends in a newline (or two) looks like, and are not a departure from the format.
    let mut lines: Vec<(usize, &str)> = text
        .lines()
        .enumerate()
        .map(|(index, line)| (index + 1, line))
        .collect();
    while lines.last().is_some_and(|(_, line)| line.trim().is_empty()) {
        lines.pop();
    }
    let Some(&(_, header_line)) = lines.first() else {
        return Err(WaveFileError::NoData {
            path: path.to_path_buf(),
        });
    };

    // Line 1: the header, comma-separated. What it is instead, when it is not, is named.
    if let Some(found) = line_shape(header_line) {
        return Err(not_classic(1, found));
    }
    if !header_line.contains(',') {
        return Err(match separator_instead_of_comma(header_line, &lines) {
            Some(found) => not_classic(1, found),
            None => WaveFileError::OneColumn {
                path: path.to_path_buf(),
            },
        });
    }
    let raw_header: Vec<&str> = split(header_line).collect();
    if raw_header
        .first()
        .is_some_and(|field| parse_spice_number_allowing_non_finite(field).is_some())
    {
        return Err(not_classic(1, CsvDeviation::NoHeader));
    }
    let width = raw_header.len();
    let header: Vec<String> = raw_header.iter().map(|field| sanitise(field)).collect();

    let samples = &lines[1..];
    if samples.is_empty() {
        return Err(WaveFileError::NoData {
            path: path.to_path_buf(),
        });
    }

    // The file's shape is settled before any option is applied to it, so a file that is not
    // classic CSV is reported as that, rather than as a column or a name count that its
    // misread header happened not to match.
    for (row, (number, line)) in samples.iter().enumerate() {
        if let Some(found) = line_shape(line) {
            return Err(not_classic(*number, found));
        }
        // The line straight after the header is where a preamble, a units row or a second
        // header shows itself: text where the first sample should be. Named as that, with where
        // the samples do start, rather than as a field that is "not a number".
        if row == 0 && !begins_with_a_number(&split(line).collect::<Vec<_>>()) {
            let first_sample = samples
                .iter()
                .find(|(_, later)| begins_with_a_number(&split(later).collect::<Vec<_>>()))
                .map(|(later, _)| *later);
            return Err(not_classic(
                *number,
                CsvDeviation::TextAfterHeader { first_sample },
            ));
        }
    }

    let time_index = resolve_column(&options.time, &header, width, path)?;
    let value_indices: Vec<usize> = match &options.columns {
        Some(requested) => requested
            .iter()
            .map(|column| resolve_column(column, &header, width, path))
            .collect::<Result<_, _>>()?,
        None => (0..width).filter(|index| *index != time_index).collect(),
    };

    let names: Vec<String> = match &options.names {
        Some(given) => {
            if given.len() != value_indices.len() {
                return Err(WaveFileError::NameCountMismatch {
                    path: path.to_path_buf(),
                    names: given.len(),
                    columns: value_indices.len(),
                });
            }
            given.clone()
        }
        None => value_indices
            .iter()
            .map(|index| {
                header
                    .get(*index)
                    .filter(|name| !name.is_empty())
                    .cloned()
                    .unwrap_or_else(|| format!("c{}", index + 1))
            })
            .collect(),
    };

    // Two outputs under one name is not a cosmetic defect: these are top-level signal names, so
    // a `ref=` naming the pair cannot say which of them it means. Compared case-insensitively,
    // because every other name this crate resolves -- an element name, a `.param`, a column
    // named in `time=`/`cols=` -- resolves that way, so `Volt` and `volt` are one name here too.
    if let Some((first, second)) = first_repeated_name(&names) {
        return Err(WaveFileError::DuplicateOutputName {
            path: path.to_path_buf(),
            name: names[second].clone(),
            columns: (value_indices[first] + 1, value_indices[second] + 1),
            from_header: options.names.is_none(),
        });
    }

    let mut times: Vec<f64> = Vec::new();
    let mut values: Vec<Vec<f64>> = vec![Vec::new(); value_indices.len()];
    for (number, line) in samples {
        let fields: Vec<&str> = split(line).collect();
        if fields.len() != width {
            return Err(WaveFileError::RaggedRow {
                path: path.to_path_buf(),
                line: *number,
                expected: width,
                found: fields.len(),
            });
        }
        let time = number_at(&fields, time_index, *number, path)?;
        if let Some(previous) = times.last() {
            if time < *previous {
                return Err(WaveFileError::TimeNotMonotonic {
                    path: path.to_path_buf(),
                    line: *number,
                    previous: *previous,
                    found: time,
                });
            }
        }
        times.push(time);
        for (slot, index) in value_indices.iter().enumerate() {
            values[slot].push(number_at(&fields, *index, *number, path)?);
        }
    }

    // A sample index read as seconds is the silently-wrong load this module exists to prevent:
    // every value plausible, the column monotonic, nothing refused, and a 10 ms capture spanning
    // 20 s. It is refused rather than repaired, because nothing in the file says what the
    // sample interval was.
    if looks_like_a_sample_index(&times) {
        return Err(WaveFileError::TimeLooksLikeASampleIndex {
            path: path.to_path_buf(),
            samples: times.len(),
        });
    }

    let applied_shift = match options.time_shift {
        TimeShift::Auto => -times[0],
        TimeShift::None => 0.0,
        TimeShift::By(shift) => shift,
    };

    let columns = values
        .into_iter()
        .map(|column| {
            times
                .iter()
                .zip(column)
                .map(|(time, value)| (time + applied_shift, options.scale * value + options.offset))
                .collect()
        })
        .collect();

    Ok(WaveTable {
        names,
        columns,
        applied_shift,
        samples: times.len(),
    })
}

/// A line that cannot be part of classic CSV whatever its fields: a blank line (the trailing
/// ones were already dropped, so this one is before the last sample) or a comment. `#` is the
/// near-universal comment and `%` is what the array-language family writes; CSV has neither.
fn line_shape(line: &str) -> Option<CsvDeviation> {
    let trimmed = line.trim();
    if trimmed.is_empty() {
        Some(CsvDeviation::BlankLine)
    } else if trimmed.starts_with('#') || trimmed.starts_with('%') {
        Some(CsvDeviation::CommentLine)
    } else {
        None
    }
}

/// The separator a header line with no comma uses instead, or `None` when it has a single
/// field and so no separator at all.
///
/// For a semicolon file, the first decimal-comma number among the samples is named too: it is
/// the usual reason for the semicolon (a European-locale export), and the user converting the
/// file needs to change both.
fn separator_instead_of_comma(header: &str, lines: &[(usize, &str)]) -> Option<CsvDeviation> {
    if header.contains(';') {
        let decimal_comma = lines.iter().skip(1).find_map(|(number, line)| {
            line.split(';')
                .map(str::trim)
                .find(|field| looks_like_a_decimal_comma(field))
                .map(|field| (*number, field.to_string()))
        });
        Some(CsvDeviation::SemicolonSeparated { decimal_comma })
    } else if header.contains('\t') {
        Some(CsvDeviation::TabSeparated)
    } else if header.split_whitespace().count() > 1 {
        Some(CsvDeviation::WhitespaceSeparated)
    } else {
        None
    }
}

/// Whether a row's first field is a number: what tells a sample from a line of text.
fn begins_with_a_number(fields: &[&str]) -> bool {
    fields
        .first()
        .is_some_and(|field| parse_spice_number_allowing_non_finite(field).is_some())
}

fn split(line: &str) -> impl Iterator<Item = &str> {
    line.split(',').map(str::trim)
}

/// The first pair of names that are the same name, as positions in `names`.
///
/// Quadratic in the output count on purpose: a capture has channels, not thousands of them, and
/// the comparison has to be the case-insensitive one a `ref=` will use rather than a hash of
/// the bytes. The row loop is where the linear-in-the-file work is, and this is not in it.
fn first_repeated_name(names: &[String]) -> Option<(usize, usize)> {
    names.iter().enumerate().find_map(|(index, name)| {
        names[..index]
            .iter()
            .position(|earlier| earlier.eq_ignore_ascii_case(name))
            .map(|earlier| (earlier, index))
    })
}

/// Whether `times` is a sample index rather than a time base in seconds.
///
/// # What it assumes
///
/// That a time column which is **exactly** `0, 1, 2, ..., n - 1` — consecutive integers, from
/// zero, in units of one — was written as a row counter and not as seconds. A real time column
/// does not look like this: an instrument's sample interval is a power-of-ten fraction of a
/// second, and even a one-sample-per-second logger would have to have started at exactly zero
/// and never dropped or repeated a sample.
///
/// The signature is checked on the whole column, not sampled: one non-integer value, one gap,
/// one repeat anywhere in the file and this is a time column.
///
/// # What it does when the assumption fails
///
/// It refuses a capture that was right. A capture genuinely sampled one second apart from zero
/// loads once its time column is numbered from 1 instead, which this rule does not catch, and
/// `tshift=auto` still starts it at `t = 0`; the refusal's own message says so. Refusing a
/// correct file that a one-line edit reinstates is the cheap error; loading a 10 ms capture as
/// a 20-second one, with every number plausible and nothing to notice, is the dear one.
///
/// # Why three samples
///
/// Two rows of `0` then `1` carry no signature at all — that is also the shape of a hand-written
/// two-point table, a 0-to-1-second ramp, and half the string literals in this module's own
/// tests. From three consecutive integers on, "a table someone typed" stops being the simpler
/// explanation.
///
/// A **one-based** index (`1, 2, 3, ...`) is deliberately not caught: widening the rule to any
/// consecutive run would take in a real capture that happens to start at a whole second, and no
/// export shape in the corpus writes one. Such a file is still read as seconds.
fn looks_like_a_sample_index(times: &[f64]) -> bool {
    const SHORTEST: usize = 3;
    times.len() >= SHORTEST
        && times
            .iter()
            .enumerate()
            .all(|(row, time)| *time == row as f64)
}

/// A column name an output can be addressed by: a netlist name, not arbitrary file text.
///
/// A scope's own headers are close to usable already (`CH1`, `Volt`, `X`) but not reliably so —
/// `Volt(V)` and `CH 1` both occur — and a name with a space or a parenthesis in it cannot be
/// written in a `ref=` field at all.
fn sanitise(field: &str) -> String {
    let cleaned: String = field
        .trim()
        .chars()
        .map(|character| {
            if character.is_ascii_alphanumeric() || character == '_' {
                character
            } else {
                '_'
            }
        })
        .collect();
    cleaned.trim_matches('_').to_string()
}

fn resolve_column(
    column: &ColumnRef,
    header: &[String],
    width: usize,
    path: &Path,
) -> Result<usize, WaveFileError> {
    let found = match column {
        ColumnRef::Index(index) => (*index < width).then_some(*index),
        ColumnRef::Name(name) => header
            .iter()
            .position(|candidate| candidate.eq_ignore_ascii_case(&sanitise(name))),
    };
    found.ok_or_else(|| WaveFileError::NoSuchColumn {
        path: path.to_path_buf(),
        column: column.clone(),
        available: width,
        names: header
            .iter()
            .filter(|name| !name.is_empty())
            .cloned()
            .collect::<BTreeSet<_>>()
            .into_iter()
            .collect(),
    })
}

fn number_at(
    fields: &[&str],
    index: usize,
    line: usize,
    path: &Path,
) -> Result<f64, WaveFileError> {
    let field = fields[index];
    if let Some(value) = parse_spice_number_allowing_non_finite(field) {
        // Rust's own float parser, which this grammar falls back to, accepts `nan`, `inf`
        // and `-inf`. Letting one through is worse than it sounds in both columns:
        //
        //   * a NaN **value** becomes a breakpoint, and the first step that interpolates
        //     across that segment returns NaN for the rest of the run, with nothing anywhere
        //     naming the capture as the cause;
        //   * a NaN **time** defeats the monotonicity check below, because `time < previous`
        //     is false when either side is NaN. The breakpoint list then has no total order,
        //     and `segment_before`'s `partition_point` is documented as returning an
        //     unspecified index on an unsorted slice -- so the waveform is not wrong in some
        //     bounded way, it is arbitrary.
        //
        // `parse_spice_number` itself refuses a non-finite value since #54, but this loader
        // asks `parse_spice_number_allowing_non_finite` so that it keeps *this* refusal: the
        // one that names the file, the line and the column, which a message about a netlist
        // field cannot.
        if !value.is_finite() {
            return Err(WaveFileError::NotFinite {
                path: path.to_path_buf(),
                line,
                column: index + 1,
                field: field.to_string(),
            });
        }
        return Ok(value);
    }
    Err(WaveFileError::NotANumber {
        path: path.to_path_buf(),
        line,
        column: index + 1,
        field: field.to_string(),
    })
}

/// Whether `field` is a number written with a decimal comma, `0,001` or `-1,5e-3`: what a
/// semicolon-separated file from a European-locale instrument writes.
fn looks_like_a_decimal_comma(field: &str) -> bool {
    let body = field.trim().trim_start_matches(['+', '-']);
    match body.split_once(',') {
        Some((before, after)) => {
            !before.is_empty()
                && !after.is_empty()
                && before.chars().all(|c| c.is_ascii_digit())
                // The tail may carry an exponent, which is still a number with the wrong
                // separator: `1,5e-3`.
                && after
                    .chars()
                    .next()
                    .map(|c| c.is_ascii_digit())
                    .unwrap_or(false)
        }
        None => false,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn here() -> PathBuf {
        PathBuf::from("capture.csv")
    }

    fn load_text(text: &str) -> Result<WaveTable, WaveFileError> {
        load_str(text, &here(), &LoadOptions::default())
    }

    /// The plain case, and the one thing about it that is not plain: the header's names become
    /// the outputs' names, so a measurement can say `ref=CH1` rather than `ref=c2`.
    #[test]
    fn a_two_column_csv_loads_with_its_header_as_the_output_name() {
        let table = load_text("Time,CH1\n0,0\n1e-6,5\n2e-6,0\n").unwrap();
        assert_eq!(table.names, vec!["CH1"]);
        assert_eq!(table.columns.len(), 1);
        assert_eq!(table.columns[0], vec![(0.0, 0.0), (1e-6, 5.0), (2e-6, 0.0)]);
        assert_eq!(table.samples, 3);
    }

    /// One block, one output per column -- the shape a multi-channel capture needs, and the
    /// same `output_names` convention every other multi-output block kind uses.
    #[test]
    fn every_column_but_the_time_column_becomes_an_output() {
        let table = load_text("X,CH1,CH2,CH3\n0,1,2,3\n1,4,5,6\n").unwrap();
        assert_eq!(table.names, vec!["CH1", "CH2", "CH3"]);
        assert_eq!(table.columns[1], vec![(0.0, 2.0), (1.0, 5.0)]);
    }

    /// A file off a real instrument, once converted: one header line, then samples, with a
    /// time column centred on the trigger so it starts negative.
    #[test]
    fn a_trigger_centred_capture_is_shifted_to_start_at_zero() {
        let text = "TIME,CH1,CH2\n-5.0e-4,0.00,0.01\n-4.99e-4,0.08,0.02\n0.0,4.98,0.03\n5.0e-4,0.01,0.04\n";
        let table = load_text(text).unwrap();
        assert_eq!(table.names, vec!["CH1", "CH2"]);
        // The capture starts at t = 0 and the shift is reported, not silent: a run that quietly
        // began 500 us before zero would put the whole comparison out of phase.
        assert_eq!(table.applied_shift, 5.0e-4);
        assert_eq!(table.columns[0][0], (0.0, 0.0));
        assert!((table.columns[0][2].0 - 5.0e-4).abs() < 1e-18);
        assert_eq!(table.columns[0][3].0, 1.0e-3);
    }

    /// The same instrument's file as it comes off the instrument, metadata preamble and all,
    /// is not classic CSV: refused with where the text is and where the samples start.
    #[test]
    fn a_metadata_preamble_is_refused_with_where_the_samples_start() {
        let text = "\
Record Length,1.0E+3,,
Sample Interval,1.0E-6,,
TIME,CH1,CH2
-5.0e-4,0.00,0.01
";
        let error = load_text(text).unwrap_err();
        assert_eq!(
            error,
            WaveFileError::NotClassicCsv {
                path: here(),
                line: 2,
                found: CsvDeviation::TextAfterHeader {
                    first_sample: Some(4)
                },
            }
        );
        let message = error.to_string();
        assert!(message.contains("lines 2 to 3 are text"), "{message}");
        assert!(message.contains("first sample is at line 4"), "{message}");
        assert!(
            message.contains("classic CSV: values separated by commas"),
            "{message}"
        );
        assert!(message.contains("Convert the file"), "{message}");
    }

    /// The pre-trigger time is the file's own, when asked for. Both answers are defensible --
    /// which is exactly why the default has to be stated and reported rather than assumed.
    #[test]
    fn the_shift_can_be_declined_or_given_outright() {
        let text = "t,v\n-1,10\n0,20\n1,30\n";
        let kept = load_str(
            text,
            &here(),
            &LoadOptions {
                time_shift: TimeShift::None,
                ..Default::default()
            },
        )
        .unwrap();
        assert_eq!(kept.applied_shift, 0.0);
        assert_eq!(kept.columns[0][0], (-1.0, 10.0));

        let moved = load_str(
            text,
            &here(),
            &LoadOptions {
                time_shift: TimeShift::By(4.0),
                ..Default::default()
            },
        )
        .unwrap();
        assert_eq!(moved.columns[0][0], (3.0, 10.0));
    }

    /// A ×10 probe, and a removed DC offset. Applied to the values and never to the time, which
    /// is why they are one option and not two.
    #[test]
    fn scale_and_offset_are_applied_to_the_values() {
        let table = load_str(
            "t,v\n0,1\n1,2\n",
            &here(),
            &LoadOptions {
                scale: 10.0,
                offset: -0.5,
                ..Default::default()
            },
        )
        .unwrap();
        assert_eq!(table.columns[0], vec![(0.0, 9.5), (1.0, 19.5)]);
    }

    /// The file's shape is reported before any option is applied to it: with `outputs=` set,
    /// a preamble file used to be refused for a name count its misread header did not match.
    #[test]
    fn the_shape_is_reported_before_the_options_are_checked() {
        let text = "Record Length,2000,,\nSample Interval,1.0E-06,,\nTIME,VIN,VOUT,\n-1e-4,5,0,\n";
        let error = load_str(
            text,
            &here(),
            &LoadOptions {
                names: Some(vec!["a".to_string(), "b".to_string()]),
                columns: Some(vec![ColumnRef::Name("VIN".to_string())]),
                ..Default::default()
            },
        )
        .unwrap_err();
        assert_eq!(
            error,
            WaveFileError::NotClassicCsv {
                path: here(),
                line: 2,
                found: CsvDeviation::TextAfterHeader {
                    first_sample: Some(4)
                },
            }
        );
    }

    /// A semicolon, a tab or aligned spaces is refused, and the message names which: the user
    /// converting the file needs to know what to change.
    #[test]
    fn a_separator_other_than_a_comma_is_named() {
        for (text, found, named) in [
            (
                "t;v\n0;1\n1;2\n",
                CsvDeviation::SemicolonSeparated {
                    decimal_comma: None,
                },
                "semicolon-separated",
            ),
            (
                "t\tv\n0\t1\n1\t2\n",
                CsvDeviation::TabSeparated,
                "tab-separated",
            ),
            (
                "t   v\n0   1\n1   2\n",
                CsvDeviation::WhitespaceSeparated,
                "separated by spaces",
            ),
        ] {
            let error = load_text(text).unwrap_err();
            assert_eq!(
                error,
                WaveFileError::NotClassicCsv {
                    path: here(),
                    line: 1,
                    found,
                },
                "{text:?}"
            );
            let message = error.to_string();
            assert!(message.contains(named), "{message}");
            assert!(message.contains("line 1"), "{message}");
            assert!(message.contains("Convert the file"), "{message}");
        }
    }

    /// Without a header there are no names, and line 1 is not quietly taken as data either:
    /// line 1 is always the header, so a file without one is refused.
    #[test]
    fn a_file_with_no_header_is_refused() {
        let error = load_text("0,1\n1,2\n").unwrap_err();
        assert_eq!(
            error,
            WaveFileError::NotClassicCsv {
                path: here(),
                line: 1,
                found: CsvDeviation::NoHeader,
            }
        );
        assert!(error.to_string().contains("no column names"), "{error}");
    }

    /// Names a scope writes are not netlist names. `Volt(V)` cannot be written in a `ref=`
    /// field at all, so it is cleaned rather than passed through to fail later somewhere else.
    #[test]
    fn a_header_name_is_cleaned_into_something_a_netlist_can_say() {
        let table = load_text("Time (s),Volt(V),CH 2\n0,1,2\n1,3,4\n").unwrap();
        assert_eq!(table.names, vec!["Volt_V", "CH_2"]);
    }

    /// Picking columns, by position or by the name the header gave them. A four-channel capture
    /// where only one channel is wanted should not become four outputs.
    #[test]
    fn a_column_can_be_chosen_by_name_or_by_position() {
        let text = "TIME,CH1,CH2\n0,1,2\n1,3,4\n";
        let by_name = load_str(
            text,
            &here(),
            &LoadOptions {
                columns: Some(vec![ColumnRef::Name("CH2".to_string())]),
                ..Default::default()
            },
        )
        .unwrap();
        assert_eq!(by_name.names, vec!["CH2"]);
        assert_eq!(by_name.columns[0], vec![(0.0, 2.0), (1.0, 4.0)]);

        let by_index = load_str(
            text,
            &here(),
            &LoadOptions {
                columns: Some(vec![ColumnRef::Index(1)]),
                ..Default::default()
            },
        )
        .unwrap();
        assert_eq!(by_index.columns[0], vec![(0.0, 1.0), (1.0, 3.0)]);
    }

    /// The time column is not always first: a logger that prints its channels and then a
    /// timestamp is a normal thing to meet.
    #[test]
    fn the_time_column_does_not_have_to_be_the_first_one() {
        let table = load_str(
            "CH1,CH2,TIME\n1,2,0\n3,4,1\n",
            &here(),
            &LoadOptions {
                time: ColumnRef::Name("TIME".to_string()),
                ..Default::default()
            },
        )
        .unwrap();
        assert_eq!(table.names, vec!["CH1", "CH2"]);
        assert_eq!(table.columns[0], vec![(0.0, 1.0), (1.0, 3.0)]);
    }

    /// `outputs=` renames, and a count that does not match the columns is refused rather than
    /// applied to the first few.
    #[test]
    fn names_can_be_given_and_a_wrong_count_is_refused() {
        let text = "t,a,b\n0,1,2\n1,3,4\n";
        let named = load_str(
            text,
            &here(),
            &LoadOptions {
                names: Some(vec!["gate".to_string(), "drain".to_string()]),
                ..Default::default()
            },
        )
        .unwrap();
        assert_eq!(named.names, vec!["gate", "drain"]);

        let error = load_str(
            text,
            &here(),
            &LoadOptions {
                names: Some(vec!["only_one".to_string()]),
                ..Default::default()
            },
        )
        .unwrap_err();
        assert!(
            matches!(error, WaveFileError::NameCountMismatch { .. }),
            "{error}"
        );
    }

    /// Every refusal names the file, the line and the problem. Asserted together because the
    /// message *is* the feature here: a capture that will not load is the one moment a user
    /// needs to be told exactly what is wrong with their file.
    #[test]
    fn every_refusal_says_what_is_wrong_and_where() {
        let cases: Vec<(&str, &str)> = vec![
            (
                "t,v\n0,1\n1\n",
                "line 3: 1 fields, but the header on line 1 has 2",
            ),
            (
                "t,v\n0,1\n1,oops\n",
                "line 3 column 2: 'oops' is not a number",
            ),
            (
                "t,v\n0,1\n-1,2\n",
                "line 3: time went backwards, from 0 to -1",
            ),
            ("t,v\n", "holds no samples"),
            ("v\n1\n2\n", "line 1: the header names one column"),
        ];
        for (text, expected) in cases {
            let error = load_text(text).unwrap_err().to_string();
            assert!(
                error.contains(expected),
                "{text:?}\n  expected to contain: {expected}\n  got: {error}"
            );
            assert!(error.contains("capture.csv"), "no file name in: {error}");
        }
    }

    /// A European-locale export writes semicolons because its numbers carry decimal commas.
    /// The refusal names both, with the first such number and its line.
    #[test]
    fn a_decimal_comma_is_named_with_the_semicolon() {
        let error = load_text("t;v\n0,000;1,23\n0,001;2,34\n").unwrap_err();
        assert_eq!(
            error,
            WaveFileError::NotClassicCsv {
                path: here(),
                line: 1,
                found: CsvDeviation::SemicolonSeparated {
                    decimal_comma: Some((2, "0,000".to_string())),
                },
            }
        );
        let message = error.to_string();
        assert!(
            message.contains("decimal commas ('0,000' at line 2)"),
            "{message}"
        );
        assert!(
            message.contains("a decimal point in every number"),
            "{message}"
        );
    }

    /// A missing column says what the file does have. A user who guessed `CH3` on a two-channel
    /// capture should not have to open the file to find out what it holds.
    #[test]
    fn a_missing_column_lists_the_ones_that_exist() {
        let error = load_str(
            "TIME,CH1,CH2\n0,1,2\n",
            &here(),
            &LoadOptions {
                columns: Some(vec![ColumnRef::Name("CH3".to_string())]),
                ..Default::default()
            },
        )
        .unwrap_err()
        .to_string();
        assert!(error.contains("no column 'CH3'"), "{error}");
        assert!(error.contains("CH1"), "{error}");
        assert!(error.contains("CH2"), "{error}");
    }

    /// A blank line before the last sample, and a `#` or `%` comment anywhere, are not CSV:
    /// each is refused at its own line.
    #[test]
    fn a_blank_or_comment_line_is_refused_at_its_line() {
        for (text, line, found) in [
            ("t,v\n0,1\n\n1,2\n", 3, CsvDeviation::BlankLine),
            (
                "# exported 2026-11-19\nt,v\n0,1\n",
                1,
                CsvDeviation::CommentLine,
            ),
            ("t,v\n0,1\n% a note\n1,2\n", 3, CsvDeviation::CommentLine),
        ] {
            assert_eq!(
                load_text(text).unwrap_err(),
                WaveFileError::NotClassicCsv {
                    path: here(),
                    line,
                    found,
                },
                "{text:?}"
            );
        }
    }

    /// What changes the bytes and not the format loads: `CRLF` line endings, blank lines after
    /// the last sample, and a UTF-8 byte-order mark.
    #[test]
    fn crlf_trailing_blank_lines_and_a_byte_order_mark_load() {
        for text in [
            "t,v\r\n0,1\r\n1,2\r\n",
            "t,v\n0,1\n1,2\n\n\n",
            "t,v\r\n0,1\r\n1,2\r\n\r\n",
            "\u{feff}t,v\n0,1\n1,2\n",
        ] {
            let table = load_text(text).unwrap_or_else(|e| panic!("{text:?}: {e}"));
            assert_eq!(table.names, vec!["v"], "{text:?}");
            assert_eq!(table.columns[0], vec![(0.0, 1.0), (1.0, 2.0)], "{text:?}");
        }
    }

    /// The netlist's own number grammar, so a hand-written capture reads the way a netlist
    /// does -- and an instrument's `1.0E-6` reads too, which is the spelling that actually
    /// turns up.
    #[test]
    fn a_field_may_be_written_in_either_grammar() {
        let table = load_text("t,v\n0,1.0E-6\n1u,2\n2e-6,3m\n").unwrap();
        assert_eq!(table.columns[0][0].1, 1.0e-6);
        assert_eq!(table.columns[0][1].0, 1.0e-6);
        assert_eq!(table.columns[0][2].1, 3.0e-3);
    }

    /// Two samples at the same instant are a step, which is a real thing a logger writes and
    /// which PWL already handles. Only going *backwards* is an error.
    #[test]
    fn a_repeated_timestamp_is_a_step_not_an_error() {
        let table = load_text("t,v\n0,0\n1,0\n1,5\n2,5\n").unwrap();
        assert_eq!(table.columns[0].len(), 4);
        assert_eq!(table.columns[0][1], (1.0, 0.0));
        assert_eq!(table.columns[0][2], (1.0, 5.0));
    }

    /// 100 000 samples, which is a deep-memory export, loaded in one pass. Guards against the
    /// loader being quadratic in the sample count -- a `contains`-per-row or a re-scan per
    /// column would turn a 2 MB file into minutes.
    #[test]
    fn a_hundred_thousand_samples_load_in_one_pass() {
        let mut text = String::from("TIME,CH1,CH2\n");
        for index in 0..100_000 {
            let time = index as f64 * 1e-7;
            text.push_str(&format!("{time:e},{},{}\n", index % 7, index % 3));
        }
        let started = std::time::Instant::now();
        let table = load_text(&text).unwrap();
        assert_eq!(table.samples, 100_000);
        assert_eq!(table.columns.len(), 2);
        assert_eq!(table.columns[0].len(), 100_000);
        // Generous on purpose: this is a guard against an accidental O(n^2), not a benchmark.
        assert!(
            started.elapsed().as_secs() < 5,
            "loading 100k samples took {:?}",
            started.elapsed()
        );
    }

    /// A file with one data row is a constant, not an error: it is what a single-point reference
    /// is, and PWL already answers it everywhere.
    #[test]
    fn one_data_row_is_a_constant() {
        let table = load_text("t,v\n0,7\n").unwrap();
        assert_eq!(table.columns[0], vec![(0.0, 7.0)]);
    }

    /// Two columns headed the same thing cannot both be an output: one `ref=` would have to
    /// mean both of them.
    #[test]
    fn two_outputs_cannot_share_a_name() {
        let error = load_text("t,vc,vc\n0,1,2\n1,3,4\n").unwrap_err();
        match &error {
            WaveFileError::DuplicateOutputName {
                name,
                columns,
                from_header,
                ..
            } => {
                assert_eq!(name, "vc");
                assert_eq!(*columns, (2, 3));
                assert!(*from_header);
            }
            other => panic!("expected DuplicateOutputName, got {other:?}"),
        }
        let message = error.to_string();
        assert!(message.contains("capture.csv"), "{message}");
        assert!(message.contains("outputs="), "{message}");
    }

    /// `Vc` and `vc` are one name, because every other name this crate resolves -- an element,
    /// a `.param`, a column named in `cols=` -- resolves case-insensitively. A pair that only
    /// differs in case would be two signals whose `ref=` is still ambiguous.
    #[test]
    fn a_name_repeated_in_another_case_is_the_same_name() {
        let error = load_text("t,Vc,vc\n0,1,2\n1,3,4\n").unwrap_err();
        assert!(
            matches!(error, WaveFileError::DuplicateOutputName { .. }),
            "{error}"
        );
    }

    /// An `outputs=` list that repeats itself is refused by the same rule, and the message
    /// names the list rather than the header -- the remedy is not the same one.
    #[test]
    fn an_outputs_list_that_repeats_itself_is_refused() {
        let error = load_str(
            "t,a,b\n0,1,2\n1,3,4\n",
            &here(),
            &LoadOptions {
                names: Some(vec!["vc".to_string(), "vc".to_string()]),
                ..Default::default()
            },
        )
        .unwrap_err();
        match &error {
            WaveFileError::DuplicateOutputName { from_header, .. } => assert!(!*from_header),
            other => panic!("expected DuplicateOutputName, got {other:?}"),
        }
        assert!(error.to_string().contains("twice"), "{error}");
    }

    /// A first column of consecutive integers from zero is a sample index, and reading it as
    /// seconds is the one failure here that nothing downstream could notice -- so it is
    /// refused, and the refusal says to convert the column to seconds.
    #[test]
    fn a_time_column_that_counts_rows_is_refused() {
        let error = load_text("X,CH1\n0,10\n1,20\n2,30\n").unwrap_err();
        assert!(
            matches!(
                error,
                WaveFileError::TimeLooksLikeASampleIndex { samples: 3, .. }
            ),
            "{error}"
        );
        let message = error.to_string();
        assert!(message.contains("sample index"), "{message}");
        assert!(
            message.contains("Convert the time column to seconds"),
            "{message}"
        );
        assert!(!message.contains("tstep"), "{message}");
    }

    /// Where the rule stops. Two rows of `0` then `1` are as much a hand-written two-point
    /// table as a sample index, and half the literals in this very module are that shape, so
    /// the signature needs three. A run that starts at one, or that skips a value, is a time
    /// column.
    #[test]
    fn the_sample_index_rule_needs_three_consecutive_integers_from_zero() {
        for text in [
            "t,v\n0,1\n1,2\n",        // two rows: no signature
            "t,v\n1,1\n2,2\n3,3\n",   // one-based: deliberately not caught
            "t,v\n0,1\n1,2\n3,3\n",   // a gap
            "t,v\n0,1\n1,2\n1,3\n",   // a repeat
            "t,v\n0,1\n0.5,2\n1,3\n", // not integers
            "t,v\n-1,1\n0,2\n1,3\n",  // consecutive, but not from zero
        ] {
            let table = load_text(text).unwrap_or_else(|error| panic!("{text:?}: {error}"));
            assert!(!table.columns[0].is_empty(), "{text:?}");
        }
    }

    /// An unreadable file names the path and the operating system's own reason, rather than a
    /// message this crate invented about a file it never saw.
    #[test]
    fn a_missing_file_names_the_path_and_the_reason() {
        let error = load(
            Path::new("definitely-not-here-7f3a.csv"),
            &LoadOptions::default(),
        )
        .unwrap_err()
        .to_string();
        assert!(error.contains("definitely-not-here-7f3a.csv"), "{error}");
        assert!(error.contains("cannot read"), "{error}");
    }
}
