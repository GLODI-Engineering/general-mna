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
//! # The contract, and the four parts of it that are about real files
//!
//! A clean two-column CSV is the easy case and not the one that matters. These four decide
//! whether a capture off an actual instrument loads:
//!
//! 1. **The preamble is skipped by shape, not by vendor.** Every leading line whose first field
//!    is not a number is preamble. Tektronix, Keysight, Rigol and Siglent all write a different
//!    header — a sniffer that had to recognise each of them would be wrong about the fifth.
//! 2. **The column header becomes the output's name.** The last preamble line with the same
//!    field count as the data is the header, so a Rigol `X,CH1,CH2` yields outputs `CH1` and
//!    `CH2` -- and since those are top-level signal names, a measurement reads `ref=CH2`
//!    instead of `ref=c3`.
//! 3. **The time base is shifted to zero by default.** A scope export is centred on the
//!    trigger, so its time column starts negative — commonly at `-5 ms` for a 10 ms window. A
//!    capture that silently began before `t = 0` would put an entire comparison half a window
//!    out of phase, and the simulation would look wrong for a reason nowhere on screen. The
//!    shift is applied and [`WaveTable::applied_shift`] reports it, so the run can say so.
//! 4. **A time base that is not in the data is given, never inferred.** A whole export family
//!    writes a sample *index* in the first column and the real time base in the header, as a
//!    `Start` and an `Increment`. Nothing in the data rows can recover it, so [`TimeBase`]
//!    takes it: `tstart=`/`tstep=` synthesise the times and discard the index column. A file
//!    with **no** time column at all, an ADC log printed over a serial link, is the same case
//!    with nothing to discard: `time=none` ([`LoadOptions::time`] `None`) makes every column a
//!    value, and `tstep=` is then required, since without it nothing says when any sample was
//!    taken ([`WaveFileError::NoTimeBase`], #91).
//!
//! # What is refused rather than guessed
//!
//! **Two outputs under one name.** A units row directly above the data (`second,Volt,Volt`) is
//! a preamble line of the data's own width, so rule 2 picks it and both channels are called
//! `Volt`. These are top-level signal names, and a `ref=Volt` cannot say which channel it
//! means, so the collision is refused and `outputs=` named — see
//! [`WaveFileError::DuplicateOutputName`]. The alternative, preferring the last preamble line
//! whose fields are not all unit words, is a sniffer by another name and rule 1's argument
//! applies to it.
//!
//! **A time column that is a sample index.** A first column of consecutive integers from zero
//! read as seconds spreads a 10 ms capture over 20 s, with every value plausible, the column
//! monotonic and nothing to notice — so it is refused by name, pointing at the `tstart=`/`tstep=`
//! of rule 4. `looks_like_a_sample_index` states what that costs when it is wrong.
//!
//! A **decimal comma**. `0,001;1,23` is a real European-locale export, and the same bytes with
//! a comma delimiter are four fields instead of two. There is no reading that is right for both
//! files, so this one is named and refused with what to do about it.
//!
//! A **non-finite sample**. `nan`, `inf` and `-inf` all parse, because Rust's own float parser
//! accepts them, and none of them is a thing a real signal does. A NaN value would become a
//! breakpoint and take the rest of the run with it; a NaN *timestamp* would pass the
//! monotonicity check below, since `time < previous` is false when either side is NaN, and leave
//! the breakpoint list with no total order for its binary search to rely on. Both are refused at
//! the field, naming the line and the column.
//!
//! Everything else that goes wrong — a ragged row, a non-numeric field, a time column that goes
//! backwards, a file with one column — names the file, the line and the problem. A one-column
//! file's refusal also names `time=none` with `tstep=`, the way it loads if that column is the
//! values.

use std::collections::BTreeSet;
use std::fmt;
use std::path::{Path, PathBuf};

use crate::expression::parse_spice_number_allowing_non_finite;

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

/// Where a capture's sample times come from.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum TimeBase {
    /// The time column, read as seconds. The default, and what every capture that carries its
    /// own time base wants.
    Column,
    /// Synthesised as `start + step * row`, in seconds — whatever the time column holds is
    /// discarded.
    ///
    /// This is for the export family that puts a sample **index** in the first column and the
    /// real time base in the header, as a `Start` and an `Increment`: `X,CH1,CH2,Start,Increment`
    /// over `Sequence,Volt,Volt,-5.0e-03,5.0e-04`. The time base is nowhere in the data rows, so
    /// no reading of them can recover it — it has to be given.
    ///
    /// The time column is still *selected* (and so still excluded from the outputs) under
    /// [`LoadOptions::time`]; it is only its values that go unread, so an index column of text
    /// rather than numbers is no obstacle once `skip=` has put the preamble behind it.
    /// [`TimeShift`] then applies to the synthesised times exactly as it does to a file's own,
    /// so a `start` of `-5 ms` still arrives at `t = 0` under [`TimeShift::Auto`].
    StartStep {
        /// The first sample's time, in seconds — the export's `Start`. Commonly negative, a
        /// scope export being centred on its trigger.
        start: f64,
        /// Seconds between samples — the export's `Increment`. Must be finite and strictly
        /// positive; see [`WaveFileError::UnusableTimeBase`].
        step: f64,
    },
}

/// How a column's samples are read.
#[derive(Debug, Clone, PartialEq)]
pub struct LoadOptions {
    /// Which column holds time. Defaults to the first.
    ///
    /// `None` says the file has **no** time column (#91): every column is a value, and the time
    /// base comes entirely from [`TimeBase::StartStep`]. For a file of pure amplitudes, which is
    /// what an ADC log printed over a serial link looks like. Without a `StartStep` there is no
    /// time base at all, and the load is refused with [`WaveFileError::NoTimeBase`] rather than
    /// given an invented one.
    pub time: Option<ColumnRef>,
    /// Where the sample times come from — see [`TimeBase`].
    pub time_base: TimeBase,
    /// Which columns become outputs, in order. `None` means every column but the time column.
    pub columns: Option<Vec<ColumnRef>>,
    /// Output names, overriding the header's. Must match the column count when given.
    pub names: Option<Vec<String>>,
    /// Preamble lines to drop. `None` detects them by shape.
    pub skip: Option<usize>,
    /// Field separator. `None` detects it.
    pub delimiter: Option<char>,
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
            time: Some(ColumnRef::Index(0)),
            time_base: TimeBase::Column,
            columns: None,
            names: None,
            skip: None,
            delimiter: None,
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
    /// No line in the file begins with a number.
    NoData {
        /// The file that holds no numbers.
        path: PathBuf,
    },
    /// A row has a different field count from the first data row.
    RaggedRow {
        /// The file.
        path: PathBuf,
        /// The offending line, counted as an editor counts them.
        line: usize,
        /// Fields in the first data row.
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
    /// A number written with a decimal comma — see the module doc.
    DecimalComma {
        /// The file.
        path: PathBuf,
        /// The line it is on.
        line: usize,
        /// The field itself.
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
    /// Fewer than two columns, so there is a time column and nothing to read.
    OneColumn {
        /// The file.
        path: PathBuf,
    },
    /// [`LoadOptions::time`] is `None`, so the file has no time column, and no
    /// [`TimeBase::StartStep`] was given to stand in for one (#91). Nothing says when any
    /// sample was taken, and a time base made up here would be a guess.
    NoTimeBase {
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
        /// The names it does have, where it has a header.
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
    /// name is broken whatever produced it: a units row that displaced the channel names, a
    /// capture with two channels genuinely headed the same, or an `outputs=` list that repeats
    /// itself.
    DuplicateOutputName {
        /// The file.
        path: PathBuf,
        /// The name claimed twice, as it would have been registered.
        name: String,
        /// The one-based columns of the file that both claimed it.
        columns: (usize, usize),
        /// Whether the names came from the file's header (`true`) or from `outputs=` (`false`).
        /// The remedy differs: a header needs overriding, an `outputs=` list needs correcting.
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
    /// A synthesised time base ([`TimeBase::StartStep`]) whose numbers cannot make one.
    UnusableTimeBase {
        /// The file.
        path: PathBuf,
        /// The `start` given.
        start: f64,
        /// The `step` given.
        step: f64,
    },
}

impl fmt::Display for WaveFileError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            WaveFileError::Unreadable { path, reason } => {
                write!(f, "cannot read '{}': {reason}", path.display())
            }
            WaveFileError::NoData { path } => write!(
                f,
                "'{}' has no data: no line in it begins with a number",
                path.display()
            ),
            WaveFileError::RaggedRow {
                path,
                line,
                expected,
                found,
            } => write!(
                f,
                "'{}' line {line}: {found} fields, but the first data row has {expected} -- \
                 every row must have the same number",
                path.display()
            ),
            WaveFileError::NotANumber {
                path,
                line,
                column,
                field,
            } => write!(
                f,
                "'{}' line {line} column {column}: '{field}' is not a number",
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
            WaveFileError::DecimalComma { path, line, field } => write!(
                f,
                "'{}' line {line}: '{field}' looks like a number written with a decimal comma. \
                 This file cannot be read either way -- with a comma separator those are two \
                 fields, without one they are a single number -- so re-export it with a \
                 decimal point",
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
                "'{}' has one column: a waveform needs a time column and at least one value \
                 column -- if that column is the values and the file has no time at all, give \
                 time=none with tstep= (the seconds between samples) and, if the first sample \
                 is not at 0, tstart=",
                path.display()
            ),
            WaveFileError::NoTimeBase { path } => write!(
                f,
                "'{}': time=none says the file has no time column, so its time base has to be \
                 given -- add tstep= (the seconds between samples) and, if the first sample is \
                 not at 0, tstart=",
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
                        " -- a units row directly above the data takes the place of the channel \
                         names, which is the usual cause; outputs=<n1,n2,...> names the outputs \
                         itself and overrides the header"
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
                 a sample index, not a time in seconds, and reading it as seconds stretches the \
                 capture over {last} s. An export of this shape carries its real time base in \
                 the header, as a Start and an Increment -- give those as tstart= and tstep= \
                 and the index column is discarded. A capture that really is sampled one second \
                 apart loads under tstart=0 tstep=1",
                path.display(),
                last = samples.saturating_sub(1)
            ),
            WaveFileError::UnusableTimeBase { path, start, step } => write!(
                f,
                "'{}': a synthesised time base needs a finite start and a finite, strictly \
                 positive step, and got start={start}, step={step} -- tstep= is the seconds \
                 between samples (the export's own Increment), which no capture has as zero or \
                 negative",
                path.display()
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
    let lines: Vec<(usize, &str)> = text
        .lines()
        .enumerate()
        .map(|(index, line)| (index + 1, line))
        .filter(|(_, line)| !is_blank_or_comment(line))
        .collect();

    // The delimiter has to be settled first: whether a line "starts with a number" cannot be
    // answered without knowing where its first field ends. `0,0` is one field of nonsense under
    // a whitespace split and two numbers under a comma.
    let delimiter = match options.delimiter {
        Some(delimiter) => Some(delimiter),
        None => detect_delimiter(&lines),
    };

    // Where the numbers start. An explicit `skip=` counts lines of the file as the user sees
    // them, blank and commented ones included, so it matches what an editor shows.
    let first_data = match options.skip {
        Some(skip) => lines
            .iter()
            .position(|(number, _)| *number > skip)
            .ok_or_else(|| WaveFileError::NoData {
                path: path.to_path_buf(),
            })?,
        None => lines
            .iter()
            .position(|(_, line)| starts_with_a_number(line, delimiter))
            .ok_or_else(|| WaveFileError::NoData {
                path: path.to_path_buf(),
            })?,
    };

    if options.time.is_none() && matches!(options.time_base, TimeBase::Column) {
        return Err(WaveFileError::NoTimeBase {
            path: path.to_path_buf(),
        });
    }

    let width = split(lines[first_data].1, delimiter).count();
    if width < 2 && options.time.is_some() {
        return Err(WaveFileError::OneColumn {
            path: path.to_path_buf(),
        });
    }

    // The header is the last preamble line with the data's own field count. Both orders occur:
    // a bare `X,CH1,CH2` on its own, and several metadata lines followed by the names.
    let header: Vec<String> = lines[..first_data]
        .iter()
        .rev()
        .map(|(_, line)| split(line, delimiter).collect::<Vec<_>>())
        .find(|fields| fields.len() == width)
        .map(|fields| fields.iter().map(|field| sanitise(field)).collect())
        .unwrap_or_default();

    let time_index = options
        .time
        .as_ref()
        .map(|column| resolve_column(column, &header, width, path))
        .transpose()?;
    let value_indices: Vec<usize> = match &options.columns {
        Some(requested) => requested
            .iter()
            .map(|column| resolve_column(column, &header, width, path))
            .collect::<Result<_, _>>()?,
        None => (0..width)
            .filter(|index| Some(*index) != time_index)
            .collect(),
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

    if let TimeBase::StartStep { start, step } = options.time_base {
        if !start.is_finite() || !step.is_finite() || step <= 0.0 {
            return Err(WaveFileError::UnusableTimeBase {
                path: path.to_path_buf(),
                start,
                step,
            });
        }
    }

    let mut times: Vec<f64> = Vec::new();
    let mut values: Vec<Vec<f64>> = vec![Vec::new(); value_indices.len()];
    for (number, line) in &lines[first_data..] {
        let fields: Vec<&str> = split(line, delimiter).collect();
        if fields.len() != width {
            return Err(WaveFileError::RaggedRow {
                path: path.to_path_buf(),
                line: *number,
                expected: width,
                found: fields.len(),
            });
        }
        // With a synthesised time base the time column's own field goes unread: it is an index
        // being discarded, and what it holds changes nothing. The monotonicity check below
        // still applies to the synthesised values, and cannot fire on them -- `step` was
        // refused above unless it is finite and strictly positive.
        let time = match (options.time_base, time_index) {
            (TimeBase::Column, Some(time_index)) => number_at(&fields, time_index, *number, path)?,
            // Refused before the first row: `time=none` needs a `StartStep`.
            (TimeBase::Column, None) => unreachable!("NoTimeBase is returned above"),
            (TimeBase::StartStep { start, step }, _) => start + step * times.len() as f64,
        };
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

    if times.is_empty() {
        return Err(WaveFileError::NoData {
            path: path.to_path_buf(),
        });
    }

    // A sample index read as seconds is the silently-wrong load this module exists to prevent:
    // every value plausible, the column monotonic, nothing refused, and a 10 ms capture spanning
    // 20 s. It is refused here rather than repaired, because the real time base is in the
    // header and no reading of the data rows can recover it -- `tstart=`/`tstep=` supply it.
    if matches!(options.time_base, TimeBase::Column) && looks_like_a_sample_index(&times) {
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
/// It refuses a capture that was right. The remedy is the same option the defect itself needs:
/// a capture genuinely sampled one second apart loads under `tstart=0 tstep=1`, which states
/// that time base rather than inferring it, and the refusal's own message says so. Refusing a
/// correct file that one field reinstates is the cheap error; loading a 10 ms capture as a
/// 20-second one, with every number plausible and nothing to notice, is the dear one.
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

fn is_blank_or_comment(line: &str) -> bool {
    let trimmed = line.trim();
    // `#` is the near-universal comment; `%` is what Octave and the array-language family
    // write, and a capture exported from one of those is a file this is meant to read.
    trimmed.is_empty() || trimmed.starts_with('#') || trimmed.starts_with('%')
}

fn starts_with_a_number(line: &str, delimiter: Option<char>) -> bool {
    split(line, delimiter)
        .next()
        .map(|field| {
            // A decimal comma counts as data here even though it will be refused two steps
            // later. Treating it as preamble instead would skip every row of the file and
            // report "no line in it begins with a number", which is true and useless -- the
            // user needs to be told about the separator, not about the absence of data.
            parse_spice_number_allowing_non_finite(field).is_some()
                || looks_like_a_decimal_comma(field)
        })
        .unwrap_or(false)
}

/// Comma, semicolon or tab, whichever appears most across the top of the file; `None` means
/// split on whitespace.
///
/// Counted over several lines rather than one, because the first line of a real export is as
/// likely to be `Record Length,1.0E+3,,` as it is to be the header, and a preamble line written
/// with spaces in a comma-separated file would otherwise decide it.
///
/// A semicolon matters: it is what an instrument set to a European locale writes, and it is the
/// one case where the delimiter and the decimal separator are not both a comma.
fn detect_delimiter(lines: &[(usize, &str)]) -> Option<char> {
    const SAMPLE: usize = 10;
    let head: Vec<&str> = lines.iter().take(SAMPLE).map(|(_, line)| *line).collect();
    let count = |candidate: char| -> usize {
        head.iter()
            .map(|line| line.matches(candidate).count())
            .sum()
    };

    // A European-locale export writes `0,001;1,23`: the comma is inside the numbers and the
    // semicolon separates them. Counting characters alone picks the comma, which splits the
    // numbers in half and produces "'000;1' is not a number" -- a message about the wrong
    // thing. So when a digit-comma-digit appears *and* the file also uses semicolons or tabs,
    // the comma is not a candidate: a file whose fields are comma-separated does not also
    // separate them with semicolons.
    //
    // The decimal comma is still refused (there is no reading that is right for both files) --
    // this only makes the refusal name it.
    let decimal_comma = head.iter().any(|line| has_digit_comma_digit(line));
    let candidates: &[char] = if decimal_comma && (count(';') > 0 || count('\t') > 0) {
        &[';', '\t']
    } else {
        &[',', ';', '\t']
    };

    candidates
        .iter()
        .copied()
        .map(|candidate| (candidate, count(candidate)))
        .filter(|(_, count)| *count > 0)
        .max_by_key(|(_, count)| *count)
        .map(|(candidate, _)| candidate)
}

/// Whether `line` holds a `digit,digit` run — the signature of a decimal comma.
fn has_digit_comma_digit(line: &str) -> bool {
    let bytes = line.as_bytes();
    bytes
        .iter()
        .enumerate()
        .skip(1)
        .take(bytes.len().saturating_sub(2))
        .any(|(index, byte)| {
            *byte == b',' && bytes[index - 1].is_ascii_digit() && bytes[index + 1].is_ascii_digit()
        })
}

fn split<'a>(line: &'a str, delimiter: Option<char>) -> Box<dyn Iterator<Item = &'a str> + 'a> {
    match delimiter {
        Some(delimiter) => Box::new(line.split(delimiter).map(str::trim)),
        None => Box::new(line.split_whitespace()),
    }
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
    // Before calling it junk: is it a number with the wrong decimal separator? Saying so is the
    // difference between a user re-exporting the file and a user wondering what is wrong with
    // their instrument.
    if looks_like_a_decimal_comma(field) {
        return Err(WaveFileError::DecimalComma {
            path: path.to_path_buf(),
            line,
            field: field.to_string(),
        });
    }
    Err(WaveFileError::NotANumber {
        path: path.to_path_buf(),
        line,
        column: index + 1,
        field: field.to_string(),
    })
}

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

    /// A file off a real instrument: several metadata lines, then the names, then the numbers --
    /// and a time column centred on the trigger, so it starts negative.
    ///
    /// This is the test that matters most. A clean CSV is not what anyone will point at this.
    #[test]
    fn a_scope_export_loads_preamble_negative_time_and_all() {
        let text = "\
Record Length,1.0E+3,,
Sample Interval,1.0E-6,,
Trigger Point,5.00000000000E+02,,
TIME,CH1,CH2
-5.0e-4,0.00,0.01
-4.99e-4,0.08,0.02
0.0,4.98,0.03
5.0e-4,0.01,0.04
";
        let table = load_str(text, &here(), &LoadOptions::default()).unwrap();
        assert_eq!(table.names, vec!["CH1", "CH2"]);
        // The capture starts at t = 0 and the shift is reported, not silent: a run that quietly
        // began 500 us before zero would put the whole comparison out of phase.
        assert_eq!(table.applied_shift, 5.0e-4);
        assert_eq!(table.columns[0][0], (0.0, 0.0));
        assert!((table.columns[0][2].0 - 5.0e-4).abs() < 1e-18);
        assert_eq!(table.columns[0][3].0, 1.0e-3);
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

    /// Semicolons, tabs and plain whitespace all occur -- a European-locale instrument writes
    /// the first, and anything printed by a microcontroller over a serial link tends to write
    /// the last.
    #[test]
    fn the_separator_is_detected_not_demanded() {
        for text in [
            "t;v\n0;1\n1;2\n",
            "t\tv\n0\t1\n1\t2\n",
            "t v\n0 1\n1 2\n",
            "t   v\n0   1\n1   2\n",
        ] {
            let table = load_text(text).unwrap_or_else(|e| panic!("{text:?}: {e}"));
            assert_eq!(table.columns[0], vec![(0.0, 1.0), (1.0, 2.0)], "{text:?}");
        }
    }

    /// A header is not required. Without one the outputs are named by position, and the first
    /// line is data rather than being eaten as names.
    #[test]
    fn a_file_with_no_header_is_data_from_its_first_line() {
        let table = load_text("0,1\n1,2\n").unwrap();
        assert_eq!(table.names, vec!["c2"]);
        assert_eq!(table.columns[0].len(), 2);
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
                time: Some(ColumnRef::Name("TIME".to_string())),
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
                "line 3: 1 fields, but the first data row has 2",
            ),
            (
                "t,v\n0,1\n1,oops\n",
                "line 3 column 2: 'oops' is not a number",
            ),
            (
                "t,v\n0,1\n-1,2\n",
                "line 3: time went backwards, from 0 to -1",
            ),
            ("just a header\nand another\n", "has no data"),
            ("v\n1\n2\n", "has one column"),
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

    /// A European-locale export is the one failure worth its own message. `0,001;1,23` is four
    /// fields with a comma separator and two numbers without one, and no single reading is right
    /// for both files -- so it is named, with what to do about it, rather than guessed at.
    #[test]
    fn a_decimal_comma_is_named_rather_than_guessed_at() {
        let error = load_text("t;v\n0,000;1,23\n0,001;2,34\n")
            .unwrap_err()
            .to_string();
        assert!(error.contains("decimal comma"), "{error}");
        assert!(error.contains("re-export"), "{error}");
        assert!(error.contains("'0,000'"), "{error}");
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

    /// `skip=` counts the file's lines the way an editor numbers them, blank and commented ones
    /// included -- otherwise a user counting rows in their editor would be off by however many
    /// this loader had quietly dropped.
    #[test]
    fn an_explicit_skip_counts_the_lines_a_user_sees() {
        let text = "a header that starts with 1 number\n\n0,1\n1,2\n";
        let table = load_str(
            text,
            &here(),
            &LoadOptions {
                skip: Some(2),
                ..Default::default()
            },
        )
        .unwrap();
        assert_eq!(table.columns[0], vec![(0.0, 1.0), (1.0, 2.0)]);
    }

    /// Blank lines and `#`/`%` comments are ignored anywhere, not only at the top: Octave and
    /// the rest of the array-language family write `%`, and a capture exported from one of them
    /// is a file this has to read.
    #[test]
    fn blank_lines_and_comments_are_ignored_wherever_they_are() {
        let table =
            load_text("# exported 2026-11-19\n\nt,v\n0,1\n\n% a note mid-file\n1,2\n").unwrap();
        assert_eq!(table.names, vec!["v"]);
        assert_eq!(table.columns[0], vec![(0.0, 1.0), (1.0, 2.0)]);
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
    /// mean both of them. The usual cause is a units row, which the corpus test owns; this is
    /// the rule itself, on a header that simply repeats.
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

    /// A time base given as a start and a step, which is the whole of the option: the time
    /// column's own values are discarded and `start + step * row` takes their place.
    #[test]
    fn a_given_time_base_replaces_the_time_column() {
        let table = load_str(
            "X,CH1\n0,10\n1,20\n2,30\n",
            &here(),
            &LoadOptions {
                time_base: TimeBase::StartStep {
                    start: -1.0e-3,
                    step: 5.0e-4,
                },
                time_shift: TimeShift::None,
                ..Default::default()
            },
        )
        .unwrap();
        assert_eq!(
            table.columns[0],
            vec![(-1.0e-3, 10.0), (-5.0e-4, 20.0), (0.0, 30.0)]
        );
    }

    /// A first column of consecutive integers from zero is a sample index, and reading it as
    /// seconds is the one failure here that nothing downstream could notice -- so it is
    /// refused, and the refusal names the option that states the real time base.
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
        assert!(message.contains("tstart=0 tstep=1"), "{message}");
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

    /// A step of zero, a negative step or a non-finite one cannot be a sample interval, and are
    /// refused before they can become breakpoints with no total order -- the same hazard the
    /// `NotFinite` refusals exist for, reached through the options rather than the file.
    #[test]
    fn a_given_time_base_needs_a_finite_positive_step() {
        for (start, step) in [
            (0.0, 0.0),
            (0.0, -1.0),
            (0.0, f64::NAN),
            (0.0, f64::INFINITY),
            (f64::NAN, 1.0),
        ] {
            let error = load_str(
                "X,CH1\n0,10\n1,20\n2,30\n",
                &here(),
                &LoadOptions {
                    time_base: TimeBase::StartStep { start, step },
                    ..Default::default()
                },
            )
            .unwrap_err();
            assert!(
                matches!(error, WaveFileError::UnusableTimeBase { .. }),
                "start={start}, step={step}: {error}"
            );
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
