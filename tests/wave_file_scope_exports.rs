//! The loader behind `kind=filewave`, against a corpus of scope-export *shapes*.
//!
//! # Why a corpus, and why synthetic
//!
//! `wave_file.rs`'s unit tests are written in string literals: each one is a few lines chosen
//! to exercise one branch. This file asks a different question: **what happens to a capture
//! that came off an instrument?** Every file in `tests/fixtures/scope-exports/` was written by
//! `generate.py` beside them, one per *shape* a capture arrives in: a preamble, CRLF, a
//! trigger-centred time base, a units row, a sample index, another separator.
//!
//! # Classic CSV only
//!
//! Since general-mna#149 the loader reads classic CSV and nothing else. So most of this corpus
//! is refused, and that is what it pins: for each shape, the exact deviation found, the line it
//! was found on, and a message that says what classic CSV is and to convert the file. A shape
//! that loads states its outcome in full (names, sample count, applied shift, span), because a
//! change in any of it is a change in what a user's capture becomes.

use std::path::{Path, PathBuf};

use general_mna::wave_file::{
    load, load_str, ColumnRef, CsvDeviation, LoadOptions, TimeShift, WaveFileError, WaveTable,
};

fn fixture(name: &str) -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("tests/fixtures/scope-exports")
        .join(name)
}

fn loaded(name: &str) -> WaveTable {
    load(&fixture(name), &LoadOptions::default())
        .unwrap_or_else(|error| panic!("'{name}' should load: {error}"))
}

fn loaded_with(name: &str, options: &LoadOptions) -> WaveTable {
    load(&fixture(name), options).unwrap_or_else(|error| panic!("'{name}' should load: {error}"))
}

fn refused(name: &str) -> WaveFileError {
    match load(&fixture(name), &LoadOptions::default()) {
        Ok(table) => panic!(
            "'{name}' should be refused, but loaded {} samples",
            table.samples
        ),
        Err(error) => error,
    }
}

/// The time of the first and last breakpoint of one column.
fn span(table: &WaveTable, column: usize) -> (f64, f64) {
    let points = &table.columns[column];
    (points[0].0, points[points.len() - 1].0)
}

fn close(left: f64, right: f64) -> bool {
    (left - right).abs() <= 1e-12 * right.abs().max(1.0)
}

/// A two-channel capture in classic CSV, for the options below.
const TWO_CHANNELS: &str = "TIME,CH1,CH2\n-1e-3,3.3,0.1\n0,3.3,0.2\n1e-3,0,0.3\n";

fn two_channels(options: &LoadOptions) -> Result<WaveTable, WaveFileError> {
    load_str(TWO_CHANNELS, Path::new("two-channels.csv"), options)
}

// ---------------------------------------------------------------------------------------------
// Shapes that load
// ---------------------------------------------------------------------------------------------

/// Two columns, a one-line header, and a time base centred on the trigger.
///
/// The simplest export there is, and still not trivial: its time column runs from -5 ms to
/// +5 ms, and `TimeShift::Auto` must move the whole capture to start at zero and *say* by how
/// much, so a run can report it.
#[test]
fn two_columns_centred_on_the_trigger() {
    let table = loaded("two-column-trigger-centred.csv");

    assert_eq!(table.names, ["CH1"], "the header names the output");
    assert_eq!(table.samples, 21);
    assert!(
        close(table.applied_shift, 5.0e-3),
        "a -5 ms start is shifted forward by 5 ms, reported as {}",
        table.applied_shift
    );
    let (first, last) = span(&table, 0);
    assert!(close(first, 0.0), "the capture starts at zero, not {first}");
    assert!(
        close(last, 10.0e-3),
        "and spans its 10 ms window, not {last}"
    );
}

/// CRLF line endings and a trailing blank line: every export written on or for Windows.
///
/// A stray `\r` left on the last field of each row would make every value unparseable, and a
/// trailing blank line is a ragged row of zero fields if it is not dropped first.
#[test]
fn crlf_and_a_trailing_blank_line() {
    let table = loaded("crlf-trailing-blank.csv");

    assert_eq!(table.names, ["CH1"]);
    assert_eq!(table.samples, 21, "the trailing blank line is not a row");
    assert!(table.columns[0].iter().all(|(_, value)| value.is_finite()));
}

/// `E-03`, `e-3`, a leading `+`, a bare `0`, and a value with no exponent.
///
/// One file per vendor's idea of how to print a float would be a dozen files. This is every
/// spelling in one, which is the same test.
#[test]
fn every_spelling_of_a_float() {
    let table = loaded("exponent-and-sign-forms.csv");

    assert_eq!(table.samples, 7);
    let values: Vec<f64> = table.columns[0].iter().map(|(_, value)| *value).collect();
    assert_eq!(values, [0.0, 0.0, 1.2, 2.2, 3.0, 3.3, 3.3]);
    let times: Vec<f64> = table.columns[0].iter().map(|(time, _)| *time).collect();
    assert!(close(times[0], 0.0), "-5.0000000E-03 shifted to zero");
    assert!(
        close(times[1], 1.0e-3),
        "-4e-3 is the same number: {}",
        times[1]
    );
    assert!(
        close(times[5], 5.0e-3),
        "a bare 0 is the trigger instant: {}",
        times[5]
    );
}

/// A capture that already starts at zero: `TimeShift::Auto` must be a no-op, and must report it.
#[test]
fn auto_shift_leaves_a_zero_based_capture_alone() {
    let table = loaded("zero-based-time.csv");

    assert_eq!(table.samples, 21);
    assert!(
        close(table.applied_shift, 0.0),
        "nothing to shift, so nothing is reported: {}",
        table.applied_shift
    );
    let (first, last) = span(&table, 0);
    assert!(close(first, 0.0));
    assert!(close(last, 10.0e-3));
}

/// Two samples at one instant -- a logger's record of an edge. Legal: time never *decreases*.
///
/// It leaves a zero-width segment in the breakpoint list, which the linear arm has to survive
/// rather than divide by.
#[test]
fn two_samples_at_one_instant_are_an_edge_not_an_error() {
    let table = loaded("repeated-timestamp.csv");

    assert_eq!(table.samples, 4);
    let times: Vec<f64> = table.columns[0].iter().map(|(time, _)| *time).collect();
    assert!(close(times[1], 1.0e-3));
    assert!(
        close(times[2], 1.0e-3),
        "both samples keep their shared stamp"
    );
    let values: Vec<f64> = table.columns[0].iter().map(|(_, value)| *value).collect();
    assert_eq!(values, [0.0, 0.0, 3.3, 3.3], "and the step between them");
}

/// `tshift=none` keeps the instrument's own time base, negative times included.
#[test]
fn the_shift_can_be_declined() {
    let options = LoadOptions {
        time_shift: TimeShift::None,
        ..LoadOptions::default()
    };
    let table = loaded_with("two-column-trigger-centred.csv", &options);

    assert!(close(table.applied_shift, 0.0), "nothing was applied");
    let (first, last) = span(&table, 0);
    assert!(
        close(first, -5.0e-3),
        "the capture still begins before the trigger: {first}"
    );
    assert!(close(last, 5.0e-3));
}

/// `scale=` and `offset=` are the ×10 probe and the removed DC term, applied once at load.
#[test]
fn a_times_ten_probe_and_a_removed_offset() {
    let options = LoadOptions {
        scale: 10.0,
        offset: -1.0,
        ..LoadOptions::default()
    };
    let table = loaded_with("exponent-and-sign-forms.csv", &options);

    let values: Vec<f64> = table.columns[0].iter().map(|(_, value)| *value).collect();
    assert_eq!(
        values,
        [-1.0, -1.0, 11.0, 21.0, 29.0, 32.0, 32.0],
        "scale * v + offset"
    );
}

// ---------------------------------------------------------------------------------------------
// The options
// ---------------------------------------------------------------------------------------------

/// `cols=` by header name picks one channel out of two, matched case-insensitively and named
/// as the file spells it.
#[test]
fn one_channel_chosen_by_its_name() {
    let table = two_channels(&LoadOptions {
        columns: Some(vec![ColumnRef::Name("ch2".into())]),
        ..LoadOptions::default()
    })
    .unwrap();
    assert_eq!(table.names, ["CH2"]);
    assert_eq!(table.columns.len(), 1);
    assert_eq!(table.columns[0][0].1, 0.1);
}

/// `outputs=` renames the channels.
#[test]
fn explicit_names_override_the_header() {
    let table = two_channels(&LoadOptions {
        names: Some(vec!["vgate".into(), "vcap".into()]),
        ..LoadOptions::default()
    })
    .unwrap();
    assert_eq!(table.names, ["vgate", "vcap"]);
}

/// `outputs=` with the wrong count is refused rather than zipped short.
#[test]
fn a_name_per_column_or_none() {
    match two_channels(&LoadOptions {
        names: Some(vec!["only-one".into()]),
        ..LoadOptions::default()
    }) {
        Err(WaveFileError::NameCountMismatch { names, columns, .. }) => {
            assert_eq!((names, columns), (1, 2));
        }
        other => panic!("expected NameCountMismatch, got {other:?}"),
    }
}

/// `time=` can name a column that is not the first one.
#[test]
fn the_time_column_can_be_named() {
    let table = load_str(
        "CH1,TIME,CH2\n3.3,-1e-3,0.1\n0,1e-3,0.2\n",
        Path::new("time-in-the-middle.csv"),
        &LoadOptions {
            time: ColumnRef::Name("time".into()),
            ..LoadOptions::default()
        },
    )
    .unwrap();
    assert_eq!(
        table.names,
        ["CH1", "CH2"],
        "the time column is not an output"
    );
    assert!(close(table.applied_shift, 1.0e-3));
}

/// A column that is not there names what is, so the next attempt can be right.
#[test]
fn a_missing_column_lists_the_ones_that_exist() {
    match two_channels(&LoadOptions {
        columns: Some(vec![ColumnRef::Name("CH3".into())]),
        ..LoadOptions::default()
    }) {
        Err(error @ WaveFileError::NoSuchColumn { .. }) => {
            let message = error.to_string();
            assert!(message.contains("column 'CH3'"), "{message}");
            assert!(
                message.contains("CH1"),
                "and says what it does have: {message}"
            );
        }
        other => panic!("expected NoSuchColumn, got {other:?}"),
    }
}

/// `outputs=` that repeats a name is refused, naming the list as the thing to correct.
#[test]
fn an_outputs_list_that_repeats_a_name_is_refused() {
    match two_channels(&LoadOptions {
        names: Some(vec!["vc".into(), "VC".into()]),
        ..LoadOptions::default()
    }) {
        Err(error @ WaveFileError::DuplicateOutputName { .. }) => {
            let message = error.to_string();
            assert!(
                message.contains("outputs= gives that name twice"),
                "{message}"
            );
        }
        other => panic!("expected DuplicateOutputName, got {other:?}"),
    }
}

// ---------------------------------------------------------------------------------------------
// Shapes that are not classic CSV: refused, each naming what was found and where
// ---------------------------------------------------------------------------------------------

/// Every shape the old loader tolerated and this one refuses, with the deviation and the line
/// it is reported at. Each message must also say what classic CSV is and to convert the file,
/// since that is the whole of what the user can do about it.
#[test]
fn each_shape_that_is_not_classic_csv_is_refused_by_name() {
    let cases: Vec<(&str, usize, CsvDeviation, &str)> = vec![
        (
            "metadata-preamble-two-channels.csv",
            2,
            CsvDeviation::TextAfterHeader {
                first_sample: Some(9),
            },
            "lines 2 to 8 are text, not samples",
        ),
        (
            "long-capture-2500.csv",
            2,
            CsvDeviation::TextAfterHeader {
                first_sample: Some(4),
            },
            "first sample is at line 4",
        ),
        (
            "units-row-under-header.csv",
            2,
            CsvDeviation::TextAfterHeader {
                first_sample: Some(3),
            },
            "line 2 is text, not a sample (a units row",
        ),
        (
            "sample-index-start-increment.csv",
            2,
            CsvDeviation::TextAfterHeader {
                first_sample: Some(3),
            },
            "first sample is at line 3",
        ),
        (
            "setup-only.csv",
            2,
            CsvDeviation::TextAfterHeader { first_sample: None },
            "no line after the header begins with a number",
        ),
        (
            "interleaved-metadata-and-data.csv",
            2,
            CsvDeviation::TextAfterHeader { first_sample: None },
            "no line after the header begins with a number",
        ),
        (
            "tab-separated.tsv",
            1,
            CsvDeviation::TabSeparated,
            "it is tab-separated",
        ),
        (
            "whitespace-aligned.txt",
            1,
            CsvDeviation::CommentLine,
            "it has a comment line",
        ),
        (
            "decimal-comma-semicolon.csv",
            1,
            CsvDeviation::SemicolonSeparated {
                decimal_comma: Some((2, "-5,0000000e-03".to_string())),
            },
            "semicolon-separated, with decimal commas ('-5,0000000e-03' at line 2)",
        ),
    ];
    for (name, line, found, phrase) in cases {
        let error = refused(name);
        assert_eq!(
            error,
            WaveFileError::NotClassicCsv {
                path: fixture(name),
                line,
                found,
            },
            "{name}"
        );
        let message = error.to_string();
        assert!(message.contains(name), "{name}: names the file: {message}");
        assert!(
            message.contains(&format!("line {line}: not classic CSV")),
            "{name}: and the line: {message}"
        );
        assert!(
            message.contains(phrase),
            "{name}: and what was found: {message}"
        );
        assert!(
            message.contains(
                "A capture must be classic CSV: values separated by commas, a decimal point in \
                 every number, the column names on line 1, and one sample per line after it"
            ),
            "{name}: and what classic CSV is: {message}"
        );
        assert!(
            message.ends_with("Convert the file"),
            "{name}: and what to do: {message}"
        );
    }
}

/// Amplitudes with no time column: the header names one column, which a waveform cannot be.
/// The message no longer offers `time=none`; it says what the file needs.
#[test]
fn values_without_a_time_column() {
    let error = refused("one-column.csv");
    assert!(
        matches!(error, WaveFileError::OneColumn { .. }),
        "{error:?}"
    );
    let message = error.to_string();
    assert!(
        message.contains("line 1: the header names one column"),
        "{message}"
    );
    assert!(message.contains("time column in seconds"), "{message}");
    assert!(!message.contains("time=none"), "{message}");
    assert!(message.ends_with("Convert the file"), "{message}");
}

/// A sample index read as seconds is refused, and the message says to convert the column to
/// seconds: the `tstart=`/`tstep=` it used to name no longer exist.
#[test]
fn a_sample_index_read_as_seconds_is_refused() {
    let error = load_str(
        "X,CH1\n0,3.3\n1,0\n2,3.3\n",
        Path::new("index.csv"),
        &LoadOptions::default(),
    )
    .unwrap_err();
    assert!(
        matches!(
            error,
            WaveFileError::TimeLooksLikeASampleIndex { samples: 3, .. }
        ),
        "{error:?}"
    );
    let message = error.to_string();
    assert!(
        message.contains("Convert the time column to seconds"),
        "{message}"
    );
    assert!(!message.contains("tstep"), "{message}");
}

// ---------------------------------------------------------------------------------------------
// Classic CSV whose content is refused
// ---------------------------------------------------------------------------------------------

/// A row one field short -- a truncated transfer, or a channel switched off mid-export.
#[test]
fn a_ragged_row_names_its_line_and_both_counts() {
    match refused("ragged-row.csv") {
        WaveFileError::RaggedRow {
            line,
            expected,
            found,
            ..
        } => assert_eq!((line, expected, found), (4, 3, 2)),
        other => panic!("expected RaggedRow, got {other:?}"),
    }
}

/// Two captures concatenated, so the time base starts over partway down.
#[test]
fn a_time_base_that_restarts_is_refused() {
    match refused("time-goes-backwards.csv") {
        WaveFileError::TimeNotMonotonic {
            line,
            previous,
            found,
            ..
        } => {
            assert_eq!(line, 5);
            assert!(
                close(previous, 2.0e-3) && close(found, 0.0),
                "{previous} -> {found}"
            );
        }
        other => panic!("expected TimeNotMonotonic, got {other:?}"),
    }
}

/// An empty field keeps the row's width, so it is a number that is not one.
#[test]
fn a_missing_sample_left_blank() {
    match refused("empty-field.csv") {
        WaveFileError::NotANumber {
            line,
            column,
            field,
            ..
        } => {
            assert_eq!((line, column), (3, 2));
            assert!(
                field.is_empty(),
                "the field quoted is the empty one: {field:?}"
            );
        }
        other => panic!("expected NotANumber, got {other:?}"),
    }
}

/// A clipped sample written as `nan` is refused, naming the line and the column.
///
/// `parse_spice_number` falls back to Rust's own float parser, which accepts `nan`, `inf` and
/// `-inf`. For a netlist field that is a question for another day; for a capture it is not a
/// question at all. A NaN value would become a breakpoint, and the first step that interpolated
/// across that segment would return NaN for the rest of the run, with nothing anywhere naming
/// the capture as the cause.
#[test]
fn an_overrange_sample_is_refused() {
    match refused("overrange-sample.csv") {
        WaveFileError::NotFinite {
            line,
            column,
            field,
            ..
        } => {
            assert_eq!(
                (line, column),
                (4, 2),
                "the third data row, the value column"
            );
            assert_eq!(field, "nan");
        }
        other => panic!("expected NotFinite, got {other:?}"),
    }
}

/// `inf` and `-inf` are refused the same way, at the first of them.
#[test]
fn an_infinite_sample_is_refused() {
    match refused("infinite-sample.csv") {
        WaveFileError::NotFinite { line, field, .. } => {
            assert_eq!(
                line, 3,
                "refused at the first one, not after reading the file"
            );
            assert_eq!(field, "inf");
        }
        other => panic!("expected NotFinite, got {other:?}"),
    }
}

/// A `nan` **timestamp** is the worse half, and the reason the check cannot live in the
/// monotonicity test.
///
/// `time < previous` is false when either side is NaN, so a NaN timestamp passes the ordering
/// check and the breakpoint list it admits has no total order at all. `segment_before`'s
/// `partition_point` is documented as returning an unspecified index on an unsorted slice, so
/// the waveform that results is not wrong in some bounded way -- it is arbitrary.
///
/// This is refused before the ordering check ever runs, because `number_at` is the one place
/// every time and every value in a capture passes through.
#[test]
fn a_nan_timestamp_is_refused_rather_than_silently_admitted() {
    match refused("nan-timestamp.csv") {
        WaveFileError::NotFinite {
            line,
            column,
            field,
            ..
        } => {
            assert_eq!((line, column), (3, 1), "the time column, column one");
            assert_eq!(field, "nan");
        }
        other => panic!("expected NotFinite, got {other:?}"),
    }
}

/// The message says why `nan` is not a number *here*, which `NotANumber` could not.
#[test]
fn the_refusal_explains_itself() {
    let message = refused("nan-timestamp.csv").to_string();

    assert!(
        message.contains("nan-timestamp.csv"),
        "names the file: {message}"
    );
    assert!(message.contains("line 3"), "and the line: {message}");
    assert!(
        message.contains("not a finite one"),
        "and distinguishes this from junk: {message}"
    );
    assert!(
        message.contains("removed or replaced"),
        "and says what to do about it: {message}"
    );
}
