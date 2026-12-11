# Scope-export shapes

Twenty-one capture files for the loader behind `kind=filewave`, one per **shape** a measured
waveform can arrive in. Loaded by `tests/wave_file_scope_exports.rs`; written by `generate.py`
in this directory.

They are **synthetic**. No capture off a real instrument has reached this project yet, so every
byte here was written by that script. What they reproduce is not any one vendor's export but the
shapes themselves.

Since general-mna#149 the loader reads **classic CSV only**: values separated by commas, a
decimal point in every number, the column names on line 1, and one sample per line after it.
`CRLF` line endings and blank lines at the end are accepted. So most of these shapes are now
refused, and the corpus pins what the user is told about each one: what classic CSV is, what was
found, on which line, and to convert the file.

The waveform in every file is the same textbook pair: a 1 kHz square drive and the step
response of a series RC across it ($R = 2.2\ \mathrm{k}\Omega$, $C = 100\ \mathrm{nF}$, so
$\tau = 220\ \mu\mathrm{s}$), sampled over a 10 ms window centred on the trigger. Which signal
it is does not matter to a loader; what matters is that a reader can see at a glance whether the
numbers survived the trip.

| File | Shape | Outcome |
|---|---|---|
| `two-column-trigger-centred.csv` | one channel, header, time from −5 ms | loads, shifted by 5 ms |
| `crlf-trailing-blank.csv` | CRLF and a trailing blank line | loads |
| `exponent-and-sign-forms.csv` | `E-03`, `e-3`, `+`, a bare `0`, no exponent | loads |
| `zero-based-time.csv` | already starts at zero | loads, shift 0 |
| `repeated-timestamp.csv` | two samples at one instant | loads |
| `metadata-preamble-two-channels.csv` | metadata preamble, then the channel names | refused at line 2: text before the first sample (line 9) |
| `long-capture-2500.csv` | 2 500 samples under a two-line preamble | refused at line 2: text before the first sample (line 4) |
| `units-row-under-header.csv` | channel names, then a units row | refused at line 2: text before the first sample (line 3) |
| `sample-index-start-increment.csv` | sample index in column 1, time base in a second header line | refused at line 2: text before the first sample (line 3) |
| `setup-only.csv` | a setup file, no numbers | refused at line 2: text, and no sample anywhere |
| `interleaved-metadata-and-data.csv` | metadata in the left columns, data in the right | refused at line 2: text, and no sample anywhere |
| `tab-separated.tsv` | tabs | refused at line 1: tab-separated |
| `whitespace-aligned.txt` | aligned columns under `#`/`%` comments | refused at line 1: a comment line |
| `decimal-comma-semicolon.csv` | `;` separators, `,` decimal point | refused at line 1: semicolon-separated, with the first decimal comma named |
| `one-column.csv` | amplitudes, no time column | refused: `OneColumn` |
| `overrange-sample.csv` | a clipped sample written `nan` | refused: `NotFinite` |
| `nan-timestamp.csv` | a `nan` in the **time** column | refused: `NotFinite` |
| `infinite-sample.csv` | `inf` and `-inf` samples | refused: `NotFinite` |
| `ragged-row.csv` | a row one field short | refused: `RaggedRow` |
| `time-goes-backwards.csv` | two captures concatenated | refused: `TimeNotMonotonic` |
| `empty-field.csv` | a sample left blank | refused: `NotANumber`, named as empty |

**When a real export arrives, add it alongside these rather than editing them.** A fixture whose
provenance is "measured" is worth more than one whose provenance is "written to pass", and the
two kinds should not be mistaken for each other.
