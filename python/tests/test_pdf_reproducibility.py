"""The generated PDF reports must recompile byte-identically.

`make artifacts` is followed by `git diff --exit-code -- notebooks artifacts` as a drift
gate: a non-empty diff is supposed to mean the source change moved a reported equation.
`pdflatex` embeds `/CreationDate`, `/ModDate` and an `/ID` derived from them, so until #97
that gate reported drift on every single run and therefore carried no information at all.
These tests are what keeps the answer honest -- they compile the committed `.tex` files in a
scratch directory and fail if the result differs from itself or from the committed PDF.

They are skipped, loudly, where `pdflatex` is not installed. That includes CI, by decision
(#107): CI runs this suite through `make test` but installs no TeX, because the committed PDF
bytes belong to the pdfTeX release that generated them on a developer machine, not to the
runner image's. The check belongs beside the generator, which only ever runs on a developer
machine -- see the comment on the `rust-python` job in `.github/workflows/ci.yml`.
"""

import importlib.util
import re
import shutil
import tempfile
import unittest
from pathlib import Path

REPOSITORY = Path(__file__).resolve().parents[2]
ARTIFACTS = REPOSITORY / "artifacts"
REPORT_STEMS = (
    "buck_converter_state_space",
    "boost_converter_state_space",
    "buck_boost_converter_state_space",
)
FIXED_STAMP = b"20260801000000"


def _load_generator():
    """Import `scripts/generate_pdfs.py`, which is tooling rather than an installed module."""
    path = REPOSITORY / "scripts" / "generate_pdfs.py"
    spec = importlib.util.spec_from_file_location("general_mna_generate_pdfs", path)
    assert spec is not None and spec.loader is not None, path
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@unittest.skipUnless(shutil.which("pdflatex"), "pdflatex is not installed")
class PdfReproducibilityTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.generator = _load_generator()

    def _compile_in_scratch(self, stem: str, runs: int = 1) -> list[bytes]:
        """Compile a committed report `runs` times in one scratch directory.

        The directory is outside the repository on purpose: a report that only reproduces
        at this checkout's path is not reproducible (GOTCHA-005).
        """
        source = ARTIFACTS / f"{stem}.tex"
        self.assertTrue(source.is_file(), f"missing {source}")
        outputs = []
        with tempfile.TemporaryDirectory() as workspace:
            scratch_tex = Path(workspace) / source.name
            scratch_tex.write_bytes(source.read_bytes())
            for _ in range(runs):
                outputs.append(self.generator.compile_tex(scratch_tex).read_bytes())
        return outputs

    def test_two_compilations_of_one_report_are_byte_identical(self) -> None:
        first, second = self._compile_in_scratch(REPORT_STEMS[0], runs=2)
        self.assertEqual(
            first,
            second,
            "two pdflatex runs over an unchanged .tex produced different bytes, so the "
            "`make artifacts` drift gate can no longer distinguish a real change from a "
            "rebuild -- see #97 and the SOURCE_DATE_EPOCH comment in "
            "scripts/generate_pdfs.py",
        )

    def test_committed_pdfs_are_what_the_committed_tex_compiles_to(self) -> None:
        for stem in REPORT_STEMS:
            with self.subTest(report=stem):
                committed = (ARTIFACTS / f"{stem}.pdf").read_bytes()
                (rebuilt,) = self._compile_in_scratch(stem)
                self.assertEqual(
                    rebuilt,
                    committed,
                    f"artifacts/{stem}.pdf is not what artifacts/{stem}.tex compiles to "
                    "outside this checkout's directory: either the committed PDF is stale "
                    "(run `make artifacts`) or the build has become path-dependent again "
                    "(#97, GOTCHA-005)",
                )

    def test_embedded_dates_are_the_fixed_epoch_and_not_the_clock(self) -> None:
        (rebuilt,) = self._compile_in_scratch(REPORT_STEMS[0])
        stamps = re.findall(rb"/(?:Creation|Mod)Date \(D:(\d{14})", rebuilt)
        self.assertEqual(
            len(stamps),
            2,
            "could not read /CreationDate and /ModDate out of the generated PDF",
        )
        self.assertEqual(
            sorted(set(stamps)),
            [FIXED_STAMP],
            "the embedded dates are not the fixed SOURCE_DATE_EPOCH of "
            "scripts/generate_pdfs.py; a value derived from the clock, the file mtimes or "
            "the commit date only changes the shape of the drift (#97)",
        )


if __name__ == "__main__":
    unittest.main()
