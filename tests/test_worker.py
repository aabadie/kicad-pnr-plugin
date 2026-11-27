"""pcbnew steps run in a child process."""
import operator

import pytest

from kicad_pnr.kicad.worker import KicadStepError, run_in_kicad


def test_worker_returns_value():
    assert run_in_kicad(operator.add, 2, 3) == 5


def test_worker_reports_child_errors():
    with pytest.raises(KicadStepError, match="ZeroDivisionError"):
        run_in_kicad(operator.truediv, 1, 0)
