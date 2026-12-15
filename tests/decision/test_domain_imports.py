"""Contract tests: verify perception and decision packages import without error."""

import subprocess
import sys


def test_planner_lazy_numpy():
    # The lazy proxy can already have cached ndarray in the parent test process.
    code = (
        "from runtime.msgs import numpy_compat\n"
        "numpy_compat.numpy_import_is_safe = lambda: False\n"
        "from decision.modules.semantic_planner import SemanticPlannerModule\n"
    )
    subprocess.run([sys.executable, "-c", code], check=True)


def test_import_perception():
    """perception package is importable."""
    import perception


def test_import_decision():
    """decision package is importable."""
    import decision


def test_import_semantic_reconstruction():
    """perception.reconstruction package is importable."""
    import perception.reconstruction


def test_import_all_subpackages():
    """The split perception/decision packages can be imported in one pass."""
    import decision
    import perception
    import perception.reconstruction as reconstruction

    assert perception is not None
    assert decision is not None
    assert reconstruction is not None
