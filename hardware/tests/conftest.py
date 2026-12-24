import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from pendulum_cad.generate import write_all  # noqa: E402
from pendulum_cad.model import build  # noqa: E402
from pendulum_cad.params import load_params  # noqa: E402


@pytest.fixture(scope="session")
def p():
    return load_params()


@pytest.fixture(scope="session")
def parts(p):
    return build(p)


@pytest.fixture(scope="session")
def out(tmp_path_factory):
    """A fresh build, so the tests never pass on stale files."""
    folder = tmp_path_factory.mktemp("generated")
    write_all(folder)
    return folder
