"""The optional COLCON_MAKE_JOBS build argument (arm64 native builds on 8 GB units) leaves the default
build exactly as it was: no default value, MAKEFLAGS only set when the argument is given, and the
colcon command line unchanged."""
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
COLCON = "colcon build --executor sequential --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release"


def _text():
    return (REPO / "Dockerfile.jazzy").read_text()


def test_the_argument_has_no_default():
    assert "ARG COLCON_MAKE_JOBS=\n" in _text()


def test_makeflags_only_when_the_argument_is_given():
    text = _text()
    assert 'if [ -n "${COLCON_MAKE_JOBS}" ]; then export MAKEFLAGS="-j${COLCON_MAKE_JOBS}"; fi' in text
    assert text.count("MAKEFLAGS") == 1


def test_the_colcon_command_is_unchanged():
    assert _text().count(COLCON) == 1
