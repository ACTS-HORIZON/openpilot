"""
jetlink from this checkout's jetlink_repo, ahead of anything installed: the
path a device gets from the jetlink link launch_chffrplus.sh makes. And
Jetlink's guard around every test here, so none reaches the machine's own
params, /dev/shm records, sysfs or sudo.
"""
import sys
from pathlib import Path

import pytest

JETLINK_REPO = str(Path(__file__).resolve().parents[4] / 'jetlink_repo')
if JETLINK_REPO in sys.path:
  sys.path.remove(JETLINK_REPO)
sys.path.insert(0, JETLINK_REPO)

from jetlink.openpilot.testing import install_guard

GUARD = install_guard()


@pytest.fixture(autouse=True)
def no_machine_files(tmp_path, monkeypatch):
  # link_on() reads the setting as a file: give every test a params store of its own
  monkeypatch.setenv('PARAMS_ROOT', str(tmp_path / 'params'))
  GUARD.start()
  yield
  assert GUARD.stop() == []
