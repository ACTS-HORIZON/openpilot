"""
The checks Jetlink holds a fork to (jetlink_repo/jetlink/openpilot/testing.py,
jetlink_repo/docs/porting.md "The fork's tests"), against this fork's adapter
and both of its modelds.
"""
from pathlib import Path

import pytest

from jetlink.openpilot.testing import check_adapter, check_fallback, check_seam
from openpilot.sunnypilot import jetlink_adapter

ROOT = Path(__file__).resolve().parents[4]
MODELDS = ('openpilot/selfdrive/modeld/modeld.py', 'openpilot/sunnypilot/modeld_v2/modeld.py')
# every hook this fork's lines call
HOOKS = ('should_run', 'status', 'reason', 'prepare', 'attach', 'handed_over', 'state', 'shutdown_step', 'runtime',
         'swap_events')


def set_link(mode: int):
  import os
  store = Path(os.environ['PARAMS_ROOT']) / 'd'
  store.mkdir(parents=True, exist_ok=True)
  (store / jetlink_adapter.LINK_KEY).write_text(str(mode))


def test_the_adapter():
  assert check_adapter(jetlink_adapter, heavy=('openpilot.common.params', 'openpilot.common.swaglog', 'openpilot.cereal')) == []


@pytest.mark.parametrize('modeld', MODELDS)
def test_the_modeld_seam(modeld):
  assert check_seam(ROOT / modeld) == []


def test_the_fallback():
  assert check_fallback(jetlink_adapter._Off('jetlink is missing'), HOOKS, link_on=jetlink_adapter.link_on) == []


@pytest.mark.parametrize('mode, name, holds', [(0, 'off', False), (1, 'usb', True), (2, 'ios', True), (3, 'wifi', False)])
def test_link_mode(mode, name, holds):
  set_link(mode)
  assert jetlink_adapter.link_mode() == name
  assert jetlink_adapter.link_on() == (name != 'off')
  assert jetlink_adapter.link_holds_port() == holds


def test_unset_or_bad_setting_is_off():
  assert jetlink_adapter.link_mode() == 'off'
  set_link(9)
  assert jetlink_adapter.link_mode() == 'off'


def test_hooks_with_the_link_off_change_nothing():
  model, small = object(), object()
  assert jetlink_adapter.prepare(False) is False
  assert jetlink_adapter.attach(model, small, 1928, 1208) is model
  assert jetlink_adapter.should_run(False, None, None) is False
  assert jetlink_adapter.reason() is None
  # a wanted power-off always goes ahead
  assert jetlink_adapter.shutdown_step(True, 'test') is True


def test_off_explains_only_when_turned_on():
  off = jetlink_adapter._Off('jetlink is missing')
  assert off.reason() is None
  set_link(2)
  assert off.reason() == 'jetlink is missing'


def test_blendful_action_function():
  class Action:
    desiredCurvature = 0.01
  plain = jetlink_adapter._with_blendful(lambda *args: Action(), 0.3)
  assert plain({}, None, 0., 0., 10.).desiredCurvature == pytest.approx(0.01)
  assert plain({}, None, 0., 0., 10., lambda c: 0.002).desiredCurvature == pytest.approx(0.012)
  # below the lateral control speed the correction is not added
  assert plain({}, None, 0., 0., 0.1, lambda c: 0.002).desiredCurvature == pytest.approx(0.01)
