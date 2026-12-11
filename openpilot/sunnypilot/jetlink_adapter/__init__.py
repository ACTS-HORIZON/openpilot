"""
Jetlink on this fork: the adapter Jetlink runs over, and the hooks manager,
modeld, hardwared, selfdrived and the UI call.

Jetlink (the jetlink_repo submodule, https://github.com/zoompilot/jetlink) runs
comma's large driving model on a device plugged into the comma's USB-C port:
a Jetson, a Mac, a Linux PC, or an iPhone or iPad running the Jetlink app.
Its stock adapter (jetlink.openpilot.stock) knows stock openpilot's paths;
Adapter below is that with this fork's modeld_v2 and MADS. Porting guide:
jetlink_repo/docs/porting.md.

The big model is picked on the Jetlink device (the iPhone/iPad app's Models
tab), not in this fork's model manager: KEYS names no big-model slot or
catalog, so Jetlink runs the model chosen there, else its own default.

Every hook here never raises and answers as if the link were off when Jetlink
is not checked out, speaks another API, or fails. A Jetlink bug must never
take manager, modeld, hardwared, selfdrived or the UI down.

manager imports this module to build its process list and runs it as
jetlinkd, the resident USB gadget owner. So the top level is the standard
library only; everything else is imported where it is used.
"""
from __future__ import annotations

import os
import threading
from pathlib import Path

# the version of jetlink.openpilot's API this adapter is written to; any other
# is treated as Jetlink being absent, with the reason as the offroad alert
API = 4

# the gadget owner, as manager names the process and selfdrived ignores it
OWNER = 'jetlinkd'

# the Jetlink setting, stored as an index (jetlink.openpilot.MODES), written
# out so the panel builds without a jetlink checkout. wifi (3) is for testing
# and set over SSH only, so the panel offers the first three
MODES = ('off', 'usb', 'ios', 'wifi')
PANEL_MODES = MODES[:3]
# the modes that hold the comma's USB port (jetlink.openpilot.interface.PORT_MODES)
PORT_MODES = ('usb', 'ios')

LINK_KEY = 'JetlinkLink'

_AGNOS = os.path.isfile('/AGNOS')


def _params_dir() -> Path:
  """The params store's directory by params.cc's rule: PARAMS_ROOT, else
  /data/params on a device and $HOME/.comma<OPENPILOT_PREFIX>/params elsewhere,
  then /<OPENPILOT_PREFIX, or d>. Environment only, so it never raises."""
  prefix = os.environ.get('OPENPILOT_PREFIX', '')
  root = os.environ.get('PARAMS_ROOT')
  if root is None:
    root = '/data/params' if _AGNOS else os.environ.get('HOME', '') + '/.comma' + prefix + '/params'
  return Path(root) / os.environ.get('OPENPILOT_PREFIX', 'd')


def link_mode() -> str:
  """The Jetlink setting, one of MODES, read as a file so it works with no
  jetlink at all. Unset or unreadable is 'off'."""
  try:
    index = int((_params_dir() / LINK_KEY).read_bytes())
  except (OSError, ValueError):
    return 'off'
  return MODES[index] if 0 <= index < len(MODES) else 'off'


def link_on() -> bool:
  return link_mode() != 'off'


def link_holds_port() -> bool:
  """Does the setting hold the comma's USB-C port? Over Wi-Fi it does not."""
  return link_mode() in PORT_MODES


def chestnut_cable() -> bool:
  """modeld's "something is on the USB-C port, so it may be a chestnut" guess.
  A Jetson or an iPhone/iPad on the port looks the same, so the cable counts
  only while Jetlink does not hold the port."""
  from openpilot.common.hardware.usb import cable_connected
  return cable_connected() and not link_holds_port()


def _with_blendful(get_action_from_model, min_lat_control_speed: float):
  """Stock modeld's action function taking modeld_v2's Blendful callback.
  modeld_v2 calls the driving model's get_action_from_model with it as a sixth
  argument, so the large model's face has to take it too."""
  def action(model_output, prev_action, lat_action_t, long_action_t, v_ego, blendful=None):
    result = get_action_from_model(model_output, prev_action, lat_action_t, long_action_t, v_ego)
    if blendful is not None and v_ego > min_lat_control_speed:
      result.desiredCurvature += blendful(result.desiredCurvature)
    return result
  return action


_adapter_cls = None


def _adapter_class():
  global _adapter_cls
  if _adapter_cls is not None:
    return _adapter_cls

  from jetlink.openpilot.stock import Stock

  class Adapter(Stock):
    """Stock openpilot, but for this fork's MADS and modeld_v2."""
    # MADS's state rides on carControlSP
    IN_CONTROL_SERVICES = ('carState', 'carControl', 'carControlSP')

    def chestnut_present(self) -> bool:
      # modeld's own test, the one it runs comma's chestnut on
      from openpilot.selfdrive.modeld.helpers import chestnut_present
      return chestnut_present()

    def model_constants(self):
      # modeld_v2 reads constants.MODEL_FREQ off the model; stock's has none
      from openpilot.sunnypilot.modeld_v2.constants import ModelConstants
      return ModelConstants

    def action_function(self):
      from openpilot.selfdrive.modeld.modeld import MIN_LAT_CONTROL_SPEED, get_action_from_model
      return _with_blendful(get_action_from_model, MIN_LAT_CONTROL_SPEED)

    def engaged(self, sm) -> bool:
      # openpilot engaged, or MADS armed (its lateral paused included: it
      # steers again on its own). selfdrived passes the same rule to the swap events
      return bool(sm['carControl'].enabled or sm['carControlSP'].mads.enabled)

    def camera_clients(self):
      # Jetlink's own VisionIPC clients for the cameras the model reads, (main,
      # extra) as modeld pairs them, so it can warp a frame as soon as its rows
      # are in the buffer (jetlink.openpilot.ahead). None: every frame the old way
      import time
      from msgq.visionipc import VisionIpcClient
      from openpilot.cereal.visionipc import VisionStreamType
      available = VisionIpcClient.available_streams('camerad', False)
      if not available:
        return None
      kinds = [VisionStreamType.VISION_STREAM_WIDE_ROAD]
      if VisionStreamType.VISION_STREAM_NARROW_ROAD in available:
        kinds.insert(0, VisionStreamType.VISION_STREAM_NARROW_ROAD)
      clients = [VisionIpcClient('camerad', kind, True) for kind in kinds]
      end = time.monotonic() + 5.0
      for client in clients:
        while not client.connect(False):
          if time.monotonic() > end:
            return None
          time.sleep(0.05)
      return clients[0], clients[-1]

  _adapter_cls = Adapter
  return Adapter


def adapter():
  """The adapter, for Jetlink's entry points that run as their own process."""
  return _adapter_class()()


def owner_config():
  """What jetlinkd needs: data only, so the owner imports nothing heavy."""
  return _adapter_class().owner_config()


def main() -> None:
  """jetlinkd: hold the USB gadget until manager stops this process."""
  _adapter_class().main()


# -- the hooks ----------------------------------------------------------------

# this process's hooks, made on first use and kept, the link off included.
# One per process, so prepare() and attach() reach the same Jetlink
_hooks = None
_making = threading.Lock()


def hooks():
  """jetlink.openpilot.hooks.Hooks over this adapter, or the link off."""
  global _hooks
  with _making:
    if _hooks is None:
      _hooks = _guard()
    return _hooks


def _guard():
  # inside a function, so a jetlink that fails to import lands here too
  try:
    import jetlink
    if getattr(jetlink, '__file__', None) is None:
      return _Off("jetlink_repo is empty: run git submodule update --init jetlink_repo")
    from jetlink.openpilot.hooks import Hooks
  except ModuleNotFoundError as e:
    if e.name == 'jetlink':
      return _Off("jetlink is not installed: run git submodule update --init jetlink_repo")
    if (e.name or '').startswith('jetlink.'):
      return _unusable("jetlink package too old for this build", e)
    return _unusable(f"jetlink failed to load: {e}", e)
  except Exception as e:
    return _unusable(f"jetlink failed to load: {type(e).__name__}: {e}", e)
  try:
    return Hooks(API, adapter, link_on=link_on, log=_cloudlog)
  except Exception as e:
    return _unusable(str(e), e)   # another API, which it names


def _cloudlog():
  from openpilot.common.swaglog import cloudlog
  return cloudlog


def _unusable(why: str, error: Exception) -> _Off:
  try:
    _cloudlog().error("jetlink: %s", why, exc_info=error)
  except Exception:
    pass
  return _Off(why)


class _Off:
  """Every hook with the link off; reason() says why, to someone who turned
  the link on. Used when there is no usable jetlink checkout."""
  # by hook; a callable is handed the hook's arguments. A wanted power-off goes
  # ahead: a missing jetlink must never keep a comma on to drain the car's battery
  ANSWERS = {'should_run': False, 'status': None, 'prepare': False, 'attach': lambda model, *_: model,
             'handed_over': False, 'state': 'none', 'shutdown_step': lambda wanted, reason='': wanted,
             'runtime': None, 'swap_events': None}

  def __init__(self, why: str = ''):
    self.why = why

  def reason(self) -> str | None:
    return self.why if self.why and link_on() else None

  def __getattr__(self, name: str):
    if name not in self.ANSWERS:
      raise AttributeError(name)
    answer = self.ANSWERS[name]
    return answer if callable(answer) else lambda *args: answer


def _hook(name: str):
  def call(*args):
    return getattr(hooks(), name)(*args)
  call.__name__ = call.__qualname__ = name
  return call


# the hooks by the names the hook lines call, each this process's hooks() at
# the call: jetlink/openpilot/hooks.py says what each does and answers
HOOK_NAMES = (*_Off.ANSWERS, 'reason')
(should_run, status, prepare, attach, handed_over, state, shutdown_step, runtime, swap_events,
 reason) = map(_hook, HOOK_NAMES)
