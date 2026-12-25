"""Shared helper: put the panda into ELM327 diagnostic mode for EPS work."""

from panda import Panda
from opendbc.car.structs import CarParams

DIAGNOSTIC_SAFETY_MODE = CarParams.SafetyModel.elm327


def enter_eps_diagnostic_mode() -> Panda:
  """Open the panda and switch it to ELM327 diagnostic mode.

  Only call this while pandad is stopped (the manager stops pandad before every
  EPS stage; standalone flash.py stops openpilot). Otherwise pandad and this
  process will fight over the USB/SPI interface and UDS frames stay blocked.
  """
  p = Panda(disable_checks=True)
  p.set_safety_mode(DIAGNOSTIC_SAFETY_MODE)

  health = p.health()
  actual = int(health["safety_mode"])
  expected = int(DIAGNOSTIC_SAFETY_MODE)
  if actual != expected:
    p.close()
    raise RuntimeError(
      f"Panda did not enter ELM327 diagnostic mode (safety_mode={actual}, expected={expected})"
    )

  print(f"Panda {p.get_serial()} in ELM327 diagnostic mode (safety_mode={expected})")
  return p
