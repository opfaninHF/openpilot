#!/usr/bin/env python3
import secrets
from pathlib import Path

from openpilot.common.hardware.hw import Paths
from openpilot.common.params import Params
from openpilot.selfdrive.selfdrived.alertmanager import set_offroad_alert


UNREGISTERED_DONGLE_ID = "UnregisteredDevice"


def is_registered_device() -> bool:
  dongle = Params().get("DongleId")
  return dongle not in (None, UNREGISTERED_DONGLE_ID)


def register(show_spinner=False) -> str:
  """Return a stable local dongle ID without calling the MR.ONE backend.

  The test branch skips device authorization: an existing ID is preserved,
  otherwise a random 16-character hexadecimal ID is generated and persisted
  in Params for subsequent boots.
  """
  params = Params()
  dongle_id = params.get("DongleId")

  if dongle_id in (None, "", UNREGISTERED_DONGLE_ID):
    dongle_id = ""
    persist_file = Path(Paths.persist_root()) / "comma" / "dongle_id"
    try:
      if persist_file.is_file():
        dongle_id = persist_file.read_text(encoding="utf-8", errors="ignore").strip()
    except OSError:
      dongle_id = ""

    if not dongle_id or dongle_id == UNREGISTERED_DONGLE_ID:
      dongle_id = secrets.token_hex(8)

  params.put("DongleId", dongle_id, block=True)
  set_offroad_alert("Offroad_UnregisteredHardware", False)
  return dongle_id


if __name__ == "__main__":
  print(register())
