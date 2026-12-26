#!/usr/bin/env python3
# simple pandad wrapper that updates the panda first
import os
import usb1
import time
import signal
import subprocess
from pathlib import Path

from panda import Panda, PandaDFU, PandaProtocolMismatch, McuType, FW_PATH
from openpilot.common.basedir import BASEDIR
from openpilot.common.params import Params, UnknownKeyName
from openpilot.common.hardware import HARDWARE
from openpilot.common.swaglog import cloudlog

from openpilot.sunnypilot.selfdrive.pandad.rivian_long_flasher import flash_rivian_long

PANDA_APP_BOOT_TIMEOUT = 45.0
PANDA_DFU_TIMEOUT = 5.0
PANDA_COLD_BOOT_REQUIRED = "PandaColdBootRequired"
PANDA_COLD_BOOT_REQUIRED_FN = Path("/data/panda_cold_boot_required")


def set_bool_param(key: str, fallback_path: Path, value: bool) -> None:
  try:
    Params().put_bool(key, value, block=True)
  except UnknownKeyName:
    # Compatibility fallback for releases whose prebuilt libparams predates this key.
    fallback_path.parent.mkdir(parents=True, exist_ok=True)
    fallback_path.write_text("1" if value else "0", encoding="utf-8")


def set_cold_boot_required(required: bool) -> None:
  set_bool_param(PANDA_COLD_BOOT_REQUIRED, PANDA_COLD_BOOT_REQUIRED_FN, required)


def wait_for_panda(timeout: float) -> list[str]:
  deadline = time.monotonic() + timeout
  while time.monotonic() < deadline:
    # Prefer the internal SPI panda so an external USB panda can never hide a
    # blank or disconnected internal board during first-boot provisioning.
    try:
      spi_serials = Panda.spi_list()
    except Exception:
      spi_serials = []
    if spi_serials:
      return spi_serials

    for serial in Panda.usb_list():
      try:
        with Panda(serial) as panda:
          if panda.is_internal():
            return [serial]
      except Exception:
        pass
    time.sleep(0.2)
  return []


def wait_for_internal_dfu(timeout: float) -> list[str]:
  deadline = time.monotonic() + timeout
  while time.monotonic() < deadline:
    dfu_serials = PandaDFU.spi_list()
    if dfu_serials:
      return dfu_serials
    time.sleep(0.2)
  return []


def prepare_internal_bootstub() -> bool:
  """Enter the ROM bootloader and provision the packaged bootstub.

  Returns True only when the freshly written bootstub does not come up and the
  panda must be fully powered off before app flashing. A jump out of the ROM
  bootloader is enough on this hardware, so the cold boot is a fallback.
  The ROM path is only used when no app enumerated after the normal boot window.
  """
  HARDWARE.recover_internal_panda()
  dfu_serials = wait_for_internal_dfu(PANDA_DFU_TIMEOUT)
  if not dfu_serials:
    # A power cycle cannot create a bootstub that was never written. Do not ask
    # the user to cold boot in this case; keep the recovery failure as a log
    # and let the next retry attempt the ROM bootloader again.
    cloudlog.error("Internal panda ROM bootloader did not appear; hardware bootstub recovery required")
    set_cold_boot_required(False)
    return False

  serial = dfu_serials[0]
  cloudlog.info(f"Internal panda ROM bootloader found: {serial}")
  try:
    with PandaDFU(serial) as dfu:
      bootstub_fn = os.path.join(FW_PATH, dfu.get_mcu_type().config.bootstub_fn)
      with open(bootstub_fn, "rb") as f:
        bootstub = f.read()
      cloudlog.info(f"Flashing internal panda bootstub ({len(bootstub)} bytes)")
      dfu.program_bootstub(bootstub)
      # Jump straight into the freshly written bootstub. Without this the MCU
      # stays parked in the ROM bootloader, never enumerates over SPI, and the
      # write only takes effect after an external power cycle.
      dfu.reset()
  except Exception:
    set_cold_boot_required(False)
    raise

  if wait_for_panda(PANDA_APP_BOOT_TIMEOUT):
    cloudlog.info("Bootstub enumerated after jump; continuing with app flashing")
    set_cold_boot_required(False)
    return False

  # Only a failed jump leaves the panda without a usable bootstub, so a real
  # power cycle is the last resort rather than the default.
  cloudlog.warning("Bootstub flashed but did not enumerate after jump; full power cycle required")
  set_cold_boot_required(True)
  return True


def get_expected_signature() -> bytes:
  fn = os.path.join(FW_PATH, McuType.H7.config.app_fn)
  return Panda.get_signature_from_firmware(fn)

def flash_panda(panda_serial: str):
  panda = Panda(panda_serial)

  # skip flashing if the detected panda is not supported
  if panda.get_type() not in Panda.SUPPORTED_DEVICES:
    cloudlog.warning(f"Panda {panda_serial} is not supported (hw_type: {panda.get_type()}), skipping flash...")
    panda.close()
    return

  fw_signature = get_expected_signature()
  internal_panda = panda.is_internal()

  panda_version = "bootstub" if panda.bootstub else panda.get_version()
  panda_signature = b"" if panda.bootstub else panda.get_signature()
  cloudlog.warning(f"Panda {panda_serial} connected, version: {panda_version}, signature {panda_signature.hex()[:16]}, expected {fw_signature.hex()[:16]}")

  if panda.bootstub or panda_signature != fw_signature:
    cloudlog.info("Panda firmware out of date, update required")
    panda.flash()
    cloudlog.info("Done flashing")

  if panda.bootstub:
    bootstub_version = panda.get_version()
    cloudlog.info(f"Flashed firmware not booting, flashing development bootloader. {bootstub_version=}, {internal_panda=}")
    if internal_panda:
      HARDWARE.recover_internal_panda()
    panda.recover(reset=(not internal_panda))
    cloudlog.info("Done flashing bootstub")

  if panda.bootstub:
    cloudlog.info("Panda still not booting, exiting")
    raise AssertionError

  panda_signature = panda.get_signature()
  if panda_signature != fw_signature:
    cloudlog.info("Version mismatch after flashing, exiting")
    raise AssertionError

  # The app is running, so any pending cold-boot prompt is stale.
  set_cold_boot_required(False)
  panda.close()


def check_panda_support(panda_serials: list[str]) -> list[str]:
  spi_serials = set(Panda.spi_list())
  for serial in panda_serials:
    if serial in spi_serials:
      return [serial]

  for serial in panda_serials:
    panda = Panda(serial)
    is_internal = panda.is_internal()
    panda.close()
    if is_internal:
      return [serial]

  return []


def main() -> None:
  # signal pandad to close the relay and exit
  def signal_handler(signum, frame):
    cloudlog.info(f"Caught signal {signum}, exiting")
    nonlocal do_exit
    do_exit = True
    if process is not None:
      process.send_signal(signal.SIGINT)

  process = None
  do_exit = False
  signal.signal(signal.SIGINT, signal_handler)

  # check health for lost heartbeat
  try:
    for s in Panda.list():
      with Panda(s) as p:
        health = p.health()
        if p.is_internal() and health["heartbeat_lost"]:
          Params().put_bool("PandaHeartbeatLost", True, block=True)
          cloudlog.event("heartbeat lost", deviceState=health)
  except Exception:
    cloudlog.exception("pandad.uncaught_exception")

  count = 0
  while not do_exit:
    try:
      cloudlog.event("pandad.flash_and_connect", count=count)

      HARDWARE.reset_internal_panda()
      count += 1

      panda_serials = wait_for_panda(PANDA_APP_BOOT_TIMEOUT)
      if not panda_serials:
        # Nothing enumerated: fall back to the ROM bootloader instead of asking
        # for a power cycle, which cannot create a bootstub that was never
        # written. Recovery is idempotent, so retrying here is always safe.
        cloudlog.info("Panda did not enumerate after reset, checking internal ROM bootloader")
        if prepare_internal_bootstub():
          # The bootstub could not be started by a jump, so keep this process
          # alive until the user power cycles the device; otherwise manager
          # immediately retries app flashing against a dead bootstub.
          while not do_exit:
            time.sleep(1)
          break
        panda_serials = wait_for_panda(PANDA_APP_BOOT_TIMEOUT)
        if not panda_serials:
          cloudlog.warning("Panda still missing after ROM bootloader recovery, retrying")
          continue

      panda_serials = Panda.list()
      if len(panda_serials):
        # custom flasher for xnor's Rivian Longitudinal Upgrade Kit
        flash_rivian_long(panda_serials)
        # find the internal supported panda (e.g. skip external Black Panda)
        panda_serials = check_panda_support(panda_serials)

        assert len(panda_serials) == 1
        cloudlog.info(f"{len(panda_serials)} panda found, connecting - {panda_serials}")
        flash_panda(panda_serials[0])

        # run real pandad
        os.environ['MANAGER_DAEMON'] = 'pandad'
        process = subprocess.Popen(["./pandad"], cwd=os.path.join(BASEDIR, "openpilot/selfdrive/pandad"))
        process.wait()
    # TODO: wrap all panda exceptions in a base panda exception
    except (usb1.USBErrorNoDevice, usb1.USBErrorPipe):
      # a panda was disconnected while setting everything up. let's try again
      cloudlog.exception("Panda USB exception while setting up")
    except PandaProtocolMismatch:
      cloudlog.exception("pandad.protocol_mismatch")
    except Exception:
      cloudlog.exception("pandad.uncaught_exception")


if __name__ == "__main__":
  main()
