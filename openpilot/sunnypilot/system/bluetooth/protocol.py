import json
import os
import socket
import threading

from dataclasses import asdict, dataclass, replace
from pathlib import Path
from typing import Any

from openpilot.common.params import Params
BUTTON_SIM_SERVICE_UUID = "b5e40001-2f6a-4c8e-9d3b-7a1c0e5f8b24"


BLUETOOTH_SOCKET_PATH = "/tmp/sunnypilot-bluetooth.sock"
BLUETOOTH_RADIO_HELPER = "/usr/comma/bluetooth-radio"
A2DP_SINK_UUID = "0000110b-0000-1000-8000-00805f9b34fb"
HID_UUID = "00001124-0000-1000-8000-00805f9b34fb"
HOG_UUID = "00001812-0000-1000-8000-00805f9b34fb"
APPEARANCE_CATEGORIES_CONTROLLER = frozenset({0x06, 0x0F})
COMMAND_TIMEOUTS = {
  "start_scan": 20.0,
  "stop_scan": 20.0,
  "connect": 35.0,
  "disconnect": 20.0,
  "forget": 20.0,
}
TRUE_VALUES = {"1", "true", "yes", "on"}


@dataclass(frozen=True)
class BluetoothDevice:
  address: str
  name: str
  paired: bool = False
  trusted: bool = False
  connected: bool = False
  blocked: bool = False
  rssi: int | None = None
  uuids: tuple[str, ...] = ()
  controller: bool = False
  button_sim: bool = False

  @classmethod
  def from_dict(cls, value: dict[str, Any]) -> "BluetoothDevice":
    return cls(
      address=str(value.get("address", "")),
      name=str(value.get("name", value.get("address", "Unknown device"))),
      paired=bool(value.get("paired", False)),
      trusted=bool(value.get("trusted", False)),
      connected=bool(value.get("connected", False)),
      blocked=bool(value.get("blocked", False)),
      rssi=int(value["rssi"]) if value.get("rssi") is not None else None,
      uuids=tuple(str(uuid).lower() for uuid in value.get("uuids", ())),
      controller=bool(value.get("controller", False)),
      button_sim=bool(value.get("button_sim", False)),
    )


@dataclass(frozen=True)
class BluetoothStatus:
  available: bool = False
  enabled: bool = True
  powered: bool = False
  discovering: bool = False
  offroad: bool = False
  pairing_address: str = ""
  devices: tuple[BluetoothDevice, ...] = ()
  prompt: dict[str, Any] | None = None
  error: str = ""

  @classmethod
  def from_dict(cls, value: dict[str, Any]) -> "BluetoothStatus":
    return cls(
      available=bool(value.get("available", False)),
      enabled=bool(value.get("enabled", True)),
      powered=bool(value.get("powered", False)),
      discovering=bool(value.get("discovering", False)),
      offroad=bool(value.get("offroad", False)),
      pairing_address=str(value.get("pairing_address", "")),
      devices=tuple(BluetoothDevice.from_dict(device) for device in value.get("devices", ())),
      prompt=value.get("prompt"),
      error=str(value.get("error", "")),
    )


def device_capabilities(
  uuids: list[str] | tuple[str, ...],
  bluetooth_class: int = 0,
  icon: str = "",
  appearance: int = 0,
) -> tuple[bool, bool]:
  normalized = {str(uuid).lower() for uuid in uuids}
  major_class = (int(bluetooth_class) >> 8) & 0x1F
  appearance_category = (int(appearance) >> 6) & 0x3FF
  controller = (
    HID_UUID in normalized
    or HOG_UUID in normalized
    or major_class == 0x05
    or appearance_category in APPEARANCE_CATEGORIES_CONTROLLER
    or icon in {"input-gaming", "input-mouse", "input-keyboard"}
  )
  button_sim = BUTTON_SIM_SERVICE_UUID in normalized
  return controller, button_sim


def is_audio_device(uuids: list[str] | tuple[str, ...], bluetooth_class: int = 0, icon: str = "") -> bool:
  normalized = {str(uuid).lower() for uuid in uuids}
  major_class = (int(bluetooth_class) >> 8) & 0x1F
  return A2DP_SINK_UUID in normalized or major_class == 0x04 or icon in {"audio-card", "audio-headphones", "audio-headset"}


def show_pairing_device(
  address: str,
  name: str,
  paired: bool,
  trusted: bool,
  connected: bool,
  blocked: bool,
  controller: bool,
  button_sim: bool = False,
  discovering: bool = False,
  audio: bool = False,
) -> bool:
  known = paired or trusted or connected
  normalized_address = "".join(character for character in address.upper() if character.isalnum())
  normalized_name = "".join(character for character in name.upper() if character.isalnum())
  named = bool(name) and name != "Unknown device" and normalized_name != normalized_address
  pure_audio = audio and not controller and not button_sim
  return known or (named and not blocked and not pure_audio)


class _DesktopFakeBluetooth:
  """Small stateful fallback for desktop UI demos when bluetooth_managerd is absent."""

  def __init__(self):
    self._lock = threading.Lock()
    self._discovering = False
    self._devices = (
      BluetoothDevice("AA:BB:CC:DD:EE:01", "button-sim", paired=True, trusted=True, connected=True, button_sim=True, rssi=-34),
      BluetoothDevice("AA:BB:CC:DD:EE:02", "Steering Remote", controller=True, rssi=-48),
    )

  def status(self) -> BluetoothStatus:
    with self._lock:
      return BluetoothStatus(
        available=True,
        enabled=True,
        powered=True,
        discovering=self._discovering,
        # Desktop demos do not run bluetooth_managerd, so keep the mock usable from Settings.
        offroad=True,
        devices=self._devices,
      )

  def _device_index(self, address: str) -> int:
    normalized_address = address.upper()
    for index, device in enumerate(self._devices):
      if device.address.upper() == normalized_address:
        return index
    raise RuntimeError("Bluetooth device not found")

  def _replace_device(self, address: str, **changes: Any) -> BluetoothDevice:
    index = self._device_index(address)
    device = replace(self._devices[index], **changes)
    self._devices = (*self._devices[:index], device, *self._devices[index + 1 :])
    return device

  def call(self, command: str, **payload: Any) -> dict[str, Any]:
    with self._lock:
      address = str(payload.get("address", ""))
      if command == "start_scan":
        self._discovering = True
      elif command == "stop_scan":
        self._discovering = False
      elif command == "pair":
        self._replace_device(address, paired=True, trusted=True)
      elif command == "connect":
        device = self._devices[self._device_index(address)]
        if not device.paired:
          raise RuntimeError("Pair the Bluetooth device before connecting")
        self._replace_device(address, connected=True)
      elif command == "disconnect":
        self._replace_device(address, connected=False)
      elif command == "forget":
        self._replace_device(address, paired=False, trusted=False, connected=False)
      elif command != "pairing_response":
        raise RuntimeError(f"Unknown Bluetooth command: {command}")
      return {}


class BluetoothClient:
  def __init__(self, socket_path: str = BLUETOOTH_SOCKET_PATH, timeout: float = 5.0):
    self.socket_path = socket_path
    self.timeout = timeout
    self._desktop_fake: _DesktopFakeBluetooth | None = None

  def _get_desktop_fake(self) -> _DesktopFakeBluetooth | None:
    if not (
      os.getenv("SP_ALLOW_DESKTOP_FAKE_BLUETOOTH", "0").lower() in TRUE_VALUES
      and os.getenv("SIMULATION", "0").lower() in TRUE_VALUES
      and os.getenv("NOBOARD", "0").lower() in TRUE_VALUES
      and not os.path.exists(self.socket_path)
    ):
      return None
    from openpilot.common.hardware import PC

    if not PC:
      return None
    if self._desktop_fake is None:
      self._desktop_fake = _DesktopFakeBluetooth()
    return self._desktop_fake

  def call(self, command: str, **payload: Any) -> dict[str, Any]:
    fake = self._get_desktop_fake()
    if fake is not None:
      return fake.call(command, **payload)

    request = json.dumps({"command": command, **payload}, separators=(",", ":")).encode() + b"\n"
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as sock:
      sock.settimeout(max(self.timeout, COMMAND_TIMEOUTS.get(command, 0.0)))
      sock.connect(self.socket_path)
      sock.sendall(request)
      response = bytearray()
      while not response.endswith(b"\n"):
        chunk = sock.recv(65536)
        if not chunk:
          break
        response.extend(chunk)

    if not response:
      raise RuntimeError("Bluetooth service returned no response")
    result = json.loads(response)
    if not result.get("ok", False):
      raise RuntimeError(str(result.get("error", "Bluetooth operation failed")))
    return result

  def status(self) -> BluetoothStatus:
    fake = self._get_desktop_fake()
    if fake is not None:
      return fake.status()
    if not os.path.exists(self.socket_path):
      params = Params()
      return BluetoothStatus(
        available=Path(BLUETOOTH_RADIO_HELPER).is_file(),
        enabled=True,
        offroad=params.get_bool("IsOffroad"),
      )
    return BluetoothStatus.from_dict(self.call("status").get("status", {}))

  @staticmethod
  def serialize_status(status: BluetoothStatus) -> dict[str, Any]:
    return asdict(status)

  def start_scan(self) -> None:
    self.call("start_scan")

  def stop_scan(self) -> None:
    self.call("stop_scan")

  def pair(self, address: str) -> None:
    self.call("pair", address=address)

  def connect(self, address: str) -> None:
    self.call("connect", address=address)

  def disconnect(self, address: str) -> None:
    self.call("disconnect", address=address)

  def forget(self, address: str) -> None:
    self.call("forget", address=address)

  def respond(self, prompt_id: str, accepted: bool, value: str = "") -> None:
    self.call("pairing_response", prompt_id=prompt_id, accepted=accepted, value=value)
