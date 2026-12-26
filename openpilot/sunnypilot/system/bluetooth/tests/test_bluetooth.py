from concurrent.futures import ThreadPoolExecutor
from itertools import count
from queue import Queue
import threading
import time
from types import SimpleNamespace

import pytest

from jeepney import DBusAddress, new_error, new_method_call, new_method_return
from jeepney.io.threading import ReceiveStopped
from jeepney.low_level import HeaderFields, MessageType

from openpilot.sunnypilot.system.bluetooth import bluez
from openpilot.sunnypilot.system.bluetooth.bluez import ADAPTER_IFACE, AGENT_IFACE, AGENT_PATH, DEVICE_IFACE, BlueZClient, PairingAgent
from openpilot.sunnypilot.system.bluetooth.daemon import BluetoothController
from openpilot.sunnypilot.system.bluetooth import radio as radio_module
from openpilot.sunnypilot.system.bluetooth.radio import BluetoothRadio
from openpilot.sunnypilot.system.bluetooth.protocol import (
  A2DP_SINK_UUID,
  HID_UUID,
  HOG_UUID,
  BluetoothClient,
  BluetoothDevice,
  BluetoothStatus,
  device_capabilities,
  is_audio_device,
  show_pairing_device,
)
from openpilot.sunnypilot.selfdrive.button_sim.protocol import SERVICE_UUID as BUTTON_SIM_SERVICE_UUID
from openpilot.common import hardware
from openpilot.sunnypilot.system.bluetooth.manager import BluetoothManager


class FakeParams:
  def __init__(self, **values):
    self.values = values

  def get_bool(self, key):
    return bool(self.values.get(key, False))

  def get(self, key, encoding=None, **_kwargs):
    value = self.values.get(key)
    return value.decode(encoding) if encoding and isinstance(value, bytes) else value

  def put_bool(self, key, value, block=False):
    self.values[key] = value

  def put(self, key, value, block=False):
    self.values[key] = value

  def remove(self, key):
    self.values.pop(key, None)


class FakeAgent:
  def __init__(self):
    self.responses = []

  def set_auto_accept_incoming(self, _enabled):
    pass

  def respond(self, prompt_id, accepted, value):
    self.responses.append((prompt_id, accepted, value))
    return prompt_id == "prompt"


class FakeBlueZ:
  def __init__(self):
    self.agent = FakeAgent()
    self.powered = False
    self.discoverable = False
    self.discovering = False
    self.closed = False
    self.actions = []
    self.connect_timeouts = []
    self.connect_error = None
    self.device = {
      "path": "/fake/device",
      "address": "00:11:22:33:44:55",
      "name": "Steering Remote",
      "paired": True,
      "trusted": True,
      "connected": False,
      "controller": True,
      "button_sim": False,
    }

  def close(self):
    self.closed = True

  def set_powered(self, powered):
    self.powered = powered

  def set_discoverable(self, discoverable):
    self.discoverable = discoverable

  def status(self):
    return {"powered": self.powered, "discovering": self.discovering, "devices": [dict(self.device)], "prompt": None}

  def start_discovery(self):
    self.discovering = True

  def stop_discovery(self):
    self.discovering = False
    self.actions.append(("stop_scan", ""))

  def device_for_address(self, _address):
    return dict(self.device)

  def pair(self, address, _device_path=None):
    self.actions.append(("pair", address))

  def connect(self, address, timeout=30.0):
    self.actions.append(("connect", address))
    self.connect_timeouts.append(timeout)
    if self.connect_error is not None:
      raise self.connect_error

  def disconnect(self, address):
    self.actions.append(("disconnect", address))

  def remove(self, address):
    self.actions.append(("remove", address))


class FakeRadio:
  available = True
  ready = True

  def __init__(self):
    self.starts = 0
    self.stops = 0

  def start(self):
    self.starts += 1

  def stop(self):
    self.stops += 1


class BlockingStopRadio(FakeRadio):
  def __init__(self):
    super().__init__()
    self.stop_started = threading.Event()
    self.allow_stop = threading.Event()

  def stop(self):
    self.stops += 1
    self.stop_started.set()
    self.allow_stop.wait()



class PairingConnection:
  address = "00:11:22:33:44:55"
  device_path = "/org/bluez/hci0/dev_00_11_22_33_44_55"

  def __init__(self):
    self.outgoing_serial = count(1)
    self.incoming = Queue()
    self.pair_started = threading.Event()
    self.unregister_started = threading.Event()
    self.pair_request = None
    self.unregister_request = None
    self.hold_unregister = False
    self.request_member = "RequestPinCode"
    self.agent_reply = None
    self.close_count = 0
    self.objects = {
      "/org/bluez/hci0": {ADAPTER_IFACE: {"Powered": True, "Discovering": True}},
      self.device_path: {DEVICE_IFACE: {"Address": self.address, "Alias": "Keyboard", "UUIDs": [HID_UUID], "Paired": False, "Trusted": False}},
    }

  def send(self, message, serial=None):
    if self.close_count:
      raise OSError("Connection closed")
    message.header.serial = serial if serial is not None else next(self.outgoing_serial)
    if message.header.message_type != MessageType.method_call:
      self.agent_reply = message
      if message.header.message_type == MessageType.method_return:
        self.objects[self.device_path][DEVICE_IFACE]["Paired"] = True
        self.incoming.put(new_method_return(self.pair_request))
      return
    member = message.header.fields[HeaderFields.member]
    if member == "Pair":
      self.pair_request = message
      request = new_method_call(DBusAddress(AGENT_PATH, bus_name=":1.42", interface=AGENT_IFACE), self.request_member, "o", (self.device_path,))
      request.header.serial = 1000
      self.incoming.put(request)
      self.pair_started.set()
      return
    if member == "UnregisterAgent":
      self.unregister_request = message
      self.unregister_started.set()
      if self.hold_unregister:
        return
    if member == "GetManagedObjects":
      self.incoming.put(new_method_return(message, "a{oa{sa{sv}}}", (self.objects,)))
      return
    if member == "Set":
      interface, name, (_, value) = message.body
      self.objects[message.header.fields[HeaderFields.path]][interface][name] = value
    elif member == "StopDiscovery":
      self.objects["/org/bluez/hci0"][ADAPTER_IFACE]["Discovering"] = False
    self.incoming.put(new_method_return(message))

  def receive(self):
    message = self.incoming.get()
    if message is None:
      raise ReceiveStopped()
    return message

  def interrupt(self):
    self.incoming.put(None)

  def reset_interrupt(self):
    pass

  def close(self):
    self.close_count += 1


@pytest.fixture
def blocked_pairing(monkeypatch):
  connection = PairingConnection()
  connections = []

  def open_connection(**_kwargs):
    connections.append(connection)
    return connection

  monkeypatch.setattr(bluez, "open_dbus_connection", open_connection)
  controller = BluetoothController(FakeParams(IsOffroad=True), BlueZClient, FakeRadio())
  pair_done = threading.Event()
  pair_worker = controller._pair_worker

  def tracked_pair_worker(address, pre_device=None):
    try:
      pair_worker(address, pre_device)
    finally:
      pair_done.set()
  monkeypatch.setattr(controller, "_pair_worker", tracked_pair_worker)
  pool = ThreadPoolExecutor(max_workers=3)
  try:
    yield controller, connection, connections, pair_done, pool
  finally:
    if connection.hold_unregister and connection.unregister_request is not None:
      connection.incoming.put(new_method_return(connection.unregister_request))
    connection.hold_unregister = False
    if connection.pair_request is not None and not pair_done.is_set():
      connection.incoming.put(new_error(connection.pair_request, "org.bluez.Error.Canceled"))
      pair_done.wait(timeout=2.0)
    controller.close()
    pool.shutdown(wait=True)


@pytest.mark.parametrize(("member", "kind", "value", "reply_value"), [
  ("RequestPinCode", "pin", "1234", "1234"),
  ("RequestPasskey", "passkey", "012345", 12345),
])
def test_bluez_status_and_response_during_blocked_pair(blocked_pairing, member, kind, value, reply_value):
  controller, connection, _, pair_done, pool = blocked_pairing
  connection.request_member = member
  controller.handle({"command": "pair", "address": connection.address})
  assert connection.pair_started.wait(timeout=2.0)
  deadline = time.monotonic() + 2.0
  while controller._bluez.agent.prompt is None and time.monotonic() < deadline:
    time.sleep(0.01)

  result = pool.submit(controller.handle, {"command": "status"}).result(timeout=2.0)["status"]
  assert not pair_done.is_set()
  assert result["prompt"]["kind"] == kind
  assert result["prompt"]["address"] == connection.address
  assert result["prompt"]["name"] == "Keyboard"
  assert pool.submit(controller.handle, {
    "command": "pairing_response", "prompt_id": result["prompt"]["id"], "accepted": True, "value": value,
  }).result(timeout=2.0) == {}
  assert pair_done.wait(timeout=2.0)
  assert connection.agent_reply.body == (reply_value,)
  status = controller.status()
  assert status["error"] == ""
  assert status["prompt"] is None
  assert status["pairing_address"] == ""
  assert status["devices"][0]["paired"] and status["devices"][0]["trusted"]


def test_bluez_concurrent_close_finishes_blocked_pair_without_reopening(blocked_pairing):
  controller, connection, connections, pair_done, pool = blocked_pairing
  controller.handle({"command": "pair", "address": connection.address})
  assert connection.pair_started.wait(timeout=2.0)
  deadline = time.monotonic() + 2.0
  while controller._bluez.agent.prompt is None and time.monotonic() < deadline:
    time.sleep(0.01)
  client = controller._bluez
  assert client.agent.prompt is not None
  connection.hold_unregister = True
  first = pool.submit(controller.close)
  assert connection.unregister_started.wait(timeout=2.0)
  second_started = threading.Event()

  def close_again():
    second_started.set()
    client.close()

  second = pool.submit(close_again)
  assert second_started.wait(timeout=2.0)
  with pytest.raises(TimeoutError):
    second.result(timeout=0.05)
  assert not pair_done.is_set()
  connection.incoming.put(new_method_return(connection.unregister_request))
  connection.hold_unregister = False
  first.result(timeout=2.0)
  second.result(timeout=2.0)
  assert pair_done.wait(timeout=2.0)
  assert client.agent.prompt is None
  assert not client._agent_thread.is_alive()
  assert connection.close_count == 1
  assert len(connections) == 1
  assert controller._bluez is None


def test_protocol_round_trip_capabilities_and_appearance():
  controller, button_sim = device_capabilities([HID_UUID])
  assert controller and not button_sim
  assert device_capabilities([HOG_UUID]) == (True, False)
  # BLE Appearance: 0x0180 -> category 0x06 (Generic Remote Control), 0x03C1 -> category 0x0F (Keyboard)
  assert device_capabilities([], appearance=0x0180) == (True, False)
  assert device_capabilities([], appearance=0x03C1) == (True, False)
  assert is_audio_device([A2DP_SINK_UUID])
  assert is_audio_device([], bluetooth_class=0x240404)
  assert not is_audio_device([HOG_UUID])
  status = BluetoothStatus.from_dict(
    {
      "available": True,
      "enabled": True,
      "devices": [{"address": "00:11:22:33:44:55", "name": "Steering Remote", "uuids": [HOG_UUID], "controller": True}],
    }
  )
  assert status.devices == (BluetoothDevice("00:11:22:33:44:55", "Steering Remote", uuids=(HOG_UUID,), controller=True),)


def test_pairing_list_filters_anonymous_and_pure_audio_only():
  # Anonymous MAC-as-name advertisement stays hidden
  assert not show_pairing_device("00:11:22:33:44:55", "00:11:22:33:44:55", False, False, False, False, False, False, False)
  # Pure audio device stays hidden unless already known
  assert not show_pairing_device("00:11:22:33:44:55", "BT Speaker", False, False, False, False, False, False, False, audio=True)
  assert show_pairing_device("00:11:22:33:44:55", "BT Speaker", True, True, False, False, False, False, False, audio=True)
  # Named BLE remote without pre-advertised 0x1812/Appearance is visible (not hard-whitelisted out)
  assert show_pairing_device("00:11:22:33:44:55", "BT-Remote", False, False, False, False, False, False, False)
  assert show_pairing_device("00:11:22:33:44:55", "Media Remote", False, False, False, False, True, False, False)
  assert show_pairing_device("00:11:22:33:44:55", "Known device", True, True, False, False, False, False, False)


def test_bluez_devices_ranks_button_sim_and_controller_above_unclassified():
  client = object.__new__(BlueZClient)
  objects = {
    "/org/bluez/hci0/dev_1": {
      DEVICE_IFACE: {"Address": "AA:BB:CC:DD:EE:01", "Alias": "BT-Remote", "RSSI": -30, "UUIDs": []},
    },
    "/org/bluez/hci0/dev_2": {
      DEVICE_IFACE: {"Address": "AA:BB:CC:DD:EE:02", "Alias": "HID Remote", "RSSI": -70, "Appearance": 0x0180, "UUIDs": []},
    },
    "/org/bluez/hci0/dev_3": {
      DEVICE_IFACE: {"Address": "AA:BB:CC:DD:EE:03", "Alias": "button-sim", "RSSI": -80, "UUIDs": [BUTTON_SIM_SERVICE_UUID]},
    },
    "/org/bluez/hci0/dev_4": {
      DEVICE_IFACE: {"Address": "AA:BB:CC:DD:EE:04", "Alias": "Speaker", "RSSI": -20, "UUIDs": [A2DP_SINK_UUID]},
    },
  }
  devices = client.devices(objects)
  assert [d["address"] for d in devices] == ["AA:BB:CC:DD:EE:03", "AA:BB:CC:DD:EE:02", "AA:BB:CC:DD:EE:01"]
  assert devices[0]["button_sim"] and not devices[0]["controller"]
  assert devices[1]["controller"] and not devices[1]["button_sim"]
  assert not devices[2]["controller"] and not devices[2]["button_sim"]
  assert "audio" not in devices[0]


def test_button_sim_device_capability_and_visibility():
  controller, button_sim = device_capabilities([BUTTON_SIM_SERVICE_UUID])
  assert not controller and button_sim
  assert show_pairing_device("00:11:22:33:44:55", "Sienna Button Sim", False, False, False, False, controller, button_sim)
  status = BluetoothStatus.from_dict(
    {
      "available": True,
      "enabled": True,
      "devices": [{"address": "00:11:22:33:44:55", "name": "Sienna Button Sim", "uuids": [BUTTON_SIM_SERVICE_UUID], "button_sim": True}],
    }
  )
  assert status.devices == (BluetoothDevice("00:11:22:33:44:55", "Sienna Button Sim", uuids=(BUTTON_SIM_SERVICE_UUID,), button_sim=True),)


def test_pair_and_forget_button_sim_updates_param():
  params = FakeParams(IsOffroad=True)
  client = FakeBlueZ()
  client.device.update({"address": "AA:BB:CC:DD:EE:01", "name": "Sienna Button Sim", "paired": False, "trusted": False, "controller": False, "button_sim": True})
  controller = BluetoothController(params, lambda: client, FakeRadio())

  controller.handle({"command": "pair", "address": "AA:BB:CC:DD:EE:01"})
  deadline = time.monotonic() + 1.0
  while params.get("ButtonSimAddress") != "AA:BB:CC:DD:EE:01" and time.monotonic() < deadline:
    time.sleep(0.01)
  assert params.get("ButtonSimAddress") == "AA:BB:CC:DD:EE:01"

  controller.handle({"command": "forget", "address": "AA:BB:CC:DD:EE:01"})
  assert params.get("ButtonSimAddress") is None


def test_pair_and_forget_cruise_speed_controller_updates_param():
  params = FakeParams(IsOffroad=True, ButtonSimAddress="AA:BB:CC:DD:EE:01")
  client = FakeBlueZ()
  # Unclassified BLE remote (no pre-advertised 0x1812/Appearance) still pairs and saves CruiseSpeedController
  client.device.update({
    "address": "AA:BB:CC:DD:EE:02",
    "name": "BT-Remote",
    "paired": False,
    "trusted": False,
    "controller": False,
    "button_sim": False,
  })
  controller = BluetoothController(params, lambda: client, FakeRadio())

  controller.handle({"command": "pair", "address": "AA:BB:CC:DD:EE:02"})
  deadline = time.monotonic() + 1.0
  while params.get("CruiseSpeedController") != "AA:BB:CC:DD:EE:02" and time.monotonic() < deadline:
    time.sleep(0.01)
  assert params.get("CruiseSpeedController") == "AA:BB:CC:DD:EE:02"
  assert params.get("ButtonSimAddress") == "AA:BB:CC:DD:EE:01"

  controller.handle({"command": "forget", "address": "AA:BB:CC:DD:EE:02"})
  assert params.get("CruiseSpeedController") is None
  assert params.get("ButtonSimAddress") == "AA:BB:CC:DD:EE:01"

  params.put("CruiseSpeedController", "AA:BB:CC:DD:EE:02", block=True)
  controller.handle({"command": "forget", "address": "AA:BB:CC:DD:EE:01"})
  assert params.get("ButtonSimAddress") is None
  assert params.get("CruiseSpeedController") == "AA:BB:CC:DD:EE:02"


def test_pair_rejects_pure_audio_device():
  params = FakeParams(IsOffroad=True)
  client = FakeBlueZ()
  client.device.update({"address": "AA:BB:CC:DD:EE:09", "name": "BT Speaker", "paired": False, "audio": True, "controller": False, "button_sim": False})
  controller = BluetoothController(params, lambda: client, FakeRadio())

  with pytest.raises(RuntimeError, match="audio"):
    controller.handle({"command": "pair", "address": "AA:BB:CC:DD:EE:09"})


def test_pair_rpa_resolves_identity_address_and_trusts(monkeypatch):
  rpa_address = "6E:11:22:33:44:55"
  rpa_path = "/org/bluez/hci0/dev_6E_11_22_33_44_55"
  identity_address = "AA:BB:CC:DD:EE:77"
  identity_path = "/org/bluez/hci0/dev_AA_BB_CC_DD_EE_77"

  class RpaPairingConnection(PairingConnection):
    def __init__(self):
      super().__init__()
      self.objects = {
        "/org/bluez/hci0": {ADAPTER_IFACE: {"Powered": True, "Discovering": True}},
        rpa_path: {DEVICE_IFACE: {"Address": rpa_address, "Alias": "Steering Remote", "UUIDs": [], "Paired": False, "Trusted": False}},
      }

    def send(self, message, serial=None):
      if message.header.message_type == MessageType.method_call and message.header.fields[HeaderFields.member] == "Pair":
        message.header.serial = serial if serial is not None else next(self.outgoing_serial)
        self.objects.pop(rpa_path, None)
        self.objects[identity_path] = {
          DEVICE_IFACE: {"Address": identity_address, "Alias": "Steering Remote", "UUIDs": [HOG_UUID], "Paired": True, "Trusted": False}
        }
        self.incoming.put(new_method_return(message))
        return
      super().send(message, serial)

  connection = RpaPairingConnection()
  monkeypatch.setattr(bluez, "open_dbus_connection", lambda **_kwargs: connection)
  params = FakeParams(IsOffroad=True)
  controller = BluetoothController(params, BlueZClient, FakeRadio())
  try:
    controller.handle({"command": "pair", "address": rpa_address})
    deadline = time.monotonic() + 2.0
    while params.get("CruiseSpeedController") != identity_address and time.monotonic() < deadline:
      time.sleep(0.01)
    assert params.get("CruiseSpeedController") == identity_address
    assert connection.objects[identity_path][DEVICE_IFACE]["Trusted"] is True
  finally:
    controller.close()


def test_desktop_fake_bluetooth_is_stateful_and_interactive(monkeypatch, tmp_path):
  monkeypatch.setenv("SP_ALLOW_DESKTOP_FAKE_BLUETOOTH", "1")
  monkeypatch.setenv("SIMULATION", "1")
  monkeypatch.setenv("NOBOARD", "1")
  client = BluetoothClient(socket_path=str(tmp_path / "bluetooth.sock"))

  initial = client.status()
  button_sim, remote = initial.devices[:2]
  assert initial.available and initial.enabled and button_sim.connected and button_sim.button_sim

  client.start_scan()
  assert client.status().discovering

  client.pair(remote.address)
  client.connect(remote.address)
  paired_remote = next(device for device in client.status().devices if device.address == remote.address)
  assert paired_remote.paired and paired_remote.trusted and paired_remote.connected

  client.forget(remote.address)
  forgotten_remote = next(device for device in client.status().devices if device.address == remote.address)
  assert not forgotten_remote.paired and not forgotten_remote.connected

  assert not hasattr(client, "set_power")
  with pytest.raises(RuntimeError, match="Unknown Bluetooth command"):
    client.call("set_power", enabled=False)
  assert client.status().enabled and client.status().powered
def test_desktop_fake_bluetooth_cannot_activate_on_device(monkeypatch, tmp_path):
  monkeypatch.setenv("SP_ALLOW_DESKTOP_FAKE_BLUETOOTH", "1")
  monkeypatch.setenv("SIMULATION", "1")
  monkeypatch.setenv("NOBOARD", "1")
  monkeypatch.setattr(hardware, "PC", False)
  client = BluetoothClient(socket_path=str(tmp_path / "bluetooth.sock"))

  assert client._get_desktop_fake() is None
  assert client._desktop_fake is None


def test_pairing_agent_accept_reject_and_timeout():
  agent = PairingAgent()
  agent.set_auto_accept_incoming(True)
  assert agent.request("confirmation", "/incoming", "123456") == (True, "")
  agent.set_auto_accept_incoming(False)
  result = []
  worker = threading.Thread(target=lambda: result.append(agent.request("confirmation", "/device", "123456", timeout=1.0)))
  worker.start()
  deadline = time.monotonic() + 1.0
  while agent.prompt is None and time.monotonic() < deadline:
    time.sleep(0.01)
  assert agent.prompt is not None
  assert agent.respond(agent.prompt["id"], True)
  worker.join(timeout=1.0)
  assert result == [(True, "")]
  assert agent.request("pin", "/device", timeout=0.01) == (False, "")


def test_always_enabled_status_and_fallback_ignore_bluetooth_enabled_param(tmp_path):
  params = FakeParams(IsOffroad=True, BluetoothEnabled=False)
  radio = FakeRadio()
  created = []
  controller = BluetoothController(params, lambda: created.append(FakeBlueZ()) or created[-1], radio)
  status = controller.status()
  assert status["available"] and status["enabled"] and status["powered"]
  assert radio.starts == 1 and len(created) == 1
  assert params.values["BluetoothEnabled"] is True  # AGNOS bluetooth-radio.service 的 ExecCondition 依赖它
  assert BluetoothClient(socket_path=str(tmp_path / "missing.sock")).status().enabled is True


def test_initialization_registers_bluetooth_agent_without_ui_poll():
  params = FakeParams(IsOffroad=True)
  radio = FakeRadio()
  created = []
  controller = BluetoothController(params, lambda: created.append(FakeBlueZ()) or created[-1], radio)

  controller.initialize()

  assert radio.starts == 1 and len(created) == 1
  assert created[0].powered


def test_set_power_rejected_and_offroad_enforcement():
  params = FakeParams(IsOffroad=True)
  radio = FakeRadio()
  clients = []
  controller = BluetoothController(params, lambda: clients.append(FakeBlueZ()) or clients[-1], radio)
  with pytest.raises(RuntimeError, match="Unknown Bluetooth command"):
    controller.handle({"command": "set_power", "enabled": False})
  status = controller.status()
  assert status["enabled"] and radio.starts == 1 and clients[0].powered and not clients[0].discoverable
  params.values["IsOffroad"] = False
  with pytest.raises(RuntimeError, match="offroad"):
    controller.handle({"command": "start_scan"})
  controller.handle({"command": "connect", "address": "00:11:22:33:44:55"})
  assert clients[0].actions[-1] == ("connect", "00:11:22:33:44:55")


def test_disconnect_is_idempotent_and_suppresses_auto_reconnect():
  params = FakeParams(IsOffroad=False)
  client = FakeBlueZ()
  controller = BluetoothController(params, lambda: client, FakeRadio())
  controller._policy_disconnected.add(client.device["address"].upper())

  controller.handle({"command": "disconnect", "address": client.device["address"]})

  address = client.device["address"].upper()
  assert client.actions == [("disconnect", client.device["address"])]
  assert address in controller._manual_disconnect_until
  assert controller._manual_disconnect_until[address] > time.monotonic()
  assert address not in controller._policy_disconnected


def test_scan_stops_after_timeout():
  params = FakeParams(IsOffroad=True)
  client = FakeBlueZ()
  controller = BluetoothController(params, lambda: client, FakeRadio())
  controller.handle({"command": "start_scan"})
  assert client.discovering and controller._scan_deadline > time.monotonic()

  controller._maintain_scan(controller.status(), controller._scan_deadline)
  assert not client.discovering and controller._scan_deadline == 0.0


def test_controller_offroad_disconnect_policy_is_opt_in_and_delayed():
  params = FakeParams(IsOffroad=True, BluetoothDisconnectControllersOffroad=False)
  client = FakeBlueZ()
  controller = BluetoothController(params, lambda: client, FakeRadio())
  controller._bluez = client
  controller_status = {
    "offroad": True,
    "devices": [
      {**client.device, "name": "Controller", "controller": True, "button_sim": False, "connected": True},
      {**client.device, "address": "AA:BB:CC:DD:EE:FF", "name": "button-sim", "controller": False, "button_sim": True, "connected": True},
    ],
  }

  assert not controller._maintain_controller_offroad_policy(controller_status, 100.0)
  params.put_bool("BluetoothDisconnectControllersOffroad", True)
  assert not controller._maintain_controller_offroad_policy(controller_status, 219.9)
  assert client.actions == []

  assert controller._maintain_controller_offroad_policy(controller_status, 220.0)
  assert client.actions == [("disconnect", client.device["address"])]
  assert client.device["address"].upper() in controller._policy_disconnected
  assert controller._maintain_controller_offroad_policy(controller_status, 221.0)
  assert client.actions == [("disconnect", client.device["address"])]


def test_controller_offroad_disconnect_policy_reconnects_onroad():
  params = FakeParams(IsOffroad=True, BluetoothDisconnectControllersOffroad=True)
  client = FakeBlueZ()
  controller = BluetoothController(params, lambda: client, FakeRadio())
  controller._bluez = client
  address = "00:11:22:33:44:55"
  controller._offroad_since = 100.0
  controller._policy_disconnected.add(address)
  controller._reconnect_backoff[address] = (3, 500.0)
  controller._last_reconnect = 210.0

  disconnected_status = {
    "offroad": False,
    "devices": [{**client.device, "controller": False, "button_sim": False, "connected": False}],
  }
  assert not controller._maintain_controller_offroad_policy(disconnected_status, 220.0)
  assert controller._offroad_since is None
  assert controller._policy_disconnected == {address}
  assert controller._policy_disconnect_retry_after == {}
  assert address not in controller._reconnect_backoff
  assert controller._last_reconnect == 0.0

  controller._maintain_reconnects(disconnected_status, 220.0, False)
  assert client.actions == [("connect", address)]
  assert client.connect_timeouts == [5.0]

  connected_status = {
    **disconnected_status,
    "devices": [{**client.device, "controller": False, "button_sim": False, "connected": True}],
  }
  controller._maintain_reconnects(connected_status, 221.0, False)
  assert controller._policy_disconnected == set()


def test_controller_auto_reconnect_uses_fixed_short_retry_and_skips_button_sim():
  params = FakeParams(IsOffroad=False, CruiseSpeedController="00:11:22:33:44:55")
  client = FakeBlueZ()
  client.connect_error = RuntimeError("Host is down")
  controller = BluetoothController(params, lambda: client, FakeRadio())
  controller._bluez = client
  status = {
    "offroad": False,
    "devices": [
      {**client.device, "controller": False, "button_sim": False, "connected": False},
      {**client.device, "address": "AA:BB:CC:DD:EE:01", "controller": False, "button_sim": True, "connected": False},
    ],
  }

  controller._maintain_reconnects(status, 100.0, False)
  assert controller._reconnect_backoff[client.device["address"]] == (1, 105.0)
  assert "AA:BB:CC:DD:EE:01" not in controller._reconnect_backoff
  controller._maintain_reconnects(status, 105.0, False)
  assert controller._reconnect_backoff[client.device["address"]] == (2, 110.0)
  assert client.connect_timeouts == [5.0, 5.0]

def test_pair_keeps_discovery_until_pair_starts():
  params = FakeParams(IsOffroad=True)
  client = FakeBlueZ()
  controller = BluetoothController(params, lambda: client, FakeRadio())
  controller.handle({"command": "start_scan"})
  controller.handle({"command": "pair", "address": client.device["address"]})

  deadline = time.monotonic() + 1.0
  while not any(action[0] == "pair" for action in client.actions) and time.monotonic() < deadline:
    time.sleep(0.01)

  pair_index = client.actions.index(("pair", client.device["address"]))
  assert client.actions[-1] == ("stop_scan", "")
  assert pair_index < len(client.actions) - 1


def test_radio_start_fails_fast_when_unit_is_skipped(monkeypatch, tmp_path):
  # AGNOS 的 ExecCondition 不满足时 systemctl start 返回 0 但服务不启动：不能持锁空等 hci0
  helper = tmp_path / "bluetooth-radio"
  helper.write_text("")
  calls = []

  def fake_run(cmd, **_kwargs):
    calls.append(cmd)
    return SimpleNamespace(returncode=3 if "is-active" in cmd else 0)

  radio = BluetoothRadio(str(helper))
  monkeypatch.setattr(radio, "_pick_unit", lambda: "bluetooth-radio.service")
  monkeypatch.setattr(radio_module.subprocess, "run", fake_run)
  monkeypatch.setattr(BluetoothRadio, "ready", property(lambda self: False))
  started = time.monotonic()
  with pytest.raises(RuntimeError, match="not active"):
    radio.start(timeout=5.0)
  assert time.monotonic() - started < 1.0
  assert calls[0] == ["sudo", "-n", "systemctl", "start", "bluetooth-radio.service"]
