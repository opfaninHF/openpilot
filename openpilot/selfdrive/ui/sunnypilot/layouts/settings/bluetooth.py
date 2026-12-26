"""Bluetooth settings for sunnypilot UI (new bluetooth system)."""
import time

from openpilot.sunnypilot.system.bluetooth.manager import BluetoothManager
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.sunnypilot.widgets.list_view import button_item_sp, simple_button_item_sp
from openpilot.system.ui.widgets import DialogResult, Widget
from openpilot.system.ui.widgets.confirm_dialog import ConfirmDialog
from openpilot.system.ui.widgets.scroller_tici import Scroller


class BluetoothLayout(Widget):
  def __init__(self):
    super().__init__()
    self._manager = BluetoothManager()
    self._manager.set_active(True)

    self._scan_button = simple_button_item_sp(
      button_text=lambda: tr("Stop scan") if self._manager.status.discovering else tr("Scan for devices"),
      callback=lambda: self._manager.set_scanning(not self._manager.status.discovering),
    )
    self._device_items = []
    self._last_signature = None
    self._last_prompt_id = ""
    self._scroller = Scroller([self._scan_button], line_separator=True, spacing=0)

  def _update_state(self):
    status = self._manager.status
    signature = (
      status.available,
      status.powered,
      status.discovering,
      status.pairing_address,
      tuple((d.address, d.name, d.paired, d.connected) for d in status.devices),
    )
    if signature != self._last_signature:
      self._last_signature = signature
      self._rebuild(status)

    self._handle_prompt(status)

  def _rebuild(self, status):
    for item in self._device_items:
      self._scroller._items.remove(item)
    self._device_items = [self._device_item(d) for d in status.devices]
    for item in self._device_items:
      self._scroller.add_widget(item)

  def _device_item(self, device):
    operation = self._manager.operation_for(device.address)
    if operation:
      btn = operation
      enabled = False
    elif device.connected:
      btn = tr("Disconnect")
      enabled = True
    elif device.paired:
      btn = tr("Connect")
      enabled = True
    else:
      btn = tr("Pair")
      enabled = True

    desc = []
    if device.connected:
      desc.append(tr("connected"))
    elif device.paired:
      desc.append(tr("paired"))
    if device.controller:
      desc.append(tr("controller"))
    if device.button_sim:
      desc.append(tr("button sim"))

    return button_item_sp(
      title=lambda name=device.name: name,
      button_text=btn,
      description=" / ".join(desc),
      enabled=lambda e=enabled: e,
      callback=lambda address=device.address: self._on_device(address),
    )

  def _on_device(self, address):
    status = self._manager.status
    device = next((d for d in status.devices if d.address == address), None)
    if device is None:
      return
    if device.connected:
      self._manager.disconnect(address)
    elif device.paired:
      self._manager.connect(address)
    else:
      self._manager.pair(address)

  def _handle_prompt(self, status):
    prompt = status.prompt
    if prompt is None or prompt.get("id") == self._last_prompt_id:
      return
    self._last_prompt_id = prompt["id"]
    name = prompt.get("name") or tr("Bluetooth device")
    value = str(prompt.get("value") or "")
    title = tr("Pair {}?").format(name)
    if value:
      title += "\n" + value

    def done(result):
      self._manager.respond(prompt["id"], result == DialogResult.CONFIRM)

    gui_app.push_widget(ConfirmDialog(title, tr("Pair"), tr("Cancel"), callback=done))

  def _render(self, rect):
    self._scroller.render(rect)