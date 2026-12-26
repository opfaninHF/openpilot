import threading
import time

from openpilot.sunnypilot.system.bluetooth import BluetoothClient, BluetoothStatus


class BluetoothManager:
  def __init__(self):
    self._client = BluetoothClient(timeout=5.0)
    self._lock = threading.Lock()
    self._client_lock = threading.Lock()
    self._status = BluetoothStatus()
    self._active = False
    self._exit = False
    self._operation_error = ""
    self._operations = {}
    self._thread = threading.Thread(target=self._poll, daemon=True)
    self._thread.start()

  @property
  def status(self) -> BluetoothStatus:
    with self._lock:
      return self._status

  def set_active(self, active: bool) -> None:
    self._active = active

  def stop(self) -> None:
    self._exit = True

  def consume_error(self) -> str:
    with self._lock:
      error = self._operation_error
      self._operation_error = ""
      return error

  def operation_for(self, address: str) -> str:
    with self._lock:
      return self._operations.get(address.upper(), "")

  def _poll(self) -> None:
    while not self._exit:
      if self._active:
        self._poll_status()
      time.sleep(1.0 if self._active else 2.0)

  def _poll_status(self) -> None:
    with self._client_lock:
      try:
        status = self._client.status()
        with self._lock:
          self._status = status
      except Exception as error:
        with self._lock:
          self._status = BluetoothStatus(error=str(error))

  def _run(self, fn, *args, operation: str = "", address: str = "") -> None:
    normalized_address = address.upper()
    if normalized_address:
      with self._lock:
        self._operations[normalized_address] = operation

    def worker():
      try:
        with self._client_lock:
          fn(*args)
      except Exception as error:
        with self._lock:
          self._operation_error = str(error)
      finally:
        if normalized_address:
          with self._lock:
            if self._operations.get(normalized_address) == operation:
              self._operations.pop(normalized_address, None)

    threading.Thread(target=worker, daemon=True).start()

  def set_scanning(self, scanning: bool) -> None:
    self._run(self._client.start_scan if scanning else self._client.stop_scan)

  def pair(self, address: str) -> None:
    self._run(self._client.pair, address, operation="pairing", address=address)

  def connect(self, address: str) -> None:
    self._run(self._client.connect, address, operation="connecting", address=address)

  def disconnect(self, address: str) -> None:
    self._run(self._client.disconnect, address, operation="disconnecting", address=address)

  def forget(self, address: str) -> None:
    self._run(self._client.forget, address, operation="forgetting", address=address)

  def respond(self, prompt_id: str, accepted: bool, value: str = "") -> None:
    self._run(self._client.respond, prompt_id, accepted, value)
