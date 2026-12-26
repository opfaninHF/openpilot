#!/usr/bin/env python3
"""C3XL 蓝牙设置服务.

在 c3xl (AGNOS / comma three) 上注册一个 BLE GATT 服务, 让手机上的
Web Bluetooth 小页面可以读取 / 修改 openpilot 的 Params 设置.

组成:
  * BLE GATT: 一个服务, 两个特征
      - RX (write)   : 手机 -> 设备, 换行分隔的 JSON
      - TX (notify)  : 设备 -> 手机, 换行分隔的 JSON (按 MTU 分片)
  * HTTPS     : 在 8443 端口提供 web/index.html (自签名证书)

必须以 comma 用户运行, 否则写出来的 Params 文件属主会变成 root.
"""
from __future__ import annotations

import argparse
import asyncio
import json
import os
import re
import ssl
import subprocess
import sys
import threading
import time
import traceback
from dataclasses import dataclass
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any

HERE = Path(__file__).resolve().parent
BASE = Path("/data/btapp")
WEB_DIR = HERE / "web"
CERT_FILE = BASE / "cert.pem"
KEY_FILE = BASE / "key.pem"
LOG_FILE = BASE / "device_manager.log"
PARAMS_KEYS_H = Path("/data/openpilot/openpilot/common/params_keys.h")
CAR_LIST_PATH = Path("/data/openpilot/openpilot/sunnypilot/selfdrive/car/car_list.json")
OPENPILOT_ROOT = Path("/data/openpilot")

sys.path.insert(0, str(HERE / "vendor"))
sys.path.insert(0, str(OPENPILOT_ROOT))

from openpilot.common.params import Params, ParamKeyType  # noqa: E402

SERVICE_UUID = "8ec90001-f315-4f60-9fb8-838830daea50"
RX_UUID = "8ec90002-f315-4f60-9fb8-838830daea50"
TX_UUID = "8ec90003-f315-4f60-9fb8-838830daea50"
ADVERT_NAME = "c3xl"
HTTP_PORT = 8443
MAX_JSON_CHARS = 8192
MAX_STRING_CHARS = 4096

FLAG_PERSISTENT = 0x02
FLAG_CLEAR_ON_MANAGER_START = 0x04
FLAG_CLEAR_ON_ONROAD_TRANSITION = 0x08
FLAG_CLEAR_ON_OFFROAD_TRANSITION = 0x10
FLAG_DONT_LOG = 0x20
FLAG_DEVELOPMENT_ONLY = 0x40
FLAG_CLEAR_ON_IGNITION_ON = 0x80
FLAG_BACKUP = 0x100
RUNTIME_FLAGS = FLAG_CLEAR_ON_MANAGER_START | FLAG_CLEAR_ON_ONROAD_TRANSITION | FLAG_CLEAR_ON_IGNITION_ON

TYPE_NAMES = {
  ParamKeyType.STRING: "STRING",
  ParamKeyType.BOOL: "BOOL",
  ParamKeyType.INT: "INT",
  ParamKeyType.FLOAT: "FLOAT",
  ParamKeyType.TIME: "TIME",
  ParamKeyType.JSON: "JSON",
  ParamKeyType.BYTES: "BYTES",
}
TYPE_BY_NAME = {v: k for k, v in TYPE_NAMES.items()}
EDITABLE_TYPES = {ParamKeyType.BOOL, ParamKeyType.INT, ParamKeyType.FLOAT, ParamKeyType.STRING, ParamKeyType.JSON}

# 不允许通过蓝牙写入的前缀 (设备身份 / 升级 / 云端 / 二进制之类)
DENY_WRITE_PREFIXES = (
  "Updater", "Sunnylink", "Athenad", "ApiCache", "CarParams", "Calibration",
  "Panda", "Recorder", "Dongle", "AccessToken", "CompletedTraining", "Git",
  "Release", "SSH", "Adb", "IsOffroad", "Passwords",
)

# 纯内部状态, 不在列表里显示
DISPLAY_DENY_PREFIXES = (
  "ApiCache_", "Athenad", "Updater", "Sunnylink", "CarParams", "Calibration",
  "Panda", "Recorder", "Dongle", "AccessToken", "Git", "Release", "Passwords",
)


def log(message: str) -> None:
  line = f"{time.strftime('%Y-%m-%d %H:%M:%S')} {message}"
  print(line, flush=True)
  try:
    with LOG_FILE.open("a", encoding="utf-8") as f:
      f.write(line + "\n")
  except OSError:
    pass


@dataclass(frozen=True)
class KeyMeta:
  name: str
  ptype: ParamKeyType
  flags: int

  @property
  def persistent(self) -> bool:
    return bool(self.flags & (FLAG_PERSISTENT | FLAG_BACKUP))

  @property
  def runtime(self) -> bool:
    return bool(self.flags & RUNTIME_FLAGS)

  @property
  def writable(self) -> bool:
    if self.ptype not in EDITABLE_TYPES:
      return False
    if self.flags & FLAG_DONT_LOG or self.runtime:
      return False
    return not self.name.startswith(DENY_WRITE_PREFIXES)


def load_key_table() -> dict[str, KeyMeta]:
  """Parse params_keys.h 得到每个 key 的类型和 flags."""
  table: dict[str, KeyMeta] = {}
  if not PARAMS_KEYS_H.is_file():
    log(f"params_keys.h not found: {PARAMS_KEYS_H}")
    return table
  pattern = re.compile(r'^\s*\{\s*"(\w+)"\s*,\s*\{\s*([A-Z_ |]+?)\s*,\s*([A-Z]+)', re.MULTILINE)
  for match in pattern.finditer(PARAMS_KEYS_H.read_text(errors="replace")):
    name, flags_text, type_name = match.groups()
    ptype = TYPE_BY_NAME.get(type_name)
    if ptype is None:
      continue
    flags = 0
    for token in flags_text.split("|"):
      token = token.strip()
      flags |= {
        "PERSISTENT": FLAG_PERSISTENT,
        "CLEAR_ON_MANAGER_START": FLAG_CLEAR_ON_MANAGER_START,
        "CLEAR_ON_ONROAD_TRANSITION": FLAG_CLEAR_ON_ONROAD_TRANSITION,
        "CLEAR_ON_OFFROAD_TRANSITION": FLAG_CLEAR_ON_OFFROAD_TRANSITION,
        "DONT_LOG": FLAG_DONT_LOG,
        "DEVELOPMENT_ONLY": FLAG_DEVELOPMENT_ONLY,
        "CLEAR_ON_IGNITION_ON": FLAG_CLEAR_ON_IGNITION_ON,
        "BACKUP": FLAG_BACKUP,
      }.get(token, 0)
    table[name] = KeyMeta(name, ptype, flags)
  return table


def type_default(ptype: ParamKeyType) -> Any:
  return {
    ParamKeyType.BOOL: False,
    ParamKeyType.INT: 0,
    ParamKeyType.FLOAT: 0.0,
    ParamKeyType.STRING: "",
    ParamKeyType.JSON: None,
  }.get(ptype)


def read_serial() -> str:
  try:
    for part in Path("/proc/cmdline").read_text().split():
      if part.startswith("androidboot.serialno="):
        return part.split("=", 1)[1]
  except OSError:
    pass
  return "unknown"


def read_car_brand(params: Params) -> str:
  try:
    raw = params.get("CarParamsPersistent")
    if raw:
      from openpilot.cereal import car
      cp = car.CarParams.from_bytes(bytes(raw))
      brand = str(getattr(cp, "brand", "") or "").strip().lower()
      if brand:
        return brand
    bundle = params.get("CarPlatformBundle")
    if bundle:
      data = json.loads(bundle) if isinstance(bundle, (str, bytes)) else bundle
      return str(data.get("brand", "")).strip().lower()
  except Exception:
    pass
  return ""


def read_ip() -> str:
  try:
    out = subprocess.check_output(["hostname", "-I"], text=True, timeout=3)
    for part in out.split():
      if part and not part.startswith("127."):
        return part
  except Exception:
    pass
  return ""


def read_version() -> str:
  try:
    out = subprocess.check_output(["git", "-C", str(OPENPILOT_ROOT), "log", "-1", "--format=%h %s"],
                                  text=True, timeout=5, stderr=subprocess.DEVNULL)
    return out.strip()
  except Exception:
    return ""


class SettingsApp:
  """与 BLE 无关的协议/参数逻辑, 方便在设备上直接 selftest."""

  def __init__(self, alias: str = "c3xl", allow_onroad: bool = False):
    self.params = Params()
    self.allow_onroad = allow_onroad
    self.meta = load_key_table()
    self.keys = sorted(k for k, m in self.meta.items()
                       if m.ptype in EDITABLE_TYPES
                       and not (m.flags & FLAG_DONT_LOG)
                       and not k.startswith(DISPLAY_DENY_PREFIXES))
    self.last_mtu = 23
    self.rx_buffer = bytearray()
    self.last_chunk = b""
    self.out_queue: asyncio.Queue[bytes] | None = None
    self.service = None
    self.device_info = {
      "name": alias,
      "serial": read_serial(),
      "version": read_version(),
      "brand": read_car_brand(self.params),
      "dongle_id": str(self.params.get("DongleId") or ""),
      "always_offroad": self.params.get_bool("OffroadMode"),
      "ip": read_ip(),
    }
    log(f"loaded {len(self.meta)} param keys, exposing {len(self.keys)}")

  # ---------- Params ----------
  def offroad(self) -> bool:
    try:
      return self.params.get_bool("IsOffroad")
    except Exception:
      return False

  def value_of(self, key: str, meta: KeyMeta) -> Any:
    try:
      value = self.params.get(key, return_default=True)
    except Exception:
      value = None
    if value is None:
      return type_default(meta.ptype)
    if isinstance(value, bytes):
      return value.decode("utf-8", "replace")
    if meta.ptype == ParamKeyType.JSON:
      try:
        size = len(json.dumps(value, ensure_ascii=False))
      except (TypeError, ValueError):
        size = 0
      if size > MAX_JSON_CHARS:
        return {"$big": size}
    return value

  def put_value(self, key: str, value: Any) -> Any:
    meta = self.meta.get(key)
    if meta is None:
      raise ValueError(f"未知设置项 {key}")
    if meta.ptype not in EDITABLE_TYPES:
      raise ValueError(f"{key} 类型不支持写入")
    if not meta.writable:
      raise ValueError(f"{key} 不允许通过蓝牙写入")
    if not self.offroad() and not self.allow_onroad:
      raise RuntimeError("只能在停车 (offroad) 时修改设置")

    ptype = meta.ptype
    if ptype == ParamKeyType.BOOL:
      if not isinstance(value, bool):
        raise ValueError("需要 true / false")
      cooked: Any = value
    elif ptype == ParamKeyType.INT:
      if isinstance(value, bool) or not isinstance(value, int) or not -(2 ** 63) <= value < 2 ** 63:
        raise ValueError("需要整数")
      cooked = int(value)
    elif ptype == ParamKeyType.FLOAT:
      if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError("需要数字")
      cooked = float(value)
    elif ptype == ParamKeyType.STRING:
      if not isinstance(value, str):
        raise ValueError("需要字符串")
      if len(value) > MAX_STRING_CHARS:
        raise ValueError("字符串太长")
      cooked = value
    elif ptype == ParamKeyType.JSON:
      if not isinstance(value, (dict, list)):
        raise ValueError("需要 JSON 对象或数组")
      if len(json.dumps(value, ensure_ascii=False)) > MAX_JSON_CHARS:
        raise ValueError("JSON 太大")
      cooked = value
    else:
      raise ValueError("类型不支持")

    self.params.put(key, cooked, block=True)
    return self.value_of(key, meta)

  # ---------- 车辆指纹 / 模型下载 ----------
  def car_catalog(self) -> dict[str, Any]:
    try:
      data = json.loads(CAR_LIST_PATH.read_text(encoding="utf-8"))
      return data if isinstance(data, dict) else {}
    except Exception as error:  # noqa: BLE001
      log(f"read car_list failed: {error}")
      return {}

  def status(self, request: dict[str, Any]) -> dict[str, Any]:
    return {"id": request.get("id"), "ok": True, "type": "status",
            "offroad": self.offroad(),
            "always_offroad": self.params.get_bool("OffroadMode")}

  def software_status(self, request: dict[str, Any]) -> dict[str, Any]:
    return {
      "id": request.get("id"),
      "ok": True,
      "type": "software_status",
      "state": str(self.params.get("UpdaterState") or "idle"),
      "fetch": self.params.get_bool("UpdaterFetchAvailable"),
      "available": self.params.get_bool("UpdateAvailable"),
      "current": str(self.params.get("UpdaterCurrentDescription") or ""),
      "new": str(self.params.get("UpdaterNewDescription") or ""),
    }

  def software_action(self, request: dict[str, Any]) -> dict[str, Any]:
    action = str(request.get("action", ""))
    if action == "check":
      subprocess.run(["pkill", "-SIGUSR1", "-f", "openpilot.system.updated.updated"], check=False)
    elif action == "download":
      subprocess.run(["pkill", "-SIGHUP", "-f", "openpilot.system.updated.updated"], check=False)
    elif action == "install":
      self.params.put_bool("DoReboot", True, block=True)
    elif action == "uninstall":
      self.params.put_bool("DoUninstall", True, block=True)
    elif action == "disable_updates":
      self.params.put_bool("DisableUpdates", True)
      self.params.put_bool("DoReboot", True, block=True)
    elif action == "enable_updates":
      self.params.put_bool("DisableUpdates", False)
      self.params.put_bool("DoReboot", True, block=True)
    else:
      return {"id": request.get("id"), "ok": False, "error": "unknown action"}
    return {"id": request.get("id"), "ok": True, "type": "software_action", "action": action}

  def dashcam_url(self, request: dict[str, Any]) -> dict[str, Any]:
    return {"id": request.get("id"), "ok": True, "type": "dashcam_url",
            "url": f"http://{read_ip()}:5088/"}

  def device_action(self, request: dict[str, Any]) -> dict[str, Any]:
    action = str(request.get("action", ""))
    if action == "reboot":
      self.params.put_bool("DoReboot", True, block=True)
    elif action == "shutdown":
      self.params.put_bool("DoShutdown", True, block=True)
    elif action == "reset_calibration":
      for key in ("CalibrationParams", "LiveTorqueParameters", "LiveParametersV2", "LiveDelay"):
        self.params.remove(key)
      self.params.put_bool("OnroadCycleRequested", True, block=True)
    elif action == "reset_settings":
      for key in self.params.all_keys():
        if not key.startswith("SunnylinkLocal"):
          self.params.remove(key)
      self.params.put_bool("DoReboot", True, block=True)
    elif action == "always_offroad":
      if self.params.get_bool("IsEngaged"):
        return {"id": request.get("id"), "ok": False, "error": "engaged"}
      self.params.put_bool("OffroadMode", True, block=True)
    elif action == "exit_offroad":
      self.params.put_bool("OffroadMode", False, block=True)
    else:
      return {"id": request.get("id"), "ok": False, "error": "unknown action"}
    return {"id": request.get("id"), "ok": True, "type": "device_action", "action": action}

  def set_language(self, request: dict[str, Any]) -> dict[str, Any]:
    code = str(request.get("language", "en"))
    if code not in ("en", "zh-CHS"):
      return {"id": request.get("id"), "ok": False, "error": "unsupported language"}
    self.params.put("LanguageSetting", code, block=True)
    return {"id": request.get("id"), "ok": True, "type": "set_language", "language": code}

  def car_list(self, request: dict[str, Any]) -> dict[str, Any]:
    offset = max(0, int(request.get("offset", 0)))
    limit = min(60, max(1, int(request.get("limit", 40))))
    query = str(request.get("query", "")).strip().lower()
    make = str(request.get("make", "")).strip()
    catalog = self.car_catalog()
    names = sorted(catalog)
    if make:
      names = [name for name in names if str((catalog.get(name) or {}).get("make", "")) == make]
    if query:
      names = [name for name in names if query in name.lower()]
    page = names[offset:offset + limit]
    cars = []
    for name in page:
      data = catalog.get(name) or {}
      years = data.get("year") or []
      cars.append({
        "name": name,
        "make": str(data.get("make", "")),
        "model": str(data.get("model", "")),
        "years": "-".join(str(year) for year in years),
        "platform": str(data.get("platform", "")),
        "package": str(data.get("package", "")),
      })
    return {"id": request.get("id"), "ok": True, "type": "car_list",
            "total": len(names), "offset": offset, "cars": cars}

  def car_makes(self, request: dict[str, Any]) -> dict[str, Any]:
    counts: dict[str, int] = {}
    for data in self.car_catalog().values():
      make = str(data.get("make") or "其他")
      counts[make] = counts.get(make, 0) + 1
    makes = [{"name": name, "count": count} for name, count in sorted(counts.items())]
    return {"id": request.get("id"), "ok": True, "type": "car_makes", "makes": makes}

  def car_select(self, request: dict[str, Any]) -> dict[str, Any]:
    if not self.offroad() and not self.allow_onroad:
      raise RuntimeError("只能在停车 (offroad) 时修改车辆指纹")
    name = str(request.get("name", ""))
    if not name:
      self.params.remove("CarPlatformBundle")
      log("car_select cleared")
      return {"id": request.get("id"), "ok": True, "type": "car_select", "selected": ""}
    data = self.car_catalog().get(name)
    if not data:
      raise ValueError(f"未知车型 {name}")
    bundle = dict(data)
    bundle["name"] = name
    self.params.put("CarPlatformBundle", bundle, block=True)
    log(f"car_select {name}")
    return {"id": request.get("id"), "ok": True, "type": "car_select", "selected": name}

  def model_bundles(self, big: bool = False) -> list[dict[str, Any]]:
    suffix = "_Chestnut" if big else ""
    cache = self.params.get("ModelManager_ModelsCache" + suffix)
    if not isinstance(cache, dict):
      return []
    bundles = cache.get("bundles")
    return bundles if isinstance(bundles, list) else []

  def model_list(self, request: dict[str, Any]) -> dict[str, Any]:
    offset = max(0, int(request.get("offset", 0)))
    limit = min(40, max(1, int(request.get("limit", 30))))
    big = request.get("big")
    want = False
    if big is not None:
      want = big if isinstance(big, bool) else str(big).lower() in ("1", "true")
    bundles = self.model_bundles(want)
    page = bundles[offset:offset + limit]
    models = []
    for bundle in page:
      models.append({
        "name": str(bundle.get("display_name", "")),
        "short": str(bundle.get("short_name", "")),
        "ref": str(bundle.get("ref", "")),
        "big": want,
        "time": str(bundle.get("build_time", "")),
      })
    active = self.params.get("ModelManager_ActiveBundle")
    active = active if isinstance(active, dict) else {}
    download_ref = self.params.get("ModelManager_DownloadRef")
    return {"id": request.get("id"), "ok": True, "type": "model_list",
            "total": len(bundles), "offset": offset, "models": models,
            "active": str(active.get("displayName", "")),
            "download_ref": download_ref.decode() if isinstance(download_ref, bytes) else str(download_ref or "")}

  def model_status(self, request: dict[str, Any]) -> dict[str, Any]:
    active = self.params.get("ModelManager_ActiveBundle")
    active = active if isinstance(active, dict) else {}
    progress = 0
    for model in active.get("models") or []:
      artifact = model.get("artifact") or {}
      value = artifact.get("downloadProgress", artifact.get("download_progress", 0)) or 0
      try:
        progress = max(progress, int(value))
      except (TypeError, ValueError):
        pass
    download_ref = self.params.get("ModelManager_DownloadRef")
    return {"id": request.get("id"), "ok": True, "type": "model_status",
            "active": str(active.get("displayName", "")),
            "status": str(active.get("status", "")),
            "progress": progress,
            "download_ref": download_ref.decode() if isinstance(download_ref, bytes) else str(download_ref or "")}

  def model_download(self, request: dict[str, Any]) -> dict[str, Any]:
    if not self.offroad() and not self.allow_onroad:
      raise RuntimeError("只能在停车 (offroad) 时下载模型")
    ref = str(request.get("ref", ""))
    if ref:
      self.params.put("ModelManager_DownloadRef", ref, block=True)
      log(f"model_download {ref}")
    else:
      self.params.remove("ModelManager_DownloadRef")
      log("model_download cancelled")
    return {"id": request.get("id"), "ok": True, "type": "model_download", "ref": ref}

  def model_clear_cache(self, request: dict[str, Any]) -> dict[str, Any]:
    if not self.offroad() and not self.allow_onroad:
      raise RuntimeError("只能在停车 (offroad) 时清理模型缓存")
    self.params.put_bool("ModelManager_ClearCache", True, block=True)
    log("model_clear_cache")
    return {"id": request.get("id"), "ok": True, "type": "model_clear_cache"}

  # ---------- protocol ----------
  def list_entries(self) -> list[list[Any]]:
    entries = []
    for key in self.keys:
      meta = self.meta[key]
      flags = (1 if meta.writable else 0) | (2 if meta.persistent else 0) | (4 if meta.runtime else 0)
      entries.append([key, TYPE_NAMES[meta.ptype], flags])
    return entries

  def collect_values(self, keys: list[str]) -> dict[str, Any]:
    values = {}
    for key in keys:
      meta = self.meta.get(key)
      if meta is None or meta.ptype not in EDITABLE_TYPES:
        continue
      values[key] = self.value_of(key, meta)
    return values

  def handle_request(self, request: dict[str, Any]) -> dict[str, Any]:
    request_id = request.get("id")
    command = str(request.get("cmd", ""))
    try:
      if command == "hello":
        return {
          "id": request_id, "ok": True, "type": "hello",
          "device": {**self.device_info, "offroad": self.offroad()},
          "mtu": self.last_mtu,
        }
      if command == "list":
        return {"id": request_id, "ok": True, "type": "list", "keys": self.list_entries()}
      if command == "snapshot":
        return {"id": request_id, "ok": True, "type": "snapshot",
                "offroad": self.offroad(), "values": self.collect_values(self.keys)}
      if command == "get":
        keys = [str(k) for k in request.get("keys", [])][:400]
        return {"id": request_id, "ok": True, "type": "get",
                "offroad": self.offroad(), "values": self.collect_values(keys)}
      if command == "set":
        values = request.get("values") or {}
        if not isinstance(values, dict):
          raise ValueError("values 需要是对象")
        if len(values) > 100:
          raise ValueError("一次最多修改 100 项")
        results = {}
        for key, value in values.items():
          try:
            results[key] = {"ok": True, "value": self.put_value(str(key), value)}
          except Exception as error:  # noqa: BLE001
            results[key] = {"ok": False, "error": str(error)}
        log(f"set {len(values)} keys: { {k: v.get('ok') for k, v in results.items()} }")
        return {"id": request_id, "ok": True, "type": "set", "offroad": self.offroad(), "results": results}
      if command == "dashcam_url":
        return self.dashcam_url(request)
      if command == "status":
        return self.status(request)
      if command == "software_status":
        return self.software_status(request)
      if command == "software_action":
        return self.software_action(request)
      if command == "device_action":
        return self.device_action(request)
      if command == "set_language":
        return self.set_language(request)
      if command == "car_list":
        return self.car_list(request)
      if command == "car_makes":
        return self.car_makes(request)
      if command == "car_select":
        return self.car_select(request)
      if command == "model_list":
        return self.model_list(request)
      if command == "model_status":
        return self.model_status(request)
      if command == "model_download":
        return self.model_download(request)
      if command == "model_clear_cache":
        return self.model_clear_cache(request)
      raise ValueError(f"未知命令 {command}")
    except Exception as error:  # noqa: BLE001
      log(f"request {command} failed: {error}")
      return {"id": request_id, "ok": False, "error": str(error)}

  # ---------- BLE plumbing ----------
  def attach_queue(self, queue: asyncio.Queue[bytes]) -> None:
    self.out_queue = queue

  def on_ble_write(self, data: bytes, mtu: int) -> None:
    if mtu and mtu > 0:
      self.last_mtu = mtu
    self.rx_buffer.extend(data)
    log(f"ble rx {len(data)}B mtu={mtu} buffered={len(self.rx_buffer)}")
    while True:
      index = self.rx_buffer.find(b"\n")
      if index < 0:
        break
      line = bytes(self.rx_buffer[:index])
      del self.rx_buffer[: index + 1]
      if not line.strip():
        continue
      try:
        request = json.loads(line)
      except json.JSONDecodeError:
        log(f"bad json: {line[:120]!r}")
        continue
      log(f"ble cmd={request.get('cmd')} id={request.get('id')} bytes={len(line)}")
      response = self.handle_request(request)
      payload = (json.dumps(response, ensure_ascii=False, separators=(",", ":")) + "\n").encode("utf-8")
      if self.out_queue is not None:
        self.out_queue.put_nowait(payload)

  async def sender(self) -> None:
    assert self.out_queue is not None
    while True:
      payload = await self.out_queue.get()
      mtu = self.last_mtu if self.last_mtu and self.last_mtu > 20 else 23
      # Keep notifications small (100 B). 514 B packets are dropped in bursts by this
      # controller/phone combination, which corrupts the JSON stream.
      chunk_size = min(max(20, mtu - 3), 100)
      notify = getattr(self.service.response, "_notify", None)
      log(f"ble tx {len(payload)}B mtu={mtu} chunk={chunk_size} notify={notify}")
      for offset in range(0, len(payload), chunk_size):
        chunk = payload[offset: offset + chunk_size]
        self.last_chunk = chunk
        try:
          self.service.response.changed(chunk)
        except Exception:
          log("notify failed:\n" + traceback.format_exc())
        # 514-byte notifications sent back-to-back overflow the controller/phone
        # buffers: the list/snapshot replies then arrive corrupted (and the client
        # times out). 30 ms per chunk keeps the queue drained.
        await asyncio.sleep(0.03)


# ---------------------------------------------------------------------------
# BlueZ GATT
# ---------------------------------------------------------------------------
def build_service_class():
  from bluez_peripheral.gatt.service import Service
  from bluez_peripheral.gatt.characteristic import characteristic, CharacteristicFlags as CharFlags

  class BleSettingsService(Service):
    def __init__(self, app: SettingsApp):
      self.app = app
      super().__init__(SERVICE_UUID, primary=True)

    @characteristic(RX_UUID, CharFlags.WRITE | CharFlags.WRITE_WITHOUT_RESPONSE)
    def command(self, options):
      return b""

    @command.setter
    def command(self, value, options):
      self.app.on_ble_write(bytes(value), int(getattr(options, "mtu", 0) or 0))

    @characteristic(TX_UUID, CharFlags.NOTIFY)
    def response(self, options):
      return self.app.last_chunk

  return BleSettingsService


# ---------------------------------------------------------------------------
# HTTPS static server
# ---------------------------------------------------------------------------
class WebHandler(SimpleHTTPRequestHandler):
  def __init__(self, *args, **kwargs):
    super().__init__(*args, directory=str(WEB_DIR), **kwargs)

  def end_headers(self):
    self.send_header("Cache-Control", "no-store")
    super().end_headers()

  def log_message(self, fmt, *args):
    log("http " + fmt % args)


def start_https(port: int) -> ThreadingHTTPServer:
  httpd = ThreadingHTTPServer(("0.0.0.0", port), WebHandler)
  context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
  context.load_cert_chain(str(CERT_FILE), str(KEY_FILE))
  httpd.socket = context.wrap_socket(httpd.socket, server_side=True)
  threading.Thread(target=httpd.serve_forever, name="https", daemon=True).start()
  log(f"https://0.0.0.0:{port} serving {WEB_DIR}")
  return httpd


def start_http(port: int) -> ThreadingHTTPServer:
  httpd = ThreadingHTTPServer(("0.0.0.0", port), WebHandler)
  threading.Thread(target=httpd.serve_forever, name="http", daemon=True).start()
  log(f"http://0.0.0.0:{port} serving {WEB_DIR} (fallback, needs chrome flag for bluetooth)")
  return httpd


# ---------------------------------------------------------------------------
async def run_ble(app: SettingsApp) -> None:
  from bluez_peripheral.util import get_message_bus, Adapter
  from bluez_peripheral.advert import Advertisement, AdvertisingIncludes

  bus = await get_message_bus()
  adapter = await Adapter.get_first(bus)
  app.device_info["name"] = await adapter.get_alias()
  global ADVERT_NAME
  serial = str(app.device_info.get("serial", ""))
  if serial and serial != "unknown":
    ADVERT_NAME = f"comma-{serial}"
  log(f"adapter alias={app.device_info['name']} advert={ADVERT_NAME}")

  app.service = build_service_class()(app)
  await app.service.register(bus, path="/com/mrone/c3xl", adapter=adapter)
  log("GATT application registered")

  # Start serving before advertising: if a phone is already connected the controller may
  # refuse a new advertising instance, but the GATT service must still answer.
  queue: asyncio.Queue[bytes] = asyncio.Queue()
  app.attach_queue(queue)
  asyncio.create_task(app.sender())
  asyncio.create_task(advertise_forever(bus, adapter))

  log("BLE settings service ready")
  await asyncio.Event().wait()


async def advertise_forever(bus, adapter) -> None:
  from bluez_peripheral.advert import Advertisement

  attempt = 0
  while True:
    attempt += 1
    path = f"/com/mrone/c3xl/advert{attempt % 2}"
    try:
      advert = Advertisement(
        ADVERT_NAME, [SERVICE_UUID],
        appearance=0, timeout=0, discoverable=True,
      )
      await advert.register(bus, adapter, path=path)
      log(f"advertising as {ADVERT_NAME} with {SERVICE_UUID} ({path})")
      return
    except Exception as error:  # noqa: BLE001
      log(f"advertise attempt {attempt} failed: {error}")
      try:
        bus.unexport(path, "org.bluez.LEAdvertisement1")
      except Exception:
        pass
      await asyncio.sleep(10)


def selftest() -> int:
  app = SettingsApp()
  for request in (
    {"id": 1, "cmd": "hello"},
    {"id": 2, "cmd": "list"},
    {"id": 3, "cmd": "get", "keys": ["IsMetric", "BluetoothAllowed", "IsOffroad"]},
  ):
    response = app.handle_request(request)
    if request["cmd"] == "list":
      print("list keys:", len(response.get("keys", [])))
      print("first 5:", response["keys"][:5])
    else:
      print(json.dumps(response, ensure_ascii=False)[:800])
  return 0


def main() -> int:
  parser = argparse.ArgumentParser()
  parser.add_argument("--selftest", action="store_true")
  parser.add_argument("--allow-onroad", action="store_true", help="测试用: 允许 onroad 写参数")
  parser.add_argument("--no-http", action="store_true")
  parser.add_argument("--port", type=int, default=HTTP_PORT)
  parser.add_argument("--http-port", type=int, default=8080, help="明文 HTTP 备用端口, 0 表示关闭")
  args = parser.parse_args()

  if not LOG_FILE.parent.exists():
    LOG_FILE.parent.mkdir(parents=True, exist_ok=True)

  if args.selftest:
    return selftest()

  if not args.no_http:
    if not CERT_FILE.is_file() or not KEY_FILE.is_file():
      log("missing cert.pem/key.pem, HTTPS disabled (run install.sh to generate)")
    else:
      start_https(args.port)
    if args.http_port:
      start_http(args.http_port)

  app = SettingsApp(allow_onroad=args.allow_onroad)
  while True:
    try:
      asyncio.run(run_ble(app))
      break
    except KeyboardInterrupt:
      return 0
    except Exception:
      # 车机蓝牙射频还没起来时 (没有 hci0) 不要退出, 等它出现
      log("BLE start failed, retrying in 5s:\n" + traceback.format_exc())
      time.sleep(5)
  return 0


if __name__ == "__main__":
  raise SystemExit(main())
