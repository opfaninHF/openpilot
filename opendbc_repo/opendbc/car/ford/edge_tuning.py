"""Shared persisted settings for 2021 CN Ford Edge MK2 (no schema / libparams_c changes)."""
import os
import time

EDGE_FOLLOW_GAP_PATH = "/data/params/edge_follow_gap_level"
EDGE_FOLLOW_GAP_VALS = (0.80, 1.10, 1.40, 1.70)  # 0=近, 1=偏近, 2=标准(默认), 3=远
EDGE_FOLLOW_GAP_DEFAULT = 2
EDGE_BEEP_ENABLED_PATH = "/data/params/edge_beep_enabled"

_gap_cache_val = EDGE_FOLLOW_GAP_DEFAULT
_gap_cache_ts = -1.0
_GAP_CACHE_TTL_S = 0.25


def read_edge_follow_gap_level(force: bool = False) -> int:
  global _gap_cache_val, _gap_cache_ts
  now = time.monotonic()
  if not force and _gap_cache_ts >= 0.0 and (now - _gap_cache_ts) < _GAP_CACHE_TTL_S:
    return _gap_cache_val
  val = EDGE_FOLLOW_GAP_DEFAULT
  try:
    with open(EDGE_FOLLOW_GAP_PATH, "r", encoding="utf-8") as f:
      raw = f.read().strip()
      parsed = int(raw)
      if 0 <= parsed < len(EDGE_FOLLOW_GAP_VALS):
        val = parsed
  except (OSError, ValueError):
    val = EDGE_FOLLOW_GAP_DEFAULT
  _gap_cache_val = val
  _gap_cache_ts = now
  return val


def write_edge_follow_gap_level(level: int) -> int:
  global _gap_cache_val, _gap_cache_ts
  clamped = int(level) % len(EDGE_FOLLOW_GAP_VALS)
  tmp = EDGE_FOLLOW_GAP_PATH + ".tmp"
  with open(tmp, "w", encoding="utf-8") as f:
    f.write(str(clamped))
  os.replace(tmp, EDGE_FOLLOW_GAP_PATH)
  _gap_cache_val = clamped
  _gap_cache_ts = time.monotonic()
  return clamped


def get_edge_t_follow(force: bool = False) -> float:
  return EDGE_FOLLOW_GAP_VALS[read_edge_follow_gap_level(force=force)]


def edge_gap_level_to_personality(level: int) -> int:
  # Map 4 levels cleanly into cereal's 3-state LongitudinalPersonality (0=aggressive, 1=standard, 2=relaxed)
  if level <= 0:
    return 0
  if level in (1, 2):
    return 1
  return 2


def read_edge_beep_enabled() -> bool:
  try:
    with open(EDGE_BEEP_ENABLED_PATH, "r", encoding="utf-8") as f:
      return f.read().strip() != "0"
  except OSError:
    return True


def write_edge_beep_enabled(enabled: bool) -> bool:
  val = bool(enabled)
  tmp = EDGE_BEEP_ENABLED_PATH + ".tmp"
  with open(tmp, "w", encoding="utf-8") as f:
    f.write("1" if val else "0")
  os.replace(tmp, EDGE_BEEP_ENABLED_PATH)
  return val
