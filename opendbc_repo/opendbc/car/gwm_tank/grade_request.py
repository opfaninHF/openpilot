"""Validate the optional, fresh controlsd calibration request at the CAN boundary."""
import json,math


def grade_extra_pct(CC_SP, now_ns, *, active, speed, accel, stopping):
  if not active or stopping or not math.isfinite(speed) or not math.isfinite(accel) or speed<=.5 or accel<=0.:
    return 0.
  for item in getattr(CC_SP,'params',[]):
    if item.key!='ZhpilotUphillCalibrationV1':continue
    try:
      raw=bytes(item.value)
      if len(raw)>2048:return 0.
      data=json.loads(raw)
      age=now_ns-data['mono'];extra=data['extraPct']
      if (data.get('version')!=1 or data.get('eligible') is not True or data.get('mode')!='标定执行' or
          isinstance(extra,bool) or not math.isfinite(extra) or not 0<=age<=200_000_000 or not .05<data['targetAccel']<=2.5 or
          not math.isfinite(data['speed']) or abs(data['speed']-speed)>1. or
          not math.isfinite(data['targetSpeed']) or data['targetSpeed']<=speed+.05):return 0.
      return max(0.,min(10.,extra))
    except (ValueError,TypeError,KeyError,OverflowError):return 0.
  return 0.
