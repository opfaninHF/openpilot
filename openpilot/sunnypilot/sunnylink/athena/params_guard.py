"""
Parameters that must never be changed through the BLE parameter RPC.
"""

BLOCKED_PARAMS = {
  "AdbEnabled",
  "BluetoothAllowed",
  "BluetoothEnabled",
  "CompletedSunnylinkConsentVersion",
  "CompletedTrainingVersion",
  "GithubUsername",
  "GithubSshKeys",
  "HasAcceptedTerms",
  "HasAcceptedTermsSP",
  "OnroadCycleRequested",
  "ParamsVersion",
}


def is_local_param(key: str) -> bool:
  return key.startswith("SunnylinkLocal")
