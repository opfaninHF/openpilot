#!/usr/bin/env bash

# Grow /data when a smaller generic userdata image was flashed to a device with
# a larger userdata partition. resize2fs is online and only changes the
# filesystem size, so this is safe to run on every boot and never shrinks data.
set -u

USERDATA_DEVICE="/dev/disk/by-partlabel/userdata"
USERDATA_MOUNT="/data"
LOG_FILE="/data/userdata_expand.log"

function log_message {
  local message="[userdata-expand] $*"
  printf '%s\n' "$message"
  printf '%s\n' "$message" >> "$LOG_FILE" 2>/dev/null || true
}

function needs_expansion {
  local partition_bytes="$1"
  local filesystem_blocks="$2"
  local block_size="$3"
  (( partition_bytes > filesystem_blocks * block_size ))
}

function expand_userdata {
  [[ -b "$USERDATA_DEVICE" ]] || return 0

  local mounted_device mounted_path device_path
  mounted_device="$(findmnt -n -o SOURCE --target "$USERDATA_MOUNT" 2>/dev/null)" || return 0
  [[ -n "$mounted_device" ]] || return 0
  mounted_path="$(readlink -f "$mounted_device" 2>/dev/null)" || return 0
  device_path="$(readlink -f "$USERDATA_DEVICE" 2>/dev/null)" || return 0
  if [[ "$mounted_path" != "$device_path" ]]; then
    return 0
  fi

  # Do not let an unavailable log file prevent the resize operation.
  touch "$LOG_FILE" 2>/dev/null || LOG_FILE="/tmp/userdata_expand.log"

  local filesystem_info block_size filesystem_blocks
  filesystem_info="$(sudo dumpe2fs -h "$USERDATA_DEVICE" 2>/dev/null)" || {
    log_message "could not read the ext4 superblock; skipping"
    return 0
  }
  block_size="$(awk -F: '/^Block size:/ {gsub(/[[:space:]]/, "", $2); print $2; exit}' <<< "$filesystem_info")"
  filesystem_blocks="$(awk -F: '/^Block count:/ {gsub(/[[:space:]]/, "", $2); print $2; exit}' <<< "$filesystem_info")"
  if [[ ! "$block_size" =~ ^[0-9]+$ || ! "$filesystem_blocks" =~ ^[0-9]+$ ]]; then
    log_message "could not parse the ext4 size; skipping"
    return 0
  fi

  local partition_bytes
  partition_bytes="$(sudo blockdev --getsize64 "$USERDATA_DEVICE" 2>/dev/null)" || {
    log_message "could not read the userdata partition size; skipping"
    return 0
  }
  if [[ ! "$partition_bytes" =~ ^[0-9]+$ ]]; then
    log_message "invalid userdata partition size '$partition_bytes'; skipping"
    return 0
  fi

  if ! needs_expansion "$partition_bytes" "$filesystem_blocks" "$block_size"; then
    return 0
  fi

  log_message "filesystem is $((filesystem_blocks * block_size)) bytes, partition is $partition_bytes bytes; expanding"
  if sudo resize2fs "$USERDATA_DEVICE" >> "$LOG_FILE" 2>&1; then
    log_message "expansion completed"
  else
    local status=$?
    log_message "resize2fs failed with status $status; continuing boot"
  fi
}

expand_userdata
