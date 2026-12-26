#!/usr/bin/env bash
export ATHENA_HOST='ws://athena.mr-one.cn'
export API_HOST='http://res.mr-one.cn'
# Skip onboarding on startup
echo -n "2" > /data/params/d/HasAcceptedTerms
echo -n "1.0" > /data/params/d/HasAcceptedTermsSP
echo -n "2" > /data/params/d/CompletedTrainingVersion
echo -n "1" > /data/params/d/IsMetric

# Force ADB enabled on every boot (test branch)
mkdir -p /data/params/d_tmp 2>/dev/null || true
[ -e /data/params/d ] || ln -sfn /data/params/d_tmp /data/params/d 2>/dev/null || true
echo -n "1" > /data/params/d/AdbEnabled
# Trigger the AGNOS param watcher so ADB starts immediately.
sudo -n systemctl start adb-param-watcher.service >/dev/null 2>&1 || true

# Force device timezone to Asia/Shanghai (Beijing)
sudo ln -sf /usr/share/zoneinfo/Asia/Shanghai /data/etc/localtime
sudo sh -c 'echo Asia/Shanghai > /data/etc/timezone'
export TZ="Asia/Shanghai"
exec ./launch_chffrplus.sh
