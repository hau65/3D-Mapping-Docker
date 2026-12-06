#!/usr/bin/env bash
set -e

echo "Killing every precedent process just in case..."
pkill -f '[r]os2 launch mobile_robot'     || true
pkill -f '[g]z sim'                       || true
pkill -f '[p]arameter_bridge'             || true
pkill -f '[r]obot_state_publisher'        || true
pkill -f '[e]kf_node'                     || true
pkill -f '[s]can_to_scan_filter_chain'    || true
pkill -f '[u]ltrasonic_fusion_node'       || true
pkill -f '[s]lam_toolbox'                 || true
pkill -f '[r]viz2'                        || true
pkill -f '[g]zserver'                     || true
pkill -f '[g]zclient'                     || true

echo "Done"
sleep 1
