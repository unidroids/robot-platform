#!/bin/bash
set -e

echo "🛑 Zastavuji a odstraňuji robot-lidar-proc.service..."
sudo systemctl stop robot-lidar-proc.service || true
sudo systemctl disable robot-lidar-proc.service || true
sudo rm -f /etc/systemd/system/robot-lidar-proc.service

sudo systemctl daemon-reexec
sudo systemctl daemon-reload
echo "✅ robot-lidar-proc.service odstraněna."
