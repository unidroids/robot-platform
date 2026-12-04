#!/bin/bash
set -e

SERVICE_NAME="robot-mission-explore.service"
SERVICE_PATH="/etc/systemd/system/$SERVICE_NAME"

echo "🛑 Zastavuji a odstraňuji službu $SERVICE_NAME..."
sudo systemctl stop "$SERVICE_NAME" || true
sudo systemctl disable "$SERVICE_NAME" || true
sudo rm -f "$SERVICE_PATH"

sudo systemctl daemon-reexec
sudo systemctl daemon-reload
echo "✅ Služba $SERVICE_NAME byla odinstalována."
