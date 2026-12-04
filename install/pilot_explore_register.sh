#!/bin/bash
set -e

PROJECT_DIR="/opt/projects/robotour"
SERVICE_DIR="$PROJECT_DIR/pilot_explore"

SERVICE_NAME="robot-pilot-explore.service"
SERVICE_PATH="/etc/systemd/system/$SERVICE_NAME"
LOG_DIR="/data/logs/pilot_explore"
LOG_FILE="$LOG_DIR/pilot_explore.log"
DATA_DIR="/data/robot/pilot_explore"

echo "📁 Vytvářím logovací složku ($LOG_DIR)..."
sudo mkdir -p "$LOG_DIR"
sudo chown -R user:user "$LOG_DIR" || true
sudo touch "$LOG_FILE"
sudo chmod 664 "$LOG_FILE"
sudo chown user:user "$LOG_FILE" || true

echo "📁 Vytvářím runtime data složku ($DATA_DIR)..."
sudo mkdir -p "$DATA_DIR"
sudo chown -R user:user "$DATA_DIR" || true
sudo chmod -R 775 "$DATA_DIR" || true

echo "🛠️ Vytvářím systemd službu: $SERVICE_NAME"

sudo tee "$SERVICE_PATH" > /dev/null <<EOF
[Unit]
Description=Robotour - Pilot Explore (Python)
Wants=network-online.target
After=network-online.target

ConditionPathExists=$SERVICE_DIR/main.py

[Service]
User=user
WorkingDirectory=$SERVICE_DIR

Environment=PYTHONUNBUFFERED=1

ExecStartPre=/bin/bash -c '/usr/bin/fuser -k 9106/tcp || true'
ExecStartPre=/bin/sleep 0.5

ExecStart=/robot/opt/projects/robotour/venv-robotour/bin/python $SERVICE_DIR/main.py

StandardOutput=append:$LOG_FILE
StandardError=append:$LOG_FILE

Restart=always
RestartSec=3
NoNewPrivileges=true

[Install]
WantedBy=multi-user.target
EOF

echo "🔄 Aktualizuji systemd a aktivuji službu..."
sudo systemctl daemon-reexec
sudo systemctl daemon-reload
sudo systemctl enable --now "$SERVICE_NAME"

echo "✅ Služba $SERVICE_NAME nasazena."
echo "   systemctl status $SERVICE_NAME"
echo "   tail -f $LOG_FILE"
