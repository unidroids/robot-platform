#!/bin/bash
set -e

SERVICE_FILE="/etc/systemd/system/robot-lidar-proc.service"
LOG_DIR="/data/logs/lidar-proc"
LOG_FILE="$LOG_DIR/lidar_proc.log"

echo "📁 Vytvářím logovací složku..."
sudo mkdir -p "$LOG_DIR"
sudo chown user:user "$LOG_DIR"
sudo touch "$LOG_FILE"
sudo chmod 664 "$LOG_FILE"

echo "🛠️ Vytvářím systemd službu: robot-lidar-proc.service"

sudo tee "$SERVICE_FILE" > /dev/null <<'EOF'
[Unit]
Description=Robotour – LiDAR Processing (Deskew, LIDAR-ODO, Surface)
After=network.target robot-lidar.service
Wants=robot-lidar.service
ConditionPathExists=/opt/projects/robotour/lidar/bin/lidar_proc_service

[Service]
User=user
WorkingDirectory=/opt/projects/robotour/server

# před spuštěním ukonči libovolný proces, který drží port 9224
ExecStartPre=/bin/bash -c '/usr/bin/fuser -k 9224/tcp || true'
ExecStartPre=/bin/sleep 0.5

ExecStart=/opt/projects/robotour/lidar/bin/lidar_proc_service --calib /opt/projects/robotour/server/calibration.dat

# logujeme přes systemd přesměrování
StandardOutput=append:/data/logs/lidar-proc/lidar_proc.log
StandardError=append:/data/logs/lidar-proc/lidar_proc.log

Restart=always
RestartSec=2

[Install]
WantedBy=multi-user.target
EOF

echo "🔁 Aktivuji službu robot-lidar-proc.service"
sudo systemctl daemon-reexec
sudo systemctl daemon-reload
sudo systemctl enable --now robot-lidar-proc.service
echo "   tail -f $LOG_FILE"
