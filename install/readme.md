# logy
mkdir -p /data/logs/fastapi
chown user:user /data/logs/fastapi
chmod 755 /data/logs/fastapi

touch /data/logs/fastapi/fastapi.log
chmod 664 /data/logs/fastapi/fastapi.log

touch /data/logs/fastapi/zeroconf.log
chmod 664 /data/logs/fastapi/zeroconf.log

touch /data/logs/fastapi/cameras.log
chmod 664 /data/logs/fastapi/cameras.log

mkdir -p /data/logs/camera_stereo
chown user:user /data/logs/camera_stereo
chmod 755 /data/logs/camera_stereo
touch /data/logs/camera_stereo/cameras.log
chmod 664 /data/logs/camera_stereo/cameras.log

mkdir -p /data/logs/lidar-proc
chown user:user /data/logs/lidar-proc
chmod 755 /data/logs/lidar-proc
touch /data/logs/lidar-proc/lidar_proc.log
chmod 664 /data/logs/lidar-proc/lidar_proc.log

mkdir -p /data/logs/logger
chown user:user /data/logs/logger
chmod 755 /data/logs/logger
touch /data/logs/logger/logger.log
chmod 664 /data/logs/logger/logger.log

mkdir -p /data/logs/compass
chown user:user /data/logs/compass
chmod 755 /data/logs/compass
touch /data/logs/compass/compass.log
chmod 664 /data/logs/compass/compass.log

mkdir -p /data/logs/gps
chown user:user /data/logs/gps
chmod 755 /data/logs/gps
touch /data/logs/gps/gps.log
chmod 664 /data/logs/gps/gps.log

mkdir -p /data/logs/rtk
chown user:user /data/logs/rtk
chmod 755 /data/logs/rtk
touch /data/logs/rtk/rtk.log
chmod 664 /data/logs/rtk/rtk.log

mkdir -p /data/logs/pilot_waypoints
chown user:user /data/logs/pilot_waypoints
chmod 755 /data/logs/pilot_waypoints
touch /data/logs/pilot_waypoints/pilot_waypoints.log
chmod 664 /data/logs/pilot_waypoints/pilot_waypoints.log

mkdir -p /data/logs/pilot_robotour
chown user:user /data/logs/pilot_robotour
chmod 755 /data/logs/pilot_robotour
touch /data/logs/pilot_robotour/pilot_robotour.log
chmod 664 /data/logs/pilot_robotour/pilot_robotour.log

mkdir -p /data/logs/pilot_maraton
chown user:user /data/logs/pilot_maraton
chmod 755 /data/logs/pilot_maraton
touch /data/logs/pilot_maraton/pilot_maraton.log
chmod 664 /data/logs/pilot_maraton/pilot_maraton.log

mkdir -p /data/logs/maps
chown user:user /data/logs/maps
chmod 755 /data/logs/maps
touch /data/logs/maps/maps.log
chmod 664 /data/logs/maps/maps.log

mkdir -p /data/logs/mission_robotour
chown user:user /data/logs/mission_robotour
chmod 755 /data/logs/mission_robotour
touch /data/logs/mission_robotour/mission_robotour.log
chmod 664 /data/logs/mission_robotour/mission_robotour.log

mkdir -p /data/robot/mission-robotour
chown -R user:user /data/robot/mission-robotour
chmod -R 775 /data/robot/mission-robotour

mkdir -p /data/logs/mission_maraton
chown user:user /data/logs/mission_maraton
chmod 755 /data/logs/mission_maraton
touch /data/logs/mission_maraton/mission_maraton.log
chmod 664 /data/logs/mission_maraton/mission_maraton.log

mkdir -p /data/robot/mission_maraton
chown -R user:user /data/robot/mission_maraton
chmod -R 775 /data/robot/mission_maraton

mkdir -p /data/robot/pilot_maraton
chown -R user:user /data/robot/pilot_maraton
chmod -R 775 /data/robot/pilot_maraton

mkdir -p /data/logs/pilot_explore /data/robot/pilot_explore /data/logs/mission_explore /data/robot/mission_explore
chown -R user:user /data/logs/pilot_explore /data/robot/pilot_explore /data/logs/mission_explore /data/robot/mission_explore

# installace
chmod +x register_fastapi.sh unregister_fastapi.sh
./register_fastapi.sh
systemctl status fastapi-server

chmod +x register_zeroconf.sh unregister_zeroconf.sh
./register_zeroconf.sh
systemctl status zeroconf

chmod +x register_camera_service.sh unregister_camera_service.sh
./register_camera_service.sh
systemctl status robot-cameras

chmod +x camera_stereo_register.sh camera_stereo_unregister.sh
./camera_stereo_register.sh
systemctl status robot-camera-stereo

chmod +x lidar_service_register.sh lidar_service_unregister.sh
./lidar_service_register.sh
systemctl status robot-lidar

chmod +x lidar_proc_register.sh lidar_proc_unregister.sh
./lidar_proc_register.sh
systemctl status robot-lidar-proc

chmod +x gamepad_service_register.sh gamepad_service_unregister.sh 

chmod +x vision_register.sh vision_unregister.sh
./vision_register.sh
systemctl status robot-vision

chmod +x pilot_vision_register.sh pilot_vision_unregister.sh
./pilot_vision_register.sh
systemctl status robot-pilot-vision

chmod +x pilot_waypoints_register.sh pilot_waypoints_unregister.sh
./pilot_waypoints_register.sh
systemctl status robot-pilot-waypoints

chmod +x pilot_robotour_register.sh pilot_robotour_unregister.sh
./pilot_robotour_register.sh
systemctl status robot-pilot-robotour

chmod +x pilot_maraton_register.sh pilot_maraton_unregister.sh
./pilot_maraton_register.sh
systemctl status robot-pilot-maraton

chmod +x pilot_explore_register.sh pilot_explore_unregister.sh
./pilot_explore_register.sh
systemctl status robot-pilot-explore

chmod +x logger_register.sh logger_unregister.sh
./logger_register.sh
systemctl status robot-logger

chmod +x compass_register.sh compass_unregister.sh
./compass_register.sh
systemctl status robot-compass

chmod +x gps_register.sh gps_unregister.sh
./gps_register.sh
systemctl status robot-gps

chmod +x rtk_register.sh rtk_unregister.sh
./rtk_register.sh
systemctl status robot-rtk

chmod +x maps_register.sh maps_unregister.sh
./maps_register.sh
systemctl status robot-maps

chmod +x mission_robotour_register.sh mission_robotour_unregister.sh
./mission_robotour_register.sh
systemctl status robot-mission-robotour

chmod +x mission_maraton_register.sh mission_maraton_unregister.sh
./mission_maraton_register.sh
systemctl status robot-mission-maraton

chmod +x mission_explore_register.sh mission_explore_unregister.sh
./mission_explore_register.sh
systemctl status robot-mission-explore

# uninstallace
./unregister_fastapi.sh 
./unregister_zeroconf.sh 
./vision_unregister.sh
./pilot_waypoints_unregister.sh
./pilot_robotour_unregister.sh
./pilot_maraton_unregister.sh
./logger_unregister.sh
./compass_unregister.sh
./gps_unregister.sh
./rtk_unregister.sh
./camera_stereo_unregister.sh
./lidar_proc_unregister.sh
./maps_unregister.sh
./mission_robotour_unregister.sh
./mission_maraton_unregister.sh
./pilot_explore_unregister.sh
./mission_explore_unregister.sh

# status
systemctl status fastapi-server
systemctl status zeroconf
systemctl status robot-cameras
systemctl status robot-camera-stereo
systemctl status robot-lidar
systemctl status robot-lidar-proc
systemctl status robot-vision
systemctl status robot-pilot-vision
systemctl status robot-pilot-waypoints
systemctl status robot-pilot-robotour
systemctl status robot-pilot-maraton
systemctl status robot-mission-robotour
systemctl status robot-mission-maraton
systemctl status robot-logger
systemctl status robot-compass
systemctl status robot-gps
systemctl status robot-rtk

# restart
sudo systemctl restart fastapi-server
sudo systemctl restart robot-camera-stereo
sudo systemctl restart robot-cameras
sudo systemctl restart robot-compass
sudo systemctl restart robot-drive
sudo systemctl restart robot-fusion
sudo systemctl restart robot-gamepad
sudo systemctl restart robot-gnss-dual
sudo systemctl restart robot-gnss-gps
sudo systemctl restart robot-gnss-rtk
sudo systemctl restart robot-heading
sudo systemctl restart robot-lidar
sudo systemctl restart robot-lidar-proc
sudo systemctl restart robot-logger
sudo systemctl restart robot-maps
sudo systemctl restart robot-mission-robotour
sudo systemctl restart robot-oow
sudo systemctl restart robot-pilot
sudo systemctl restart robot-pilot-vision
sudo systemctl restart robot-pilot-waypoints
sudo systemctl restart robot-pilot-robotour
sudo systemctl restart robot-pointperfect

sudo systemctl restart robot-vision
sudo systemctl restart zeroconf

# vypis
nano /data/logs/fastapi/fastapi.log 
tail -f /data/logs/fastapi/fastapi.log

nano /data/logs/fastapi/zeroconf.log
tail -f /data/logs/fastapi/zeroconf.log

nano /data/logs/camera/cameras.log
tail -f /data/logs/camera/cameras.log

nano /data/logs/camera_stereo/cameras.log
tail -f /data/logs/camera_stereo/cameras.log

nano /data/logs/lidar/lidar.log
tail -f /data/logs/lidar/lidar.log

tail -f /data/logs/lidar-proc/lidar_proc.log

nano /data/logs/vision/vision.log
tail -f /data/logs/vision/vision.log

tail -f /data/logs/drive/drive.log

nano /data/logs/pilot_vision/pilot_vision.log
tail -f /data/logs/pilot_vision/pilot_vision.log

nano /data/logs/pilot_waypoints/pilot_waypoints.log
tail -f /data/logs/pilot_waypoints/pilot_waypoints.log

nano /data/logs/pilot_robotour/pilot_robotour.log
tail -f /data/logs/pilot_robotour/pilot_robotour.log

nano /data/logs/mission_robotour/mission_robotour.log
tail -f /data/logs/mission_robotour/mission_robotour.log

nano /data/logs/logger/logger.log
tail -f /data/logs/logger/logger.log

nano /data/logs/compass/compass.log
tail -f /data/logs/compass/compass.log

nano /data/logs/gps/gps.log
tail -f /data/logs/gps/gps.log

nano /data/logs/rtk/rtk.log
tail -f /data/logs/rtk/rtk.log

tail -f /data/logs/oow/service.log

tail -f /data/logs/fusion/fusion.log
