#!/bin/bash
export DISPLAY=:1
export WAYLAND_DISPLAY=wayland-1
export XDG_RUNTIME_DIR=/run/user/1000
export QT_QPA_PLATFORM=xcb
export GZ_PARTITION=default

source /opt/ros/jazzy/setup.bash
source /home/varennes/Bureau/robotdarwin/gei845_ws/install/setup.bash

# 1. Obtenir le Window ID de Gazebo
WID=$(xwininfo -root -tree | grep -i "Gazebo Sim" | head -n 1 | awk '{print $1}')
echo "Fenetre Gazebo detectee : $WID"

# 2. Re-centrer la pose initiale du robot
gz service -s /world/empty/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 2000 --req "name: \"darwin\", position: {x: 0, y: 0, z: 0.3417}, orientation: {w: 1, x: 0, y: 0, z: 0}" >/dev/null 2>&1
sleep 1

# 3. Demarrer l'enregistrement video MP4 de la fenetre Gazebo
VIDEO_FILE="/home/varennes/Bureau/robotdarwin/marche_darwin_simulation.mp4"
rm -f "$VIDEO_FILE"

gst-launch-1.0 -e ximagesrc display-name=:1 xid=$WID ! videoconvert ! videorate ! "video/x-raw,framerate=25/1" ! openh264enc bitrate=2000000 ! h264parse ! mp4mux ! filesink location="$VIDEO_FILE" >/dev/null 2>&1 &
REC_PID=$!
echo "Enregistrement video lance (PID: $REC_PID)..."
sleep 2

# 4. Lancer le noeud de marche dynamique
echo "Lancement de dynamic_walk..."
cd /home/varennes/Bureau/robotdarwin/gei845_ws
ros2 run darwin_control dynamic_walk

# 5. Attendre 2 secondes a la fin puis arreter proprement l'enregistrement (SIGINT pour finaliser MP4)
sleep 2
echo "Finalisation de la video..."
kill -INT $REC_PID 2>/dev/null
wait $REC_PID 2>/dev/null
sleep 1

echo "Video enregistree dans $VIDEO_FILE"
ls -lh "$VIDEO_FILE"
