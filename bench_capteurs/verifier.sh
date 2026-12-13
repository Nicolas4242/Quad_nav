#!/usr/bin/env bash
# Chaque mode est exécuté dans un sous-shell. Les logs sont propres à la séance.
set -o pipefail
case "${1:-}" in
  logiciel|capteurs) ;;
  *) echo "Usage : bash verifier.sh logiciel|capteurs" >&2; exit 2 ;;
esac
log=$(mktemp "$HOME/quadnav-$1-XXXXXX") || exit 1
echo "Journal : $log"
(
if [[ "$1" == logiciel ]]; then
echo '=== 1/2 LOGICIEL ET USB ==='
date -Is
cd ~/Quad_nav || exit 1
git rev-parse --short HEAD
git status --short -- ros2_ws/src CSable-Electronics/arduino
source /opt/ros/jazzy/setup.bash || exit 1
source ~/camera_ws/install/local_setup.bash || exit 1
source ~/Quad_nav/ros2_ws/install/local_setup.bash || exit 1
ros2 launch quadruped_control robot.launch.py preview:=true || exit 1
for pkg in quadruped_control quadruped_behaviors camera_ros web_video_server sllidar_ros2; do ros2 pkg prefix "$pkg"; done
(cd ros2_ws/src/quadruped_control && python3 -m unittest discover -s test -p 'test_serial_bridge.py' && python3 -m unittest discover -s test -p 'test_robot_config.py') || exit 1
(cd ros2_ws/src/quadruped_behaviors && python3 -m unittest discover -s test -p 'test_*_logic.py') || exit 1
ls -l /dev/serial/by-id/ /dev/ttyUSB* /dev/ttyACM* 2>/dev/null
lsusb
echo '=== FIN 1/2 ==='
else
echo '=== 2/2 CAPTEURS ET OBSTACLE ==='
source /opt/ros/jazzy/setup.bash || exit 1
source ~/camera_ws/install/local_setup.bash || exit 1
source ~/Quad_nav/ros2_ws/install/local_setup.bash || exit 1
export ROS_DOMAIN_ID=82
cfg=$(python3 - <<'PYCONFIG'
from quadruped_control.robot_config import read_config
data = read_config()
guard = data['obstacle_stop']
print(data['sllidar_node']['serial_port'])
for key in ('command', 'scan', 'distance', 'image', 'detections', 'detect_service'):
    print('/' + data['interfaces'][key])
print(guard['stop_distance'])
print((guard['min_valid_range'] + guard['stop_distance']) / 2)
PYCONFIG
) || exit 1
mapfile -t values <<< "$cfg"
[[ ${#values[@]} == 9 ]] || exit 1
port=${values[0]}
cmd=${values[1]}
scan=${values[2]}
distance=${values[3]}
image=${values[4]}
detections=${values[5]}
service=${values[6]}
echo "Dégager le secteur avant au-delà de ${values[7]} m."
read -r -p "Servos hors tension et bridge arrêté uniquement. Confirmer le port C1 $port en tapant son chemin : " confirmation </dev/tty
[[ "$confirmation" == "$port" ]] || { echo 'Corriger sllidar_node.serial_port dans robot.yaml.'; exit 1; }
if [[ ! -c "$port" ]]; then echo "Port absent : $port. Corriger puis relancer le test capteurs."; exit 1; fi
initial=$(timeout 8 ros2 node list) || { echo 'Graphe ROS inaccessible'; exit 1; }
if [[ -n "$initial" ]]; then echo "Domaine 82 déjà utilisé : $initial"; exit 1; fi
logs=$(mktemp -d)
pids=()
launch_test() { setsid "$@" >"$logs/$1-$3.log" 2>&1 & pids+=("$!"); }
cleanup() { for pid in "${pids[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true; done; }
trap cleanup EXIT
trap 'exit 130' INT TERM
launch_test ros2 launch quadruped_control robot.launch.py use_serial:=false use_camera:=true use_web_video:=true use_lidar:=true use_imu_web:=false use_lidar_web:=false use_behaviors:=true use_imu:=false use_lidar_guard:=true use_detection:=true
sleep 8
ros2 node list
sample() { echo "--- $1 / $2"; timeout 7 ros2 topic echo "$1" --once --field "$2" --qos-reliability best_effort || echo 'Aucun échantillon lu'; }
sample "$image" width
sample "$image" height
sample "$scan" header.frame_id
for topic in "$image" "$scan"; do
  echo "--- Cadence $topic (dernière fenêtre)"
  PYTHONUNBUFFERED=1 timeout -s INT 8 ros2 topic hz "$topic" --window 50 >"$logs/hz" 2>&1
  tail -4 "$logs/hz"
done
echo '--- Détection visuelle'
timeout 18 ros2 topic echo "$detections" --once >"$logs/detection" 2>&1 & listener=$!
sleep 2
timeout 15 ros2 service call "$service" std_srvs/srv/Trigger '{}' || echo 'Service sans réponse'
wait "$listener" || echo 'Résultat de détection absent'
head -c 1600 "$logs/detection"; echo
echo '--- Obstacle (avant dégagé)'
sample "$distance" data
nodes=$(timeout 8 ros2 node list) || exit 1
if grep -qx /obstacle_stop <<< "$nodes" && ! grep -qx /serial_bridge <<< "$nodes"; then
  PYTHONUNBUFFERED=1 timeout 60 ros2 topic echo "$cmd" --field data >"$logs/commandes" 2>&1 & listener=$!
  sleep 2
  timeout 7 ros2 topic pub --once "$cmd" std_msgs/msg/String "{data: start}"
  read -r -p "Placer la cible vers ${values[8]} m DEVANT le C1 puis appuyer sur Entrée sous 40 s. " </dev/tty
  sleep 2
  sample "$distance" data
  kill "$listener" 2>/dev/null || true
  wait "$listener" 2>/dev/null || true
  echo '--- Commandes observées (attendu : start puis stand au passage de la cible)'
  cat "$logs/commandes"
else
  echo 'Essai obstacle ignoré : vérifier les nœuds obstacle_stop et serial_bridge.'
fi
echo '--- Erreurs et décisions des nœuds'
grep -Eih 'error|fatal|exception|traceback|obstacle à|model.*(absent|introuvable)' "$logs"/*.log | tail -16
echo "Journaux complets sur le Pi : $logs"
echo '=== FIN 2/2 ==='
fi
) 2>&1 | tee "$log"
