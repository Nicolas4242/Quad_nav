# Comportements à partir des capteurs (`quadruped_behaviors`)

Ce package ajoute trois nœuds qui **utilisent** les capteurs déjà publiés par
`quadruped_control`, avec sa configuration commune. Ils lisent les topics
existants et, quand il faut agir, publient une commande sur `/command`,
exactement comme `command_emit` : `serial_bridge` la transmet ensuite à
l'Arduino.

```text
serial_bridge ── /imu/data ──────────► imu_monitor ──► /robot/events
pilote LiDAR ─── /scan ──────────────► obstacle_stop ─► /command "stand"
camera_ros ───── /camera/image_raw ──► object_detector ► /camera/detections(/image)
command_emit ─── /command ───► (les trois nœuds suivent l'état marche / arrêt)
```

## Construire et lancer (sur le Pi)

```bash
source /opt/ros/jazzy/setup.bash
source ~/camera_ws/install/local_setup.bash
cd ~/Quad_nav/ros2_ws
sudo apt install python3-opencv python3-numpy
colcon build --symlink-install --packages-up-to quadruped_behaviors
source install/local_setup.bash
```

Terminal A : `ros2 launch quadruped_control robot.launch.py` (inchangé).
Le pilote LiDAR doit publier `/scan`, comme pour `reception_lidar`.

Terminal B : `ros2 launch quadruped_behaviors behaviors.launch.py`
(options `use_imu:=false`, `use_lidar:=false`, `use_detection:=false`).

Terminal C : `ros2 run quadruped_control command_emit`, puis `start`, `back`, `stand`,
`detect`, etc.

Pour suivre les événements : `ros2 topic echo /robot/events`.

## `imu_monitor` : chute, choc, déviation, blocage

La gravité est séparée du mouvement par un filtre passe-bas (0,5 s). Le nœud
sait si le robot doit marcher en suivant `/command` (`start` ou `back` → marche,
`stand`, `stop`, `quit` → arrêt).

| Événement | Règle par défaut |
|---|---|
| `FALL` | inclinaison > 60° pendant 0,5 s ; `RECOVERED` quand < 30° pendant 1 s |
| `IMPACT` | accélération horizontale hors gravité > 20 m/s², avec la direction de la poussée |
| `DRIFT_LEFT` / `DRIFT_RIGHT` | rotation cumulée autour de la verticale > 15° depuis la dernière commande de marche |
| `STUCK` | marche commandée, mais RMS de l'accélération avant < 0,3 m/s² sur 3 s |

Le biais du gyroscope est appris quand le robot est immobile, puis retiré
pendant la marche. Par défaut, les événements sont seulement signalés. Pour
réagir automatiquement, régler `stop_on_fall` (coupure du couple),
`stand_on_impact` et `stand_on_stuck` dans le bloc `imu_monitor` de
[robot.yaml](../quadruped_control/config/robot.yaml). Conserver la coupure du couple
désactivée sur un robot non soutenu.

**À vérifier sur le robot :**
- **Axes de montage** : poser le robot à plat et faire `ros2 topic echo /imu/data --once`.
  L'axe qui vaut environ +9,8 est le haut (`up_axis`). Pousser le robot vers
  l'avant pour voir quel axe devient positif (`forward_axis`). Par exemple :
  `--ros-args -p up_axis:=-y -p forward_axis:=+x`.
- **Seuils** : enregistrer une marche normale (`ros2 bag record /imu/data /command`),
  puis régler `impact_threshold` et `stuck_rms_threshold` pour qu'une marche
  normale ne déclenche rien.
- **Limite du blocage** : un accéléromètre mesure les variations de vitesse,
  pas la vitesse. Si le robot patine, son corps oscille encore, et la détection
  peut ne pas se déclencher. Combiner avec la distance LiDAR qui ne diminue pas
  serait plus fiable.

## `obstacle_stop` : arrêt devant un obstacle

Le bloc `obstacle_stop` du YAML regroupe la distance d’arrêt, le secteur,
le montage du LiDAR, la portée minimale et le nombre de scans consécutifs.
Avec `back`, le secteur surveillé pivote de 180° et la distance publiée concerne l’arrière jusqu’au prochain `start`. Vérifier que le LiDAR voit cette zone. Un secteur sans mesure valide ne déclenche aucun arrêt.

Après une modification, relancer le nœud (reconstruire d'abord si le package
n'a pas été construit avec `--symlink-install`). Pour un essai ponctuel :
`--ros-args -p stop_distance:=0.5`.

`stand` est envoyé une seule fois, et seulement pendant la marche. Si `start`
est retapé alors que l'obstacle est encore là, le robot s'arrête de nouveau.
La distance est mesurée depuis le LiDAR, pas depuis l'avant du robot. La
distance la plus proche dans la zone est publiée sur `/obstacle/distance`
(NaN si rien).

## `object_detector` : reconnaissance d'objets à la demande

Taper `detect` dans `command_emit`, ou bien
`ros2 service call /detect_objects std_srvs/srv/Trigger`. Le nœud analyse
la dernière image (refusée si elle a plus de 2 s) avec SSD MobileNet v3
(80 classes COCO : personne, chaise, bouteille, chien...) sur le CPU,
grâce à OpenCV DNN.

**Si le robot marche**, le nœud envoie `stand`, attend `settle_time` (1 s)
que le robot soit immobile, analyse une image reçue après cette attente, puis
renvoie la commande initiale (`start` ou `back`) si `resume_after_detection` est actif (même après échec possible). Si `stand`, `stop` ou `quit` arrive pendant la pause, la marche
n'est pas relancée. Le service répond dès l'arrêt ; le résultat arrive ensuite
sur `/camera/detections`. Désactivable avec `pause_while_walking: false`.
Comme `imu_monitor` voit passer cette commande, il remet son cap à zéro.

`serial_bridge` affichera « Commande refusée : detect » : c'est normal, car
ce mot n'est pas destiné à l'Arduino et il n'est pas envoyé.

Résultats :
- **Journal** : objets reconnus et scores.
- **`/camera/detections`** : JSON avec `label`, `confidence` et `box` [x, y, l, h] en pixels.
- **Image annotée** : `http://IP_DU_PI:8080/stream_viewer?topic=/camera/detections/image`.
- **Copie JPEG** : `~/detections/`.

### Modèle (à télécharger une fois sur le Pi)

```bash
mkdir -p ~/models/ssd_mobilenet_v3 && cd ~/models/ssd_mobilenet_v3
wget http://download.tensorflow.org/models/object_detection/ssd_mobilenet_v3_large_coco_2020_01_14.tar.gz
tar -xzf ssd_mobilenet_v3_large_coco_2020_01_14.tar.gz
mv ssd_mobilenet_v3_large_coco_2020_01_14/frozen_inference_graph.pb .
wget https://raw.githubusercontent.com/opencv/opencv_extra/4.x/testdata/dnn/ssd_mobilenet_v3_large_coco_2020_01_14.pbtxt
```

Le dossier se change avec `-p model_dir:=...`, et le score minimal avec
`confidence_threshold`.

## Tests

La logique IMU et LiDAR est testée sans ROS, avec des mesures simulées
(exécutable aussi sur Mac) :

```bash
cd ros2_ws/src/quadruped_behaviors
python3 -m unittest discover -s test -p 'test_*_logic.py' -v
```

Ces tests ne valident ni les seuils réels, ni le montage de l'IMU, ni le
modèle de vision : ces points restent à vérifier sur le robot.
