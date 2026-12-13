# Quadnav — utiliser le quadrupède CSable / Fennec

Le Raspberry Pi exécute ROS 2. Il reçoit les scans du LiDAR C1 et les images de la caméra, puis échange les commandes et les mesures IMU avec l’Arduino Mega 2560 par liaison série. L’Arduino pilote les douze servomoteurs. Depuis un ordinateur, on commande le robot en SSH et on consulte les capteurs dans un navigateur.

**Configuration Raspberry Pi.** Modifier [robot.yaml](ros2_ws/src/quadruped_control/config/robot.yaml).
Consulter [le guide](CONFIGURATION_PI.md) et contrôler le démarrage sans lancer le matériel avec
`ros2 launch quadruped_control robot.launch.py preview:=true`. Le parcours ci-dessous correspond
au YAML livré. Si un pilote, un serveur ou les comportements démarrent déjà dans A, ne pas les lancer deux fois.

**Parcours courant.** Se connecter par Tailscale, lancer le terminal A, puis envoyer `status` dans le terminal B. Une fois la réponse Arduino visible dans A, ouvrir les visualisations ou activer les comportements souhaités. Les sections techniques en fin de page servent à modifier le code ou à diagnostiquer un écart.

## Première connexion au Raspberry Pi depuis un nouvel ordinateur

Pour piloter le robot depuis cet ordinateur, il faut Tailscale, un client SSH et un navigateur. Les programmes ROS sont exécutés sur le Pi.

1. Télécharger et installer [Tailscale pour son système](https://tailscale.com/download), ouvrir l’application et se connecter avec son propre compte.
2. Ouvrir [l’invitation Tailscale du projet Quadnav](https://login.tailscale.com/admin/invite/QEeKiRmKJnQKBBrne2Sy11) dans le navigateur, avec le même compte. Vérifier le réseau ou la machine indiquée, puis accepter. Si Tailscale signale que le lien a expiré ou a déjà été utilisé, demander son renouvellement au responsable du projet.
3. Allumer le Pi et attendre qu’il soit connecté à Tailscale. Son adresse Tailscale est `100.70.164.36`, y compris quand il change de Wi-Fi. L’ordinateur peut utiliser un autre réseau.
4. Ouvrir Terminal (macOS/Linux) ou PowerShell (Windows avec le client OpenSSH installé), puis exécuter la commande suivante. Utiliser une clé SSH autorisée ou, si le Pi le demande, le mot de passe du compte Linux `csablev2`.

```bash
ssh csablev2@100.70.164.36
```

Une fois connecté, saisir `hostname` pour afficher le nom du Pi et `exit` pour revenir au terminal local.

**Raccourci sur Mac ou Linux.** Sur l’ordinateur, créer le dossier avec `mkdir -p ~/.ssh`, ouvrir `nano ~/.ssh/config` et ajouter ce bloc aux entrées existantes. Enregistrer avec Ctrl+O, Entrée, puis quitter avec Ctrl+X.

```sshconfig
Host csablev2
    HostName 100.70.164.36
    User csablev2
```

Les prochaines connexions se font avec `ssh csablev2`.

**Si la connexion échoue.** Un délai dépassé invite à vérifier que le Pi est allumé, que Tailscale est connecté des deux côtés et que le compte a accès au Pi. Si SSH affiche `Permission denied`, vérifier auprès du responsable la clé ou le mode d’authentification prévu pour `csablev2`.

## Première utilisation du robot

Ces commandes supposent que le Pi est allumé et que ses espaces de travail ROS sont déjà construits. Ouvrir deux terminaux sur l’ordinateur et se connecter au Pi dans chacun avec `ssh csablev2` (ou `ssh csablev2@100.70.164.36`). Exécuter les blocs suivants **sur le Pi**, chacun dans le terminal indiqué.

### Terminal A — liaison Arduino, caméra et vidéo

```bash
source /opt/ros/jazzy/setup.bash
source ~/camera_ws/install/local_setup.bash
source ~/Quad_nav/ros2_ws/install/local_setup.bash
ros2 launch quadruped_control robot.launch.py
```

Laisser ce terminal ouvert. La passerelle série y affiche la connexion à l’Arduino et ses réponses. Depuis le navigateur de l’ordinateur, ouvrir la [vidéo de la caméra](http://100.70.164.36:8080/stream_viewer?topic=/camera/image_raw). Une image qui s’actualise confirme que la caméra et le serveur vidéo fonctionnent.

### Terminal B — envoyer une commande

```bash
source /opt/ros/jazzy/setup.bash
source ~/Quad_nav/ros2_ws/install/local_setup.bash
ros2 run quadruped_control command_emit
```

À l’invite `Command >`, saisir **`status`** puis Entrée. Le terminal B confirme la publication dans ROS. Vérifier dans le **terminal A** que l’Arduino répond avant de demander un mouvement.

| Commande saisie dans B | Effet attendu |
|---|---|
| `status` | Demande l’état de l’Arduino. |
| `start` | Démarre la marche. |
| `stand` | Demande la posture debout. |
| `stop` | Coupe le couple moteur. Le firmware du dépôt exige ensuite une réinitialisation de l’Arduino pour réactiver les moteurs. Soutenir le robot avant cet essai. |
| `quit` | Envoie `stand` à l’Arduino, puis ferme l’émetteur et la passerelle série. |

### Visualiser les capteurs

Laisser le lancement du terminal A actif. Ouvrir les pages dans le navigateur de l’ordinateur connecté à Tailscale.

**Caméra.** Le terminal A démarre déjà la caméra et son serveur vidéo. Ouvrir la [vue caméra](http://100.70.164.36:8080/stream_viewer?topic=/camera/image_raw) et déplacer un objet devant l’objectif. Il doit apparaître en mouvement sur l’image. Ce flux correspond au topic ROS `/camera/image_raw`.

**IMU et LiDAR.** Chaque visualiseur fonctionne dans son propre terminal SSH. Pour chacun, ouvrir un nouveau terminal sur l’ordinateur, se connecter avec `ssh csablev2`, puis charger ROS et le projet sur le Pi :

```bash
source /opt/ros/jazzy/setup.bash
source ~/Quad_nav/ros2_ws/install/local_setup.bash
```

**IMU — terminal C.** Lancer la commande suivante, puis ouvrir les [courbes IMU](http://100.70.164.36:8082).

```bash
ros2 run quadruped_control reception_gyroscope
```

Le graphique du haut affiche l’accélération en m/s², gravité incluse. Celui du bas affiche la vitesse de rotation en rad/s. Les axes X, Y et Z du capteur sont rouge, vert et bleu. Les valeurs à droite du tracé sont les plus récentes ; la fenêtre couvre dix secondes. Sur un robot immobile, la norme de l’accélération est proche de 9,81 m/s² et les trois vitesses de rotation sont proches de zéro. Si un blanc apparaît, observer le message en haut de la page, puis comparer avec `ros2 topic hz /imu/data --window 100` dans une autre session ROS. La procédure complète figure dans [diagnostique.txt](diagnostique.txt).

**LiDAR — pilote et terminal D.** Dans D, exécuter `ros2 topic info -v /scan`. Si un pilote publie déjà, passer directement à la vérification de fréquence. Sinon, ouvrir une session SSH supplémentaire sur le Pi pour le pilote et charger ROS Jazzy. La commande rapportée pour Quadnav utilise le pilote SLAMTEC C1. Le port USB et l’installation restent à confirmer sur le robot.

```bash
source /opt/ros/jazzy/setup.bash
source ~/Quad_nav/ros2_ws/install/local_setup.bash
ros2 pkg prefix sllidar_ros2
```

Si le package est trouvé, lancer dans cette même session :

```bash
ros2 launch quadruped_control robot.launch.py use_serial:=false use_camera:=false use_web_video:=false use_lidar:=true use_imu_web:=false use_lidar_web:=false use_behaviors:=false
```

Si ROS ne trouve pas le package, charger le fichier `install/local_setup.bash` du workspace du pilote sur le Pi, puis réessayer. Laisser le pilote actif. Le débit de 460800 bauds correspond au [lancement officiel du C1](https://github.com/Slamtec/sllidar_ros2/blob/main/launch/sllidar_c1_launch.py). Vérifier que le périphérique choisi correspond bien au LiDAR ; le bridge Arduino utilise normalement `/dev/ttyUSB0`.

Dans D, vérifier le producteur, le repère et l’arrivée de nouveaux scans :

```bash
ros2 topic info -v /scan
ros2 topic echo /scan --once --field header.frame_id
ros2 topic hz /scan
```

Avec cette commande de lancement, le producteur attendu est `sllidar_node` et le repère est `laser_frame`. Attendre l’affichage d’une fréquence, puis quitter la mesure avec **Ctrl+C**. Une fois le flux présent, lancer :

```bash
ros2 run quadruped_control reception_lidar
```

Ouvrir la [vue LiDAR](http://100.70.164.36:8081). La croix rouge situe le capteur à l’origine. Chaque point représente un écho du dernier balayage, avec des axes en mètres et une vue initiale de −5 à +5 m. Déplacer une cible dans le plan de balayage pour vérifier que les points suivent. Si le pilote cesse d’émettre, la dernière image reste affichée.

Pour fermer un visualiseur, appuyer sur **Ctrl+C** dans son terminal C ou D. Fermer uniquement l’onglet du navigateur laisse le programme actif sur le Pi.

### Activer les comportements automatiques (facultatif)

Pour le premier essai, commencer en posture debout. Lancer les comportements **avant** de saisir `start` : ils suivent l’état de marche à partir des nouvelles commandes reçues sur `/command`. Le terminal A fournit l’IMU et la caméra ; le pilote C1 doit tourner pour l’arrêt sur obstacle. Les pages de visualisation peuvent rester fermées.

Dans une nouvelle session SSH sur le Pi (terminal E) :

```bash
source /opt/ros/jazzy/setup.bash
source ~/Quad_nav/ros2_ws/install/local_setup.bash
ros2 launch quadruped_behaviors behaviors.launch.py
```

Le lancement active les trois fonctions ci-dessous. Pour commencer avec le LiDAR seul, ajouter `use_imu:=false use_detection:=false` à la commande. L’option `use_lidar:=false` désactive l’arrêt sur obstacle.

| Fonction | Déclenchement et résultat attendu |
|---|---|
| Arrêt devant un obstacle | En marche, deux scans successifs avec un obstacle à moins de 1 m dans le secteur avant (±45° par défaut) déclenchent `stand`. Les distances inférieures à 0,15 m sont ignorées. La distance est mesurée depuis le capteur. Vérifier son orientation sur le robot. |
| Surveillance IMU | Publie les événements de chute, retour à la verticale, choc, déviation ou blocage sur `/robot/events`. Par défaut, ces événements sont informatifs. Les axes et seuils doivent être vérifiés sur le montage réel. |
| Détection d’objets | Dans B, saisir `detect` même si ce mot ne figure pas dans l’invite. Le détecteur analyse une image caméra avec SSD MobileNet v3 et OpenCV. Le bridge peut signaler qu’il refuse `detect` : cette commande est traitée sur le Pi. |

Pour observer les résultats, ouvrir une session SSH, charger les deux environnements comme dans E, puis lancer **une** des commandes suivantes (Ctrl+C pour quitter) :

```bash
ros2 topic echo /obstacle/distance
ros2 topic echo /robot/events
ros2 topic echo /camera/detections
```

Pour déclencher la vision depuis ROS, utiliser `ros2 service call /detect_objects std_srvs/srv/Trigger`. En marche, le détecteur demande `stand`, attend une seconde et cherche une image reçue après cette pause. Il peut relancer la marche, **même si l’image attendue n’arrive pas**, sauf si une commande d’arrêt a été reçue et traitée pendant l’attente. Examiner les objets, scores et rectangles dans le résultat JSON, ouvrir la [dernière image annotée](http://100.70.164.36:8080/stream_viewer?topic=/camera/detections/image) ou consulter les JPEG dans `~/detections/` sur le Pi.

### Terminer la session

Pour terminer en posture debout, saisir `stand` dans B, attendre que le robot soit stabilisé, puis saisir `quit`. Arrêter les comportements dans E avec **Ctrl+C**. Dans A, appuyer sur **Ctrl+C** pour arrêter la caméra et le serveur vidéo. Un Ctrl+C dans A seul ne transmet aucune commande moteur. Arrêter aussi les visualiseurs et le pilote C1 lancés séparément avec **Ctrl+C** dans leurs terminaux. Saisir ensuite `exit` dans chaque session SSH.

## Configuration de référence du Pi

Cet inventaire décrit les dépendances utilisées par le code et les chemins attendus sur le Pi existant. Les versions installées seront relevées sur la machine.

| Élément | Rôle et configuration attendue |
|---|---|
| Tailscale et serveur SSH | Accès au Pi depuis le poste opérateur. |
| ROS 2 Jazzy, Python 3, colcon et rosdep | Exécution ROS, construction et résolution des dépendances des packages. Le projet utilise notamment rclpy, launch, launch_ros, std_msgs, sensor_msgs et std_srvs. |
| quadruped_control et pyserial | Une seule passerelle utilise le port Arduino, configuré par défaut sur `/dev/ttyUSB0` à 115200 bauds. Les mesures du BNO055 arrivent sous forme de six valeurs et sont publiées sur `/imu/data`. |
| camera_ros, libcamera et web_video_server | Workspace caméra attendu dans `~/camera_ws`. Le YAML demande 640 × 480, mode capteur 1640:1232 et rotation de 180°. |
| sllidar_ros2 | Pilote C1, port rapporté `/dev/ttyUSB1`, 460800 bauds, repère `laser_frame`, topic `/scan`. Les numéros USB peuvent changer après rebranchement. |
| Matplotlib et Tornado | Serveurs de visualisation du LiDAR et de l’IMU. |
| quadruped_behaviors, OpenCV et NumPy | Réactions aux capteurs et détection sur CPU. Le modèle attend `frozen_inference_graph.pb` et `ssd_mobilenet_v3_large_coco_2020_01_14.pbtxt` dans `~/models/ssd_mobilenet_v3/`. |

**Après modification du code sur le Pi**, arrêter les nœuds concernés, puis construire uniquement les packages du projet et relancer les terminaux concernés :

```bash
source /opt/ros/jazzy/setup.bash
source ~/camera_ws/install/local_setup.bash
cd ~/Quad_nav/ros2_ws
colcon build --symlink-install --packages-select quadruped_control quadruped_behaviors
source install/local_setup.bash
ros2 pkg prefix quadruped_control
ros2 pkg prefix quadruped_behaviors
```

Les deux préfixes doivent pointer dans `~/Quad_nav/ros2_ws/install`. Les paramètres du Pi, des comportements et du banc sont dans [robot.yaml](ros2_ws/src/quadruped_control/config/robot.yaml). Pour isoler une panne, quitter d’abord le lancement actif dans A, puis relancer `ros2 launch quadruped_control robot.launch.py use_serial:=false use_camera:=true use_web_video:=false use_lidar:=false use_imu_web:=false use_lidar_web:=false use_behaviors:=false` pour la caméra seule, ou ajouter `use_serial:=true use_camera:=false use_web_video:=false use_lidar:=false use_imu_web:=false use_lidar_web:=false use_behaviors:=false` à la commande de lancement de base pour le bridge seul.

## Où intervenir dans le dépôt

| Emplacement | Contenu |
|---|---|
| [quadruped_control](ros2_ws/src/quadruped_control/) | Émetteur clavier, passerelle série, visualiseurs, lancement matériel et configuration. |
| [quadruped_behaviors](ros2_ws/src/quadruped_behaviors/) | Surveillance IMU, arrêt sur obstacle, détection et tests de logique. |
| [CSable-Electronics](CSable-Electronics/) | Firmware Arduino, outils série historiques et essais moteurs. L’Arduino vise une boucle de marche de 10 ms et envoie l’IMU toutes les 20 ms en fonctionnement normal. |
| [CSable-Control](CSable-Control/) | Environnement MATLAB distinct pour la cinématique, les trajectoires et le contrôle. Sur banc, le SDK Dynamixel et l’adaptateur U2D2 permettent de communiquer directement avec les moteurs. |
| [CSable-Mehcanical](CSable-Mehcanical/) et [CSable-Simulation](CSable-Simulation/) | Modèle mécanique et simulation. |

Le montage documenté utilise un shield Dynamixel, huit XM430-W350-R et quatre AX-12A, un bus moteur à 1 Mbit/s et une alimentation 12 V. Sur l’Arduino, la liaison avec le Pi passe par Serial2 (TX2 broche 16, RX2 broche 17). Le protocole série brut et les commandes ROS diffèrent sur un point important : un `QUIT` brut coupe le couple dans le firmware, alors que `quit` dans le terminal B est traduit en `stand` par le bridge.

**Cartographie.** La page LiDAR affiche le dernier scan. Un essai séparé avec `slam_toolbox` utilisait une transformation fixe entre `odom` et `base_link`. La cartographie en déplacement reste expérimentale et ne fait pas partie du lancement courant.

## Vérifications à faire lors de la prochaine connexion

1. **Identifier l’installation réellement utilisée.** Dans A, avant le lancement, relever `hostname`, `cat /etc/os-release`, `tailscale ip -4`, `git -C ~/Quad_nav rev-parse --short HEAD` et les préfixes avec `ros2 pkg prefix camera_ros`, `ros2 pkg prefix sllidar_ros2` et `ros2 pkg prefix quadruped_behaviors`. Comparer la révision du Pi à celle du dépôt. Relever les versions de ROS, du pilote et des bibliothèques caméra.
2. **Confirmer les périphériques.** Consulter `ls -l /dev/serial/by-id/` si disponible, associer chaque adaptateur à son port, puis relever le producteur et le repère du premier scan. Confirmer le firmware chargé et les axes physiques de l’IMU et du LiDAR.
3. **Vérifier le parcours utilisateur.** Tester l’accès depuis un nouveau compte autorisé, la réponse à `status`, les trois pages web, le chargement du modèle de vision et une détection à l’arrêt. Tester ensuite les comportements en marche et l’arrêt de la session.
4. **Mesurer sur le robot.** Suivre [diagnostique.txt](diagnostique.txt) pour examiner les trous IMU, la fréquence des commandes moteur et des capteurs, la latence des comportements et la charge du Pi. Les périodes programmées restent des cibles jusqu’à leur mesure.

Pour rejouer les tests logiciels depuis la racine du dépôt, sur un ordinateur avec Python 3 :

```bash
(cd ros2_ws/src/quadruped_control && python3 -m unittest discover -s test -p 'test_serial_bridge.py')
(cd ros2_ws/src/quadruped_behaviors && python3 -m unittest discover -s test -p 'test_*_logic.py')
```
