# Quad_nav · Diagnostics avancés

[Retour aux deux tests rapides](bench_capteurs/README.md)

## Que peut-on valider aujourd’hui ?

**Le test central avant le SLAM consiste à placer une cible devant le robot, à vérifier où le LiDAR la situe, puis à observer la décision prise par ROS.** Ces trois observations permettent de distinguer une erreur de mesure, une erreur de repère et une erreur de décision. Garder les servomoteurs hors tension pour cette première campagne.

| Question à trancher | Manipulation et signe de réussite | Ce que le résultat établit |
|---|---|---|
| Le logiciel réagit-il correctement à des entrées connues ? (§1) | Exécuter les tests du bridge, de la configuration et des comportements. Ils couvrent entre autres les trames série incomplètes, la perte de connexion, les alertes IMU et le filtrage des obstacles. | Les règles testées fonctionnent sur données simulées pour cette révision. |
| La caméra fournit-elle une image récente au poste opérateur ? (§2) | Déplacer une cible à gauche et à droite. Vérifier son mouvement dans le navigateur et la continuité des images sur ROS. | La capture, la publication ROS et l’affichage fonctionnent ensemble. Si la vidéo gèle, comparer le flux ROS pour localiser la coupure. |
| La reconnaissance utilise-t-elle la nouvelle image ? (§2) | Déplacer un objet connu entre deux demandes. La boîte doit suivre l’objet et le label doit correspondre. Couper la caméra et vérifier le refus de l’image périmée. | Le détecteur traite une image récente et gère la perte de sa source dans ces scénarios. |
| Le LiDAR situe-t-il un obstacle au bon endroit ? (§3) | Mesurer deux distances depuis le centre du C1, puis déplacer la cible sur le côté. Comparer les distances, le côté affiché et la cadence de /scan. | On vérifie l’échelle en mètres, l’orientation du scan par rapport au robot et la continuité du flux. |
| ROS demande-t-il un arrêt au bon moment ? (§3) | Après start simulé, présenter la cible devant à 0,60 m, puis refaire l’essai sur le côté. Observer stand sur /command uniquement dans le cas frontal. | Le LiDAR réel alimente la décision d’arrêt. La distance de freinage se mesure ensuite sur le robot en mouvement (§6). |
| Le Pi et le Mega communiquent-ils dans les deux sens ? (§4) | Envoyer status depuis le Pi et observer la réponse sollicitée dans le journal du bridge. | La commande atteint le firmware et sa réponse revient au Pi. |
| L’IMU mesure-t-elle correctement et d’où viennent les blancs du graphique ? (§4) | Avec une source IMU active, incliner le capteur, vérifier les axes et comparer chaque blanc à la cadence de /imu/data. | On contrôle le sens des mesures et on distingue une interruption déjà présente sur ROS d’un problème d’affichage. Avec le firmware de marche bloqué au démarrage moteur, différer cet essai réel. |
| Le système tient-il quand tout tourne ensemble ? (§5) | Faire fonctionner vidéo, C1 et détection pendant 10 min. Relever les interruptions, puis couper et relancer chaque source. | On mesure la tenue en charge et on identifie les composants qui exigent un redémarrage manuel. |

**Après réparation (§6)**, trois résultats supplémentaires seront nécessaires : les douze servos répondent avec les IDs attendus, le quadrupède exécute réellement les commandes de posture et de marche, et il s’immobilise à une distance mesurée devant un obstacle. Vérifier aussi qu’une détection d’objet interrompue par une commande d’arrêt ne relance pas la marche.

**État des preuves.** Les 21 tests logiciels ont réussi sur la copie locale indiquée en §1. Pour les essais physiques, remplir la feuille de résultats en fin de guide avec les observations de la session sur le Pi. Ces diagnostics caractérisent les capteurs et les comportements existants. La précision d’une carte et la dérive de localisation demanderont des essais propres au SLAM.

## Avant chaque session

Depuis l’ordinateur connecté à Tailscale, ouvrir une session par terminal avec `ssh csablev2@100.70.164.36`. Dans **chaque nouveau terminal sur le Pi**, charger l’environnement :

```bash
source /opt/ros/jazzy/setup.bash
source ~/camera_ws/install/local_setup.bash
source ~/Quad_nav/ros2_ws/install/local_setup.bash
cd ~/Quad_nav
```

Noter la date, le résultat de `git rev-parse HEAD` et de `git status --short`, le firmware chargé, les pièces connectées et les réglages modifiés. Vérifier `ros2 node list` avant chaque lancement pour éviter les doubles instances. Les commandes de mesure continues s’arrêtent avec Ctrl+C dans leur propre terminal. Les pages web s’ouvrent sur **l’ordinateur**.

## 1. Tests logiciels sans matériel

Depuis la racine du dépôt, sur le Mac ou le Pi :

```bash
(cd ros2_ws/src/quadruped_control && python3 -m unittest discover -s test -p 'test_serial_bridge.py' && python3 -m unittest discover -s test -p 'test_robot_config.py' -v)
(cd ros2_ws/src/quadruped_behaviors && python3 -m unittest discover -s test -p 'test_*_logic.py' -v)
```

Référence locale du 7 décembre 2026, révision `e28f142` : 9 tests du bridge et 12 tests de logique IMU/obstacle réussis. Relever les résultats de la version déployée. Ces tests exercent la logique avec des entrées simulées.

## 2. Caméra, vidéo et reconnaissance

**Terminal A** — démarrer la caméra et la vidéo, liaison Arduino désactivée :

```bash
ros2 launch quadruped_control robot.launch.py use_serial:=false use_camera:=true use_web_video:=true use_lidar:=false use_imu_web:=false use_lidar_web:=false use_behaviors:=false
```

**Terminal B** — inspecter les métadonnées et observer la cadence pendant 60 s :

```bash
ros2 topic echo /camera/camera_info --once --qos-reliability best_effort
ros2 topic hz /camera/image_raw
```

Ouvrir la [vidéo](http://100.70.164.36:8080/stream_viewer?topic=/camera/image_raw). Déplacer une cible à gauche puis à droite. Vérifier l’orientation, les dimensions attendues (640 × 480 avec le YAML du dépôt), la fluidité et le suivi de la cible. Noter fréquence et intervalle maximal.

**Terminal B**, après Ctrl+C sur la mesure :

```bash
ros2 launch quadruped_behaviors behaviors.launch.py use_imu:=false use_lidar:=false use_detection:=true
```

**Terminal C** — laisser tourner `ros2 topic echo /camera/detections`. **Terminal D** — demander une détection :

```bash
ros2 service call /detect_objects std_srvs/srv/Trigger
```

Placer une chaise ou une bouteille, la déplacer et répéter trois fois. Vérifier le label et la boîte dans C, la [vue annotée](http://100.70.164.36:8080/stream_viewer?topic=/camera/detections/image) et la création du JPEG dans `~/detections/`. Refaire sur scène vide et relever les faux positifs. Arrêter A, attendre plus de 2 s puis rappeler le service : vérifier le refus de l’image périmée ou absente. Relancer A et vérifier qu’une nouvelle image est analysée. Si le modèle manque, contrôler le journal et les fichiers dans `~/models/ssd_mobilenet_v3` suivant le README du package. Pour tester ce défaut volontairement, lancer le détecteur seul avec un `model_dir` vide après avoir arrêté B. Conserver les fichiers du modèle. Arrêter B avant l’essai obstacle isolé.

## 3. LiDAR C1 sur table et arrêt sur obstacle sans moteurs

**Terminal B** — identifier le port par débranchement/rebranchement du C1. Comparer les sorties avant et après :

```bash
lsusb
ls -l /dev/serial/by-id/
ros2 pkg prefix sllidar_ros2
ros2 topic info -v /scan
```

Si le dossier by-id manque, observer le branchement avec `sudo dmesg -w`. Si le package manque, charger le workspace du pilote. S’il existe déjà un producteur de scans, le conserver seul. Sinon lancer le pilote avec le port **identifié pour le C1** (USB1 est un exemple) :

```bash
ros2 launch quadruped_control robot.launch.py use_serial:=false use_camera:=false use_web_video:=false use_lidar:=true use_imu_web:=false use_lidar_web:=false use_behaviors:=false
```

**Terminal C** — vérifier un producteur, le repère et la cadence pendant 60 s :

```bash
ros2 topic info -v /scan
ros2 topic echo /scan --once --field header.frame_id --qos-reliability best_effort
ros2 topic hz /scan
```

Puis lancer `ros2 run quadruped_control reception_lidar` dans C et ouvrir la [vue LiDAR](http://100.70.164.36:8081). Dans un secteur dégagé, placer une cible plane devant le capteur à deux distances mesurées depuis son centre (par exemple 0,60 m et 1,20 m), puis sur le côté. Vérifier le sens avant/gauche/droite et relever distance réelle, distance affichée et écart. Fixer la tolérance requise pour le projet avant de prononcer la conformité.

**Essai obstacle avec le C1 réel.** Garder les servos hors tension et vérifier que `ros2 node list` ne contient aucun `/serial_bridge`. Arrêter toute autre passerelle vers un actionneur. Dans D lancer :

```bash
ros2 launch quadruped_behaviors behaviors.launch.py use_detection:=false use_imu:=false use_lidar:=true
```

Dans E laisser tourner `ros2 topic echo /command`. Dans F utiliser `ros2 topic echo /obstacle/distance --once` pour relever la distance avant, puis publier la demande logique de marche :

```bash
ros2 topic pub --once /command std_msgs/msg/String "{data: start}"
```

| Manipulation | Résultat attendu avec les réglages du dépôt |
|---|---|
| Secteur avant libre, envoyer start, puis présenter la cible à 1,20 m | E affiche start. Aucun stand causé par cette cible. |
| Avancer la cible à 0,60 m devant | Après deux scans valides consécutifs, un stand dans E et la distance dans le journal D. |
| Laisser la cible en place et republier start | Nouvelle séquence start puis stand. |
| Libérer l’avant, placer la cible à 90° et republier start | Aucun stand causé par la cible latérale. Secteur surveillé par défaut ±45°. |
| Arrêter le pilote | Les nouveaux scans cessent. Le dernier dessin peut rester affiché. Relever la réaction et vérifier la reprise après relance. |

Les tests unitaires complètent les cas difficiles à produire à la main (scan isolé et mesures invalides). Consigner séparément la réaction à une perte de flux et la détection d’un obstacle.

## 4. Liaison Arduino et IMU

Terminer les simulations de commandes et arrêter les comportements avant de relancer une passerelle physique. Garder les servos hors tension. Avec le **firmware de marche** sur le Mega, utiliser deux terminaux :

```bash
# Terminal A, après fermeture du launch précédent
ros2 launch quadruped_control robot.launch.py use_serial:=true use_camera:=false use_web_video:=false use_lidar:=false use_imu_web:=false use_lidar_web:=false use_behaviors:=false
```

```bash
# Terminal B
ros2 run quadruped_control command_emit
```

Saisir `status` dans B, vérifier dans A la réponse détaillée de l’Arduino (avec les positions brutes si le matériel est prêt). Un BOOT valide déjà le trajet Mega → Pi. Vérifier que la réponse suit la demande. Tester un mot inconnu, puis `quit` : le bridge doit se fermer et libérer le port. Le journal d’envoi seul ne prouve pas la réception. Si des `ERR,unknown_cmd` s’imbriquent, isoler un éventuel écho UART en déconnectant hors tension le TX de l’adaptateur vers RX2, tout en conservant le retour TX2 vers le Pi. Le sketch de diagnostic moteur imprime des scans et ignore les commandes ROS.

**IMU réelle.** Le firmware de marche sort de sa boucle avant l’émission IMU si les moteurs échouent à l’initialisation. Dans ce cas, marquer la mesure réelle « différée » ou utiliser un firmware d’essai IMU indépendant, identifié dans le compte rendu. Au démarrage, relever `OK,bno055_initialized` ou l’avertissement de câblage.

Avec une source active, lancer en terminaux distincts :

```bash
ros2 run quadruped_control reception_gyroscope
```

```bash
ros2 topic echo /imu/data --once
ros2 topic hz /imu/data --window 100
```

À plat, relever une norme proche de 9,81 m/s² et un gyro proche de zéro. Incliner puis maintenir : la gravité change d’axe et le gyro revient vers zéro. Vérifier les signes sur une rotation connue. Comparer la [courbe](http://100.70.164.36:8082) aux arrivées ROS. En cas de blanc, noter l’heure, l’intervalle maximal ROS et les requêtes navigateur /data. Si ROS reste régulier, examiner en priorité affichage et réseau. Si les deux décrochent, examiner le bridge et les trames Arduino. Enregistrer un incident avec `ros2 bag record -o imu_essai_01 /imu/data /command` (nom inédit).

**Comportements IMU.** Sans bridge physique, lancer `ros2 run quadruped_behaviors imu_monitor`, observer `ros2 topic echo /robot/events` et rejouer un bag de référence avec `ros2 bag play CHEMIN_DU_BAG --topics /imu/data /command`. Comparer les événements aux annotations du scénario : chute/rétablissement, choc, dérive gauche/droite et blocage. Sans bag annoté, conserver le résultat des tests unitaires et marquer le rejeu « à faire ». Évaluer les fausses alertes en marche après réparation.

## 5. Endurance, charge et redémarrage

Avec caméra et C1 actifs, refaire les mesures d’abord séparément, puis pendant **10 min ensemble** avec vidéo ouverte et plusieurs détections. Ce temps est une durée d’essai proposée. Noter fréquence, intervalles maximaux, erreurs, charge CPU, mémoire et température du Pi. Mesurer la première détection séparément des suivantes. Fermer puis rouvrir le navigateur, interrompre puis relancer caméra et pilote séparément. Arrêter les nœuds avec Ctrl+C, vérifier `ros2 node list`, puis refaire une détection et une mesure LiDAR. Consigner ce qui reprend spontanément et ce qui demande une relance.

Pour conserver les décisions et scans d’un essai (nom de dossier unique) :

```bash
ros2 bag record -o obstacle_essai_01 /scan /obstacle/distance /command /robot/events
```

Pour la mesure fine, distinguer période des messages, durée du calcul et latence jusqu’à l’effet. Sur Pi, chronométrer les callbacks avec une horloge monotone et séparer conversion d’image, inférence et écriture JPEG. Sur Mega, mesurer avec micros() les calculs, écritures moteur, lecture IMU et UART. Compter les fins de cycles hors échéance, notamment lors de status. Références nominales : commande 10 ms, émission IMU 20 ms, statut périodique 5 s. Pour les délais physiques, filmer le stimulus et l’effet avec une même référence temporelle.

## 6. Après réparation des moteurs

1. Robot soutenu, vérifier l’alimentation au moteur et le sélecteur du shield. Téléverser le sketch de diagnostic déjà préparé en position UPLOAD, remettre sur DYNAMIXEL, alimenter les servos puis faire RESET. Dans le bridge, conserver les lignes FOUND et le total. Attendu à 1 Mbaud : XM430 IDs 1 à 8 en protocole 2, AX-12A IDs 11 à 14 en protocole 1. En cas de zéro réponse, essayer un seul moteur relié directement, puis une interface connue fonctionnelle. Modifier les connexions hors tension.
2. Remettre le firmware de marche. Vérifier la mise debout au démarrage, puis status, start, stand et l’état physique. Terminer par stop, robot soutenu : vérifier la coupure du couple, puis le réarmement par RESET. Un ping ou un indicateur logiciel de couple ne valide pas le mouvement.
3. Vérifier l’arrêt réel devant une cible, mesurer la distance restante et le délai entre le deuxième scan valide et l’immobilisation. Refaire le scénario de cible latérale et de nouvelle demande de marche avec obstacle présent.
4. En marche, demander detect. Vérifier stand, stabilisation, utilisation d’une nouvelle image, résultat et reprise. Répéter avec stand ou stop pendant la pause : vérifier l’absence de reprise. Refaire avec obstacle présent lors de la reprise. Enregistrer les commandes et observer le mouvement réel.
5. Refaire l’essai d’endurance avec tous les capteurs, la marche, les trois pages web, des requêtes status et des détections. Compter fausses alertes, interruptions et échéances manquées.

## Feuille de résultats

Dupliquer une ligne par scénario. Conserver le journal, le bag ou la capture avec la révision testée. Employer **réussi**, **échoué** ou **différé**. Une cible encore indéfinie donne une mesure de référence, en attente d’un critère d’acceptation.

| Date / version | Scénario et matériel | Critère | Mesure (durée, n, médiane/p95/max ou écart) | Verdict | Preuve / action |
|---|---|---|---|---|---|
| | | | | | |

Avant le SLAM, revoir ensemble les preuves de cadence et de fraîcheur de /scan, les distances et l’orientation du repère, la tenue en charge et la reprise après coupure. La validation de la base mobile restera ouverte jusqu’aux essais physiques de la section 6.
