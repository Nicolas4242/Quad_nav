# Quad_nav · Essais avancés

[Retour au test rapide](README.md)

**But actuel** — Mesurer ce que le Raspberry Pi reçoit de l’IMU, du LiDAR C1 et de la caméra, puis identifier ce qui change quand les autres capteurs, le web et les traitements disponibles tournent ensemble. Aucune fréquence cible n’est nécessaire.

**Périmètre** — Version avec robot.yaml commun, après reconstruction des deux packages ROS. La configuration la plus chargée aujourd’hui reste provisoire. Le GPS et la localisation SLAM ne sont pas intégrés. Les résultats actuels serviront de référence pour quantifier leur coût à leur arrivée. Ils ne valident ni la navigation autonome ni la précision de localisation.

**Première séance** — Suivre les sections 1 à 5 puis 8. Les sections 6 et 7 approfondissent les limites et les causes. La section 9 prépare la suite du projet.

| Quand | Essais | Durée programmée hors manipulations et lancement |
|---|---|---:|
| § 1 à 3 | Installation et vérification caméra | 20 s de test |
| § 4 | 3 capteurs seuls, 3 paires, 1 ensemble | 8 min 10 s |
| § 5 | 5 configurations web, 2 témoins, 2 charges applicatives | 10 min 30 s |
| § 6 | 3 balayages caméra de 5 fréquences | 10 min, plus changements de paramètres |
| § 7 | Diagnostic physique et endurance | 90 s par trace et 15 min de mesure longue |
| § 8 | Analyse et vérification des critères | Sur les fichiers déjà enregistrés |

Les durées des sections 4 et 5 incluent 10 s de stabilisation puis 60 s de mesure par cas. Avec trois répétitions, multiplier par trois. La préparation des capteurs, les changements de page et les éventuels essais de firmware prennent du temps supplémentaire.

## Configuration commune et commandes par scénario

Depuis le dépôt à jour sur le Pi, construire les deux packages une fois avec
`cd ~/Quad_nav/ros2_ws && colcon build --symlink-install --packages-up-to quadruped_behaviors`.
Après chargement du workspace, les sondes utilisent le même fichier que les lanceurs.
Dans les exemples, remplacer `~/bench_capteurs` par `~/Quad_nav/bench_capteurs` si le banc est déjà dans le dépôt.

**Méthode recommandée.** Depuis le dossier du banc, exécuter les commandes suivantes pour préparer une série.

```bash
python3 mesure.py camera lidar imu ensemble serveurs clients --plan
```

Cette option affiche les commandes exactes et les URL adaptées au YAML sans démarrer les pilotes.
Choisir une seule méthode : soit la commande groupée affichée pour chaque cas dans un terminal
distinct, soit les lancements individuels du § 3. Arrêter le lancement précédent avant de le remplacer.
Les cas web qui partagent les mêmes nœuds demandent seulement de changer les pages.
Les options du plan fixent les pilotes et serveurs du cas, sans modifier le YAML.
Les choix individuels de comportements suivent le fichier. Le clavier reste manuel.
Les essais IMU nécessitent un robot stabilisé. Lire les précautions du § 3.

`bench` fixe les durées, répétitions, trace, interface réseau, seuil de trou et paliers du balayage.
Les options explicites restent prioritaires, y compris `--no-trace`. Pour un autre fichier,
exporter `QUAD_NAV_CONFIG` dans chaque terminal avec le même chemin absolu.
Les scripts de mesure et de balayage acceptent aussi `--config /chemin/robot.yaml`.
Un instantané du YAML et son empreinte sont joints à chaque mesure. Ils documentent la configuration
demandée. Les éventuels paramètres changés en cours de fonctionnement doivent être notés séparément.
Les groupes de synthèse distinguent les empreintes. L’analyse sur Mac reste indépendante de ROS.
Les noms et durées ci-dessous correspondent aux valeurs livrées.

## 1. Comprendre qui fait quoi

| Étape | À faire à la main | Ce que le banc automatise |
|---|---|---|
| Préparer | Brancher, identifier les ports, charger ROS, démarrer les pilotes | Aucun démarrage matériel |
| Changer de scénario | Démarrer ou arrêter les nœuds, ouvrir ou fermer les pages, valider l’invite | Choisir les flux à observer, attendre la stabilisation, mesurer, sauvegarder |
| Répéter | Garder les conditions identiques, reproduire les actions physiques | Enchaîner les répétitions d’un même cas avec `--repeat` |
| Changer la cadence | Préparer la caméra, ou modifier le firmware IMU séparément | `balayage.py` seul change la consigne caméra si le pilote le permet |
| Observer une action | Présenter une cible, demander une détection ou noter un événement | `--trace` aligne les signaux et événements ROS reçus |
| Analyser | Lancer `bilan.py`, vérifier les essais et interpréter | Calculer les indicateurs, comparer, générer les CSV et graphiques |

**Règle essentielle.** `python3 mesure.py camera` observe la caméra. Cette commande laisse les autres pilotes dans leur état actuel. Si le LiDAR tourne déjà, il faut l’arrêter soi-même pour tester la caméra seule.

- **Plusieurs scénarios sur la ligne de commande** — Le script attend Entrée avant chacun, y compris le premier. Préparer la ligne correspondante du tableau, puis valider.
- **Un seul scénario** — La stabilisation commence sans confirmation. Préparer la configuration avant de lancer la commande.
- **Plusieurs répétitions** — Aucune pause entre les répétitions d’un même scénario. Le script annonce chaque nouvelle stabilisation.
- **Interruption** — Ctrl+C dans le terminal du banc interrompt la campagne. Les essais complets restent disponibles. Les dossiers sans fichier `complete` sont ignorés par le bilan. Relancer uniquement les cas manquants.

## 2. Installer et vérifier une fois

### Sur le Mac

Décompresser l’archive. Ouvrir un terminal dans le dossier contenant `bench_capteurs`. Adapter l’alias SSH `csablev2` si l’équipe en utilise un autre. Le transfert met à jour les fichiers de même nom sur le Pi. Conserver à part toute modification locale du banc.

```bash
scp -r bench_capteurs csablev2:~/
ssh csablev2
```

**Essai facultatif sans robot.** Depuis le dossier `bench_capteurs` sur le Mac avec Python 3 et Matplotlib, exécuter ces commandes. Utiliser un dossier de simulation neuf à chaque génération.

```bash
python3 -m unittest -v
python3 -c "from test_banc import demo; demo('simulation')"
python3 bilan.py simulation --out rapport_simule
```

Vérifier que le rapport simulé montre un trou caméra et une interruption IMU malgré une moyenne de 50 Hz dans le cas clients. Ces valeurs sont fictives.

### Sur le Pi, dans chaque terminal Bash

Garder un terminal **M** pour le banc. Ouvrir au besoin d’autres sessions avec `ssh csablev2` depuis le Mac. Dans chacune, charger le même environnement.

```bash
source /opt/ros/jazzy/setup.bash
source ~/camera_ws/install/local_setup.bash
source ~/Quad_nav/ros2_ws/install/local_setup.bash
cd ~/bench_capteurs
```

Dans **M**, effectuer les contrôles suivants.

```bash
git -C ~/Quad_nav rev-parse --short HEAD
python3 -c "import rclpy, sensor_msgs, std_msgs"
for p in quadruped_control camera_ros sllidar_ros2 web_video_server quadruped_behaviors; do ros2 pkg prefix "$p"; done
ros2 node list
ls -l /dev/serial/by-id/
ip -br link
hostname -I
```

- Si le C1 est introuvable, charger le `install/local_setup.bash` du workspace de son pilote. Si les comportements ou le modèle manquent, reporter les essais concernés et poursuivre les mesures de base.
- Vérifier les ports par identification du périphérique. Le dépôt utilise normalement `/dev/ttyUSB0` pour l’Arduino et cite `/dev/ttyUSB1` pour le C1. Ils peuvent changer. Vérifier le fichier actif avec `cat "$(ros2 pkg prefix --share quadruped_control)/config/robot.yaml"`.
- Noter la version du firmware, le mode caméra, l’éclairage, la posture, le réseau et les changements de code. Conserver ces conditions entre comparaisons. Fermer les autres outils de mesure, dont `ros2 topic hz` et les enregistrements vidéo ROS.
- Dans **M**, choisir un dossier neuf pour la séance. Si la session SSH est rouverte, redéfinir la même variable pour reprendre.

```bash
RUN=mesures/reference_01
echo "$RUN"
```

## 3. Préparer les terminaux et vérifier un premier flux

**Matériel.** Commencer par la caméra et le C1, bridge arrêté et servos hors tension. Le firmware normal peut redresser le robot au démarrage. Pour les essais avec IMU, utiliser le banc stabilisé et la procédure habituelle de mise en service supervisée. Garder le robot immobile. En mode STOPPED ou si l’initialisation des moteurs échoue, le firmware peut ne transmettre aucune IMU. L’essai « IMU seule » isole donc son flux sur le Pi, avec la boucle Arduino normale.

**Manuel.** Chaque ligne du tableau correspond à un terminal séparé. Lancer uniquement les éléments demandés à l’étape en cours. Conserver ceux qui restent nécessaires. Pour enlever un élément, utiliser Ctrl+C dans son terminal. Éviter un lancement global de `robot.launch.py` en parallèle, qui dupliquerait les producteurs.

| Terminal | Rôle | Commande sur le Pi |
|---|---|---|
| C | Caméra seule | `ros2 launch quadruped_control robot.launch.py use_serial:=false use_camera:=true use_web_video:=false use_lidar:=false use_imu_web:=false use_lidar_web:=false use_behaviors:=false` |
| L | LiDAR seul, adapter le port vérifié | `ros2 launch quadruped_control robot.launch.py use_serial:=false use_camera:=false use_web_video:=false use_lidar:=true use_imu_web:=false use_lidar_web:=false use_behaviors:=false` |
| I | Bridge Arduino et IMU | `ros2 launch quadruped_control robot.launch.py use_serial:=true use_camera:=false use_web_video:=false use_lidar:=false use_imu_web:=false use_lidar_web:=false use_behaviors:=false` |
| V | Serveur vidéo | `ros2 launch quadruped_control robot.launch.py use_serial:=false use_camera:=false use_web_video:=true use_lidar:=false use_imu_web:=false use_lidar_web:=false use_behaviors:=false` |
| G | Visualiseur IMU | `ros2 run quadruped_control reception_gyroscope` |
| R | Visualiseur LiDAR | `ros2 run quadruped_control reception_lidar` |
| B | Comportements disponibles | `ros2 launch quadruped_behaviors behaviors.launch.py` |
| M | Mesures | Commandes des sections suivantes |
| D | Diagnostic ou demande de détection | Commandes ponctuelles indiquées ci-dessous |

**Premier essai.** Démarrer C uniquement. Dans M, vérifier un producteur sur `/camera/image_raw`, puis lancer une mesure courte hors campagne.

```bash
ros2 topic info /camera/image_raw
python3 mesure.py camera --warmup 5 --seconds 15 --out verification
```

**Automatique.** Le banc affiche le nombre de messages, la fréquence et le nombre de producteurs au début et à la fin. Attendre une fréquence positive et `[1, 1]`. La première série peut commencer si ces contrôles sont bons. Les essais courts restent dans `verification`.

**En cas de doute**, consulter dans D les topics actifs avec `ros2 topic list`, puis `ros2 topic info -v /scan`, `ros2 topic info -v /imu/data` ou l’équivalent caméra. Un producteur sans message peut indiquer un souci de capteur, de démarrage ou de compatibilité QoS. Deux producteurs rendent la fréquence ambiguë. Corriger la cause et refaire le cas sous un profil distinct si l’essai précédent a été sauvegardé.

## 4. Campagne A · Isoler les trois capteurs

Dans M, lancer une fois la commande suivante. Pendant toute cette phase, garder V, G, R et B arrêtés et toutes les pages fermées.

```bash
python3 mesure.py camera lidar lidar_camera imu imu_lidar imu_camera ensemble --out "$RUN"
```

**Manuel à chaque invite.** Suivre le tableau dans l’ordre. Le démarrage de l’IMU est regroupé pour limiter les manipulations de l’Arduino.

| Invite | Terminaux à laisser actifs | Action avant Entrée |
|---|---|---|
| `camera` | C | Garder la caméra du test court |
| `lidar` | L | Arrêter C, lancer L |
| `lidar_camera` | L C | Relancer C |
| `imu` | I | Arrêter L et C, préparer le robot puis lancer I |
| `imu_lidar` | I L | Ajouter L |
| `imu_camera` | I C | Arrêter L, ajouter C |
| `ensemble` | I L C | Ajouter L et garder les trois pour la suite |

**Automatique.** La fenêtre de mesure est commune aux sondes actives. Les horodatages sont gardés en mémoire pendant l’essai. CPU, température si disponible et compteurs réseau sont relevés chaque seconde. Le banc écrit ensuite les fichiers.

**À vérifier.** Pour chaque capteur, comparer seul → paire → ensemble. Si l’IMU ralentit avec la caméra mais reste stable avec le LiDAR, refaire ces deux paires dans l’ordre inverse. Cela identifie une interaction à étudier, sans établir sa cause.

## 5. Campagne B · Web, coût du banc et charge disponible

### 5.1 Serveurs et navigateur

Garder I L C actifs. Lancer V G R. Laisser B arrêté. Sur le Mac, préparer ces adresses en remplaçant IP_DU_PI par l’adresse accessible.

| Page | URL |
|---|---|
| IMU | `http://IP_DU_PI:8082` |
| LiDAR | `http://IP_DU_PI:8081` |
| Vidéo | `http://IP_DU_PI:8080/stream_viewer?topic=/camera/image_raw` |

Dans M, lancer la série.

```bash
python3 mesure.py serveurs imu_web lidar_web video clients temoin sans_image --out "$RUN"
```

| Invite | Manuel sur le Mac | Automatique sur le Pi |
|---|---|---|
| `serveurs` | Fermer toutes les pages | Observer les trois flux |
| `imu_web` | Ouvrir seulement l’IMU | Observer les trois flux |
| `lidar_web` | Fermer l’IMU et ouvrir seulement le LiDAR | Observer les trois flux |
| `video` | Fermer le LiDAR et ouvrir seulement la vidéo | Observer les trois flux |
| `clients` | Garder la vidéo et ajouter les deux autres pages visibles | Observer les trois flux |
| `temoin` | Ne rien changer | Mesurer uniquement le système |
| `sans_image` | Ne rien changer, garder la vidéo ouverte | Observer IMU et LiDAR, sans abonnement caméra du banc |

**Interprétation.** Comparer ensemble → serveurs pour le coût des serveurs, puis serveurs → chaque page pour celui des clients. Comparer clients et temoin pour estimer le coût CPU du banc. Comparer clients et sans_image pour voir si la sonde caméra perturbe les deux autres flux. Le témoin sans abonnement ne peut fournir aucune fréquence. Une page IMU ou LiDAR rafraîchie toutes les 100 ms ne donne pas la cadence du capteur.

### 5.2 Traitements actuels

Garder I L C V G R et les trois pages. Démarrer B. Dans D, vérifier `ros2 service list` et le chargement du modèle dans le journal de B. Rester à l’arrêt pour toute cette section. Le détecteur en marche peut publier des commandes de pause et de reprise.

```bash
python3 mesure.py charge detection --out "$RUN"
```

| Invite | Intervention manuelle | Question |
|---|---|---|
| `charge` | Ne demander aucune détection | Quel est le coût des nœuds chargés au repos par rapport à clients ? |
| `detection` | Présenter la même scène et demander des détections dans D | Quel est le coût supplémentaire de l’inférence et du traitement associé ? |

Pour `detection`, lancer un chronomètre quand M annonce la stabilisation. La mesure commence 10 s plus tard. Effectuer cinq appels, à 5, 15, 25, 35 et 45 s **de mesure**, soit 15, 25, 35, 45 et 55 s sur ce chronomètre. Attendre la réponse précédente et noter tout retard ou échec. À chaque fois, exécuter dans D :

```bash
ros2 service call /detect_objects std_srvs/srv/Trigger '{}'
```

La commande est manuelle. Le banc ne déclenche pas l’inférence. Contrôler que la réponse indique un succès. Le temps affiché par le détecteur ne couvre que l’inférence. La conversion, le dessin et l’écriture JPEG peuvent aussi affecter le Pi. Si le modèle manque, marquer `detection` comme non réalisé. Pour isoler les traitements IMU et LiDAR, remplacer B par `ros2 launch quadruped_behaviors behaviors.launch.py use_detection:=false` puis lancer `python3 mesure.py charge --profil sans_modele --out "$RUN"`.

**Fin de la campagne de base.** Passer directement à la section 8 pour une première lecture. Arrêter B avant les balayages.

## 6. Campagne C · Chercher les limites de cadence

### 6.1 Caméra, balayage semi-automatique

**Manuel.** Préparer le premier cas avec C seul. Vérifier la disponibilité du réglage et noter les deux valeurs initiales. Le [pilote camera_ros](https://github.com/christianrauch/camera_ros#dynamic-frame-configuration-controls) expose ce contrôle selon le matériel.

```bash
ros2 param get /camera FrameDurationLimits
```

Si le réglage est absent ou si la lecture ne renvoie pas deux entiers, conserver les essais passifs. Sinon exécuter **une ligne à la fois** après avoir préparé chaque configuration. Le balayage ne demande aucune confirmation entre les paliers.

| Avant lancement | Commande dans M |
|---|---|
| C seul | `python3 balayage.py camera --hz 10 15 20 25 30 --seconds 30 --out "$RUN"` |
| I L C seuls | `python3 balayage.py ensemble --hz 10 15 20 25 30 --seconds 30 --out "$RUN"` |
| I L C V G R et trois pages visibles | `python3 balayage.py clients --hz 30 25 20 15 10 --seconds 30 --out "$RUN"` |

**Automatique.** Le script convertit chaque cadence en durée par image, applique et relit le paramètre, attend la stabilisation, mesure, puis tente de restaurer les valeurs initiales à la fin de chaque série. Une consigne relue ne garantit pas la cadence réelle.

**Manuel après chaque série.** Refaire la commande de lecture et comparer aux valeurs initiales. Après interruption brutale ou échec de restauration, relancer C avec sa configuration d’origine et vérifier avant de poursuivre. Garder la même résolution, le même éclairage et le même mode caméra.

**Chercher le point de saturation.** Si 25 et 30 Hz demandés donnent presque le même débit, ou si les silences des autres flux augmentent, explorer les paliers voisins. Exemple, avec la configuration clients déjà en place :

```bash
python3 balayage.py clients --hz 24 26 28 --seconds 120 --repeat 3 --out "$RUN"
```

### 6.2 IMU, variation manuelle facultative

Le firmware standard fixe `IMU_PERIOD_MS` dans `arduino_uart2_quad_standard_gait.ino`. La valeur du dépôt est 20 ms, soit 50 émissions demandées par seconde. Cette période ne donne ni la fréquence de conversion interne du BNO055 ni une garantie de débit ROS.

| Période à programmer | Cadence à déclarer |
|---:|---:|
| 50 ms | 20 Hz |
| 40 ms | 25 Hz |
| 25 ms | 40 Hz |
| 20 ms | 50 Hz |

1. **Manuel** — Conserver le firmware original. Sur une copie et avec la procédure de l’équipe, modifier uniquement la période, recompiler et téléverser sur le banc supervisé. Vérifier la remise en service et la posture. Si le firmware ne doit pas changer, consigner la seule période actuelle.
2. **Manuel** — Pour 25 ms, lancer la commande ci-dessous. Aux invites, préparer successivement I seul, I L C, puis I L C V G R avec les trois pages. B reste arrêté.
3. **Automatique** — Mesurer trois fois chaque cas. Remplacer 40 par la valeur correspondant à chaque version chargée.
4. **Manuel** — Restaurer la version initiale et vérifier sa période. Avant toute augmentation au-delà de 50 Hz, prévoir une mesure indépendante de la boucle moteur, qui partage le temps Arduino avec l’IMU.

```bash
python3 mesure.py imu ensemble clients --imu-hz 40 --repeat 3 --out "$RUN"
```

### 6.3 LiDAR, cadence publiée

Utiliser les essais `lidar`, `ensemble` et `clients`. Le [pilote consulté](https://github.com/Slamtec/sllidar_ros2/blob/main/src/sllidar_node.cpp) utilise `scan_frequency` dans le calcul des points par tour. Cela ne suffit pas pour garantir un réglage physique de la rotation. Ne pas modifier le débit série pour simuler un changement de fréquence. Si une future version du pilote offre plusieurs modes confirmés, refaire ces trois essais avec un profil distinct par mode.

| Option | Effet réel |
|---|---|
| `mesure.py --imu-hz`, `--camera-hz`, `--lidar-hz` | Déclarer ce qui est déjà programmé pour le rapport |
| `balayage.py … --hz` | Demander plusieurs cadences **à la caméra** |
| `bilan.py … --imu`, `--camera`, `--lidar` | Évaluer les exigences **après** acquisition |

## 7. Campagne D · Comprendre un incident et confirmer la tenue

### 7.1 Observer les signaux physiques

Préparer I L C V G R B, les trois pages et le robot immobile. Dans M, ouvrir un terminal interactif et lancer :

```bash
python3 mesure.py charge --trace --seconds 90 --profil cible --out "$RUN"
```

**Manuel.** Au message « Mesure active », démarrer un chronomètre. Laisser 15 s stables. Présenter une cible à distance connue dans le plan du LiDAR, puis la retirer 20 s plus tard. Répéter une fois. À chaque changement, saisir par exemple `cible 0,8 m` puis Entrée dans M. Une ligne vide crée aussi un repère. Les notes ne commandent pas le robot. Leur date inclut la réaction humaine et le délai SSH.

**Automatique.** Le graphique place sur le même axe de temps les arrivées ROS, les six axes de l’IMU si observée, la distance avant publiée par `obstacle_stop` et les événements reçus sur `/command`, `/robot/events` et `/camera/detections`. Les notes et événements restent dans `notes.csv` et `evenements.csv`, même si les annotations très proches sont espacées sur le graphique. Sans producteur, le signal correspondant manque. Aucune vidéo ni aucun scan complet n’est sauvegardé.

**Vérifier.** La distance diminue-t-elle à la présentation de la cible ? Les intervalles changent-ils au même moment ? Refaire l’essai sans cible puis sans `--trace`. Une commande ROS indique une demande. Pour dater le mouvement réel, comparer à une observation indépendante, par exemple une vidéo externe avec un repère commun. Une coïncidence sur une courbe ne démontre pas une cause.

Une trace simulée est disponible dans la distribution autonome du banc.

### 7.2 Répéter et faire durer

- **Répétabilité.** Refaire les configurations qui semblent limitantes en inversant l’ordre. Utiliser des durées identiques pour comparer au cas seul. Exemple, avec les configurations de la campagne B à préparer à chaque invite :
  ```bash
  python3 mesure.py clients serveurs ensemble --repeat 3 --seconds 120 --out "$RUN"
  ```
- **Endurance.** Rétablir I L C V G R B et les trois pages, sans requête de détection. Garder la configuration stable sous surveillance. Le banc relève automatiquement les températures disponibles et les interruptions.
  ```bash
  python3 mesure.py charge --seconds 900 --profil endurance --out "$RUN"
  ```
- **Comparaison avant/après.** Les correctifs de l’annexe sont facultatifs. Refaire le même cas avec un autre `--profil`. Pour comparer au fonctionnement seul dans ce profil, refaire aussi l’essai seul.
- **Fin de séance.** Attendre le chemin du dernier dossier enregistré. Fermer les pages, arrêter B et les visualiseurs, puis les pilotes lancés pour les essais. Suivre la procédure de mise hors service du robot. Arrêter le banc ou le bridge ne coupe pas le couple moteur.

## 8. Générer et lire le rapport

### 8.1 Choisir où effectuer l’analyse

**Sur le Pi**, depuis M avec Python et Matplotlib, remplacer `wlan0` par l’interface physique utilisée si nécessaire.

```bash
echo "$RUN"
python3 bilan.py "$RUN" --out rapport_reference_01
```

**Ou sur le Mac**, depuis le dossier local `bench_capteurs`, copier la séance dans un dossier de destination neuf. Adapter le nom si la variable RUN a été modifiée. Si Matplotlib manque, utiliser un environnement Python local qui le contient ou y installer `python3 -m pip install matplotlib`.

```bash
scp -r csablev2:~/bench_capteurs/mesures/reference_01 ./reference_01
python3 bilan.py reference_01 --out rapport_reference_01
```

Le répertoire donné à `bilan.py` doit contenir directement les dossiers horodatés. Si le rapport indique « Aucun essai complet », vérifier le niveau de dossier et les fichiers `complete`.

### 8.2 Ordre de lecture

| Fichier | Question à se poser |
|---|---|
| `synthese.csv` | Ai-je autant d’essais valides que d’essais lancés ? Quelle est la médiane des débits et la pire interruption ? |
| `comparaison.png` | Quel scénario modifie le plus le débit de chaque capteur ? Un point représente un essai. |
| `capteurs.csv` | Quel essai précis explique l’écart ? Vérifier son état, les producteurs et la gigue. |
| PNG horodaté | Quand le problème apparaît-il ? Examiner simultanément les intervalles, l’activité système et les traces éventuelles. |
| `systeme.csv` | Que coûtent la sonde, les serveurs et les pages ? Le témoin figure ici. |
| `balayage.png` | Si une consigne caméra est déclarée, quel effet a-t-elle sur les trois flux ? Les points donnent la médiane, les traits l’étendue des essais exploitables. |

**Fréquence et régularité.** Le débit est le nombre de messages reçus divisé par la durée entière. La pire seconde est le minimum sur les secondes successives alignées au départ. Le p99 des intervalles indique la durée sous laquelle se trouvent 99 % des intervalles observés. La gigue p95 mesure l’écart absolu à la période médiane. Le silence maximal inclut les bords de la fenêtre. Un flux régulier mais lent peut avoir une excellente gigue.

**Comparaison.** `ecart_solo_pct` compare les débits médians à la référence seule du même profil, des mêmes consignes déclarées et de la même durée. −12 signifie une baisse de 12 %. Une case vide indique une référence manquante ou non exploitable. Les traces ont leur propre profil. Les notes seules ne séparent pas les groupes.

**Pertes et horloges.** `trous_internes` repère les intervalles supérieurs à 1,5 fois la médiane. Ce seuil est exploratoire. Les horodatages du bridge IMU sont créés sur le Pi après la liaison série. Des arrivées irrégulières malgré des en-têtes réguliers suggèrent une attente après horodatage. Sans identifiant source, ni un trou ni un déficit de volume ne prouve une perte physique. Le débit réseau inclut les autres usages de l’interface, dont SSH.

### 8.3 Revenir sur les mesures lorsque les exigences seront connues

Exemple fictif avec un débit moyen minimal en Hz et un silence maximal en ms pour chaque capteur. Dans M, reprendre le même RUN. Sur Mac, remplacer `"$RUN"` par `reference_01`.

```bash
python3 bilan.py "$RUN" --imu 45 60 --lidar 8 200 --camera 14 150 --out hypothese_01
```

Le bilan « tenu » concerne uniquement les deux critères et les essais du groupe. Vérifier les trois capteurs ensemble, les répétitions et le test long. Si deux réglages donnent des résultats plus proches que la dispersion entre répétitions, conserver une conclusion incertaine. Rapporter la meilleure cadence observée et les conditions testées. Un maximum sur une seconde ne constitue pas une garantie.

**Compte rendu à remplir pour chaque campagne**

| Version Pi et firmware | Configuration et durée | Débit médian | Pire silence | Écart au solo | Observation ou incident | Décision |
|---|---|---:|---:|---:|---|---|
| … | … | … Hz | … ms | … % | … | Retenir, refaire ou approfondir |

## 9. Quand le GPS et la localisation SLAM seront intégrés

**Rien à exécuter dans cette section aujourd’hui.** Conserver la campagne actuelle et ses paramètres. L’arrivée d’un nouveau traitement changera la charge du Pi et imposera une nouvelle acquisition. Les anciens fichiers resteront utiles pour mesurer la différence.

| Évolution | À ajouter au banc après vérification des interfaces réelles | Essais à prévoir |
|---|---|---|
| GPS | Topic, type de message, horloge du récepteur, état de validité et incertitude disponible | GPS seul, GPS avec les trois capteurs, acquisition initiale, interruptions et reprise. Séparer messages reçus et positions valides. |
| Localisation SLAM | Sortie de pose, repères, horodatage, rythme des mises à jour et état du suivi | Même parcours avec et sans traitement SLAM. Mesurer l’âge des poses et le coût CPU. Sur un trajet repéré, vérifier la dérive, le retour au point initial et la reprise après perte de suivi. |
| Fusion ou navigation complète | Position effectivement utilisée par la commande, synchronisation entre sources, indicateurs de qualité disponibles | Comparer capteurs seuls, GPS ajouté, SLAM ajouté, puis combinaison si l’architecture le prévoit. Refaire les essais web et d’endurance. |

Une position publiée fréquemment peut être fausse, répétée ou ancienne. Prévoir des points de référence indépendants pour évaluer la précision. Distinguer une nouvelle pose d’une transformation republiée. Définir les objectifs à partir de la vitesse, de la distance parcourue entre mises à jour et de l’erreur de localisation admissible.

**Adaptations logicielles à prévoir.** Dans `mesure.py`, ajouter les nouveaux types, abonnements et scénarios. Dans `bilan.py`, étendre les listes de capteurs, les graphiques et les métriques propres à la localisation. Ajouter les tests correspondants dans `test_banc.py`. Le banc actuel est limité aux trois flux existants. Ne pas ajouter de paramètres GPS ou SLAM fictifs aux commandes actuelles.

## Annexe · Réglages utiles pour comparer deux essais

Dans `object_detector`, choisir `image_depth: 1` pour limiter les images en attente,
`save_dir: ""` pour omettre les JPEG ou `resume_after_detection: false` pour éviter la reprise automatique.
Modifier un seul paramètre à la fois, relancer les nœuds et comparer les profils. Les anciens correctifs
séparés de la version précédente ne font pas partie de cette procédure.

## Annexe · Exemples de calcul pour les besoins futurs

Commencer sans seuil. Pour chaque fonction, définir l’événement le plus court ou le déplacement maximal acceptable, puis réserver une partie du délai au traitement et à la réaction du robot. Les exemples ci-dessous sont des hypothèses à discuter. Une fréquence nominale ne garantit aucun intervalle maximal.

| Fonction | Besoin à déterminer | Premier calcul et essai de validation |
|---|---|---|
| IMU · inclinaison, chute et blocage | Combien de mesures pendant une inclinaison persistante ? | Le code demande 0,5 s d’inclinaison après filtrage, et examine 3 s pour le blocage. Viser 10 points en 0,5 s donne 20 Hz réguliers. Mesurer aussi le retard du filtre et de l’événement. Dans la version de référence, un intervalle supérieur à 0,5 s réinitialise la gravité et la fenêtre de blocage. |
| IMU · chocs, dérive et future fusion | Durée minimale d’un choc et vitesse de rotation maximale | Trois points sur 60 ms demandent environ 50 Hz réguliers. Un choc de 10 ms peut passer entièrement entre deux trames à 50 Hz. Pour limiter la rotation entre mesures à 2° à 90°/s, viser au moins 45 Hz. Vérifier biais, saturation, axes et synchronisation avant fusion. |
| LiDAR · arrêt sur obstacle | Distance disponible avant la limite à respecter | Le code demande deux scans consécutifs sous 1 m dans le secteur avant. Voir le calcul ci-dessous. Tester les distances et angles connus, puis le délai jusqu’à la décision. |
| LiDAR · futur SLAM | Translation et rotation admissibles entre scans | Avec 0,3 m/s, 45°/s, 3 cm et 5° admis, il faut au moins max(0,3/0,03, 45/5) = 10 Hz réguliers. Vérifier aussi la déformation pendant un tour, les transformations, l’odométrie et la dérive sur un parcours fermé. |
| Caméra · détection ponctuelle | Temps d’attente d’une nouvelle image et délai jusqu’au résultat | Réserver 100 ms à l’attente donne 10 Hz réguliers hors transport. En marche le code prévoit 1 s de stabilisation, puis jusqu’à 2 s d’attente. Chronométrer séparément demande, arrivée d’image, inférence et résultat. Vérifier la fraîcheur avec une scène qui change. |
| Caméra · vidéo et éventuel suivi | Délai visible et déplacement entre images | Pour un objet se déplaçant à 300 pixels/s et un déplacement admis de 20 pixels, viser 15 images utiles/s. Filmer un chronomètre et comparer au navigateur dans le même plan pour mesurer le retard réel. |

### Budget pour les deux scans LiDAR

Pour un obstacle fixe, prendre la vitesse maximale mesurée v, la distance au seuil D, la garde finale G (porte-à-faux du robot inclus), la marge d’erreur E et la distance parcourue après commande B. Déduire aussi le temps L entre la mesure pertinente et la commande, incluant la fin de rotation, la publication et les traitements.

    T disponible = (D − G − E − B) / v − L
    fréquence régulière minimale = 2 / T disponible

Si T est négatif ou nul, revoir vitesse, distance de déclenchement ou freinage. Exemple fictif avec D = 1 m, G = 0,5 m, E = 0,1 m, B = 0,2 m, v = 0,5 m/s et L = 0,1 s. Il reste 0,3 s pour deux scans, soit 6,7 Hz au minimum sans marge supplémentaire. Choisir une marge et vérifier les intervalles réels. Ne déduire aucune garantie d’arrêt de ce calcul. Le délai entre trois arrivées successives couvre deux périodes complètes, mais ne prouve ni la présence de deux détections valides ni la durée d’arrêt physique. Vérifier aussi la réaction à une disparition de /scan.
