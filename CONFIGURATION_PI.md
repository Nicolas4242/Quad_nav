# Quad_nav · Un seul fichier de réglages pour le Raspberry Pi

Éditer [robot.yaml](ros2_ws/src/quadruped_control/config/robot.yaml). Le firmware Arduino reste indépendant. Les réglages du Pi sont lus au démarrage. Aucun ordre de marche n’est envoyé par le lanceur. L’Arduino garde sa propre séquence de mise en posture.

## Première installation sur le Pi

Après transfert de la version complète du dépôt et installation des dépendances habituelles, dont python3-yaml, exécuter dans Bash :

```bash
source /opt/ros/jazzy/setup.bash
source ~/camera_ws/install/local_setup.bash
cd ~/Quad_nav/ros2_ws
colcon build --symlink-install --packages-up-to quadruped_behaviors
source install/local_setup.bash
ros2 launch quadruped_control robot.launch.py preview:=true
```

L’aperçu indique le fichier résolu, les nœuds demandés et leurs réglages. Il ne lance aucun pilote et ne confirme pas la disponibilité du matériel. Pour voir le chemin réellement installé, utiliser `readlink -f "$(ros2 pkg prefix --share quadruped_control)/config/robot.yaml"`. Si le fichier installé est une copie, reconstruire après modification ou définir dans **chaque** terminal :

```bash
export QUAD_NAV_CONFIG="$HOME/Quad_nav/ros2_ws/src/quadruped_control/config/robot.yaml"
```

## Décider ce qui démarre

Dans le bloc `startup`, les valeurs livrées reprennent le lancement habituel du bridge, de la caméra et du serveur vidéo. Pour lancer la détection d’obstacles avec le C1, vérifier le port puis activer `use_lidar`, `use_behaviors` et `use_lidar_guard`. Désactiver `use_imu` et `use_detection` si seul le comportement obstacle est voulu. Les visualiseurs se règlent séparément avec `use_imu_web` et `use_lidar_web`.

| Commande | Effet |
|---|---|
| `ros2 launch quadruped_control robot.launch.py preview:=true` | Lire le plan uniquement |
| `ros2 launch quadruped_control robot.launch.py` | Lancer les éléments actifs du YAML |
| `ros2 launch quadruped_behaviors behaviors.launch.py` | Lancer uniquement les comportements choisis, même si le groupe est désactivé dans le lancement principal |
| `ros2 run quadruped_control command_emit` | Ouvrir le clavier interactif dans un terminal séparé |
| `ros2 node list` et `ros2 param dump /imu_monitor` | Vérifier les nœuds réellement présents et les paramètres du nœud IMU si actif |

Ne pas relancer séparément un composant déjà actif. Les anciens arguments restent disponibles. Dans robot.launch.py, use_lidar sélectionne le pilote. Dans behaviors.launch.py, use_lidar garde son sens historique et sélectionne obstacle_stop. Les arguments explicites remplacent les interrupteurs du YAML pour cette exécution. `params_file:=/chemin/complet.yaml` sélectionne une autre configuration complète. Les exécutables Python du projet lancés avec ros2 run utilisent aussi le YAML. Leurs surcharges explicites `--ros-args -p` s’appliquent au démarrage. Les pilotes externes lancés hors du lanceur commun conservent leurs propres réglages.

## Points à contrôler

- Vérifier les ports physiques du bridge et du C1. L’aperçu détecte les doublons de ports configurés dans le même lancement, sans tester les périphériques ni les programmes déjà actifs.
- `stop_on_fall: false` préserve le comportement existant. Une commande stop coupe le couple. `resume_after_detection: true` conserve la reprise possible après une pause vision, y compris si l’analyse échoue. Pour interdire la reprise automatique, passer ce réglage à false avant lancement.
- Les sept exécutables Python, les pilotes, les seuils et délais des comportements, les files ROS, les ports, les noms de topics et le service sont regroupés dans le YAML. Les commandes du protocole Arduino, le code des algorithmes et les classes COCO restent dans les sources. Les contrôles supplémentaires d’un pilote externe dépendent de la version installée.
- `bench` fournit les valeurs par défaut au [banc de mesures](bench_capteurs/README.md). Depuis le dossier bench_capteurs, `python3 mesure.py camera ensemble clients --plan` affiche les commandes et les URL sans démarrer le robot. Les scénarios forcent les pilotes nécessaires à leur comparaison. Les actions physiques et l’ouverture des pages restent manuelles.
- Aucun superviseur, GPS ou SLAM n’est activé par ce changement. Le YAML décrit le fonctionnement demandé, pas la posture réelle du robot.
