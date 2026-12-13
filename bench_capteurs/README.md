# Comparer les fréquences des capteurs

**Premier essai · 2 terminaux SSH · 2 minutes de mesure et de stabilisation.** On compare la caméra seule, le LiDAR seul puis les deux ensemble. Garder les servos hors tension et le bridge Arduino arrêté.

## 1. Préparer les deux terminaux

Sur le Pi, après installation des packages, copier ce bloc dans **A et B**.

```bash
source /opt/ros/jazzy/setup.bash
source ~/camera_ws/install/local_setup.bash
source ~/Quad_nav/ros2_ws/install/local_setup.bash
cd ~/Quad_nav/bench_capteurs
```

Fermer les anciens pilotes et pages web. Vérifier le port du C1 dans `robot.yaml`.

## 2. Lancer la série dans A

```bash
RUN="mesures/$(date +%Y%m%d_%H%M%S)"
python3 mesure.py camera lidar lidar_camera --seconds 30 --warmup 10 --repeat 1 --out "$RUN"
```

**À chaque étape**, A affiche la commande à copier dans B.

1. **B** — Arrêter le lancement précédent avec Ctrl+C s’il y en a un. Copier la nouvelle commande et attendre que le pilote soit prêt.
2. **A** — Appuyer sur Entrée. Le banc attend 10 s, mesure 30 s et sauvegarde les résultats.
3. Recommencer à l’invite suivante. Après le troisième essai, arrêter B avec Ctrl+C.

## 3. Lire les résultats dans A

```bash
python3 bilan.py "$RUN" --out "$RUN/rapport"
cat "$RUN/rapport/synthese.csv"
echo "$RUN/rapport"
```

Ouvrir **comparaison.png** pour voir si le débit baisse avec les deux capteurs. Dans **synthese.csv**, vérifier que les essais sont valides, puis comparer `ecart_solo_pct` et `pire_silence_ms`. Une moyenne stable peut cacher une interruption.

**Pour la suite** — [IMU, serveurs, comportements, balayage et traces physiques](ESSAIS_AVANCES.md). Pour afficher les commandes de la campagne complète sans rien lancer, exécuter `python3 mesure.py camera lidar imu ensemble serveurs clients charge --plan`.
