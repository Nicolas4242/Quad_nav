# Tests avancés sur le Pi

[Retour aux 5 étapes de base](README.md)

**A mesure. B lance les capteurs.** Chaque bloc est indépendant. Commence par le 1, puis choisis les essais qui t’intéressent. Termine par le 5.

Garde le robot immobile sur un banc stabilisé, sous surveillance. Les essais avec IMU nécessitent les moteurs alimentés et initialisés. L’Arduino peut redresser le robot au démarrage. Aucun essai ici ne nécessite de commander la marche.

**Si tu viens de finir les 7 essais**, garde A et B ouverts, arrête les pilotes dans B et ferme les pages web. Dans A, vérifie que `echo "$RUN"` affiche le dossier de la séance.

<details>
<summary>Si tu as fermé les terminaux, reprends ici</summary>

Sur le Pi déjà installé, exécute ce bloc dans A et B.

```bash
source /opt/ros/jazzy/setup.bash
source ~/camera_ws/install/local_setup.bash
source ~/Quad_nav/ros2_ws/install/local_setup.bash
cd ~/Quad_nav/bench_capteurs
```

Dans A, retrouve les séances avec `ls mesures`. Pour reprendre une séance, adapte la date ci-dessous. Pour en créer une, utilise plutôt `RUN="mesures/$(date +%Y%m%d_%H%M%S)"`.

```bash
RUN="mesures/20261214_151827"
```

</details>

## 1. Confirmer les résultats · 4 min

Ferme les pages web. Dans **A**, lance trois mesures des trois capteurs ensemble, puis trois de la caméra seule.

```bash
python3 mesure.py ensemble camera --seconds 30 --warmup 10 --repeat 3 --out "$RUN"
```

1. **B** — Exécute la commande `ros2 launch ...` affichée par A.
2. **A** — Quand les pilotes sont prêts, appuie sur Entrée une seule fois.
3. **Attends les trois répétitions automatiques.** À la prochaine invite, fais Ctrl+C dans B et recommence avec la nouvelle commande. Arrête B à la fin.

Garde la même scène et le même éclairage. Compare les deux configurations à l’étape 5. Si tu reprends la séance de base, les répétitions s’ajoutent aux premiers essais de même durée et profil.

## 2. Mesurer le coût du web · 5 min 20

Dans **A**, lance les huit cas.

```bash
python3 mesure.py ensemble serveurs imu_web lidar_web video clients temoin sans_image --seconds 30 --warmup 10 --repeat 1 --out "$RUN"
```

**Nouvelle commande affichée** → remplace le lancement dans B. **« Conserver les nœuds »** → laisse B tourner. Dans les deux cas, prépare les pages sur ton ordinateur, puis valide dans A. Remplace `IP_DU_PI` par l’adresse utilisée en SSH.

| Étape affichée | Pages à garder ouvertes |
|---|---|
| ensemble | Aucune, serveurs arrêtés |
| serveurs | Aucune, serveurs démarrés |
| imu_web | IMU seule |
| lidar_web | LiDAR seul |
| video | Vidéo seule |
| clients | Les trois pages visibles |
| temoin | Les trois, sans rien changer. Le banc mesure seulement le système |
| sans_image | Les trois. Le banc cesse de lire les images, la vidéo reste ouverte |

À la fin, Ctrl+C dans B. Compare **ensemble → serveurs → clients** pour distinguer le coût des serveurs de celui des consultations. Compare **clients → sans_image** pour estimer l’effet de la lecture des images par le banc.

## 3. Tester la vision · 2 min 20

Garde les trois pages visibles dès que les serveurs sont prêts. Vérifie que `use_detection` est actif et que le modèle est chargé. Ouvre un troisième terminal SSH **C** et exécute `source /opt/ros/jazzy/setup.bash`.

Lance cette série dans **A**.

```bash
python3 mesure.py charge detection --seconds 60 --warmup 10 --repeat 1 --out "$RUN"
```

- **charge** — Lance la commande dans B, vérifie les pages puis valide dans A. Ne fais rien pendant les 70 s.
- **detection** — Garde B lancé. Valide dans A et démarre un chrono quand A affiche « stabilisation ». Dans **C**, lance la commande suivante à 15, 25, 35, 45 et 55 s. Attends chaque réponse et vérifie `success=True`. Si le service annoncé par A a un autre nom, adapte la commande.

```bash
ros2 service call /detect_objects std_srvs/srv/Trigger '{}'
```

Compare **charge** et **detection** uniquement si les appels ont réussi. Arrête B et ferme les pages après le dernier enregistrement.

<details>
<summary>Option · Relier une anomalie à un événement physique ou tester 15 min</summary>

Avant d’arrêter B, garde les trois pages et les traitements de l’étape 3. Dans A, choisis une commande. Avec un seul scénario, la mesure commence directement.

```bash
python3 mesure.py charge --trace --seconds 90 --warmup 10 --repeat 1 --profil cible --out "$RUN"
```

À « Mesure active », attends 15 s, présente une cible devant le LiDAR, puis retire-la 20 s plus tard. À chaque changement, écris une note dans A puis Entrée. Le graphique de l’essai rapproche les notes, les signaux IMU et la distance si le traitement LiDAR est actif. Aucune vidéo n’est enregistrée.

Pour l’endurance, garde la scène fixe et surveille le robot.

```bash
python3 mesure.py charge --seconds 900 --warmup 10 --repeat 1 --profil endurance --out "$RUN"
```

</details>

## 4. Chercher la limite caméra · 3 min 20 par configuration

Dans **A**, affiche les trois commandes possibles. Ce bloc ne démarre rien.

```bash
python3 mesure.py camera ensemble clients --plan
```

1. **B** — Lance la ligne affichée pour `camera`. Ferme toutes les pages.
2. **A** — Exécute `ros2 param get /camera FrameDurationLimits`. Note les deux valeurs. Si le paramètre est absent ou illisible, passe au rapport.
3. **A** — Lance uniquement la ligne correspondant à ce qui tourne dans B. Le banc enchaîne les cinq fréquences sans intervention.

```bash
python3 balayage.py camera --hz 10 15 20 25 30 --seconds 30 --warmup 10 --repeat 1 --out "$RUN"
```

Après chaque série, relis `ros2 param get /camera FrameDurationLimits`. Le script tente de restaurer les valeurs initiales. Si elles diffèrent, arrête le pilote et rétablis la configuration avant de continuer.

Pour comparer sous charge, fais Ctrl+C dans B et recommence les trois gestes avec `ensemble` (pages fermées), puis `clients` (trois pages visibles). Dans la commande de balayage, remplace `camera` par le scénario choisi. Arrête B à la fin.

Seule la caméra change de consigne. Si 25 et 30 Hz donnent le même débit, tu as identifié un plateau dans cette configuration. Les options `--imu-hz` et `--lidar-hz` indiquent seulement une cadence au rapport. Le dernier palier testé ne suffit pas à établir un maximum.

## 5. Régénérer le rapport · A

Attends la fin du dernier enregistrement. Ferme les pages et arrête B. **Ctrl+C ne coupe pas le couple moteur.** Suis la procédure de mise hors service du robot.

```bash
python3 bilan.py "$RUN" --out "$RUN/rapport"
realpath "$RUN/rapport"
```

| Fichier | Question |
|---|---|
| synthese.csv | Tous les essais sont-ils valides ? La fréquence et le pire silence changent-ils ? |
| comparaison.png | L’écart se répète-t-il sur plusieurs essais ? |
| capteurs.csv | Quel essai présente des intervalles longs ou irréguliers ? |
| systeme.csv | La charge CPU, la température ou le trafic augmentent-ils ? |
| balayage.png | Quelle fréquence est réellement reçue pour chaque consigne ? |

Les fréquences sont celles reçues par ROS. Une pause observée ne prouve pas une perte au niveau du capteur.

<details>
<summary>Pour aller plus loin · indicateurs, objectifs futurs et évolutions du banc</summary>

**Fréquence et régularité.** Le débit est le nombre de messages reçus divisé par la durée entière. La pire seconde est le minimum sur les secondes successives alignées au départ. Le p99 des intervalles indique la durée sous laquelle se trouvent 99 % des intervalles observés. La gigue p95 mesure l’écart absolu à la période médiane. Le silence maximal inclut les bords de la fenêtre. Un flux régulier mais lent peut avoir une excellente gigue.

**Comparaison.** `ecart_solo_pct` compare les débits médians à la référence seule du même profil, des mêmes consignes déclarées et de la même durée. −12 signifie une baisse de 12 %. Une case vide indique une référence manquante ou non exploitable. Les traces ont leur propre profil. Les notes seules ne séparent pas les groupes.

**Pertes et horloges.** `trous_internes` repère les intervalles supérieurs à 1,5 fois la médiane. Ce seuil est exploratoire. Les horodatages du bridge IMU sont créés sur le Pi après la liaison série. Des arrivées irrégulières malgré des en-têtes réguliers suggèrent une attente après horodatage. Sans identifiant source, ni un trou ni un déficit de volume ne prouve une perte physique. Le débit réseau inclut les autres usages de l’interface, dont SSH.

### Revenir sur les mesures lorsque les exigences seront connues

Exemple fictif avec un débit moyen minimal en Hz et un silence maximal en ms pour chaque capteur. Dans A, reprendre le même RUN. Sur Mac, remplacer `"$RUN"` par `reference_01`.

```bash
python3 bilan.py "$RUN" --imu 45 60 --lidar 8 200 --camera 14 150 --out hypothese_01
```

Le bilan « tenu » concerne uniquement les deux critères et les essais du groupe. Vérifier les trois capteurs ensemble, les répétitions et le test long. Si deux réglages donnent des résultats plus proches que la dispersion entre répétitions, conserver une conclusion incertaine. Rapporter la meilleure cadence observée et les conditions testées. Un maximum sur une seconde ne constitue pas une garantie.

**Compte rendu à remplir pour chaque campagne**

| Version Pi et firmware | Configuration et durée | Débit médian | Pire silence | Écart au solo | Observation ou incident | Décision |
|---|---|---:|---:|---:|---|---|
| … | … | … Hz | … ms | … % | … | Retenir, refaire ou approfondir |

### GPS et localisation SLAM au LiDAR

**Rien à exécuter dans cette section aujourd’hui.** Conserver la campagne actuelle et ses paramètres. L’arrivée d’un nouveau traitement changera la charge du Pi et imposera une nouvelle acquisition. Les anciens fichiers resteront utiles pour mesurer la différence.

| Évolution | À ajouter au banc après vérification des interfaces réelles | Essais à prévoir |
|---|---|---|
| GPS | Topic, type de message, horloge du récepteur, état de validité et incertitude disponible | GPS seul, GPS avec les trois capteurs, acquisition initiale, interruptions et reprise. Séparer messages reçus et positions valides. |
| Localisation SLAM | Sortie de pose, repères, horodatage, rythme des mises à jour et état du suivi | Même parcours avec et sans traitement SLAM. Mesurer l’âge des poses et le coût CPU. Sur un trajet repéré, vérifier la dérive, le retour au point initial et la reprise après perte de suivi. |
| Fusion ou navigation complète | Position effectivement utilisée par la commande, synchronisation entre sources, indicateurs de qualité disponibles | Comparer capteurs seuls, GPS ajouté, SLAM ajouté, puis combinaison si l’architecture le prévoit. Refaire les essais web et d’endurance. |

Une position publiée fréquemment peut être fausse, répétée ou ancienne. Prévoir des points de référence indépendants pour évaluer la précision. Distinguer une nouvelle pose d’une transformation republiée. Définir les objectifs à partir de la vitesse, de la distance parcourue entre mises à jour et de l’erreur de localisation admissible.

**Adaptations logicielles à prévoir.** Dans `mesure.py`, ajouter les nouveaux types, abonnements et scénarios. Dans `bilan.py`, étendre les listes de capteurs, les graphiques et les métriques propres à la localisation. Ajouter les tests correspondants dans `test_banc.py`. Le banc actuel est limité aux trois flux existants. Ne pas ajouter de paramètres GPS ou SLAM fictifs aux commandes actuelles.

### Réglages utiles pour comparer deux essais

Dans `object_detector`, choisir `image_depth: 1` pour limiter les images en attente,
`save_dir: ""` pour omettre les JPEG ou `resume_after_detection: false` pour éviter la reprise automatique.
Modifier un seul paramètre à la fois, relancer les nœuds et comparer les profils. Les anciens correctifs
séparés de la version précédente ne font pas partie de cette procédure.

### Exemples de calcul pour les besoins futurs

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

</details>
