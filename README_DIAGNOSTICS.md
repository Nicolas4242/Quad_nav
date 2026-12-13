# Quad_nav · Tester le robot sans moteurs

**Pour comparer les fréquences et obtenir des graphiques**, suivre le [guide des capteurs](bench_capteurs/README.md). Pour vérifier que la caméra et le LiDAR fonctionnent et que ROS réagit à un obstacle, suivre les deux étapes ci-dessous.

## 1. Vérifier le logiciel sur le Pi

Dans un terminal SSH, après [installation du projet](CONFIGURATION_PI.md) :

```bash
cd ~/Quad_nav
bash bench_capteurs/verifier.sh logiciel
```

**Automatique** — Vérification de la configuration, tests Python et liste des ports USB. Aucun pilote ne démarre.

**À vérifier** — Les tests affichent `OK`. Repérer le port du LiDAR C1 et vérifier qu’il correspond à `sllidar_node.serial_port` dans `robot.yaml`. Corriger toute erreur avant la suite.

## 2. Tester la caméra et le LiDAR

**Avant de lancer** — Servomoteurs hors tension, bridge Arduino arrêté, anciens pilotes fermés. Placer un objet visible devant la caméra et dégager le secteur du LiDAR. Ce test simule la commande `start` sur un domaine ROS isolé.

```bash
bash bench_capteurs/verifier.sh capteurs
```

**À faire** — Confirmer le port du C1. Attendre la consigne avant de placer la cible à la distance indiquée, puis valider avec Entrée.

**Automatique** — Le script démarre ses nœuds, relève les fréquences, demande une détection, observe la décision d’arrêt puis ferme ses nœuds.

**Résultat attendu** — Images et scans reçus, réponse du détecteur si le modèle est installé, puis `stand` après apparition de la cible. Cela vérifie la décision ROS. L’arrêt physique reste à tester séparément.

[Diagnostic détaillé par composant](DIAGNOSTICS_AVANCES.md) · [Configuration du Pi](CONFIGURATION_PI.md)
