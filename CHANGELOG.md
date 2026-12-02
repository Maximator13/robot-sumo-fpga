# Historique des versions

Format inspiré de [Keep a Changelog](https://keepachangelog.com/fr/1.1.0/), numérotation [SemVer](https://semver.org/lang/fr/). Une version n'est publiée (tag `vX.Y.Z` + release avec le `.jic`) qu'après validation du robot sur piste.

## [2.0.0] - 2026-12-02

Version validée sur la piste à chemins serrés le 30/11/2026 (c'est celle programmée dans le robot).

### Ajouté
- Trigger de Schmitt sur les 5 capteurs de sol (`SEUIL_NOIR_G` 2200, `SEUIL_BLANC_G` 1900) : plus d'oscillation quand un capteur est au bord de la ligne.
- Filtre de ligne voisine (`ligne_vue`) : un capteur extérieur séparé du centre par un capteur blanc est ignoré.
- Pivot sur place à 75 % (`VITESSE_PIVOT`) quand la ligne est perdue et pendant le demi-tour.
- Document d'architecture : vues macro puis vues détaillées, types et largeurs des signaux, interfaces des blocs, chronogrammes.
- `LICENSE`, `CONTRIBUTING.md`, `CHANGELOG.md`, modèles d'issue et de pull request.

### Modifié
- Vitesses du suiveur : 65 / 45 / 30 % devient 72 / 50 / 35 %.
- Roue intérieure arrêtée dès que la ligne touche le capteur extérieur sans le centre (`10000` et `11000`).
- Message de démarrage décrit par une machine à 3 états.

### Retiré
- Toute marche arrière pendant les virages tant que la ligne est vue (source d'à-coups sur la nouvelle piste).

## [1.0.0] - 2026-11-27

Version validée sur l'ancienne piste le 27/11/2026.

### Ajouté
- Projet complet : reset 1 ms, diviseur 500 kHz, PWM 5 kHz, machine à états du combat, suiveur de ligne, surveillance de la batterie, liaison série (`Robot PRET !`, commandes `c` et `s`).
- Lecture de l'ADC par l'IP « ADC Controller for DE-series Boards » (corrigée pour la DE0-Nano).
- Choix du mode sans PC : KEY0 = suiveur, KEY1 = combat.
- Suiveur par paliers (65 / 45 / 30 / 0 %), mémoire de branche pour les angles droits.
- 11 bancs de test ModelSim auto-vérifiants et script `sim/simuler.do`.

[2.0.0]: https://github.com/Maximator13/robot-sumo-fpga/compare/v1.0.0...v2.0.0
[1.0.0]: https://github.com/Maximator13/robot-sumo-fpga/releases/tag/v1.0.0
