# Contribuer au projet

Merci de suivre ces règles : elles reprennent les exigences du cours (code commenté, en-têtes) et ce qui a marché pendant les essais sur piste.

## Prérequis

- Intel Quartus Prime Lite **20.1** (support Cyclone IV) et ModelSim-Intel FPGA Starter Edition.
- Pilote USB-Blaster installé.
- Une carte DE0-Nano et le robot Sumovore pour les essais.

## Organisation des branches

- `main` contient toujours une version qui compile, passe les 11 bancs de test et a été validée sur piste.
- Travailler sur une branche : `essai/<sujet>` pour un réglage du robot, `doc/<sujet>` pour la documentation, `fix/<sujet>` pour une correction.
- Fusionner dans `main` par une pull request, en remplissant la liste de vérification du modèle.

## Essais sur piste

- **Un seul changement par essai.** Deux changements à la fois empêchent de savoir lequel a fait progresser ou régresser le robot.
- Garder le `.jic` de la dernière version validée sous la main avant d'essayer autre chose.
- Noter le résultat de chaque essai (ce qui a changé, ce qui a été observé) dans la pull request ou dans une issue « Essai sur piste ».

## Règles de code VHDL

- **En-tête obligatoire** en haut de chaque fichier : Fichier, Entité, Projet, Description, Principe, Entrées, Sorties, Génériques (voir n'importe quel fichier de `src/`).
- Commentaires en français, abondants : un code non commenté n'est pas accepté par l'enseignant.
- VHDL-93 pour le code synthétisable, noms explicites, aucun latch.
- Toute entrée asynchrone (bouton, capteur IR, ligne série) passe par 2 bascules de synchronisation.
- Machines à états de Moore : sorties décodées depuis l'état par affectations concurrentes.
- Les constantes de réglage restent en tête du module qui les utilise, marquées `CALIBRATION`, avec l'historique des valeurs essayées.
- Ne pas modifier la logique de `UART_RX.vhd` et `UART_TX.vhd` (code fourni).

## Avant chaque commit

1. Simulation : dans ModelSim, depuis le dossier `sim/`, `do simuler.do` doit afficher **OK** pour les 11 bancs.
2. Compilation Quartus : 0 erreur, aucun latch, toutes les marges de timing positives.
3. Si une constante de réglage change : mettre à jour les valeurs dans les bancs de test concernés, le tableau « Calibration » du `README.md` et `livrables/architecture.html` (puis régénérer `architecture.pdf`).
4. Ne commiter que les sources et les fichiers de programmation `.sof` / `.jic` (le `.gitignore` écarte les fichiers générés par Quartus et ModelSim).

## IP de l'ADC

Le générateur de Quartus 20.1 ignore les réglages de la fenêtre de l'IP. Après chaque régénération, corriger à la main `ip/adc_ctrl/synthesis/submodules/adc_ctrl_adc_mega_0.v` : `board = "DE0-Nano"` et `numch = 4'd8`, puis vérifier dans le rapport de synthèse que `BOARD = DE0-Nano`.

## Messages de commit

En français, une première ligne courte qui dit ce qui change (par exemple « Suiveur de ligne réglé sur la piste à chemins serrés »), puis si besoin un paragraphe qui explique pourquoi.

## Publier une version

1. Version validée sur piste et fusionnée dans `main`.
2. Ajouter une section au `CHANGELOG.md`.
3. Créer le tag annoté `vX.Y.Z` et une release GitHub avec `robot_sumo.jic`, `robot_sumo.sof` et `architecture.pdf`.
