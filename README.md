# Robot SUMO sur FPGA (DE0-Nano, Cyclone IV)

[![Version](https://img.shields.io/github/v/release/Maximator13/robot-sumo-fpga?label=version)](https://github.com/Maximator13/robot-sumo-fpga/releases) [![Licence MIT](https://img.shields.io/badge/licence-MIT-blue)](LICENSE) ![VHDL](https://img.shields.io/badge/VHDL-93-informational) ![Quartus](https://img.shields.io/badge/Quartus%20Prime%20Lite-20.1-0071c5)

Projet du cours « Circuits logiques programmables (FPGA) / VHDL », MKX 3A, IMT Mines Alès.

Le FPGA Cyclone IV E (EP4CE22F17C6N) d'une carte Terasic DE0-Nano pilote un robot mini-sumo dans deux modes, choisis depuis un PC par liaison série ou directement avec les boutons de la carte :

| Commande PC | Bouton DE0-Nano | Mode |
|---|---|---|
| `c` | KEY1 | Combat SUMO : attente réglementaire de 5 s, recherche de l'adversaire en longs arcs de cercle, visée puis charge, évitement de la bordure du Dohyo |
| `s` | KEY0 | Suiveur de ligne : course sur la piste « EMA », 2 allers-retours puis arrêt au point de départ |

À la mise sous tension (et après un appui sur BP1), le robot envoie `Robot PRET !` au PC puis attend une commande.

## Fonctionnalités

- Circuit de reset : `rst_b` à '0' pendant 1 ms à la mise sous tension et après un appui sur BP1 d'au moins 10 ms (un parasite sur le fil de BP1 ne relance plus le robot).
- Horloge système de 500 kHz obtenue par division de l'oscillateur 50 MHz.
- Lecture en boucle des 8 voies de l'ADC128S022 (batterie et 5 capteurs de sol) par l'IP « ADC Controller for DE-series Boards ».
- Machine à états du combat conforme au diagramme du cahier des charges (6 états) :
  - recherche en longs arcs de cercle, côté inversé toutes les 3 s (trajet en S), roue extérieure qui accélère jusqu'au milieu de l'arc puis ralentit ;
  - capteurs IR gauche et droit séparés : visée (pivot sur place vers l'adversaire vu d'un seul côté), puis charge avec accélération exponentielle (75, 84, 94, 100 %) ;
  - bélier : bloqué nez à nez (chute de tension des piles), le robot recule 150 ms puis recharge ;
  - au bord : pause moteurs coupés 50 ms, recul, puis pivot à l'opposé du bord ; le bord passe avant l'adversaire.
- Machine à états du suivi de ligne : 80 % en ligne droite, correction par paliers, roue intérieure arrêtée en virage serré (aucune marche arrière tant que la ligne est vue), lignes voisines ignorées, pivot sur place quand la ligne est perdue, angles droits, demi-tour aux extrémités, arrêt après 4 extrémités.
- Capteurs de sol avec hystérésis (trigger de Schmitt) : deux seuils noir / blanc, pas d'oscillation au bord de la ligne.
- Choix du mode sans PC : KEY0 = suiveur, KEY1 = combat (boutons synchronisés par 2 bascules).
- Commande des moteurs par PWM 5 kHz sur les entrées ENABLE du pont en H L293D.
- Surveillance de la batterie : LED7 en PWM proportionnelle à la tension (10 % à 7,2 V, 100 % à 9 V) ; batterie vide (sous 7,2 V moteurs arrêtés, sous 6,0 V moteurs en marche, pendant 1 s) : LED7 clignote à 1 Hz et les moteurs sont arrêtés. Le seuil sous charge tolère la chute de tension due au courant des moteurs.
- Liaison série 9600 bauds, 8 bits, sans parité, 1 bit de stop (modules UART fournis, commentés).

## Architecture

```
CLOCK_50 ─► circuit_reset ─► rst_b ─────────────────────────────► tous les modules
         └► diviseur_frequence ─► clk_500KHz ───────────────────► domaine 500 kHz
ADC ◄──► adc_ctrl (IP) ─► detection_capteurs ─► sol, bordure, adv_gauche/droit ─► fsm_combat / suiveur_ligne
                                     └► code batterie ─► batterie_monitor ─► LED7, batt_vide
                                                     └──────────────────────────► fsm_combat (bélier)
PC ─► UART_RX ─► selection_mode ─► mode ────────────────► aiguillage ─► pwm_gen x2 ─► moteurs
PC ◄─ UART_TX ◄─ message_demarrage
```

| Module | Horloge | Rôle |
|---|---|---|
| `circuit_reset` | 50 MHz | Reset général de 1 ms, BP1 synchronisé par 2 bascules et filtré (appui de 10 ms minimum) |
| `diviseur_frequence` | 50 MHz | Horloge système 500 kHz (division par 100) |
| `adc_ctrl` (IP) | 50 MHz | Lecture SPI des 8 voies de l'ADC (SCLK 3,125 MHz) |
| `detection_capteurs` | 500 kHz | Noir / clair avec hystérésis (trigger de Schmitt), signal de bordure, adversaire à gauche et à droite (capteurs IR synchronisés, maintenus 100 ms) |
| `batterie_monitor` | 500 kHz | LED7 (PWM ou clignotement), détection de batterie vide (seuil selon que les moteurs tournent) |
| `UART_RX`, `UART_TX` | 500 kHz | Réception et émission série |
| `message_demarrage` | 500 kHz | Envoi de `Robot PRET !\n\r` après chaque reset |
| `selection_mode` | 500 kHz | Choix du mode par les caractères `c` et `s` |
| `fsm_combat` | 500 kHz | Machine à états du combat SUMO, et ses mécanismes annexes (rampe de charge, profil des arcs, pause au bord, bélier) |
| `suiveur_ligne` | 500 kHz | Machine à états du suivi de ligne |
| `pwm_gen` | 500 kHz | PWM 5 kHz (moteurs et LED7) |
| `robot_sumo_top` | - | Assemblage structurel, aiguillage des commandes moteurs |

Le détail (schéma des blocs, machines à états, ressources) est dans [`livrables/architecture.pdf`](livrables/architecture.pdf).

## Structure du dépôt

| Dossier | Contenu |
|---|---|
| `src/` | Sources VHDL synthétisables (VHDL-93) |
| `ip/` | IP de l'ADC : configuration (`adc_ctrl.qsys`) et fichiers générés |
| `tb/` | Bancs de test auto-vérifiants et modèle de simulation de l'ADC128S022 |
| `sim/` | Script de simulation ModelSim (`simuler.do`) |
| `constraints/` | Contraintes temporelles (`robot_sumo.sdc`) |
| `quartus/` | Projet Quartus (`robot_sumo.qpf`, `robot_sumo.qsf`) et fichiers de programmation `.sof` / `.jic` |
| `livrables/` | Document d'architecture (HTML et PDF) |
| `.github/` | Modèles d'issue (essai sur piste) et de pull request |

## Prérequis

- Intel Quartus Prime Lite **20.1** avec le support Cyclone IV et ModelSim-Intel FPGA Starter Edition.
- Pilote USB-Blaster installé (`<quartus>/drivers`).
- Un terminal série (PuTTY par exemple).

## Compiler

1. Ouvrir `quartus/robot_sumo.qpf` dans Quartus Prime Lite 20.1.
2. Lancer la compilation complète (Processing > Start Compilation).
3. Résultat attendu : 0 erreur, aucun latch, toutes les marges de timing positives. Les broches sont visibles dans Assignments > Pin Planner.

Ressources utilisées : 1 135 éléments logiques sur 22 320 (5 %), 661 registres, 24 broches.

## Simuler

1. Ouvrir ModelSim.
2. File > Change Directory vers le dossier `sim/`.
3. Dans la console : `do simuler.do`

Le script compile l'IP de l'ADC, les sources et les 11 bancs de test, les exécute et affiche un bilan (OK / ECHEC). Chaque banc vérifie lui-même ses résultats ; le banc `tb_robot_sumo_top` simule le robot complet (message de démarrage, combat, bordure, batterie vide, reset par BP1, suivi de ligne).

## Programmer et utiliser

1. Tester d'abord le robot avec l'outil de test fourni (`SumoTests.jic`).
2. Programmer la DE0-Nano (Tools > Programmer, mode JTAG) avec `quartus/output_files/robot_sumo.jic` pour une configuration persistante, ou `robot_sumo.sof` pour un essai.
3. Ouvrir le terminal série sur le port COM du module USB/série : 9600 bauds, 8N1, sans contrôle de flux.
4. Mettre le robot sous tension : `Robot PRET !` s'affiche.
5. Envoyer `c` (combat, départ après 5 s) ou `s` (suivi de ligne), ou appuyer sur KEY1 (combat) ou KEY0 (suiveur) de la DE0-Nano. BP1 relance le robot en attente.

### LED de la DE0-Nano

| LED | Signification |
|---|---|
| LED7 | Niveau de batterie (luminosité), clignotement 1 Hz = batterie vide |
| LED6, LED5 | Mode : `00` attente, `01` combat, `10` suiveur de ligne |
| LED4 à LED0 | Capteurs de sol voyant du noir (gauche à droite), aide au réglage du seuil |

## Calibration

Chaque module garde ses propres constantes, documentées en tête de fichier (pas de paquetage commun). Les réglages propres à chaque robot sont (recompiler après modification) :

| Constante (fichier) | Valeur par défaut | Réglage |
|---|---|---|
| `SEUIL_NOIR_G`, `SEUIL_BLANC_G` (`detection_capteurs`) | 2200, 1900 | Seuils haut et bas du trigger de Schmitt : LED0 à LED4 allumées sur noir, éteintes sur la bordure beige et sur le blanc ; zone trop large = zigzag, trop étroite = à-coups |
| `DIR_AVANT_GAUCHE`, `DIR_AVANT_DROIT` (`robot_sumo_top`) | '1', '1' | En suiveur, sur une ligne droite, les deux roues doivent avancer ; inverser la constante de la roue qui recule |
| `VITESSE_ARC_MIN`, `AMPLITUDE_ARC`, `VITESSE_ARC_INT` (`fsm_combat`) | 85, 15, 70 % | Arcs de recherche : roue extérieure de 85 à 100 %, roue intérieure 70 % (écart plus grand = arc plus serré) |
| `ARC_CYCLES_G` (`fsm_combat`) | 1 500 000 (3 s) | Durée d'un arc avant de changer de côté (plus long = S plus larges) |
| `VITESSE_VISEE` (`fsm_combat`) | 85 % | Pivot vers l'adversaire vu d'un seul côté |
| `VITESSE_ATTAQUE_DEPART`, `RAMPE_CYCLES_G` (`fsm_combat`) | 75 %, 10 000 (20 ms) | Départ et paliers de la charge (100 % d'un coup fait cabrer le robot) |
| `VITESSE_RECUL`, `VITESSE_DEMI_TOUR` (`fsm_combat`) | 80 %, 90 % | Recul au bord (et du bélier), pivot après le recul |
| `FREIN_BORDURE_CYCLES_G` (`robot_sumo_top`) | 25 000 (50 ms) | Pause moteurs coupés au bord avant le recul : plus long si la carte redémarre au bord, plus court si le robot sort |
| `PIVOT_BORDURE_CYCLES_G` (`robot_sumo_top`) | 150 000 (300 ms) | Durée du pivot après le recul |
| `CHUTE_BLOCAGE`, `BLOCAGE_CYCLES_G`, `BELIER_RECUL_CYCLES_G` (`fsm_combat`) | 414 (1 V), 300 ms, 150 ms | Bélier : chute de tension qui signale le blocage, durée du blocage, durée du recul |
| `ADV_MAINTIEN_CYCLES_G` (`robot_sumo_top`) | 50 000 (100 ms) | Maintien de la détection de l'adversaire (le capteur IR décroche par instants) |
| `VITESSE_*` (`suiveur_ligne`) | 80 / 72 / 50 / 35 %, pivot 75 % | Ligne droite ; roue extérieure en virage ; roue intérieure en correction légère, en virage (arrêtée en virage serré) ; pivot sur place (ligne perdue, demi-tour) |
| `BORDURE_MAINTIEN_CYCLES_G` (`robot_sumo_top`) | 150 000 (300 ms) | Durée du recul après détection de la bordure |
| `FIN_LIGNE_CYCLES_G` (`robot_sumo_top`) | 100 000 (200 ms) | Durée de blanc considérée comme une extrémité de ligne, à ajuster sur la piste EMA |

## Matériel

- Carte Terasic DE0-Nano (Cyclone IV E EP4CE22F17C6N, oscillateur 50 MHz).
- Robot mini-sumo Sumovore et sa carte d'interface FPGA (connecteur 2x13 JP3).
- ADC128S022 (8 voies, 12 bits, SPI) intégré à la DE0-Nano.
- Pont en H L293D, capteurs de sol QRD1114, capteurs d'obstacle PNA4602, module USB/série FT232R.
- Alimentation : 6 piles AA (9 V nominal).

## Versions

Chaque version validée sur piste porte un tag et une [release](https://github.com/Maximator13/robot-sumo-fpga/releases) qui contient le `.jic` prêt à programmer. Le détail des changements est dans [`CHANGELOG.md`](CHANGELOG.md).

| Version | Date | Validée sur |
|---|---|---|
| Non publiée | 04/12/2026 | combat en cours d'essai sur le Dohyo (suiveur plus rapide en ligne droite, combat refait), voir [`CHANGELOG.md`](CHANGELOG.md) |
| [v2.0.0](https://github.com/Maximator13/robot-sumo-fpga/releases/tag/v2.0.0) | 30/11/2026 | piste à chemins serrés (dernière version validée) |
| [v1.0.0](https://github.com/Maximator13/robot-sumo-fpga/releases/tag/v1.0.0) | 27/11/2026 | ancienne piste |

## Contribuer

Les règles (branches, un seul changement par essai sur piste, en-têtes VHDL, vérifications avant commit) sont dans [`CONTRIBUTING.md`](CONTRIBUTING.md).

## Licence

Code sous licence [MIT](LICENSE), sauf `src/UART_RX.vhd` et `src/UART_TX.vhd` (code fourni par l'enseignant, issu de nandland.com) et les fichiers générés de l'IP dans `ip/` (Intel).
