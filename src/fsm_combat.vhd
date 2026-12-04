--------------------------------------------------------------------------------
-- Fichier      : fsm_combat.vhd
-- Entité       : fsm_combat
-- Projet       : Robot SUMO, DE0-Nano (Cyclone IV EP4CE22F17C6N)
-- Description  : Machine à états du sous-système "Combat Sumo" imposée par le
--                cahier des charges §6.3. Elle fixe le sens et la vitesse de
--                chaque roue selon la situation (attente, recherche de
--                l'adversaire, attaque, recul au bord du Dohyo, arrêt).
-- Principe     : Machine à états dans le style du cours (chapitre 16,
--                exemple feuCarrefour) : le processus "sequencement" calcule
--                l'état suivant, un compteur et le côté où tourner ; les
--                sorties sont décodées par affectations concurrentes, depuis
--                l'état, les registres et les entrées des capteurs IR (pour
--                la visée ; ces entrées sortent déjà de bascules dans
--                detection_capteurs, donc sans parasite). Quatre petits
--                processus annexes, un par mécanisme, ont chacun leur
--                compteur : rampe de la charge, profil de vitesse des arcs,
--                pause au bord, bélier.
--                États : POWER_ON, ATTENTE_5S, RECHERCHE_ADVERSAIRE,
--                ATTAQUE_ADVERSAIRE, EVITEMENT_BORDURE, ARRET.
--                Comportement dans chaque état :
--                - RECHERCHE : le robot avance en longs arcs de cercle
--                  (roue extérieure rapide, roue intérieure un peu moins)
--                  au lieu de pivoter sur place : les capteurs IR balaient
--                  le Dohyo lentement, donc voient mieux, et le robot se
--                  déplace. Premier arc du côté où l'adversaire a été vu en
--                  dernier (ou du côté choisi en quittant le bord), puis le
--                  côté change toutes les ARC_CYCLES_G : trajet en S.
--                  Vitesse "sinusoïdale" (profil en triangle) : pendant
--                  chaque arc, la roue extérieure accélère de
--                  VITESSE_ARC_MIN jusqu'à VITESSE_ARC_MIN + AMPLITUDE_ARC
--                  au milieu de l'arc, puis ralentit (+1 % ou -1 % tous les
--                  PAS_ARC cycles). Dès que l'adversaire est vu : attaque.
--                - ATTAQUE : viser, puis charger.
--                  Visée : vu par un seul capteur IR, l'adversaire est sur le
--                  côté ; le robot pivote sur place, vite, vers lui (la roue
--                  de ce côté recule) jusqu'à le voir des deux capteurs.
--                  Charge : vu par les deux capteurs, il est en face ; les
--                  deux roues avancent avec une accélération exponentielle :
--                  la vitesse part de VITESSE_ATTAQUE_DEPART et augmente d'un
--                  huitième d'elle-même toutes les RAMPE_CYCLES_G (75, 84,
--                  94 puis 100 % en 60 ms). L'accélération continue pendant
--                  la visée : après un pivot, la charge repart déjà lancée.
--                  Bélier : le robot n'a pas de capteur de courant, mais la
--                  tension des piles chute quand les moteurs forcent. Pendant
--                  la charge, si la tension reste plus de CHUTE_BLOCAGE sous
--                  la tension au repos (mesurée pendant l'attente de 5 s,
--                  moteurs arrêtés) pendant BLOCAGE_CYCLES_G, le robot est
--                  bloqué nez à nez : il recule pendant BELIER_RECUL_CYCLES_G
--                  puis recharge depuis VITESSE_ATTAQUE_DEPART pour frapper
--                  un nouveau coup au lieu de forcer à l'arrêt.
--                - EVITEMENT : d'abord une pause moteurs coupés pendant
--                  FREIN_CYCLES_G, puis recul tant que la bordure est vue
--                  (elle est maintenue 300 ms par detection_capteurs), puis
--                  pivot sur place pendant PIVOT_CYCLES_G, du côté opposé au
--                  bord vu, pour se tourner vers le centre. La pause évite de
--                  passer d'un coup de la marche avant à fond à la marche
--                  arrière : ce pic de courant fait s'effondrer les piles et
--                  redémarrer la carte (robot arrêté pour de bon).
--                  L'adversaire est ignoré pendant l'évitement (les capteurs
--                  IR voient jusqu'à 70 cm et prendraient le public pour une
--                  cible).
--                Priorités, de la plus forte à la plus faible :
--                1. reset (rst_b = '0') : POWER_ON ;
--                2. batterie vide : ARRET, définitif jusqu'au reset ;
--                3. mode combat quitté par le PC (actif = '0') : POWER_ON ;
--                4. transitions du diagramme. La bordure l'emporte toujours
--                   sur l'adversaire : rester sur le Dohyo d'abord.
-- Entrées      : clk, rst_b    : horloge 500 kHz, reset asynchrone actif à '0'.
--                actif         : '1' quand le mode combat est sélectionné.
--                adv_gauche    : '1' si le capteur IR gauche voit l'adversaire.
--                adv_droit     : '1' si le capteur IR droit voit l'adversaire.
--                bordure       : '1' au bord du Dohyo (maintenu pour le recul).
--                sol_noir      : couleur sous les 5 capteurs de sol ('1' = noir,
--                                bit 4 = gauche ... bit 0 = droit), pour savoir
--                                de quel côté est le bord.
--                batt_vide     : '1' quand la batterie est vide.
--                code_batterie : tension des piles (code ADC), pour le bélier.
-- Sorties      : avance_gauche, avance_droite   : '1' = la roue avance,
--                                                 '0' = elle recule.
--                vitesse_gauche, vitesse_droite : vitesse de chaque roue en %.
-- Génériques   : ATTENTE_CYCLES_G : attente avant le combat
--                (2 500 000 cycles = 5 s à 500 kHz).
--                PIVOT_CYCLES_G   : durée du pivot après le recul
--                (150 000 cycles = 300 ms, CALIBRATION : à allonger si le
--                robot ne se tourne pas assez vers le centre).
--                FREIN_CYCLES_G   : pause moteurs coupés au bord avant le
--                recul (25 000 cycles = 50 ms, CALIBRATION : plus long si la
--                carte redémarre encore au bord, plus court si le robot
--                sort du Dohyo).
--                ARC_CYCLES_G     : durée d'un arc de recherche avant de
--                changer de côté (1 500 000 cycles = 3 s, CALIBRATION : à
--                allonger pour des S plus larges). Au moins
--                2 x AMPLITUDE_ARC cycles.
--                RAMPE_CYCLES_G   : durée d'un palier de l'accélération
--                (10 000 cycles = 20 ms : 100 % atteint en 60 ms).
--                BLOCAGE_CYCLES_G : durée de chute de tension qui signale un
--                blocage (150 000 cycles = 300 ms, CALIBRATION).
--                BELIER_RECUL_CYCLES_G : durée du recul du bélier
--                (75 000 cycles = 150 ms, CALIBRATION).
--------------------------------------------------------------------------------
LIBRARY IEEE;
USE IEEE.STD_LOGIC_1164.ALL;
USE IEEE.NUMERIC_STD.ALL;

ENTITY fsm_combat IS
  GENERIC (
    ATTENTE_CYCLES_G      : NATURAL := 2_500_000;  -- 5 s à 500 kHz
    PIVOT_CYCLES_G        : NATURAL := 150_000;    -- 300 ms
    FREIN_CYCLES_G        : NATURAL := 25_000;     -- 50 ms moteurs coupés au bord
    ARC_CYCLES_G          : NATURAL := 1_500_000;  -- 3 s par arc de recherche
    RAMPE_CYCLES_G        : NATURAL := 10_000;     -- 20 ms par palier d'accélération
    BLOCAGE_CYCLES_G      : NATURAL := 150_000;    -- 300 ms de chute = bloqué
    BELIER_RECUL_CYCLES_G : NATURAL := 75_000      -- 150 ms de recul
  );
  PORT (
    clk            : IN  STD_LOGIC;                      -- horloge système 500 kHz
    rst_b          : IN  STD_LOGIC;                      -- reset asynchrone, actif à '0'
    actif          : IN  STD_LOGIC;                      -- mode combat sélectionné
    adv_gauche     : IN  STD_LOGIC;                      -- adversaire vu à gauche
    adv_droit      : IN  STD_LOGIC;                      -- adversaire vu à droite
    bordure        : IN  STD_LOGIC;                      -- bord du Dohyo détecté
    sol_noir       : IN  STD_LOGIC_VECTOR(4 DOWNTO 0);   -- capteurs sol, '1' = noir
    batt_vide      : IN  STD_LOGIC;                      -- batterie vide
    code_batterie  : IN  UNSIGNED(11 DOWNTO 0);          -- tension piles (code ADC)
    avance_gauche  : OUT STD_LOGIC;                      -- roue gauche : '1' avance
    avance_droite  : OUT STD_LOGIC;                      -- roue droite : '1' avance
    vitesse_gauche : OUT UNSIGNED(6 DOWNTO 0);           -- vitesse roue gauche (%)
    vitesse_droite : OUT UNSIGNED(6 DOWNTO 0)            -- vitesse roue droite (%)
  );
END ENTITY fsm_combat;

ARCHITECTURE fsm_combat_arch OF fsm_combat IS

  -- États du diagramme du cahier des charges (codage laissé au synthétiseur).
  TYPE t_etat_combat IS (POWER_ON, ATTENTE_5S, RECHERCHE_ADVERSAIRE,
                         ATTAQUE_ADVERSAIRE, EVITEMENT_BORDURE, ARRET);
  SIGNAL etat : t_etat_combat;

  -- Compteur de la machine à états, selon l'état : durée de l'attente de
  -- 5 s, position dans l'arc en cours (RECHERCHE), durée du pivot
  -- (EVITEMENT, 0 = encore en phase de recul). Plage large, suffisante pour
  -- chacun de ces usages.
  SIGNAL compteur : NATURAL RANGE 0 TO ATTENTE_CYCLES_G + PIVOT_CYCLES_G
                                       + ARC_CYCLES_G;

  -- Côté vers lequel tourner : '1' = droite, '0' = gauche. Mis à jour quand
  -- un seul capteur voit l'adversaire, en arrivant au bord, et à la fin de
  -- chaque arc de recherche.
  SIGNAL tourner_droite : STD_LOGIC;

  -- Adversaire vu par au moins un des deux capteurs.
  SIGNAL adversaire : STD_LOGIC;

  -- Rampe de la charge : vitesse du moment et durée du palier en cours.
  SIGNAL vitesse_charge : UNSIGNED(6 DOWNTO 0);
  SIGNAL duree_palier   : NATURAL RANGE 0 TO RAMPE_CYCLES_G;

  -- Profil de vitesse de l'arc en cours : 0 au début et à la fin de l'arc,
  -- AMPLITUDE_ARC au milieu ; duree_pas compte les cycles entre deux pas
  -- de 1 %.
  CONSTANT AMPLITUDE_ARC : NATURAL := 15;     -- roue extérieure de 85 à 100 %
  CONSTANT PAS_ARC       : NATURAL := ARC_CYCLES_G / (2 * AMPLITUDE_ARC);
  SIGNAL profil_arc      : NATURAL RANGE 0 TO AMPLITUDE_ARC;
  SIGNAL duree_pas       : NATURAL RANGE 0 TO PAS_ARC;
  SIGNAL vitesse_arc     : UNSIGNED(6 DOWNTO 0);   -- roue extérieure de l'arc

  -- Pause moteurs coupés en arrivant au bord, avant le recul.
  SIGNAL duree_frein : NATURAL RANGE 0 TO FREIN_CYCLES_G;
  SIGNAL frein       : STD_LOGIC;

  -- Bélier : tension au repos (relevée pendant l'attente de 5 s), recul en
  -- cours, et cycles passés en chute de tension ou en recul.
  SIGNAL code_repos   : NATURAL RANGE 0 TO 4095;
  SIGNAL belier_recul : STD_LOGIC;
  SIGNAL duree_belier : NATURAL RANGE 0 TO BLOCAGE_CYCLES_G + BELIER_RECUL_CYCLES_G;

  -- Chute de tension qui signale le blocage (CALIBRATION) : 1,0 V aux
  -- bornes des piles, soit 1,0 / 3 x 4096 / 3,3 = 414 codes ADC.
  CONSTANT CHUTE_BLOCAGE : NATURAL := 414;

  -- Commandes décodées : pivot sur place (fin de l'évitement), recul des
  -- deux roues (évitement ou bélier), visée vers un adversaire vu d'un seul
  -- côté.
  SIGNAL pivot        : STD_LOGIC;
  SIGNAL recul        : STD_LOGIC;
  SIGNAL viser_gauche : STD_LOGIC;
  SIGNAL viser_droite : STD_LOGIC;

  -- Vitesses en % (CALIBRATION).
  CONSTANT VITESSE_ARRET     : UNSIGNED(6 DOWNTO 0) := TO_UNSIGNED(0, 7);
  -- Arcs de recherche. Le pivot sur place (40 à 90 %) tournait trop vite
  -- pour les capteurs IR ou pas du tout. En arc, le robot tourne lentement
  -- en avançant. Écart entre les roues plus grand = arc plus serré.
  -- 75/35 %, 55-95/35 %, 70-100/50 % : arcs trop serrés (demi-cercles) et
  -- trop lents. Roue extérieure de 85 % (début et fin de l'arc) à 100 %
  -- (milieu), roue intérieure à 70 % : longs arcs larges et rapides.
  -- VITESSE_ARC_MIN est un entier : on lui ajoute profil_arc.
  CONSTANT VITESSE_ARC_MIN   : NATURAL := 85;
  CONSTANT VITESSE_ARC_INT   : UNSIGNED(6 DOWNTO 0) := TO_UNSIGNED(70, 7);
  -- Pivot de visée vers un adversaire vu d'un seul côté. Roue de ce côté à
  -- mi-vitesse : le moteur calait ; 65 % et 75 % : trop lent.
  CONSTANT VITESSE_VISEE     : UNSIGNED(6 DOWNTO 0) := TO_UNSIGNED(85, 7);
  -- Départ de la charge : 50 % trop mou ; 100 % d'un coup : le robot se
  -- cabre. 75 % puis la rampe jusqu'à 100 % en 60 ms.
  CONSTANT VITESSE_ATTAQUE_DEPART : UNSIGNED(6 DOWNTO 0) := TO_UNSIGNED(75, 7);
  CONSTANT VITESSE_ATTAQUE   : UNSIGNED(6 DOWNTO 0) := TO_UNSIGNED(100, 7);  -- poussée maximale
  -- Recul au bord : 100 % juste après la marche avant à fond faisait
  -- redémarrer la carte (pic de courant) : 80 %, après la pause.
  CONSTANT VITESSE_RECUL     : UNSIGNED(6 DOWNTO 0) := TO_UNSIGNED(80, 7);
  CONSTANT VITESSE_DEMI_TOUR : UNSIGNED(6 DOWNTO 0) := TO_UNSIGNED(90, 7);   -- pivot après le recul

BEGIN

  adversaire <= adv_gauche OR adv_droit;

  ------------------------------------------------------------------------------
  -- Machine à états : état suivant, compteur, côté où tourner.
  ------------------------------------------------------------------------------
  sequencement : PROCESS (clk, rst_b)
  BEGIN
    IF rst_b = '0' THEN
      -- Reset : robot immobile, en attente de l'ordre de combat.
      etat           <= POWER_ON;
      compteur       <= 0;
      tourner_droite <= '1';
      code_repos     <= 0;
    ELSIF RISING_EDGE(clk) THEN

      -- Le compteur ne sert pas dans POWER_ON, ATTAQUE ni ARRET : il y reste
      -- à zéro. Chaque transition vers un état qui l'utilise le remet à 0.
      IF etat = POWER_ON OR etat = ATTAQUE_ADVERSAIRE OR etat = ARRET THEN
        compteur <= 0;
      END IF;

      IF etat = ARRET OR batt_vide = '1' THEN
        -- Batterie vide : arrêt définitif, seul le reset en fait sortir.
        etat <= ARRET;
      ELSIF actif = '0' THEN
        -- Le PC a quitté le mode combat : retour au repos.
        etat <= POWER_ON;
      ELSE
        CASE etat IS

          WHEN POWER_ON =>
            -- Mode combat demandé : début du compte à rebours de 5 s.
            etat <= ATTENTE_5S;

          WHEN ATTENTE_5S =>
            -- Le robot ne bouge pas pendant 5 s (règlement), puis cherche.
            -- Moteurs arrêtés : on relève la tension des piles au repos,
            -- référence du bélier.
            code_repos <= TO_INTEGER(code_batterie);
            IF compteur = ATTENTE_CYCLES_G - 1 THEN
              etat     <= RECHERCHE_ADVERSAIRE;
              compteur <= 0;
            ELSE
              compteur <= compteur + 1;
            END IF;

          WHEN RECHERCHE_ADVERSAIRE =>
            IF bordure = '1' THEN
              -- Compteur à 0 : l'évitement commence (pause puis recul).
              etat     <= EVITEMENT_BORDURE;
              compteur <= 0;
            ELSIF adversaire = '1' THEN
              etat <= ATTAQUE_ADVERSAIRE;
            ELSIF compteur = ARC_CYCLES_G - 1 THEN
              -- Arc terminé sans rien voir : arc suivant de l'autre côté.
              compteur       <= 0;
              tourner_droite <= NOT tourner_droite;
            ELSE
              compteur <= compteur + 1;
            END IF;

          WHEN ATTAQUE_ADVERSAIRE =>
            -- Mémorise le côté où l'adversaire est vu seul : s'il sort du
            -- champ, la recherche repart de ce côté.
            IF adv_gauche = '1' AND adv_droit = '0' THEN
              tourner_droite <= '0';
            ELSIF adv_droit = '1' AND adv_gauche = '0' THEN
              tourner_droite <= '1';
            END IF;
            IF bordure = '1' THEN
              -- L'évitement commence (pause puis recul).
              etat <= EVITEMENT_BORDURE;
            ELSIF adversaire = '0' THEN
              -- Un arc complet repart du côté mémorisé.
              etat <= RECHERCHE_ADVERSAIRE;
            END IF;

          WHEN EVITEMENT_BORDURE =>
            IF bordure = '1' THEN
              -- Phase de recul (bordure vue ou encore maintenue). Tant qu'un
              -- capteur voit le bord clair, on choisit le côté du pivot qui
              -- suivra : à gauche si seul le côté droit voit le bord, à
              -- droite sinon (bord à gauche ou droit devant).
              -- Pendant le maintien (tout est redevenu noir), le choix reste.
              compteur <= 0;
              IF sol_noir /= "11111" THEN
                IF sol_noir(4) = '1' AND sol_noir(3) = '1'
                   AND (sol_noir(1) = '0' OR sol_noir(0) = '0') THEN
                  tourner_droite <= '0';
                ELSE
                  tourner_droite <= '1';
                END IF;
              END IF;
            ELSIF compteur = PIVOT_CYCLES_G THEN
              -- Recul et pivot terminés : face au centre, on cherche.
              etat     <= RECHERCHE_ADVERSAIRE;
              compteur <= 0;
            ELSE
              -- Phase de pivot (compteur de 1 à PIVOT_CYCLES_G).
              compteur <= compteur + 1;
            END IF;

          WHEN ARRET =>
            etat <= ARRET;

        END CASE;
      END IF;
    END IF;
  END PROCESS sequencement;

  ------------------------------------------------------------------------------
  -- Rampe de la charge : accélération exponentielle. À la fin de chaque
  -- palier, la vitesse augmente d'un huitième d'elle-même (décalage de 3
  -- bits), plafonnée à VITESSE_ATTAQUE. Hors attaque et pendant le recul du
  -- bélier, elle revient à la vitesse de départ.
  ------------------------------------------------------------------------------
  rampe_charge : PROCESS (clk, rst_b)
  BEGIN
    IF rst_b = '0' THEN
      vitesse_charge <= VITESSE_ATTAQUE_DEPART;
      duree_palier   <= 0;
    ELSIF RISING_EDGE(clk) THEN
      IF etat /= ATTAQUE_ADVERSAIRE OR belier_recul = '1' THEN
        vitesse_charge <= VITESSE_ATTAQUE_DEPART;
        duree_palier   <= 0;
      ELSIF duree_palier = RAMPE_CYCLES_G - 1 THEN
        duree_palier <= 0;
        IF vitesse_charge >= VITESSE_ATTAQUE - SHIFT_RIGHT(vitesse_charge, 3) THEN
          vitesse_charge <= VITESSE_ATTAQUE;
        ELSE
          vitesse_charge <= vitesse_charge + SHIFT_RIGHT(vitesse_charge, 3);
        END IF;
      ELSE
        duree_palier <= duree_palier + 1;
      END IF;
    END IF;
  END PROCESS rampe_charge;

  ------------------------------------------------------------------------------
  -- Profil de vitesse des arcs : +1 % tous les PAS_ARC cycles sur la
  -- première moitié de l'arc, -1 % sur la seconde. Repart de 0 au début de
  -- chaque arc et hors recherche.
  ------------------------------------------------------------------------------
  profil_des_arcs : PROCESS (clk, rst_b)
  BEGIN
    IF rst_b = '0' THEN
      profil_arc <= 0;
      duree_pas  <= 0;
    ELSIF RISING_EDGE(clk) THEN
      IF etat /= RECHERCHE_ADVERSAIRE OR compteur = ARC_CYCLES_G - 1 THEN
        profil_arc <= 0;
        duree_pas  <= 0;
      ELSIF duree_pas = PAS_ARC - 1 THEN
        duree_pas <= 0;
        IF compteur < ARC_CYCLES_G / 2 THEN
          IF profil_arc < AMPLITUDE_ARC THEN
            profil_arc <= profil_arc + 1;
          END IF;
        ELSIF profil_arc > 0 THEN
          profil_arc <= profil_arc - 1;
        END IF;
      ELSE
        duree_pas <= duree_pas + 1;
      END IF;
    END IF;
  END PROCESS profil_des_arcs;

  ------------------------------------------------------------------------------
  -- Pause au bord : comptée depuis l'entrée dans l'évitement. Si le bord
  -- revient pendant le pivot, on reste dans l'évitement : pas de nouvelle
  -- pause.
  ------------------------------------------------------------------------------
  pause_bord : PROCESS (clk, rst_b)
  BEGIN
    IF rst_b = '0' THEN
      duree_frein <= 0;
    ELSIF RISING_EDGE(clk) THEN
      IF etat /= EVITEMENT_BORDURE THEN
        duree_frein <= 0;
      ELSIF duree_frein < FREIN_CYCLES_G THEN
        duree_frein <= duree_frein + 1;
      END IF;
    END IF;
  END PROCESS pause_bord;

  ------------------------------------------------------------------------------
  -- Bélier : pendant une charge de face, tension effondrée pendant
  -- BLOCAGE_CYCLES_G = robot bloqué. Il recule alors pendant
  -- BELIER_RECUL_CYCLES_G, puis la charge reprend (la rampe repart de la
  -- vitesse de départ).
  ------------------------------------------------------------------------------
  belier : PROCESS (clk, rst_b)
  BEGIN
    IF rst_b = '0' THEN
      belier_recul <= '0';
      duree_belier <= 0;
    ELSIF RISING_EDGE(clk) THEN
      IF etat /= ATTAQUE_ADVERSAIRE THEN
        belier_recul <= '0';
        duree_belier <= 0;
      ELSIF belier_recul = '1' THEN
        -- Recul en cours.
        IF duree_belier = BELIER_RECUL_CYCLES_G - 1 THEN
          belier_recul <= '0';
          duree_belier <= 0;
        ELSE
          duree_belier <= duree_belier + 1;
        END IF;
      ELSIF adv_gauche = '1' AND adv_droit = '1'
            AND TO_INTEGER(code_batterie) + CHUTE_BLOCAGE < code_repos THEN
        -- Charge de face et tension effondrée : les moteurs forcent.
        IF duree_belier = BLOCAGE_CYCLES_G - 1 THEN
          belier_recul <= '1';
          duree_belier <= 0;
        ELSE
          duree_belier <= duree_belier + 1;
        END IF;
      ELSE
        -- Pas de blocage : le décompte repart de zéro.
        duree_belier <= 0;
      END IF;
    END IF;
  END PROCESS belier;

  ------------------------------------------------------------------------------
  -- Sorties, décodées depuis l'état et les registres.
  ------------------------------------------------------------------------------
  -- Roue extérieure de l'arc de recherche : vitesse "sinusoïdale".
  vitesse_arc <= TO_UNSIGNED(VITESSE_ARC_MIN + profil_arc, 7);

  -- Pause moteurs coupés au début de l'évitement.
  frein <= '1' WHEN etat = EVITEMENT_BORDURE AND duree_frein < FREIN_CYCLES_G
           ELSE '0';

  -- Pivot sur place : après le recul de l'évitement (compteur > 0).
  pivot <= '1' WHEN etat = EVITEMENT_BORDURE AND compteur /= 0 ELSE '0';

  -- Recul des deux roues : début de l'évitement (compteur à 0), ou recul
  -- du bélier pendant l'attaque.
  recul <= '1' WHEN (etat = EVITEMENT_BORDURE AND compteur = 0)
                 OR (etat = ATTAQUE_ADVERSAIRE AND belier_recul = '1')
           ELSE '0';

  -- Visée : en attaque, adversaire vu par un seul des deux capteurs (sauf
  -- pendant le recul du bélier).
  viser_gauche <= '1' WHEN etat = ATTAQUE_ADVERSAIRE AND belier_recul = '0'
                       AND adv_gauche = '1' AND adv_droit = '0'
                  ELSE '0';
  viser_droite <= '1' WHEN etat = ATTAQUE_ADVERSAIRE AND belier_recul = '0'
                       AND adv_droit = '1' AND adv_gauche = '0'
                  ELSE '0';

  -- Sens : en pivot (fin d'évitement ou visée), la roue du côté où l'on
  -- tourne recule ; pendant un recul, les deux roues reculent ; sinon
  -- (arcs de recherche compris), marche avant.
  avance_gauche <= '0' WHEN (pivot = '1' AND tourner_droite = '0')
                         OR viser_gauche = '1' OR recul = '1'
                   ELSE '1';
  avance_droite <= '0' WHEN (pivot = '1' AND tourner_droite = '1')
                         OR viser_droite = '1' OR recul = '1'
                   ELSE '1';

  -- Vitesses, par priorité : pause au bord (moteurs coupés) ; arc de
  -- recherche (roue extérieure = la gauche quand on tourne à droite) ;
  -- recul (évitement ou bélier) ; visée ; charge en accélération ; pivot
  -- après le recul ; sinon arrêt.
  vitesse_gauche <= VITESSE_ARRET     WHEN frein = '1' ELSE
                    vitesse_arc       WHEN etat = RECHERCHE_ADVERSAIRE AND tourner_droite = '1' ELSE
                    VITESSE_ARC_INT   WHEN etat = RECHERCHE_ADVERSAIRE ELSE
                    VITESSE_RECUL     WHEN recul = '1' ELSE
                    VITESSE_VISEE     WHEN viser_gauche = '1' OR viser_droite = '1' ELSE
                    vitesse_charge    WHEN etat = ATTAQUE_ADVERSAIRE ELSE
                    VITESSE_DEMI_TOUR WHEN etat = EVITEMENT_BORDURE ELSE
                    VITESSE_ARRET;
  vitesse_droite <= VITESSE_ARRET     WHEN frein = '1' ELSE
                    vitesse_arc       WHEN etat = RECHERCHE_ADVERSAIRE AND tourner_droite = '0' ELSE
                    VITESSE_ARC_INT   WHEN etat = RECHERCHE_ADVERSAIRE ELSE
                    VITESSE_RECUL     WHEN recul = '1' ELSE
                    VITESSE_VISEE     WHEN viser_gauche = '1' OR viser_droite = '1' ELSE
                    vitesse_charge    WHEN etat = ATTAQUE_ADVERSAIRE ELSE
                    VITESSE_DEMI_TOUR WHEN etat = EVITEMENT_BORDURE ELSE
                    VITESSE_ARRET;

END ARCHITECTURE fsm_combat_arch;
