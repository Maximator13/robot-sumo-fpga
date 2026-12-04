--------------------------------------------------------------------------------
-- Fichier      : detection_capteurs.vhd
-- Entité       : detection_capteurs
-- Projet       : Robot SUMO, DE0-Nano (Cyclone IV EP4CE22F17C6N)
-- Description  : Transforme les mesures des capteurs en informations simples
--                pour les machines à états : sol noir ou clair sous chacun
--                des 5 capteurs de sol, bord du Dohyo ("bordure"), présence
--                d'un adversaire (capteurs infrarouges), tension batterie.
-- Principe     : Horloge système 500 kHz.
--                - Les mesures de l'ADC arrivent du domaine 50 MHz : elles
--                  sont d'abord recopiées dans des registres 500 kHz, pour
--                  travailler sur des valeurs stables.
--                - Sol : le noir réfléchit peu, le code ADC monte. Chaque
--                  capteur passe par un trigger de Schmitt (hystérésis) :
--                  noir au-dessus de SEUIL_NOIR_G, blanc en dessous de
--                  SEUIL_BLANC_G, couleur précédente gardée entre les deux.
--                  Un seuil unique (tout ou rien) faisait osciller la sortie
--                  quand le capteur est au bord de la ligne, d'où des
--                  à-coups des moteurs.
--                - Bordure : '1' dès qu'un des 5 capteurs voit clair (bord
--                  beige du Dohyo). Un décompteur la maintient à '1' encore
--                  BORDURE_MAINTIEN_CYCLES_G cycles après le retour au noir :
--                  c'est la durée du recul du robot.
--                - Adversaire : les capteurs infrarouges (sortie '0' si
--                  obstacle) sont asynchrones ; ils passent par 2 bascules de
--                  synchronisation et restent séparés (gauche, droit) pour
--                  que le combat sache de quel côté tourner. Chaque côté est
--                  maintenu à '1' ADV_MAINTIEN_CYCLES_G cycles après la
--                  dernière détection : à distance, la sortie du capteur
--                  décroche par instants, et sans ce maintien le robot
--                  quitterait l'attaque et repartirait en recherche.
--                Toutes les sorties sont des bascules.
-- Entrées      : clk, rst_b      : horloge 500 kHz, reset asynchrone actif à '0'.
--                ch_batterie     : mesure ADC de la batterie (voie 0).
--                ch_sol_*        : mesures ADC des 5 capteurs de sol.
--                ir_gauche_b, ir_droit_b : capteurs d'obstacle, '0' = obstacle.
-- Sorties      : sol_noir      : '1' = noir ; bit 4 = gauche, 3 = centre
--                                gauche, 2 = centre, 1 = centre droit, 0 = droit.
--                bordure       : bord du Dohyo détecté (maintenu).
--                adv_gauche    : adversaire vu par le capteur IR gauche.
--                adv_droit     : adversaire vu par le capteur IR droit.
--                code_batterie : code ADC de la batterie (0 à 4095).
-- Génériques   : BORDURE_MAINTIEN_CYCLES_G : maintien de la bordure en
--                cycles (150 000 = 300 ms à 500 kHz).
--                ADV_MAINTIEN_CYCLES_G : maintien de la détection de
--                l'adversaire en cycles (50 000 = 100 ms, CALIBRATION).
--                SEUIL_NOIR_G, SEUIL_BLANC_G : seuils haut et bas du trigger
--                de Schmitt en code ADC (2200 et 1900, à calibrer sur le
--                robot : SEUIL_NOIR_G sous le code du noir le plus clair,
--                SEUIL_BLANC_G au-dessus du code du blanc le plus sombre).
--------------------------------------------------------------------------------
LIBRARY IEEE;
USE IEEE.STD_LOGIC_1164.ALL;
USE IEEE.NUMERIC_STD.ALL;

ENTITY detection_capteurs IS
  GENERIC (
    BORDURE_MAINTIEN_CYCLES_G : NATURAL := 150_000;   -- 300 ms à 500 kHz
    ADV_MAINTIEN_CYCLES_G     : NATURAL := 50_000;    -- 100 ms à 500 kHz
    -- Trigger de Schmitt (CALIBRATION) : deux seuils autour de l'ancien
    -- seuil unique 2048, écart de 300 codes (environ 0,24 V). Réglé sur la
    -- piste : 400 codes supprimaient les à-coups mais retardaient les
    -- capteurs (zigzag) ; 200 codes laissaient des à-coups dans les
    -- virages serrés.
    SEUIL_NOIR_G              : NATURAL := 2200;      -- passe au noir au-dessus
    SEUIL_BLANC_G             : NATURAL := 1900       -- repasse au blanc en dessous
  );
  PORT (
    clk                 : IN  STD_LOGIC;                       -- horloge système 500 kHz
    rst_b               : IN  STD_LOGIC;                       -- reset asynchrone, actif à '0'
    ch_batterie         : IN  STD_LOGIC_VECTOR(11 DOWNTO 0);   -- voie 0 : batterie
    ch_sol_centre_gauche: IN  STD_LOGIC_VECTOR(11 DOWNTO 0);   -- voie 1
    ch_sol_centre       : IN  STD_LOGIC_VECTOR(11 DOWNTO 0);   -- voie 2
    ch_sol_centre_droit : IN  STD_LOGIC_VECTOR(11 DOWNTO 0);   -- voie 3
    ch_sol_gauche       : IN  STD_LOGIC_VECTOR(11 DOWNTO 0);   -- voie 4
    ch_sol_droit        : IN  STD_LOGIC_VECTOR(11 DOWNTO 0);   -- voie 5
    ir_gauche_b         : IN  STD_LOGIC;                       -- obstacle à gauche si '0'
    ir_droit_b          : IN  STD_LOGIC;                       -- obstacle à droite si '0'
    sol_noir            : OUT STD_LOGIC_VECTOR(4 DOWNTO 0);    -- '1' = noir sous le capteur
    bordure             : OUT STD_LOGIC;                       -- bord du Dohyo détecté
    adv_gauche          : OUT STD_LOGIC;                       -- adversaire vu à gauche
    adv_droit           : OUT STD_LOGIC;                       -- adversaire vu à droite
    code_batterie       : OUT UNSIGNED(11 DOWNTO 0)            -- tension batterie (code ADC)
  );
END ENTITY detection_capteurs;

ARCHITECTURE detection_capteurs_arch OF detection_capteurs IS

  -- Copies des mesures dans le domaine 500 kHz.
  SIGNAL batterie_reg      : UNSIGNED(11 DOWNTO 0);
  SIGNAL gauche_reg        : UNSIGNED(11 DOWNTO 0);
  SIGNAL centre_gauche_reg : UNSIGNED(11 DOWNTO 0);
  SIGNAL centre_reg        : UNSIGNED(11 DOWNTO 0);
  SIGNAL centre_droit_reg  : UNSIGNED(11 DOWNTO 0);
  SIGNAL droit_reg         : UNSIGNED(11 DOWNTO 0);

  -- Sorties sol et bordure, et cycles de maintien restants.
  SIGNAL sol_noir_reg : STD_LOGIC_VECTOR(4 DOWNTO 0);
  SIGNAL bordure_reg  : STD_LOGIC;
  SIGNAL maintien     : NATURAL RANGE 0 TO BORDURE_MAINTIEN_CYCLES_G;

  -- Synchronisation des capteurs IR (1re bascule, niveau brut).
  SIGNAL ir_gauche_sync_b : STD_LOGIC;
  SIGNAL ir_droit_sync_b  : STD_LOGIC;
  SIGNAL adv_gauche_reg   : STD_LOGIC;
  SIGNAL adv_droit_reg    : STD_LOGIC;
  -- 2e bascule de synchronisation (niveau synchronisé, '0' = obstacle).
  SIGNAL ir_gauche_sync2_b : STD_LOGIC;
  SIGNAL ir_droit_sync2_b  : STD_LOGIC;
  -- Cycles de maintien restants de chaque côté.
  SIGNAL maintien_g : NATURAL RANGE 0 TO ADV_MAINTIEN_CYCLES_G;
  SIGNAL maintien_d : NATURAL RANGE 0 TO ADV_MAINTIEN_CYCLES_G;

BEGIN

  ------------------------------------------------------------------------------
  -- Recopie des mesures, couleur du sol et bordure.
  ------------------------------------------------------------------------------
  traitement_sol : PROCESS (clk, rst_b)
    VARIABLE noir : STD_LOGIC_VECTOR(4 DOWNTO 0);   -- couleur calculée ce cycle
  BEGIN
    IF rst_b = '0' THEN
      -- Reset : aucune mesure. Par prudence, le robot se considère au bord
      -- tant qu'il n'a pas vu du noir sous ses 5 capteurs.
      batterie_reg      <= (OTHERS => '0');
      gauche_reg        <= (OTHERS => '0');
      centre_gauche_reg <= (OTHERS => '0');
      centre_reg        <= (OTHERS => '0');
      centre_droit_reg  <= (OTHERS => '0');
      droit_reg         <= (OTHERS => '0');
      sol_noir_reg      <= (OTHERS => '0');
      bordure_reg       <= '1';
      maintien          <= 0;
    ELSIF RISING_EDGE(clk) THEN
      -- Mesures du domaine 50 MHz figées pour tout le cycle.
      batterie_reg      <= UNSIGNED(ch_batterie);
      gauche_reg        <= UNSIGNED(ch_sol_gauche);
      centre_gauche_reg <= UNSIGNED(ch_sol_centre_gauche);
      centre_reg        <= UNSIGNED(ch_sol_centre);
      centre_droit_reg  <= UNSIGNED(ch_sol_centre_droit);
      droit_reg         <= UNSIGNED(ch_sol_droit);

      -- Couleur du sol sous chaque capteur, '1' = noir, avec hystérésis
      -- (trigger de Schmitt) : un capteur passe au noir au-dessus de
      -- SEUIL_NOIR_G, repasse au blanc en dessous de SEUIL_BLANC_G, et
      -- garde sa couleur précédente entre les deux. Sur le bord de la
      -- ligne, la mesure bruitée ne fait donc plus osciller la sortie.
      noir := sol_noir_reg;
      IF    gauche_reg        > SEUIL_NOIR_G  THEN noir(4) := '1';
      ELSIF gauche_reg        < SEUIL_BLANC_G THEN noir(4) := '0'; END IF;
      IF    centre_gauche_reg > SEUIL_NOIR_G  THEN noir(3) := '1';
      ELSIF centre_gauche_reg < SEUIL_BLANC_G THEN noir(3) := '0'; END IF;
      IF    centre_reg        > SEUIL_NOIR_G  THEN noir(2) := '1';
      ELSIF centre_reg        < SEUIL_BLANC_G THEN noir(2) := '0'; END IF;
      IF    centre_droit_reg  > SEUIL_NOIR_G  THEN noir(1) := '1';
      ELSIF centre_droit_reg  < SEUIL_BLANC_G THEN noir(1) := '0'; END IF;
      IF    droit_reg         > SEUIL_NOIR_G  THEN noir(0) := '1';
      ELSIF droit_reg         < SEUIL_BLANC_G THEN noir(0) := '0'; END IF;
      sol_noir_reg <= noir;

      -- Bordure, calculée sur la même couleur.
      IF noir /= "11111" THEN
        -- Un capteur voit clair : bord du Dohyo, le maintien repart.
        bordure_reg <= '1';
        maintien    <= BORDURE_MAINTIEN_CYCLES_G;
      ELSIF maintien /= 0 THEN
        -- Tout est noir mais le maintien continue (le robot recule encore).
        maintien    <= maintien - 1;
      ELSE
        -- Tout est noir depuis assez longtemps : le robot est sur le Dohyo.
        bordure_reg <= '0';
      END IF;
    END IF;
  END PROCESS traitement_sol;

  ------------------------------------------------------------------------------
  -- Capteurs d'obstacle : 2 bascules de synchronisation (anti-métastabilité),
  -- puis maintien de la détection de chaque côté.
  ------------------------------------------------------------------------------
  synchronisation_ir : PROCESS (clk, rst_b)
  BEGIN
    IF rst_b = '0' THEN
      ir_gauche_sync_b  <= '1';
      ir_droit_sync_b   <= '1';
      ir_gauche_sync2_b <= '1';
      ir_droit_sync2_b  <= '1';
      adv_gauche_reg    <= '0';
      adv_droit_reg     <= '0';
      maintien_g        <= 0;
      maintien_d        <= 0;
    ELSIF RISING_EDGE(clk) THEN
      -- 1re bascule : échantillonne les signaux asynchrones.
      ir_gauche_sync_b  <= ir_gauche_b;
      ir_droit_sync_b   <= ir_droit_b;
      -- 2e bascule : niveau stable, utilisable par la logique.
      ir_gauche_sync2_b <= ir_gauche_sync_b;
      ir_droit_sync2_b  <= ir_droit_sync_b;

      -- Côté gauche : '1' dès que le capteur voit l'obstacle, et encore
      -- ADV_MAINTIEN_CYCLES_G cycles après qu'il l'a perdu.
      IF ir_gauche_sync2_b = '0' THEN
        adv_gauche_reg <= '1';
        maintien_g     <= ADV_MAINTIEN_CYCLES_G;
      ELSIF maintien_g /= 0 THEN
        maintien_g     <= maintien_g - 1;
      ELSE
        adv_gauche_reg <= '0';
      END IF;

      -- Côté droit : même principe.
      IF ir_droit_sync2_b = '0' THEN
        adv_droit_reg <= '1';
        maintien_d    <= ADV_MAINTIEN_CYCLES_G;
      ELSIF maintien_d /= 0 THEN
        maintien_d    <= maintien_d - 1;
      ELSE
        adv_droit_reg <= '0';
      END IF;
    END IF;
  END PROCESS synchronisation_ir;

  -- Sorties : directement les bascules.
  sol_noir      <= sol_noir_reg;
  bordure       <= bordure_reg;
  adv_gauche    <= adv_gauche_reg;
  adv_droit     <= adv_droit_reg;
  code_batterie <= batterie_reg;

END ARCHITECTURE detection_capteurs_arch;
