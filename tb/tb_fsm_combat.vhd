--------------------------------------------------------------------------------
-- Fichier      : tb_fsm_combat.vhd
-- Entité       : tb_fsm_combat
-- Projet       : Robot SUMO, DE0-Nano (Cyclone IV EP4CE22F17C6N)
-- Description  : Banc de test auto-vérifiant de la machine à états du combat.
-- Principe     : Horloge 500 kHz, attente réduite à 20 cycles, pivot après
--                le recul réduit à 10 cycles. On parcourt les transitions du
--                diagramme du cahier des charges en vérifiant à chaque fois
--                le sens et la vitesse des roues : arrêt hors combat, attente
--                immobile, recherche (arcs de cercle, côté inversé à
--                chaque arc, roue extérieure qui accélère jusqu'au milieu
--                de l'arc puis ralentit), attaque de face avec son accélération
--                exponentielle (75, 84, 94, 100 %), visée (pivot sur
--                place vers un adversaire vu d'un seul côté), bélier (recul
--                puis nouvelle charge quand la tension des piles s'effondre
--                pendant la charge), recherche du côté où l'adversaire a disparu, recul au
--                bord puis pivot à l'opposé du bord, retour au repos si le
--                mode est quitté, arrêt définitif si la batterie est vide.
--                "TEST OK" seulement si 0 échec.
-- Entrées      : aucune (banc de test)
-- Sorties      : aucune (banc de test)
-- Génériques   : aucun
--------------------------------------------------------------------------------
LIBRARY IEEE;
USE IEEE.STD_LOGIC_1164.ALL;
USE IEEE.NUMERIC_STD.ALL;

ENTITY tb_fsm_combat IS
END ENTITY tb_fsm_combat;

ARCHITECTURE tb_fsm_combat_arch OF tb_fsm_combat IS

  CONSTANT ATTENTE_SIM : NATURAL := 20;   -- attente avant combat (40 µs)
  CONSTANT PIVOT_SIM   : NATURAL := 10;   -- pivot après le recul (20 µs)
  CONSTANT FREIN_SIM   : NATURAL := 3;    -- pause au bord avant le recul (6 µs)
  CONSTANT ARC_SIM     : NATURAL := 120;  -- arc de recherche (240 µs, pas de 2 cycles)
  CONSTANT RAMPE_SIM   : NATURAL := 4;    -- palier d'accélération (8 µs)
  CONSTANT BLOCAGE_SIM : NATURAL := 6;    -- chute de tension = blocage (12 µs)
  CONSTANT BELIER_SIM  : NATURAL := 5;    -- recul du bélier (10 µs)

  SIGNAL clk        : STD_LOGIC := '0';
  SIGNAL rst_b      : STD_LOGIC := '0';
  SIGNAL actif      : STD_LOGIC := '0';
  SIGNAL adv_g      : STD_LOGIC := '0';
  SIGNAL adv_d      : STD_LOGIC := '0';
  SIGNAL bordure    : STD_LOGIC := '0';
  SIGNAL sol_noir   : STD_LOGIC_VECTOR(4 DOWNTO 0) := "11111";
  SIGNAL batt_vide  : STD_LOGIC := '0';
  -- Tension des piles : 3200 (environ 8,4 V) au repos.
  SIGNAL code       : UNSIGNED(11 DOWNTO 0) := TO_UNSIGNED(3200, 12);
  SIGNAL avance_g, avance_d   : STD_LOGIC;
  SIGNAL vitesse_g, vitesse_d : UNSIGNED(6 DOWNTO 0);
  SIGNAL fin_simu   : BOOLEAN := FALSE;

BEGIN

  u_fsm : ENTITY WORK.fsm_combat
    GENERIC MAP (ATTENTE_CYCLES_G => ATTENTE_SIM, PIVOT_CYCLES_G => PIVOT_SIM,
                 FREIN_CYCLES_G => FREIN_SIM,
                 ARC_CYCLES_G => ARC_SIM,
                 RAMPE_CYCLES_G => RAMPE_SIM, BLOCAGE_CYCLES_G => BLOCAGE_SIM,
                 BELIER_RECUL_CYCLES_G => BELIER_SIM)
    PORT MAP (clk => clk, rst_b => rst_b, actif => actif,
              adv_gauche => adv_g, adv_droit => adv_d,
              bordure => bordure, sol_noir => sol_noir, batt_vide => batt_vide,
              code_batterie => code,
              avance_gauche => avance_g, avance_droite => avance_d,
              vitesse_gauche => vitesse_g, vitesse_droite => vitesse_d);

  horloge : PROCESS
  BEGIN
    WHILE NOT fin_simu LOOP
      clk <= '0'; WAIT FOR 1 us;
      clk <= '1'; WAIT FOR 1 us;
    END LOOP;
    WAIT;
  END PROCESS horloge;

  verification : PROCESS
    VARIABLE nb_controles : NATURAL := 0;
    VARIABLE nb_echecs    : NATURAL := 0;

    PROCEDURE verifier (condition : BOOLEAN; message : STRING) IS
    BEGIN
      nb_controles := nb_controles + 1;
      IF NOT condition THEN
        nb_echecs := nb_echecs + 1;
        REPORT "ECHEC : " & message SEVERITY ERROR;
      END IF;
    END PROCEDURE verifier;

    PROCEDURE attendre (n : NATURAL) IS
    BEGIN
      FOR i IN 1 TO n LOOP
        WAIT UNTIL RISING_EDGE(clk);
      END LOOP;
      WAIT FOR 100 ns;
    END PROCEDURE attendre;

    -- Vérifie la commande des deux roues.
    -- Vérifie un arc de recherche : deux roues en avant, roue intérieure à
    -- 70 %, roue extérieure entre ext_min et ext_max.
    PROCEDURE arc (droite : BOOLEAN; ext_min, ext_max : NATURAL; situation : STRING) IS
      VARIABLE v_ext, v_int : NATURAL;
    BEGIN
      IF droite THEN
        v_ext := TO_INTEGER(vitesse_g); v_int := TO_INTEGER(vitesse_d);
      ELSE
        v_ext := TO_INTEGER(vitesse_d); v_int := TO_INTEGER(vitesse_g);
      END IF;
      verifier(avance_g = '1' AND avance_d = '1' AND v_int = 70
               AND v_ext >= ext_min AND v_ext <= ext_max,
               situation & " : sens " & STD_LOGIC'IMAGE(avance_g) & "/" & STD_LOGIC'IMAGE(avance_d)
               & ", vitesses " & INTEGER'IMAGE(TO_INTEGER(vitesse_g)) & "/"
               & INTEGER'IMAGE(TO_INTEGER(vitesse_d)));
    END PROCEDURE arc;

    PROCEDURE roues (ag, ad : STD_LOGIC; vg, vd : NATURAL; situation : STRING) IS
    BEGIN
      verifier(avance_g = ag AND avance_d = ad AND vitesse_g = vg AND vitesse_d = vd,
               situation & " : sens " & STD_LOGIC'IMAGE(avance_g) & "/" & STD_LOGIC'IMAGE(avance_d)
               & ", vitesses " & INTEGER'IMAGE(TO_INTEGER(vitesse_g)) & "/"
               & INTEGER'IMAGE(TO_INTEGER(vitesse_d)));
    END PROCEDURE roues;

  BEGIN
    WAIT FOR 5 us;
    rst_b <= '1';

    -- Mode combat non sélectionné : moteurs arrêtés.
    attendre(5);
    roues('1', '1', 0, 0, "hors combat");

    -- Mode combat : attente immobile, puis recherche (arc à droite).
    actif <= '1';
    attendre(ATTENTE_SIM / 2);
    roues('1', '1', 0, 0, "pendant l'attente de 5 s");
    attendre(ATTENTE_SIM);
    arc(TRUE, 85, 92, "recherche : arc à droite (début d'arc)");

    -- Adversaire vu par les deux capteurs : tout droit, en accélérant d'un
    -- huitième de la vitesse à chaque palier, jusqu'à 100 %.
    adv_g <= '1';
    adv_d <= '1';
    attendre(2);
    roues('1', '1', 75, 75, "attaque de face : vitesse de départ");
    attendre(RAMPE_SIM);
    roues('1', '1', 84, 84, "accélération : 1er palier");
    attendre(RAMPE_SIM);
    roues('1', '1', 94, 94, "accélération : 2e palier");
    attendre(5 * RAMPE_SIM);
    roues('1', '1', 100, 100, "accélération : vitesse maximale");
    attendre(3 * RAMPE_SIM);
    roues('1', '1', 100, 100, "vitesse plafonnée à 100 %");

    -- Petite chute de tension (0,5 V, en dessous de la chute de blocage) :
    -- la charge continue.
    code <= TO_UNSIGNED(3000, 12);
    attendre(BLOCAGE_SIM + 4);
    roues('1', '1', 100, 100, "petite chute de tension : charge maintenue");

    -- Bélier : tension effondrée (1,2 V sous le repos) pendant la charge,
    -- le robot est bloqué. Il recule, puis recharge depuis 75 %.
    code <= TO_UNSIGNED(2700, 12);
    attendre(BLOCAGE_SIM + 2);
    roues('0', '0', 80, 80, "bélier : recul après le blocage");
    code <= TO_UNSIGNED(3200, 12);
    attendre(BELIER_SIM - 1);
    roues('1', '1', 75, 75, "bélier : nouvelle charge depuis 75 %");
    attendre(2 * RAMPE_SIM);
    roues('1', '1', 94, 94, "bélier : la nouvelle charge accélère");

    -- Adversaire vu à gauche seulement : visée, pivot sur place à gauche.
    adv_d <= '0';
    attendre(2);
    roues('0', '1', 85, 85, "visée : adversaire à gauche");

    -- Adversaire perdu : arc à gauche, où il était.
    adv_g <= '0';
    attendre(2);
    arc(FALSE, 85, 87, "arc à gauche après la perte");

    -- Adversaire vu à droite seulement : visée, pivot sur place à droite.
    adv_d <= '1';
    attendre(2);
    roues('1', '0', 85, 85, "visée : adversaire à droite");
    -- Puis vu des deux côtés : charge, qui repart de la vitesse de départ.
    adv_g <= '1';
    attendre(1);
    roues('1', '1', 75, 75, "charge après la visée");
    adv_g <= '0';

    -- Bord vu à droite pendant l'attaque : recul (la bordure prime).
    bordure  <= '1';
    sol_noir <= "11100";
    attendre(2);
    roues('0', '0', 0, 0, "pause moteurs coupés en arrivant au bord");
    attendre(FREIN_SIM);
    roues('0', '0', 80, 80, "recul, bord à droite");

    -- Retour au noir, bordure encore maintenue : le recul continue.
    sol_noir <= "11111";
    adv_d    <= '0';
    attendre(3);
    roues('0', '0', 80, 80, "recul pendant le maintien de la bordure");

    -- Bordure relâchée : pivot à gauche (opposé au bord), adversaire ignoré.
    bordure <= '0';
    adv_g   <= '1';
    attendre(2);
    roues('0', '1', 90, 90, "pivot à gauche après le recul");
    attendre(PIVOT_SIM / 2);
    roues('0', '1', 90, 90, "pivot non interrompu par l'adversaire");

    -- Fin du pivot : recherche, qui voit l'adversaire et attaque.
    attendre(PIVOT_SIM);
    roues('0', '1', 85, 85, "visée à gauche après l'évitement");
    adv_g <= '0';
    attendre(2);
    arc(FALSE, 85, 87, "arc à gauche");

    -- Bord vu à gauche pendant la recherche : recul, puis pivot à droite.
    bordure  <= '1';
    sol_noir <= "01111";
    attendre(FREIN_SIM + 2);
    roues('0', '0', 80, 80, "recul, bord à gauche");
    sol_noir <= "11111";
    bordure  <= '0';
    attendre(2);
    roues('1', '0', 90, 90, "pivot à droite après le recul");

    -- Bord revu pendant le pivot : le recul reprend.
    bordure  <= '1';
    sol_noir <= "11011";
    attendre(2);
    roues('0', '0', 80, 80, "recul repris pendant le pivot (sans pause)");
    sol_noir <= "11111";
    bordure  <= '0';
    attendre(PIVOT_SIM + 3);
    arc(TRUE, 85, 87, "arc à droite (bord droit devant)");

    -- Vitesse sinusoïdale : la roue extérieure accélère jusqu'au milieu de
    -- l'arc, puis ralentit.
    attendre(ARC_SIM / 2 - 2);
    arc(TRUE, 97, 100, "milieu de l'arc : roue extérieure accélérée");
    attendre(ARC_SIM / 2 - 6);
    arc(TRUE, 85, 89, "fin de l'arc : roue extérieure ralentie");

    -- Rien vu pendant l'arc : arc suivant de l'autre côté (trajet en S),
    -- qui repart lentement.
    attendre(8);
    arc(FALSE, 85, 89, "arc à gauche après un arc sans adversaire");
    attendre(ARC_SIM);
    arc(TRUE, 85, 89, "puis de nouveau à droite");

    -- Bord vu pendant l'arc : recul dès le premier cycle.
    bordure  <= '1';
    sol_noir <= "11011";
    attendre(1);
    roues('0', '0', 0, 0, "pause immédiate, bord vu pendant l'arc");
    sol_noir <= "11111";
    bordure  <= '0';

    -- Le PC quitte le mode combat : arrêt.
    actif <= '0';
    attendre(2);
    roues('1', '1', 0, 0, "mode combat quitté");

    -- Batterie vide pendant le combat : arrêt définitif.
    actif <= '1';
    attendre(ATTENTE_SIM + 5);
    arc(TRUE, 85, 87, "nouvelle recherche");
    batt_vide <= '1';
    attendre(2);
    roues('1', '1', 0, 0, "batterie vide");
    batt_vide <= '0';
    adv_g     <= '1';
    adv_d     <= '1';
    attendre(10);
    roues('1', '1', 0, 0, "arrêt définitif malgré le retour de la batterie");

    -- Seul le reset fait sortir de l'arrêt.
    rst_b <= '0';
    WAIT FOR 5 us;
    rst_b <= '1';
    attendre(ATTENTE_SIM + 5);
    roues('1', '1', 75, 75, "après reset : nouveau combat (adversaire en face)");

    IF nb_echecs = 0 THEN
      REPORT "TEST OK : tb_fsm_combat (" & INTEGER'IMAGE(nb_controles) & " controles)" SEVERITY NOTE;
    ELSE
      REPORT "TEST KO : tb_fsm_combat (" & INTEGER'IMAGE(nb_echecs) & " echec(s))" SEVERITY FAILURE;
    END IF;
    fin_simu <= TRUE;
    WAIT;
  END PROCESS verification;

END ARCHITECTURE tb_fsm_combat_arch;
