# Banc d'essai du moteur Everest Mètre

Deux bancs pour juger le calcul des toits avant toute mise en ligne.

**Toits synthétiques** (`synth.js`, `bench.js`) : 16 formes de géométrie exacte (deux-pans, croupe, L, T, décrochés en
hauteur et en plan, appentis, lucarnes + cheminée, extension toit plat, villa complexe, mitoyen), chacune en trois
variantes (emprise juste, emprise décalée de 1,2 m, ardoise peu lue à 6 points/m²). La vérité terrain est connue au m²
près, débords compris.

    node bench.js ev3_v2.js

**Maisons réelles** (`real.js`, `dumpviz.js`, `viz.py`) : 39 maisons du Calvados (Bernières, Asnelles, Bayeux,
Frénouville, Luc, Colombelles, Courseulles), nuage LiDAR HD IGN + emprise BD TOPO + photo, collectés dans le navigateur
avec `harvest.js` (l'IGN n'est pas joignable depuis l'environnement de calcul). Planches visuelles par maison.

    node real.js ev3_v2.js out.json
    node dumpviz.js ev3_v2.js viz && python3 viz.py viz planches

Résultats du 9 décembre 2026 (moteur v2) :
- synthétiques, surface de couverture débords compris : écart moyen −0,8 %, médian 0,9 %, 90 % des cas sous 3,4 %, pire 6,5 %
  (villa complexe en ardoise peu lue). L'ancien calcul MNS de l'appli : +5 à +30 %.
- réels : l'appli en ligne (pente supposée BD TOPO, débord forfaitaire 40 cm) s'écarte de la mesure de 16 % en médiane,
  de -39 % à +58 % ; 26 maisons sur 39 au-delà de 10 %.

Fichiers : `ev3_v2.js` / `em_v2.js` = moteurs en ligne depuis le 9 décembre 2026 ; `ev3_orig.js` / `em_orig.js` = moteurs
d'avant, pour comparer. `e2e_run.py` + `e2e_mkmock.js` : parcours complet de l'appli dans Chrome sans tête, IGN simulé
à partir d'une maison du banc (`npm install polygon-clipping proj4 three`, Playwright).
