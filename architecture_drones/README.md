# Architecture électronique des deux drones

Ce dossier décrit l'électronique des deux drones à voilure fixe (drone 1 de reconnaissance, drone 2 de largage) dans un seul modèle, `hw/model.py`. Tout le reste en est généré : schémas de câblage, schéma d'alimentation, brochages, netlist, nomenclature, fichiers de paramètres ArduPilot, bilan de liaison LoRa et rapport de contrôles. Rien ici n'émet quoi que ce soit par radio.

## Contenu
- `hw/model.py` : pièces, broches, réseaux et numérotation SERIALn du contrôleur de vol. Les valeurs marquées « hypothèse » (courants, capacités des convertisseurs, gain d'antenne) sont à confirmer sur les fiches.
- `hw/checks.py` : contrôles électriques (un seul émetteur par réseau, TX vers RX, niveaux logiques 3,3 V, broches interdites de l'ESP32 et de l'ESP32-S3, plage de tension de chaque pièce, courant moyen et de pointe de chaque réseau 5 V, tenue de la batterie 6S à 25,2 V).
- `hw/legal.py` : contrôle réglementaire de chaque liaison radio (bande, puissance rayonnée, temps d'émission) et durée d'une trame LoRa. Chaque limite porte sa source et dit si elle a été lue.
- `hw/render.py` : schémas SVG générés par programme (aucun outil de dessin).
- `hw/ardupilot.py` : fichiers `ardupilot/D1_plane.param` et `ardupilot/D2_plane.param` (commande et télémétrie par l'ELRS en MAVLink) ; `ardupilot/scripts/arret_urgence.lua` (épreuve 3, non essayé) est écrit à la main.
- `hw/linkbudget.py` : bilan de liaison du lien entre les deux drones (LoRa, nRF24, ESP-NOW), durées d'émission ; produit `out/bilan_liaison.md`.
- `build.py` : regénère tout `out/` et `ardupilot/`. `python3 -I -B build.py`
- `tests/test_hw.py` : 43 tests, dont des pannes injectées (TX contre TX, surtension, GPIO de la flash, réseau surchargé, puissance hors limite) que les contrôles doivent détecter, et la vérification que les fichiers générés sont à jour. `python3 -I -B -m unittest discover -s tests -p "test_*.py"`
- `docs/CONFORMITE_RADIO.md` et `docs/DECISIONS.md`.

## Schémas (dans `out/`)
- `systeme_liaisons.svg` : les liaisons radio du système avec leurs réglages.
- `D1_cablage_signaux.svg`, `D2_cablage_signaux.svg` : câblage des signaux.
- `D1_alimentation.svg`, `D2_alimentation.svg` : distribution de l'alimentation avec les courants.
- `D1_brochage_balise_ESP32.svg`, `D1_brochage_LoRa_Heltec.svg`, `D2_brochage_LoRa_Heltec.svg` : brochage des cartes ESP32.
- `D1_netlist.json/csv`, `D2_netlist.json/csv`, `nomenclature.csv`, `controles.md`, `bilan_liaison.md`.

Ce sont des schémas de câblage par blocs, pas des schémas de carte électronique : aucune carte n'est à fabriquer, le câblage relie des modules du commerce. Un schéma sous KiCad n'a pas été fait (l'outil n'est pas disponible ici).

## Ce qui est vérifié et ce qui ne l'est pas
Vérifié par programme : cohérence du câblage, courants face aux capacités supposées, niveaux logiques, broches des ESP32, limites radio face aux réglages. Les logiciels des deux liaisons existantes ont leurs propres tests : `protocole_lora/test/run_tests.sh` (tous passés le 5 décembre 2026, avec pymavlink) et les 111 tests de `balise_drone` (plus 22 tests du décodeur MAVLink avec pymavlink).
Non vérifié, faute de matériel ou de texte : voir `docs/DECISIONS.md` (points ouverts).
