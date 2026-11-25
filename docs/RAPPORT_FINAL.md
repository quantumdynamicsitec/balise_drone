# Rapport final : balise de signalement électronique pour drone (ESP32)

Version du 25 novembre 2026. Ce rapport dit ce qui a été fait, ce qui a été vérifié et comment, et ce qui ne l'a pas été. Les sources et les décisions détaillées sont dans `docs/CONFORMITE.md` et `docs/DECISIONS.md`.

## Résumé

Le lot 1 (signalement électronique français) fonctionne sur la carte : un ESP32-D0WD-V3 branché en COM9 porte le firmware 0.4, qui construit les trames, applique la règle de cadence, protège la configuration par un mot de passe administrateur et ne transmet aucune trame réglementaire tant que l'utilisateur ne l'a pas décidé. L'application Windows « Balise Drone » est installée avec son raccourci sur le Bureau. Le lot 2 (identification européenne) existe en Python et en C ; la carte construit les mêmes octets que la référence (commande `odid_preview`, sans émission), mais rien n'est émis ni comparé à un récepteur réel. Le lot 3 n'est pas commencé, pour des raisons matérielles et d'outillage précisées plus bas.

Estimation de l'avancement, avec la part d'incertitude que comporte toute estimation : lot 1 environ 85 %, lot 2 environ 45 %, lot 3 0 %, soit un peu plus de 40 % de l'ensemble. Une partie du reste ne peut pas être faite avec ce matériel ou sans émettre (voir plus bas).

## Ce qui a été vérifié, et comment

Sur la carte (firmware 0.4, aucune émission réglementaire, `enable_rf` jamais envoyée) : les trois trames françaises construites à partir de valeurs fictives sont identiques, octet pour octet, à la référence Python ; il en va de même pour trois scènes d'identification européenne (messages, pack, trame Wi-Fi, annonce Bluetooth 4), dont dix valeurs invalides sont refusées ; la cadence décidée par la carte est identique à la référence sur trois cas ; les refus (valeurs invalides, niveau d'accès, confirmation absente) se produisent ; le journal, le scellage des identifiants, la simulation (radio inhibée, `emitted` à zéro) et la réinitialisation fonctionnent. Les détails sont dans `docs/TESTS.md`.

Sur le PC : 89 tests automatiques réussis, dont des tests qui détectent des altérations volontaires du code ; installation de l'application par `install.ps1` (environnement Python, dépendances épinglées, autotest de 10 contrôles) et test de fumée de l'interface avec une carte simulée (11 contrôles et une capture d'écran).

## Ce qui n'a pas été vérifié

T7, la réception du réseau neutre `BALISE-TEST-XXXX` : la carte le diffuse puis le coupe seule au bout de 30 s, mais Windows refuse le scan Wi-Fi tant que l'accès à la localisation est coupé, et je n'ai pas modifié ce paramètre de confidentialité. Deux moyens simples : activer volontairement la localisation le temps du test, ou regarder la liste Wi-Fi d'un téléphone pendant le test radio.

Une session réelle entre l'application et la carte : le test de fumée utilise une carte simulée, et l'ouverture par le raccourci n'a pas été essayée.

L'annexe de l'arrêté : son texte n'a pas pu être lu (site non accessible depuis l'espace de travail). La structure de la trame (type de gestion 8 contre 6 dans le projet notifié à l'OMC en 2018, TLV, puissance de 20 dBm) suit le cadrage et reste à confirmer. Tant que ce point n'est pas levé, l'émission réglementaire ne doit pas être activée en conditions réelles.

Le lot 2 : la carte et la référence s'accordent, mais toutes deux suivent ma lecture de la bibliothèque Open Drone ID ; rien n'a été émis ni comparé à un récepteur réel (cela exigerait une émission réglementaire, interdite pendant les essais) ; le caractère de contrôle du numéro d'exploitant n'est pas calculé (EN 4709-002 §4.5 non lu).

## Ce qui reste à faire

Lot 1 : confirmer l'annexe de l'arrêté ; vérifier T7 ; construire un exécutable avec PyInstaller sur le PC (non fait, `dist` est vide, l'application tourne dans un environnement Python) ; ajouter un bouton de flashage dans l'application (non fait ; le flashage se fait par PlatformIO).
Lot 2 : ajouter les clés au schéma et un onglet de l'application, émettre en Wi-Fi Beacon et en Bluetooth 4 depuis la carte (après décision de l'utilisateur), comparer avec un récepteur (application Open Drone ID), lire EN 4709-002.
Lot 3 : déclencheur MAVLink armé, Bluetooth 5 longue portée, NAN, onglet de contrôle terrain. Obstacles (DECISIONS D-22) : le Bluetooth 5 longue portée n'est, à ma connaissance, pas géré par l'ESP32 classique, il faudrait changer de puce ; MAVLink ne peut pas être vérifié ici sans contrôleur de vol ni `pymavlink` ; NAN ne peut pas l'être non plus ; le contrôle terrain attend l'accès Wi-Fi de Windows.
Choix de périmètre : l'utilisateur a indiqué que le règlement vise le signalement français (DECISIONS D-08). Le lot 1 fait donc foi pour le challenge ; le lot 2 est un complément facultatif. Aucune confirmation écrite des organisateurs n'a été obtenue.

## Règles de sécurité respectées

Aucune trame réglementaire émise ; seul le réseau neutre `BALISE-TEST-XXXX` a été diffusé, 30 s au plus. `rf_enabled` n'a jamais été passé à vrai. Aucun eFuse écrit, ni Secure Boot, ni chiffrement de la flash. Seule la carte identifiée (COM9) a été flashée. Aucune élévation de droits ; aucun paramètre de sécurité, de confidentialité ou de pare-feu de Windows modifié. Aucun secret d'exploitant écrit dans un fichier, un journal, un profil ou un test. Identifiants fictifs uniquement. Aucun code GPL copié (`THIRD_PARTY.md`).

## Points à connaître

Le mot de passe administrateur n'est pas récupérable : seule la réinitialisation de la carte (qui efface aussi la configuration) permet de repartir. Un condensat à 10 000 itérations protège contre une lecture occasionnelle de la mémoire, pas contre une attaque matérielle organisée ; le chiffrement de la flash n'est pas activé, comme le cadrage l'interdit.
Les dossiers `__pycache__` créés par les essais ont été supprimés le 25 novembre 2026 avec l'autorisation de l'utilisateur ; les tests se lancent avec `python3 -I -B` pour ne plus en créer (l’option `-I` ignore la variable d’environnement `PYTHONDONTWRITEBYTECODE`, d’où `-B`).
