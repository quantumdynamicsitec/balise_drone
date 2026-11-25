# Décisions et écarts

Ce document consigne chaque choix fait sans interroger l'utilisateur, avec la raison. Un choix peut être revu : il est écrit pour qu'on puisse le contester.

## D-01 Carte cible : ESP32 classique
Le cadrage a été reçu avec une carte JC-ESP32P4-M3-DEV (Guition). L'ESP32-P4 n'a ni Wi-Fi ni Bluetooth : la radio est portée par un ESP32-C6 soudé dans le même module, relié par SDIO. L'API d'émission de trames brutes n'est pas exposée par le pilote standard esp-hosted ; il aurait fallu écrire un micrologiciel pour le C6 ou le flasher directement (accès UART du C6 non confirmé sur cette carte). L'utilisateur a ensuite décidé de passer à un ESP32 classique, qui a la radio intégrée et propose `esp_wifi_80211_tx()`. Le projet cible donc l'ESP32 classique. Le code portable (encodeur, cadence, GNSS) n'en dépend pas.

## D-02 Texte de l'arrêté non relu en source primaire
Le texte de l'arrêté du 27 décembre 2019 (annexes comprises) n'a pas pu être récupéré dans cet espace de travail : les adresses de Légifrance et du Journal officiel ne sont pas autorisées au téléchargement. Les valeurs du cadrage (OUI 6A:5C:35, types de TLV, tailles, facteur 10^5, canal 6) sont donc reprises telles quelles et marquées « à confirmer ». Recoupements obtenus : trois secondes ou trente mètres, canal 6, trame unique non chiffrée (plusieurs synthèses secondaires, voir CONFORMITE.md) ; format de l'identifiant et exemple `000 NMR 000 000 000 000 000 000 000 001` (note DSAC 21-001, lue directement).
Point à vérifier en priorité : le projet d'arrêté notifié en 2018 à l'OMC indiquait une trame de gestion de sous-type 6 alors que le cadrage retient le sous-type 8 (beacon). Je suis le cadrage (sous-type 8, `0x80` en premier octet) ; la vérification contre l'annexe publiée reste à faire par l'équipe.

## D-03 Choix de format de trame
Le cadrage laisse libres certains détails ; voici ce qui est retenu, par défaut raisonnable : SSID vide, intervalle de beacon 100 TU, capacités `0x0401`, débits 1 Mb/s (82 84 8B 96), élément DS indiquant le canal 6. Adresse source = adresse MAC de l'ESP32 (choix à revoir si la DSAC exige autre chose). Altitude et hauteur : entiers 16 bits signés en mètres ; vitesse : 8 bits en m/s ; cap : 16 bits en degrés. Ces tailles viennent du cadrage et doivent être confrontées à l'annexe (voir D-02).

## D-04 Règle d'émission
Une trame est émise dès qu'au moins 3 s ou 30 m se sont écoulés depuis la précédente, du décollage à l'atterrissage. L'option « 100 TU sur tout canal » n'est pas implémentée. Détection du décollage : vitesse sol ≥ 3 m/s tenue 1 s, ou hauteur ≥ 5 m, ou vitesse verticale ≥ 1 m/s tenue 1 s. Atterrissage : vitesse < 1 m/s et hauteur < 3 m pendant 30 s. La distance est calculée en projection équirectangulaire, suffisante à cette échelle.

## D-05 Sécurité radio pendant le développement
`rf_enabled` vaut faux par défaut dans le schéma, et un test l'impose. Aucune trame réglementaire n'est émise par ce code tant que cet indicateur n'est pas passé à vrai par l'utilisateur lui-même. Les essais radio utiliseront uniquement `radio_test` (SSID neutre, sans élément 6A:5C:35).

## D-06 Outils disponibles
L'espace de travail n'a pas de réseau pour installer PlatformIO, ESP-IDF, PySide6 ou pytest, et ne voit pas le port USB de la carte (la machine virtuelle est sous Linux). Conséquences : tests en `unittest` standard et compilateur C de la machine virtuelle ; le micrologiciel pour la carte et l'application Windows ne sont pas compilés ici. Voir TESTS.md pour ce qui est réellement vérifié.

## D-07 Un seul schéma de configuration
`config_schema.json` est la source unique. `tools/gen_config.py` produit `firmware/include/config_gen.h` et `app/balise_core/config_gen.py` ; un test vérifie que les fichiers générés sont à jour.

## D-08 Règlement du challenge (Release C)
Le règlement 2026-2027 impose à l'épreuve 1 (conformité à la réglementation européenne, catégorie ouverte A3) : drone marqué, télépilote formé, et pour un drone de plus de 800 g au décollage « un système actif d'identification à distance », avec renvoi vers AlphaTango. Le texte ne précise pas s'il vise le signalement français, l'identification directe européenne, ou l'un ou l'autre. Décision de l'utilisateur le 25 novembre 2026 : c'est le signalement français qui est visé. Le lot 1 est donc la référence pour le règlement ; le lot 2 (européen) reste un complément facultatif, sans priorité. Cette réponse vient de l'utilisateur et n'a pas été confirmée par les organisateurs ; si une réponse écrite des organisateurs la contredisait, elle l'emporterait (le règlement les invite à répondre aux difficultés de conformité). Le règlement plafonne aussi le coût total du projet à 1 000 euros : la balise et son GNSS doivent figurer dans le budget détaillé.

## D-09 Activation de l'émission réglementaire
`rf_enabled` ne se change pas par `set_config` (refusé par la carte et par l'application). Il faut la commande `enable_rf` avec la confirmation explicite `EMISSION-REGLEMENTAIRE`, que l'application n'envoie qu'après une boîte de dialogue de confirmation. Un profil n'enregistre jamais `rf_enabled` à vrai. Je n'ai jamais envoyé cette commande. Le Wi-Fi n'est démarré par le firmware que si une trame est autorisée, de sorte que la radio reste éteinte tant que l'émission est coupée.

## D-10 Garde d'émission
Une trame n'est émise que si la règle de cadence la demande, hors simulation, avec `rf_enabled` vrai, hors session de configuration (battement reçu depuis moins de 5 s) et avec un fix GNSS valide. Chaque cause d'inhibition a son compteur, lisible par la commande `status`. Ordre de priorité des compteurs : simulation, émission coupée, session, GNSS.

## D-11 GNSS et hauteur
GNSS en NMEA sur l'UART2 de l'ESP32 (RX 16, TX 17, 9600 bauds, valeurs à confirmer selon le module et le câblage). La trame de navigation est déclenchée sur RMC valide ; l'altitude vient de GGA. La hauteur est l'altitude moins la dernière altitude mesurée au sol avant le décollage ; la position de décollage est celle de la détection. UBX-NAV-PVT : analyseur Python seulement, pas encore dans le firmware.

## D-12 Application Windows sans PyInstaller pour l'instant
PyInstaller et PySide6 ne sont pas installables ici. `install.ps1` crée un environnement Python dans `%LOCALAPPDATA%\BaliseDrone\venv`, y installe `requirements.txt`, lance l'autotest et crée le raccourci du Bureau (chemin obtenu par `GetFolderPath('Desktop')`, donc correct avec un Bureau redirigé par OneDrive). Si `dist\BaliseDrone\BaliseDrone.exe` existe, le raccourci pointe dessus. Le dossier `dist` est vide : la construction PyInstaller reste à faire sur le PC. L'icône est générée par `tools/make_icon.py` (dessin original).

## D-13 Ce qui manque encore par rapport au cadrage (lot 1)
Niveaux d'accès avec mot de passe administrateur (PBKDF2), identifiants scellés, journal des 20 dernières modifications, migration de schéma, voyants selon tous les états, analyse UBX dans le firmware, flashage depuis l'application avec esptool, tests T4, T6 et T7 exécutés sur la carte. Lots 2 (identification européenne) et 3 (MAVLink, BT5, NAN, onglet de contrôle terrain) non commencés.

## D-14 Niveaux d'accès (firmware 0.3)
Deux niveaux : utilisateur et administrateur. L'administrateur est obtenu par `login` avec un mot de passe ; la session expire seule. Réservés à l'administrateur : `wifi_channel`, `tx_power_dbm`, `period_ms`, `distance_m` (paramètres réglementaires) et `enable_rf`. Les identifiants (`fr_manufacturer`, `fr_model`, `fr_serial`) sont libres tant que la carte n'est pas scellée, puis réservés à l'administrateur. `trigger`, `takeoff_speed_ms`, `takeoff_height_m` et `landing_hold_s` restent accessibles à l'utilisateur. `rf_enabled` et toute clé inconnue ne passent jamais par `set_config`. La règle est écrite une seule fois en C (`access.c`) et testée contre un miroir Python ; un test sur carte la vérifie aussi.

## D-15 Mot de passe administrateur
Le mot de passe est haché avec PBKDF2-HMAC-SHA-256 (10 000 itérations, sel aléatoire de 16 octets, condensat de 32 octets) et seul ce condensat est stocké en mémoire non volatile. Longueur minimale de 8 caractères. Trois échecs de connexion bloquent les essais pendant 30 s. Le premier mot de passe peut être défini sans connexion tant qu'aucun n'existe ; ensuite il faut être administrateur. J'ai implémenté SHA-256, HMAC et PBKDF2 moi-même d'après FIPS 180-4, RFC 2104 et RFC 8018, testés contre des vecteurs publics et contre `hashlib` de Python, pour ne copier aucun code sous licence incompatible. Les fonctions portent le préfixe `bal_` parce que `hmac_sha256` existe déjà dans la bibliothèque Wi-Fi du framework et faisait échouer l'édition de liens.
Limite : un condensat à 10 000 itérations résiste à une lecture occasionnelle de la mémoire, pas à une attaque matérielle organisée ; le chiffrement de la flash n'est pas activé (irréversible, interdit par le cadrage).

## D-16 Journal et migration
Journal circulaire des 20 dernières modifications (clé, niveau, horodatage de démarrage) ; il ne contient jamais de valeur secrète et l'activation de l'émission y apparaît comme `rf_enabled` seulement si la commande `enable_rf` a été acceptée. Une fonction de migration de schéma conserve les valeurs valides d'une version précédente et remet les autres à leur défaut.

## D-17 Réinitialisation d'usine
Commande `factory_reset` avec la confirmation exacte `REINITIALISATION`, réservée à l'administrateur : elle efface mot de passe, scellage, journal et configuration, ce qui remet `rf_enabled` à faux. C'est ce qui permet à `verify_board.py` de laisser la carte propre après ses essais de sécurité. Ces essais n'ont lieu que si aucun mot de passe n'existe déjà ; sinon la carte n'est pas touchée.

## D-18 Épinglage PySide6 et installation
PySide6 6.8.1 exige Python inférieur à 3.14 ; le Python du PC est plus récent et `pip` ne trouvait aucune distribution. Épinglage porté à 6.11.1 (Python 3.10 à 3.14 annoncé par l'éditeur). `install.ps1` vérifie maintenant les imports, s'arrête si `pip` ou l'autotest échoue et ne crée alors aucun raccourci. Un premier passage avait créé un raccourci vers un environnement vide : c'est corrigé.

## D-19 Vérification sur carte sans saisie au clavier
VS Code n'accepte que des clics dans cette session. Les vérifications sont donc des tâches (`firmware/.vscode/tasks.json`) lancées par Terminal > Exécuter la tâche : vérification de la carte, test radio neutre avec scan Windows, diagnostic de démarrage, lecture de l'état Wi-Fi du PC, installation et autotest.

## D-20 Scan Wi-Fi Windows bloqué par la confidentialité
Le scan Wi-Fi de Windows échoue avec l'erreur 5 (« WlanQueryInterface… ») et renvoie vers la page Localisation : l'accès à la localisation est coupé. Le réactiver reviendrait à modifier un paramètre de confidentialité de Windows, ce que le cadrage interdit ; je ne l'ai pas fait. T7 (réception du réseau neutre) reste donc à faire, soit après activation volontaire de la localisation par l'utilisateur, soit en regardant la liste Wi-Fi d'un téléphone pendant que la carte diffuse `BALISE-TEST-XXXX` (30 s au plus).

## D-21 Lot 2 : cœur Python, port en C et aperçu sur la carte (firmware 0.4)
Livré : `app/balise_core/odid.py` (encodeurs et décodeurs Open Drone ID, Message Pack, trame Wi-Fi Beacon, annonce Bluetooth 4, contrôle de format du numéro d'exploitant) et 29 tests T3 (`tests/test_odid.py`), avec vecteurs calculés à la main et mutations détectées. Les tests ont révélé quatre défauts de mon premier jet, corrigés : plage de vitesse verticale (±62 m/s), direction non validée, expression régulière acceptant un saut de ligne final, erreur non ASCII non encapsulée. Une erreur d'ordre des quartets du Basic ID a été trouvée à la relecture.
Fait depuis : port en C (`firmware/src/odid.c`), identique à la référence Python sur des scènes aléatoires, et commande `odid_preview` du firmware 0.4, qui construit les messages, le pack, la trame Wi-Fi et l'annonce Bluetooth 4 sans les émettre. La carte a rendu les mêmes octets que la référence sur trois scènes fictives et a refusé les dix valeurs invalides essayées (voir `docs/TESTS.md`). J'ai choisi de ne pas ajouter de commande d'émission européenne : la vérifier exigerait d'émettre une trame réglementaire, ce que le cadrage interdit pendant le développement.
Non fait : nouvelles clés dans `config_schema.json` (le contenu de la scène n'est pas encore configurable depuis l'application), émission sur carte (Wi-Fi ou Bluetooth), onglet de l'application. Les octets sont conformes à ma lecture de la bibliothèque de référence et la carte est conforme à ces octets ; ce n'est pas une preuve d'interopérabilité avec un récepteur réel.
Numéro d'exploitant : le module n'extrait que la partie publique ; le secret n'est ni renvoyé, ni journalisé, ni écrit (test : le module ne contient aucun appel d'écriture, les secrets des tests sont tirés au hasard à l'exécution). Le caractère de contrôle n'est pas calculé, faute d'avoir lu EN 4709-002 §4.5 ; ne pas présenter ce contrôle comme une validation officielle.

## D-22 Lot 3 : non commencé, et pourquoi
Déclencheur MAVLink armé, Bluetooth 5 longue portée, NAN et onglet de contrôle terrain (API WLAN de Windows) ne sont pas commencés. Quatre obstacles, que je préfère dire tout de suite plutôt que d'insister :
- Bluetooth 5 longue portée (PHY codé) : à ma connaissance, l'ESP32 classique (D0WD-V3) ne le gère pas ; il faudrait une autre puce (par exemple ESP32-C3, S3 ou C6, d'après les fiches d'Espressif, à revérifier). Aucun code n'a été écrit pour une fonction que la carte ne peut pas exécuter.
- MAVLink : sans contrôleur de vol ni bibliothèque `pymavlink` (installations de paquets refusées par le réseau), je ne pourrais pas vérifier un décodeur indépendamment de ma lecture de la spécification. Je n'ai donc pas écrit un déclencheur « armé » dont l'exactitude resterait invérifiée ; la sécurité qui consiste à ne jamais émettre sans condition y perdrait plus qu'elle ne gagnerait.
- NAN (Wi-Fi Aware) : aucun moyen de le vérifier ici, et il suppose lui aussi une émission.
- Contrôle terrain : il dépend de l'accès Wi-Fi de Windows, bloqué par la confidentialité (D-20), paramètre que je n'ai pas le droit de modifier.
