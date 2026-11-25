# Composants tiers et licences

Aucun code de projets sous GPL (droneID_FR, ArduRemoteID) n'a été copié. Les formats de trame viennent des spécifications citées dans `docs/CONFORMITE.md` ; SHA-256, HMAC et PBKDF2 sont réécrits d'après FIPS 180-4, RFC 2104 et RFC 8018.

Utilisés à la compilation ou à l'exécution (licences indiquées d'après mes connaissances des projets, à revérifier dans les dépôts avant diffusion) :
- Plateforme PlatformIO espressif32 6.9.0 et chaîne xtensa-esp32-elf : Apache-2.0 pour la plateforme, licences GCC pour la chaîne.
- Arduino-ESP32 (cadre de développement) : LGPL-2.1. Il est lié au firmware ; une diffusion du binaire demande de respecter cette licence.
- ESP-IDF (dont la pile Wi-Fi) : Apache-2.0.
- esptool (téléversement, via PlatformIO) : GPL-2.0, utilisé comme outil séparé, non intégré au firmware ni à l'application.
- PySide6 6.11.1 / Qt : LGPL-3.0 (ou GPL, ou commerciale) ; liaison dynamique, pas de modification.
- pyserial 3.5 : BSD-3-Clause.
- Pillow : licence HPND, utilisée seulement par `tools/make_icon.py` pour générer l'icône (dessin original).
- PyInstaller (non utilisé à ce jour) : GPL-2.0 avec exception pour les programmes produits.

Rien d'autre n'est embarqué. Toute dépendance ajoutée doit être épinglée dans `requirements.txt` ou `platformio.ini` et inscrite ici.

Consultés, rien copié : opendroneid-core-c (Apache-2.0), dont j'ai lu les structures et les formules d'encodage pour écrire `app/balise_core/odid.py` et son port en C `firmware/src/odid.c` (réécrits, rien copié) ; aucun code d'ArduRemoteID ni de droneID_FR (GPL) n'a été copié.
