# Balise de signalement électronique pour drone (ESP32)

État au 25 novembre 2026 : lot 1 (signalement français) fonctionnel sur la carte ; lot 2 (identification européenne) construit en Python et en C, avec un aperçu sur la carte sans émission ; lot 3 (MAVLink, BT5, NAN, contrôle terrain) non commencé (obstacles dans `docs/DECISIONS.md` D-22). Le firmware 0.4 est compilé, flashé sur un ESP32-D0WD-V3 (COM9) et vérifié (trames identiques à la référence, cadence, sécurité, inhibition, aperçu européen) sans aucune émission réglementaire. L'application Windows est installée avec son raccourci sur le Bureau et son autotest passe ; sa session réelle avec la carte et T7 (réception du réseau neutre) restent à vérifier. Voir `docs/RAPPORT_FINAL.md`.

Contenu : `config_schema.json` (source unique de la configuration), `firmware/` (PlatformIO, ESP32 classique), `app/` (application PySide6 et cœur Python), `tests/`, `tools/`, `docs/` (DECISIONS, CONFORMITE, TESTS, PROTOCOLE_SERIE, MODE_OPERATOIRE, RAPPORT_FINAL), `THIRD_PARTY.md`.

Règle de sécurité : aucune trame réglementaire n'est émise tant que `rf_enabled` n'a pas été mis à vrai par l'utilisateur lui-même, avec le niveau administrateur et la confirmation explicite. Les essais radio n'utilisent que le réseau neutre `BALISE-TEST-XXXX`.
