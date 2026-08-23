# Robot Voiture EEIA 2026

Robot autonome de tri d'objets (cube, pavé, sphère, cylindre) sur une arène fermée, construit autour d'un Raspberry Pi 5 et d'un ESP32. Projet pédagogique : l'infrastructure (communication, pilotage bas niveau, LEDs d'état) est fournie ; les algorithmes de navigation, de vision et de contrôle du bras sont à écrire par les participants.

## Architecture

Deux couches, reliées par un câble USB série.

```
Raspberry Pi 5 (cerveau)                 ESP32 (muscles)
──────────────────────────               ────────────────
Python 3                                 MicroPython
Cartographie, navigation, vision         Moteurs, servos, capteurs temps réel
pi/                                      esp32/
        │                                        │
        └──────────── USB /dev/ttyUSB0 ──────────┘
                    115200 bauds, protocole texte
```

- **`pi/`** — Python 3. Communication avec l'ESP32 (`pi/communication/`), pilotage des LEDs d'état (`pi/leds/`), vision caméra (`pi/vision/`), navigation (`pi/navigation/`), bras (`pi/bras/`). 
- **`esp32/`** — MicroPython. Drivers matériels (`esp32/drivers/`) et serveur de commandes série (`esp32/communication/pi_link.py`), point d'entrée `esp32/main.py`.
- **`pi/atelier/`** — modules à écrire par les participants (vision, contrôle du bras par renforcement).

Documentation détaillée : [docs/architecture_voiture.md](docs/architecture_voiture.md), et la série pédagogique `docs/cours_*.md` (physique des capteurs, drivers, protocole, cartographie, algorithmique...).

## Accès et contrôle

Il n'y a **pas d'interface web**. Le Pi est piloté directement en **VNC** (ou SSH) depuis un PC : on se connecte au bureau du Pi (ou à son terminal) et on exécute les scripts Python directement.

```bash
# Depuis le Pi (ou via VNC/SSH) :
python3 -m tests.pi.test_scan          # exemple : lancer un script de test
```

Le Pi doit être accessible sur le réseau (WiFi local ou point d'accès selon la configuration retenue) pour la connexion VNC/SSH.

## Navigation 

Le TF-Luna est monté proche du sol. Sur le terrain, on a constaté qu'au-delà d'environ **24 cm**, son faisceau n'intercepte plus que le sol au lieu de porter sur les murs/obstacles de l'arène (2 m de côté) — il est donc inutilisable pour le scan de cartographie 0°-180° tel que conçu initialement.

**Direction retenue :** remplacer ce scan par de la **navigation à la caméra avec des marqueurs ArUco**, qui servira aussi bien à la localisation qu'au « scan » de l'environnement. Le TF-Luna reste utilisable pour des mesures ponctuelles à courte portée (détection d'obstacle immédiat, approche finale d'un objet).


## Structure du dépôt

```
voiture/
├── docs/                        documentation technique et pédagogique
├── esp32/                       code MicroPython (ESP32)
│   ├── communication/pi_link.py serveur de commandes série
│   ├── config.py
│   ├── drivers/                 moteurs, servos, TF-Luna, IMU, encodeurs, bras
│   └── main.py                  point d'entrée
├── pi/                          code Python 3 (Raspberry Pi)
│   ├── bras/                    contrôle du bras (en cours de reconstruction)
│   ├── communication/esp32_link.py  client série + LEDs d'état
│   ├── config.py
│   ├── leds/                    LEDs d'état (GPIO, lgpio)
│   ├── navigation/               géométrie, odométrie
│   ├── mission/                  orchestration (en cours de reconstruction)
│   └── vision/                   caméra, détection (YOLO/ArUco)
├── tests/                       scripts de test manuels (pi/ et esp32/)
└── stl_objets/                  objets 3D imprimables à trier
```

## Communication Pi ↔ ESP32

Protocole texte simple sur port série (`/dev/ttyUSB0`, 115200 bauds), une commande par ligne terminée par `\n`. Détails complets, pièges matériels (DTR/RTS, UART0 réservé au REPL) et référence des commandes : [docs/cours_03_communication.md](docs/cours_03_communication.md) et les README de chaque module (`esp32/communication/README_pi_link.md`, `pi/communication/README_esp32_link.md`).

## Dépendances

Côté Pi (Python 3) :

```
opencv-python   # caméra, ArUco (cv2.aruco)
pyserial        # communication série avec l'ESP32
lgpio           # LEDs d'état (Pi 4/5)
numpy
```

Côté ESP32 : MicroPython, aucune dépendance externe (drivers écrits directement sur `machine`/`time`/`uselect`).

## Développement

- Le port série ne peut être ouvert que par un seul processus à la fois : fermer toute session Thonny avant de lancer un script qui utilise `pi/communication/esp32_link.py`.
- Les scripts de test manuels sont dans `tests/pi/` et `tests/esp32/` (ce dernier à exécuter depuis Thonny, sur l'ESP32).
- Voir `docs/cours_00_vue_ensemble.md` pour le contexte complet du projet et les choix d'architecture.
