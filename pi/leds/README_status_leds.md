# `status_leds.py` — LEDs d'état sur Raspberry Pi

## Projet Robot Voiture EEIA 2026

Ce module pilote quatre LEDs qui donnent, d'un coup d'œil et sans écran,
l'état courant du robot. C'est le seul retour visuel disponible pendant une
démonstration où le Pi tourne sans clavier ni moniteur.

Compatible **Raspberry Pi 4 et Pi 5** via la bibliothèque `lgpio`.

---

## Table des matières

1. [Pourquoi lgpio et non RPi.GPIO](#1-pourquoi-lgpio-et-non-rpigpio)
2. [Câblage](#2-câblage)
3. [Tableau des états](#3-tableau-des-états)
4. [Clignotement par threads](#4-clignotement-par-threads)
5. [Référence des fonctions](#5-référence-des-fonctions)
6. [Intégration avec esp32_link](#6-intégration-avec-esp32_link)
7. [Nettoyage des GPIO](#7-nettoyage-des-gpio)
8. [Dépannage](#8-dépannage)

---

## 1. Pourquoi lgpio et non RPi.GPIO

`RPi.GPIO` est la bibliothèque historique, présente dans tous les tutoriels.
Elle ne fonctionne **pas** sur Raspberry Pi 5.

```python
import RPi.GPIO as GPIO
GPIO.setmode(GPIO.BCM)
# → RuntimeError: cannot determine SOC peripheral base address
```

La raison est matérielle : le Pi 5 introduit une puce d'entrées-sorties
dédiée, le **RP1**, qui remplace l'accès mémoire direct aux registres du SoC
utilisé par `RPi.GPIO`. La bibliothèque cherche une adresse qui n'existe plus.

`lgpio` passe par l'interface `gpiochip` du noyau Linux, qui est la couche
d'abstraction standard. Elle fonctionne identiquement sur les deux
générations :

| Bibliothèque | Pi 4 | Pi 5 |
|---|---|---|
| `RPi.GPIO` | oui | **non** |
| `lgpio` | oui | oui |

Comme les participants de l'EEIA travailleront sur Pi 4 et le prototype sur
Pi 5, `lgpio` est le seul choix qui permet un code unique.

### Installation

```bash
cd ~/voiture
source venv/bin/activate
pip install lgpio
```

### Correspondance des appels

| RPi.GPIO | lgpio |
|---|---|
| `GPIO.setmode(GPIO.BCM)` | implicite — numérotation BCM par défaut |
| `GPIO.setup(pin, GPIO.OUT)` | `lgpio.gpio_claim_output(chip, pin, 0)` |
| `GPIO.output(pin, GPIO.HIGH)` | `lgpio.gpio_write(chip, pin, 1)` |
| `GPIO.output(pin, GPIO.LOW)` | `lgpio.gpio_write(chip, pin, 0)` |
| `GPIO.cleanup()` | `lgpio.gpiochip_close(chip)` |

`lgpio.gpiochip_open(0)` ouvre le contrôleur GPIO principal et retourne un
handle qu'il faut passer à tous les appels suivants. Ce handle est stocké dans
`_chip` à l'import du module.

---

## 2. Câblage

```
GPIO Pi ──── résistance 330 Ω ──── anode LED (+) ──── cathode LED (−) ──── GND
```

| LED | Couleur | GPIO (BCM) | Broche physique | Résistance |
|---|---|---|---|---|
| 1 | Bleue | GPIO 17 | 11 | 330 Ω |
| 2 | Jaune | GPIO 27 | 13 | 330 Ω |
| 3 | Verte | GPIO 23 | 16 | 330 Ω |
| 4 | Rouge | GPIO 24 | 18 | 330 Ω |

La résistance de 330 Ω limite le courant à environ 10 mA sous 3,3 V, ce qui
reste très en dessous des 16 mA maximum par broche du Pi. Sans elle, la LED
et la broche seraient endommagées.

L'anode est la patte longue de la LED. Une LED montée à l'envers ne s'allume
simplement pas — elle n'est pas détruite, il suffit de la retourner.

Note sur la numérotation : ce module utilise les numéros **BCM** (GPIO 17), pas
les numéros de broche physique (11). C'est la convention de `lgpio` et de la
majorité de la documentation Raspberry Pi.

---

## 3. Tableau des états

| LED | Couleur | Rôle |
|---|---|---|
| 1 | Bleue | système et communication ESP32 |
| 2 | Jaune | scan et traitement |
| 3 | Verte | navigation et déplacement |
| 4 | Rouge | erreur et arrêt d'urgence |

### Signification des comportements

Le nombre de LEDs étant limité, l'information est portée à la fois par la
couleur et par le rythme.

```
DÉMARRAGE
  Bleue clignote lent     → tentative de connexion à l'ESP32
  Bleue fixe              → connexion établie, système prêt

PHASE SCAN
  Jaune clignote lent     → scan TF-Luna en cours (~50 s)
  Jaune fixe              → scan terminé

PHASE TRAITEMENT
  Jaune clignote rapide   → cartographie, détection, calcul A*
  Jaune fixe              → carte et itinéraire prêts

PHASE NAVIGATION
  Verte clignote          → robot en mouvement
  Verte fixe              → destination atteinte

ERREUR
  Rouge clignote rapide   → erreur de communication ou d'exécution
  Rouge fixe              → arrêt d'urgence déclenché
  Toutes clignotent       → erreur critique système

FIN DE MISSION
  Toutes fixes            → mission accomplie
```

La LED jaune porte deux phases distinctes — scan et traitement — différenciées
par la vitesse de clignotement : 0,5 s de période pour le scan, 0,15 s pour le
traitement. Ce choix vient de la contrainte matérielle initiale : le projet ne
disposait que de quatre couleurs.

En pratique la distinction est très lisible, car les deux phases s'enchaînent :
le clignotement lent qui accélère brusquement signale sans ambiguïté que le
scan est fini et que le calcul a commencé.

---

## 4. Clignotement par threads

Un clignotement naïf bloquerait tout le programme :

```python
# NE PAS FAIRE
while True:
    allumer(); time.sleep(0.25)
    eteindre(); time.sleep(0.25)
```

Pendant ces `sleep`, le Pi ne pourrait ni lire le port série, ni calculer.

Chaque LED dispose donc de son propre thread, avec un objet `threading.Event`
pour l'arrêter proprement :

```python
_threads     = { pin: None              for pin in LEDS }
_stop_events = { pin: threading.Event() for pin in LEDS }
```

### Boucle de clignotement

```python
def _clignoter(pin, periode):
    while not _stop_events[pin].is_set():
        lgpio.gpio_write(_chip, pin, 1)
        time.sleep(periode / 2)
        lgpio.gpio_write(_chip, pin, 0)
        time.sleep(periode / 2)
```

Le thread vérifie l'événement d'arrêt à chaque cycle. Il ne peut donc pas
survivre plus d'une période après la demande d'arrêt.

### Arrêt propre

```python
def _arreter_clignotement(pin):
    _stop_events[pin].set()                    # demande l'arrêt
    if _threads[pin] and _threads[pin].is_alive():
        _threads[pin].join(timeout=1)          # attend la fin effective
    _stop_events[pin].clear()                  # réarme pour la prochaine fois
    lgpio.gpio_write(_chip, pin, 0)            # garantit LED éteinte
```

Les quatre étapes comptent. Sans le `join()`, l'ancien thread pourrait écrire
sur la broche après qu'un nouvel état ait été appliqué, produisant un
scintillement parasite. Sans le `clear()`, l'événement resterait armé et le
thread suivant s'arrêterait immédiatement.

`_arreter_clignotement()` est appelée systématiquement au début de `_allumer()`
et `_eteindre()`. Il est donc toujours sûr de changer l'état d'une LED, quel
que soit son état précédent.

### Threads daemon

```python
_threads[pin] = threading.Thread(target=_clignoter, args=(pin, periode),
                                 daemon=True)
```

Le drapeau `daemon=True` permet au programme principal de se terminer sans
attendre les threads de clignotement. Sans lui, un `Ctrl+C` laisserait le
processus suspendu indéfiniment.

---

## 5. Référence des fonctions

### LED 1 — Bleue, système

| Fonction | Effet |
|---|---|
| `led_systeme_attente()` | clignotement lent — connexion en cours |
| `led_systeme_pret()` | fixe — système opérationnel |
| `led_systeme_eteindre()` | éteinte |

### LED 2 — Jaune, scan et traitement

| Fonction | Effet |
|---|---|
| `led_scan_debut()` | clignotement lent — scan en cours |
| `led_scan_fin()` | fixe — scan terminé |
| `led_traitement_debut()` | clignotement rapide — calcul en cours |
| `led_traitement_fin()` | fixe — calcul terminé |
| `led_scan_eteindre()` | éteinte |

### LED 3 — Verte, navigation

| Fonction | Effet |
|---|---|
| `led_navigation_debut()` | clignotement — robot en mouvement |
| `led_navigation_fin()` | fixe — destination atteinte |
| `led_navigation_eteindre()` | éteinte |

### LED 4 — Rouge, erreur

| Fonction | Effet |
|---|---|
| `led_erreur()` | clignotement rapide — erreur signalée |
| `led_arret_urgence()` | fixe — arrêt d'urgence |
| `led_erreur_critique()` | les quatre LEDs clignotent rapidement |
| `led_erreur_eteindre()` | éteinte |

### Utilitaires

| Fonction | Effet |
|---|---|
| `toutes_eteintes()` | éteint tout, arrête tous les threads |
| `mission_accomplie()` | les quatre LEDs fixes |
| `nettoyer()` | éteint tout et libère le contrôleur GPIO |

---

## 6. Intégration avec esp32_link

Le module est importé et piloté automatiquement par `esp32_link.py`. Le code
applicatif n'a normalement **pas besoin de l'appeler directement**.

```python
# Dans esp32_link.py
def avancer(distance_cm):
    led_navigation_debut()
    resultat = _envoyer_commande("FORWARD:{}".format(distance_cm), timeout_s=30)
    if resultat:
        led_navigation_fin()
    return resultat
```

Ce couplage garantit que les LEDs reflètent l'état réel. Une mise à jour
manuelle depuis le code applicatif risquerait de désynchroniser l'affichage de
la réalité — c'est exactement ce qu'il faut éviter sur un système sans écran.

Les appels manuels restent pertinents pour les phases qui ne passent pas par
l'ESP32 :

```python
from pi.leds.status_leds import led_traitement_debut, led_traitement_fin

led_traitement_debut()
grille = construire_grille(points)
chemin = calculer_astar(grille, depart, arrivee)
led_traitement_fin()
```

---

## 7. Nettoyage des GPIO

`lgpio` réserve les broches auprès du noyau. Sans libération explicite, elles
restent verrouillées après la fin du programme et le lancement suivant échoue.

La méthode fiable est `atexit`, qui s'exécute même en cas d'exception non
rattrapée ou de `Ctrl+C` :

```python
import atexit
from pi.leds.status_leds import nettoyer

atexit.register(nettoyer)
```

À placer une seule fois, en tête de `main.py` ou du script de test.

Si une broche reste bloquée malgré tout — message `GPIO busy` au lancement —
un redémarrage du Pi libère systématiquement le contrôleur.

---

## 8. Dépannage

### `RuntimeError: cannot determine SOC peripheral base address`

Le code utilise encore `RPi.GPIO` sur un Pi 5. Vérifiez qu'aucun
`import RPi.GPIO` ne subsiste dans le fichier.

### `ModuleNotFoundError: No module named 'lgpio'`

```bash
cd ~/voiture
source venv/bin/activate
pip install lgpio
```

Attention à bien activer l'environnement virtuel avant l'installation, sinon
le paquet est installé ailleurs que là où le programme le cherche.

### `ModuleNotFoundError: No module named 'pi'`

Problème de chemin Python, pas de LEDs. Lancez les tests depuis la racine du
projet :

```bash
cd ~/voiture
python3 tests/pi/test_leds.py
```

Et vérifiez que l'en-tête du fichier de test contient bien :

```python
import sys, os
sys.path.insert(0, os.path.abspath(
    os.path.join(os.path.dirname(__file__), '../..')))
```

### `lgpio.error: 'GPIO busy'`

Une broche est encore réservée par un processus précédent qui ne s'est pas
terminé proprement. Vérifiez qu'aucune instance du programme ne tourne encore,
sinon redémarrez le Pi.

C'est précisément ce que `atexit.register(nettoyer)` évite.

### Une LED ne s'allume pas

Testez-la isolément :

```bash
python3 -c "
import lgpio, time
chip = lgpio.gpiochip_open(0)
lgpio.gpio_claim_output(chip, 17, 0)
lgpio.gpio_write(chip, 17, 1)
time.sleep(2)
lgpio.gpio_write(chip, 17, 0)
lgpio.gpiochip_close(chip)
"
```

Si rien ne s'allume, vérifiez dans l'ordre : le sens de la LED — anode côté
GPIO, la présence de la résistance, la continuité du fil de masse, et le
numéro de broche physique correspondant au GPIO BCM.

### Les LEDs clignotent de façon irrégulière

Le Pi est saturé. Les threads de clignotement ont une priorité normale et
peuvent être retardés si le processeur est occupé — typiquement pendant une
inférence YOLO.

Ce n'est pas un défaut du module. Si la régularité devient critique, il
faudrait passer par le PWM matériel, mais l'irrégularité reste sans importance
pour un simple indicateur d'état.

---

*Documentation rédigée dans le cadre du projet Robot Voiture EEIA 2026*
