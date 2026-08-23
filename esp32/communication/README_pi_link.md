# `pi_link.py` — Communication ESP32 → Raspberry Pi

## Projet Robot Voiture EEIA 2026

Ce module est le **serveur de commandes** embarqué sur l'ESP32. Il écoute en
permanence les ordres envoyés par le Raspberry Pi via le câble USB, les traduit
en appels aux drivers matériels, et renvoie une réponse structurée.

C'est le seul point d'entrée du Pi vers le matériel : aucun autre module ESP32
ne communique directement avec l'extérieur.

---

## Table des matières

1. [Position dans l'architecture](#1-position-dans-larchitecture)
2. [Le problème de l'UART0 sur ESP32](#2-le-problème-de-luart0-sur-esp32)
3. [Mécanisme de lecture non bloquante](#3-mécanisme-de-lecture-non-bloquante)
4. [Protocole de communication](#4-protocole-de-communication)
5. [Machine à états — le drapeau `_occupe`](#5-machine-à-états--le-drapeau-_occupe)
6. [Référence des fonctions](#6-référence-des-fonctions)
7. [Cycle de vie complet](#7-cycle-de-vie-complet)
8. [Gestion des erreurs](#8-gestion-des-erreurs)
9. [Ajouter une nouvelle commande](#9-ajouter-une-nouvelle-commande)
10. [Dépannage](#10-dépannage)

---

## 1. Position dans l'architecture

```
                    Raspberry Pi 5
                          │
                          │  câble USB (/dev/ttyUSB0)
                          │  115200 bauds, 8N1
                          ▼
        ┌─────────────────────────────────────┐
        │            pi_link.py               │
        │  ┌───────────────────────────────┐  │
        │  │ _lire_commande()              │  │
        │  │ _parser_commande()            │  │
        │  │ _executer()  ← dispatcher     │  │
        │  │ _envoyer()                    │  │
        │  └───────────────────────────────┘  │
        └───────┬─────────┬─────────┬─────────┘
                │         │         │
        ┌───────▼───┐ ┌───▼────┐ ┌──▼──────────┐
        │deplacement│ │  arm   │ │servo+tf_luna│
        │   .py     │ │  .py   │ │             │
        └───────────┘ └────────┘ └─────────────┘
```

`pi_link.py` ne contient **aucune logique matérielle**. Il ne fait que router
des chaînes de caractères vers les bonnes fonctions des drivers. Toute la
complexité (PWM, I2C, encodeurs, correction de trajectoire) reste dans les
drivers sous-jacents.

Ce découpage a une conséquence pratique : si une commande ne fonctionne pas,
le bug est presque toujours dans le driver appelé, pas dans `pi_link.py`.
Testez toujours le driver isolément avant de suspecter la communication.

---

## 2. Le problème de l'UART0 sur ESP32

C'est le point le plus important de ce module, et celui qui a coûté le plus
de temps pendant le développement.

### Ce qui ne marche pas

Sur ESP32, le port USB est câblé sur **UART0**, qui est aussi le canal du
REPL MicroPython (la console interactive de Thonny). Tenter de l'instancier
directement échoue :

```python
from machine import UART
_uart = UART(0, baudrate=115200)
# → OSError: (-259, 'ESP_ERR_INVALID_STATE')
```

L'UART0 est déjà réservé par le système. Il existe une astuce pour le libérer :

```python
import uos
uos.dupterm(None, 1)   # désactive le REPL
```

Mais cette approche a un défaut rédhibitoire : une fois exécutée depuis
`main.py`, **Thonny ne peut plus se connecter**. Vous êtes verrouillé dehors
et devez repasser par le bouton BOOT pour reflasher. Pour un projet
pédagogique où les participants vont modifier le code en permanence, c'est
inacceptable.

### Ce qui marche

MicroPython expose le même port USB via `sys.stdin` et `sys.stdout`. On les
utilise directement, sans toucher à l'UART :

```python
sys.stdout.buffer.write((message + "\n").encode('utf-8'))   # écriture
sys.stdin.read(1)                                            # lecture
```

Deux détails comptent ici.

**Pourquoi `.buffer` et pas `sys.stdout.write()` directement ?** `.buffer`
donne accès au flux en octets bruts, sans passer par la couche texte du REPL
qui peut réencoder ou mettre en tampon. Côté Pi, pyserial lit des octets — on
lui envoie des octets.

**Pourquoi pas `sys.stdout.flush()` ?** Cette méthode n'existe pas dans
MicroPython. L'appeler lève `AttributeError: 'TextIOWrapper' object has no
attribute 'flush'`. L'écriture est directe, il n'y a rien à vider.

---

## 3. Mécanisme de lecture non bloquante

`sys.stdin.read(1)` est **bloquant** : appelé sans précaution, il fige le
programme jusqu'à réception d'un caractère. Le robot cesserait de répondre.

La solution est `uselect`, l'équivalent MicroPython de `uart.any()` :

```python
_poll = uselect.poll()
_poll.register(sys.stdin, uselect.POLLIN)
```

`_poll.poll(0)` avec un timeout de zéro retourne immédiatement : la liste est
non vide si un caractère attend, vide sinon. On ne lit que quand on sait
qu'il y a quelque chose.

### Accumulation caractère par caractère

Il n'existe pas de `readline()` non bloquant. On lit donc un caractère à la
fois et on accumule dans `_buffer` jusqu'au `\n` :

```
Pi envoie : "FORWARD:30\n"

Appel 1 → 'F'  → _buffer = "F"          → retourne None
Appel 2 → 'O'  → _buffer = "FO"         → retourne None
...
Appel 10 → '0' → _buffer = "FORWARD:30" → retourne None
Appel 11 → '\n' → ligne complète         → retourne "FORWARD:30"
                  _buffer remis à ""
```

La boucle `while _poll.poll(0)` vide tout ce qui est disponible à chaque
passage. Si la commande complète est déjà arrivée dans le tampon série, elle
est reconstituée en un seul appel à `_lire_commande()`.

Conséquence importante : **`_lire_commande()` retourne `None` la plupart du
temps**, et ce n'est pas une erreur. C'est le comportement normal quand aucune
ligne complète n'est disponible.

---

## 4. Protocole de communication

Texte simple, une commande par ligne, terminée par `\n`. Encodage UTF-8.

### Commandes reçues (Pi → ESP32)

| Commande | Argument | Driver appelé | Durée typique |
|---|---|---|---|
| `SCAN` | — | `servo.scanner()` + `tf_luna` | 50 s |
| `FORWARD:30` | distance cm | `deplacement.avancer()` | 2 – 10 s |
| `BACKWARD:20` | distance cm | `deplacement.reculer()` | 2 – 10 s |
| `ROTATE_RIGHT:90` | angle ° | `deplacement.tourner_droite()` | 2 – 5 s |
| `ROTATE_LEFT:90` | angle ° | `deplacement.tourner_gauche()` | 2 – 5 s |
| `GRAB` | — | `arm.fermer_pince()` | < 1 s |
| `RELEASE` | — | `arm.ouvrir_pince()` | < 1 s |
| `ARM_UP` | — | `arm.position_repos()` | 2 – 3 s |
| `ARM_DOWN` | — | `arm.position_saisie()` | 2 – 3 s |
| `ARM:120,90` | bras, pince | `arm.bouger_bras()` + `bouger_pince()` | 1 – 3 s |
| `BASE_LEFT` | — | `arm.orienter_base_gauche()` | < 1 s |
| `BASE_RIGHT` | — | `arm.orienter_base_droite()` | < 1 s |
| `BASE_CENTER` | — | `arm.orienter_base_centre()` | < 1 s |
| `STOP` | — | `deplacement.arreter()` | immédiat |
| `STATUS` | — | `deplacement.lire_orientation()` | immédiat |

### Réponses émises (ESP32 → Pi)

| Réponse | Signification | Quand |
|---|---|---|
| `READY` | ESP32 initialisé et prêt | une fois, au démarrage |
| `SCAN:angle,distance` | un point de mesure | pendant `SCAN`, ~181 fois |
| `SCAN_DONE` | scan terminé, servo recentré | fin de `SCAN` |
| `ORIENTATION:87.5` | cap actuel en degrés | avant `OK` sur déplacements |
| `OK` | commande exécutée avec succès | après exécution complète |
| `BUSY` | commande rejetée, ESP32 occupé | si `_occupe` était déjà `True` |
| `ERROR:message` | exception pendant l'exécution | en cas d'échec |

### Règle fondamentale — `OK` arrive après

`OK` n'est pas un accusé de réception. Il signifie « l'action physique est
terminée ». Pour `FORWARD:30`, le Pi attend donc **pendant tout le
déplacement** avant de recevoir sa réponse.

C'est un choix délibéré : le Pi n'a pas besoin de deviner quand le robot a
fini de bouger, il le sait. Cela impose en revanche des timeouts généreux
côté Pi — 30 s pour un déplacement, 30 s pour un scan.

### Exemple d'échange complet

```
Pi                              ESP32
 │                                │
 │                          (démarrage, calibration MPU ~1s)
 │ ◄──────── READY ───────────────│
 │                                │
 │────── FORWARD:30 ─────────────►│
 │                                │  avancer(30) — encodeurs + correction
 │                                │  ... 2 secondes ...
 │ ◄─── ORIENTATION:1.4 ──────────│
 │ ◄─────── OK ───────────────────│
 │                                │
 │────────── SCAN ───────────────►│
 │ ◄──── SCAN:0,28 ───────────────│
 │ ◄──── SCAN:1,28 ───────────────│
 │ ◄──── SCAN:2,28 ───────────────│
 │            ... 181 points ...  │
 │ ◄────── SCAN_DONE ─────────────│
 │                                │
 │──────── ARM:120,90 ───────────►│
 │                                │  bouger_bras(120) + bouger_pince(90)
 │ ◄─────── OK ───────────────────│
```

---

## 5. Machine à états — le drapeau `_occupe`

L'ESP32 ne traite qu'une commande à la fois. Le drapeau booléen `_occupe`
protège contre les commandes concurrentes.

```
        ┌──────────────────────────────┐
        │      _occupe = False         │
        │      (au repos, écoute)      │
        └──────────┬───────────────────┘
                   │ commande reçue
                   ▼
        ┌──────────────────────────────┐
        │      _occupe = True          │
        │   _executer() en cours       │
        └──────────┬───────────────────┘
                   │
      ┌────────────┼────────────┐
      │            │            │
   succès      exception     STOP reçu
      │            │            │
      ▼            ▼            ▼
    'OK'      'ERROR:...'   arrêt moteurs
      │            │         + 'OK'
      └────────────┴────────────┘
                   │ finally: _occupe = False
                   ▼
        ┌──────────────────────────────┐
        │      _occupe = False         │
        └──────────────────────────────┘
```

### Trois comportements dans la boucle principale

**`STOP` est traité avant tout.** Le test `if nom == 'STOP'` vient en premier,
avant même la vérification de `_occupe`. Le robot peut donc toujours être
arrêté, même en plein déplacement. C'est une mesure de sécurité — si le Pi
détecte un obstacle imminent, il ne doit pas attendre la fin du mouvement.

**Toute autre commande pendant une exécution reçoit `BUSY`.** L'ESP32 ne met
rien en file d'attente. Le choix d'une file aurait rendu le comportement moins
prévisible : le Pi ne saurait pas combien de commandes sont en attente ni
quand elles s'exécuteront. Avec `BUSY`, le Pi garde le contrôle du timing et
réessaie lui-même.

**`_occupe` est remis à `False` dans un bloc `finally`.** Même si le driver
lève une exception, le drapeau est libéré. Sans ce `finally`, une seule erreur
bloquerait l'ESP32 définitivement en état occupé — plus aucune commande ne
passerait jusqu'au reset.

---

## 6. Référence des fonctions

### Fonctions internes

#### `_envoyer(message)`

Écrit un message sur le port USB, avec ajout automatique du `\n`.

```python
_envoyer('OK')                    # envoie "OK\n"
_envoyer('SCAN:45,120')           # envoie "SCAN:45,120\n"
```

Utilise `sys.stdout.buffer.write()` en octets bruts. Ne jamais remplacer par
`print()` — `print()` passe par la couche texte du REPL et peut ajouter des
caractères parasites que pyserial interprétera mal.

#### `_lire_commande()`

Lit de façon non bloquante et retourne une ligne complète, ou `None`.

```python
commande = _lire_commande()
if commande:
    # une ligne complète a été reçue
```

Retourne `None` dans trois cas : aucun caractère disponible, ligne incomplète
en cours d'accumulation, ou ligne vide (juste un `\n`).

#### `_parser_commande(commande)`

Sépare le nom de la commande de son argument sur le premier `:` rencontré.

```python
_parser_commande('FORWARD:30')   # → ('FORWARD', '30')
_parser_commande('ARM:120,90')   # → ('ARM', '120,90')
_parser_commande('SCAN')         # → ('SCAN', None)
```

Le `split(':', 1)` avec la limite à 1 est important : il permet à l'argument
de contenir lui-même des `:` sans casser le parsing.

#### `_callback_scan(angle)`

Passé à `servo.scanner()` comme fonction de rappel. Appelé à chaque pas du
servo, il lit le TF-Luna et transmet le point au Pi.

```python
def _callback_scan(angle):
    distance = lire_distance_stable()
    if distance != -1:
        _envoyer("SCAN:{},{}".format(angle, distance))
```

Les mesures invalides (amplitude hors plage `[100, 65534]`) retournent `-1`
et ne sont **jamais envoyées**. Le Pi reçoit donc parfois moins de 181 points,
ce qui est normal.

Ce découplage est volontaire : `servo.py` ne connaît pas le TF-Luna ni le
protocole. Il appelle simplement une fonction à chaque pas. On pourrait
changer de capteur sans toucher au driver servo.

#### `_executer(nom, valeur)`

Le dispatcher. Une longue chaîne de `if / elif` qui associe chaque nom de
commande à un appel de driver, puis émet la réponse.

Toute la fonction est enveloppée dans `try / except / finally` :

```python
try:
    # ... dispatch et exécution ...
except Exception as e:
    _envoyer("ERROR:{}".format(str(e)))
finally:
    _occupe = False
```

Aucune exception ne peut faire planter la boucle principale. Le Pi est
toujours informé, et l'ESP32 redevient toujours disponible.

### Fonction publique

#### `demarrer()`

Point d'entrée unique, appelé depuis `main.py`. Ne retourne jamais.

```python
# main.py
from communication.pi_link import demarrer
demarrer()
```

Séquence :

1. `_calibrer()` — calibration du MPU6050, environ 1 seconde, **robot immobile**
2. `_envoyer('READY')` — signale au Pi que le système est opérationnel
3. Boucle infinie : lecture → parsing → dispatch → exécution

Le `time.sleep_ms(10)` en fin de boucle évite de saturer le CPU. À 100 Hz, la
latence de réaction reste imperceptible.

---

## 7. Cycle de vie complet

### Au démarrage de l'ESP32

```
Mise sous tension / reset
        │
        ▼
boot.py (si présent)
        │
        ▼
main.py → from communication.pi_link import demarrer
        │
        ├─► import des drivers en cascade :
        │     deplacement.py → motors.py, mpu6050.py, encodeur.py
        │     arm.py         → charge arm_etats.json ou recalibre
        │     servo.py       → positionne le servo à 90°
        │     tf_luna.py     → ouvre UART1 sur GPIO 4/16
        │
        ▼
demarrer()
        │
        ├─► _calibrer()      — MPU6050, ~1 s, ne pas bouger
        ├─► _envoyer('READY')
        │
        ▼
    boucle infinie
```

Le temps total entre la mise sous tension et l'émission de `READY` est
d'environ **3 à 5 secondes** : démarrage MicroPython, imports, recalibration
éventuelle du bras, calibration du MPU. C'est pourquoi le Pi attend jusqu'à
10 secondes avant de conclure à un échec.

### Pendant l'exécution

La boucle tourne à 100 Hz. Tant qu'aucune commande n'arrive, elle ne fait
qu'appeler `_lire_commande()` — qui retourne `None` — et dormir 10 ms.

Pendant l'exécution d'une commande longue (`FORWARD`, `SCAN`), la boucle est
**bloquée** dans `_executer()`. Les caractères envoyés par le Pi pendant ce
temps s'accumulent dans le tampon série matériel et seront lus au retour dans
la boucle. Aucune commande n'est perdue, elles sont simplement traitées avec
retard — et recevront `BUSY` si `_occupe` est encore actif au moment du
traitement.

---

## 8. Gestion des erreurs

### Erreurs remontées au Pi

Toute exception dans un driver devient un message `ERROR:` :

```
ERROR:could not convert string to float: 'abc'
    → FORWARD:abc — argument non numérique

ERROR:format attendu ARM:angle_bras,angle_pince
    → ARM:120 — un seul angle au lieu de deux

ERROR:commande inconnue - FORWARDS
    → faute de frappe dans le nom de commande
```

Le message inclut le texte de l'exception Python, ce qui aide énormément au
diagnostic depuis le Pi sans avoir à rebrancher Thonny.

### Erreurs silencieuses côté ESP32

Certaines conditions ne remontent pas d'erreur mais provoquent un
comportement inattendu — à connaître :

**Un encodeur défaillant.** `deplacement.avancer()` vérifie les capteurs après
300 ms. Si le capteur requis ne compte pas, la fonction s'arrête et affiche un
message local, mais `pi_link` renverra quand même `OK` puisqu'aucune exception
n'a été levée. Le robot n'aura pas bougé. Symptôme côté Pi : `OK` arrive
anormalement vite.

**Un angle hors limites sur le bras.** `arm.py` applique un clamping
automatique et affiche un avertissement, mais n'échoue pas. `ARM:250,90`
appliquera 180° au bras. C'est voulu — le modèle RL ne doit jamais casser le
matériel — mais le Pi ne sait pas que sa valeur a été corrigée.

**Une mesure TF-Luna invalide.** Le point est simplement omis du scan. Si
l'environnement est très sombre ou très réfléchissant, le scan peut renvoyer
beaucoup moins de points que prévu sans qu'aucune erreur ne soit signalée.

---

## 9. Ajouter une nouvelle commande

Trois modifications, dans cet ordre.

**Étape 1 — ajouter la branche dans `_executer()` :**

```python
elif nom == 'MA_COMMANDE':
    mon_driver.ma_fonction(float(valeur))
    _envoyer('OK')
```

**Étape 2 — ajouter l'import en tête de fichier :**

```python
from drivers.mon_driver import ma_fonction
```

**Étape 3 — ajouter la fonction miroir dans `esp32_link.py` côté Pi :**

```python
def ma_commande(valeur):
    """Docstring décrivant l'effet physique."""
    return _envoyer_commande("MA_COMMANDE:{}".format(valeur), timeout_s=15)
```

Trois règles à respecter pour rester cohérent avec l'existant : le nom de
commande est en **majuscules sans accent**, l'argument est séparé par `:` et
les sous-arguments par `,`, et `OK` est émis **après** l'action, jamais avant.

Pensez aussi à mettre à jour le tableau du protocole dans
`architecture_robot_eeia.md` — c'est le document de référence de l'équipe.

---

## 10. Dépannage

### `OSError: (-259, 'ESP_ERR_INVALID_STATE')` à l'import

Du code tente d'instancier `UART(0)`. Vérifiez qu'aucune version ancienne de
`pi_link.py` ne traîne sur l'ESP32, et qu'il n'y a pas d'`import machine.UART`
résiduel en tête de fichier.

### `AttributeError: 'TextIOWrapper' object has no attribute 'flush'`

Un appel à `sys.stdout.flush()` subsiste quelque part. Cette méthode n'existe
pas en MicroPython — supprimez la ligne.

### Le Pi ne reçoit jamais `READY`

Dans l'ordre de probabilité :

Thonny est encore ouvert et monopolise le port. Vérifiez avec
`ps aux | grep thonny` et tuez le processus avec `pkill -f thonny`.

Le Pi ouvre le port avec DTR/RTS actifs, ce qui redémarre l'ESP32 en mode
bootloader. Voir la section correspondante du README de `esp32_link.py` — les
lignes `dtr = False` et `rts = False` doivent être posées **avant** `open()`.

L'ESP32 plante pendant l'initialisation d'un driver, avant même d'atteindre
`_envoyer('READY')`. Rebranchez Thonny et lancez `main.py` manuellement pour
voir la trace d'erreur.

### L'ESP32 renvoie `BUSY` en permanence

Le drapeau `_occupe` est resté bloqué à `True`. En principe impossible grâce
au `finally`, sauf si le code a été modifié. Vérifiez que le bloc
`finally: _occupe = False` est bien présent dans `_executer()`. Un reset
matériel débloque la situation.

### Le port disparaît en cours de test — `Errno 5`

L'ESP32 a redémarré, presque toujours à cause d'une chute de tension au
démarrage des moteurs (brownout). Le périphérique USB se ré-énumère et le
descripteur de fichier du Pi devient invalide.

C'est un problème d'alimentation, pas de logiciel. Vérifiez que l'ESP32 est
alimenté par la batterie du robot et non par le seul port USB du Pi, et
envisagez un condensateur de découplage de 470 µF à 1000 µF aux bornes de
l'alimentation moteurs.

---

*Documentation rédigée dans le cadre du projet Robot Voiture EEIA 2026*
