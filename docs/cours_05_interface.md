# Cours 05 — L'interface web

## Flask, threads et état partagé

> **Obsolète — interface web retirée du projet.** Le pilotage se fait
> désormais directement en **VNC/SSH** sur le Pi (voir `README.md`) :
> plus de serveur Flask, plus de point d'accès WiFi dédié, plus de
> `pi/web/`. Ce document est conservé pour sa valeur pédagogique propre
> — Flask, threads, état partagé et verrous restent des concepts utiles
> — mais ne décrit plus l'architecture du projet. Toute nouvelle
> fonctionnalité de suivi de mission devra passer par un script exécuté
> directement sur le Pi, pas par une API HTTP.

Ce dernier document traite de l'interface de contrôle : pourquoi elle
existe, comment elle est architecturée, et quel problème de concurrence
elle a fallu résoudre.

C'est aussi le document qui montre comment un composant ajouté tard dans
un projet peut s'intégrer sans rien casser — à condition de respecter les
frontières déjà établies.

---

## Table des matières

1. [Pourquoi une interface web](#1-pourquoi-une-interface-web)
2. [Le point d'accès WiFi](#2-le-point-daccès-wifi)
3. [Le problème de concurrence](#3-le-problème-de-concurrence)
4. [L'état partagé et le verrou](#4-létat-partagé-et-le-verrou)
5. [La séquence de mission dans un thread](#5-la-séquence-de-mission-dans-un-thread)
6. [Le serveur Flask](#6-le-serveur-flask)
7. [Le mode manuel](#7-le-mode-manuel)
8. [L'exécution des tests](#8-lexécution-des-tests)
9. [Le client JavaScript](#9-le-client-javascript)
10. [Le service systemd](#10-le-service-systemd)

---

## 1. Pourquoi une interface web

### 1.1 Le besoin

Une fois le robot posé dans l'arène, il n'y a plus d'écran, plus de
clavier, plus de câble. Trois besoins subsistent.

**Lancer la mission.** Le robot ne doit pas démarrer tout seul à
l'allumage : on peut vouloir allumer le Pi pour reflasher l'ESP32 ou
consulter un fichier.

**Voir ce qui se passe.** Sans écran, les quatre LEDs donnent une
indication grossière. Elles ne disent pas combien de points ont été
scannés, ni quelle erreur s'est produite.

**Piloter à la main.** Pour calibrer une distance, vérifier un angle,
tester la pince — sans écrire de script à chaque fois.

### 1.2 Les alternatives écartées

**Un bouton poussoir.** Simple, instantané, ne dépend de rien. Mais un
bouton ne donne aucun retour d'information, et ne permet pas de piloter le
bras.

**Une connexion SSH.** Aucun matériel supplémentaire, mais il faut un
ordinateur et un réseau. Le jour de la démonstration, c'est fragile.

**Un écran embarqué.** Coût, encombrement, câblage, et une surface
d'affichage minuscule.

L'interface web réunit les avantages : aucun matériel supplémentaire,
retour d'information riche, pilotage complet, et un téléphone suffit.

### 1.3 Ce qu'elle coûte

Le démarrage du point d'accès prend une trentaine de secondes après
l'allumage — bien plus qu'un bouton. Et il faut un téléphone à portée.

Rien n'empêche d'ajouter un bouton physique plus tard, en complément.

---

## 2. Le point d'accès WiFi

### 2.1 Un réseau sans Internet

Le Pi crée son propre réseau WiFi, sans être connecté à quoi que ce soit.
NetworkManager le permet nativement sur Raspberry Pi OS.

```bash
nmcli connection add \
    type wifi \
    ifname wlan0 \
    con-name Hotspot \
    ssid ROBOT_EEIA \
    802-11-wireless.mode ap \
    ipv4.method shared \
    wifi-sec.key-mgmt wpa-psk \
    wifi-sec.psk "eeia2026"
```

Deux options méritent explication.

`802-11-wireless.mode ap` fait du Pi un **point d'accès** et non un
client. Sans cela, il chercherait un réseau existant.

`ipv4.method shared` active un serveur DHCP. Les clients reçoivent une
adresse automatiquement, et le Pi prend **10.42.0.1**. Aucune
configuration côté téléphone.

### 2.2 Les réglages de compatibilité

La configuration par défaut fonctionnait sur certains téléphones et pas
sur d'autres. Il a fallu la restreindre :

```bash
nmcli connection modify Hotspot wifi-sec.proto rsn
nmcli connection modify Hotspot wifi-sec.pairwise ccmp
nmcli connection modify Hotspot wifi-sec.group ccmp
nmcli connection modify Hotspot wifi-sec.pmf 1
nmcli connection modify Hotspot 802-11-wireless.band bg
nmcli connection modify Hotspot 802-11-wireless.channel 6
```

Chacun règle un problème précis.

`proto rsn` force le **WPA2 pur**, sans repli vers WPA1. Certains
téléphones refusent une configuration ambiguë.

`pairwise ccmp` et `group ccmp` imposent le chiffrement **AES**
uniquement, en excluant TKIP, l'ancien algorithme.

`pmf 1` **désactive** le 802.11w — *Protected Management Frames*. C'est
une sécurité supplémentaire du WiFi moderne, mal gérée par certains
chipsets. NetworkManager l'active en mode optionnel par défaut, ce qui
suffisait à faire échouer l'association sur les appareils Xiaomi.

`band bg` et `channel 6` imposent la bande 2,4 GHz et un canal bas,
universellement supportés.

Le principe de dépannage à retenir : **quand un appareil se connecte et
un autre non, chercher une option de négociation, pas une panne**.

### 2.4 Le piège des données mobiles

Un dernier problème, purement côté téléphone. Le point d'accès n'offre
pas Internet. Android — particulièrement sous MIUI — considère alors le
WiFi comme inutilisable et route tout le trafic HTTP vers la **4G**, où
`10.42.0.1` n'existe évidemment pas.

Le symptôme est déroutant : le téléphone est connecté au réseau, mais la
page reste inaccessible. Couper les données mobiles règle immédiatement le
problème, ce qui confirme le diagnostic.

Le réglage permanent est de désactiver le basculement automatique dans les
options WiFi.

---

## 3. Le problème de concurrence

### 3.1 La contrainte fondamentale

`/dev/ttyUSB0` ne peut être ouvert que par **un seul processus**. C'est
une contrainte du système d'exploitation, pas un choix de conception.

Or l'interface web doit pouvoir lancer une mission qui utilise ce port, et
`esp32_link.py` détient une connexion série globale.

### 3.2 L'architecture qui ne marche pas

L'approche naturelle serait deux processus séparés :

```
Processus 1 : serveur web
Processus 2 : mission

        ✗ les deux voudraient ouvrir /dev/ttyUSB0
        ✗ le second échouerait
```

### 3.3 L'architecture retenue

**Un seul processus, deux fils d'exécution.**

```
        Processus unique — python3 -m pi.web.serveur
        │
        ├── Thread principal : serveur Flask
        │     écoute sur 0.0.0.0:8080
        │     répond aux requêtes HTTP
        │     ne bloque jamais
        │     ne touche jamais à l'ESP32
        │
        ├── Thread mission (créé à la demande)
        │     scan → cartographie → A* → collecte
        │     détient la connexion série
        │     consulte etat.arret_demande() entre chaque étape
        │
        └── État partagé — mission/etat.py
              protégé par un threading.Lock
              le serveur lit et pose des drapeaux
              la mission écrit sa progression
```

Le point essentiel : **le serveur ne parle jamais directement à
l'ESP32**. Il pose un drapeau dans l'état partagé, et le thread mission
le consulte.

Ce découplage a deux vertus. Une requête HTTP qui traîne ne peut pas
bloquer le robot. Et une mission qui plante ne fait pas tomber
l'interface.

### 3.4 Threads et processus

Un rappel utile pour les participants.

```
Processus  : mémoire séparée, ne partage rien
             → deux processus ne peuvent pas se passer un objet Python

Thread     : mémoire partagée dans le même processus
             → deux threads voient les mêmes variables
             → d'où le besoin de synchronisation
```

Nous utilisons des threads précisément parce qu'ils partagent la mémoire.
C'est ce qui permet à `etat` d'être un objet unique visible des deux
côtés.

---

## 4. L'état partagé et le verrou

### 4.1 Pourquoi un verrou est nécessaire

Deux threads qui modifient la même variable peuvent produire un résultat
incohérent. L'exemple canonique :

```
Thread A veut faire  compteur += 1
Thread B veut faire  compteur += 1

Décomposé en trois opérations machine :
    1. lire compteur
    2. ajouter 1
    3. écrire compteur

Entrelacement possible :
    A lit 5
    B lit 5              ← avant que A n'ait écrit
    A calcule 6, écrit 6
    B calcule 6, écrit 6  ← une incrémentation perdue

Résultat : 6 au lieu de 7
```

Ce genre de bug est **intermittent** et dépend du hasard de
l'ordonnancement — donc très difficile à reproduire.

### 4.2 Le verrou

```python
import threading

class EtatRobot:
    def __init__(self):
        self._verrou = threading.Lock()
        self._phase  = VEILLE
        # ...

    def definir_phase(self, phase):
        with self._verrou:
            self._phase = phase

    def phase(self):
        with self._verrou:
            return self._phase
```

Le `with self._verrou:` garantit qu'**un seul thread à la fois** exécute
le bloc. Les autres attendent leur tour.

L'instruction `with` assure aussi la libération du verrou même si une
exception survient — c'est le même mécanisme que pour l'ouverture de
fichiers.

### 4.3 Le risque du verrou

Un verrou mal utilisé provoque un **interblocage** — deux threads qui
s'attendent mutuellement et se figent définitivement.

La règle appliquée pour l'éviter : **aucun appel externe à l'intérieur
d'un bloc verrouillé**. Les sections critiques sont courtes — une
affectation, une lecture — et n'appellent jamais une autre méthode qui
pourrait vouloir le même verrou.

Un contre-exemple à ne pas écrire :

```python
def definir_phase(self, phase):
    with self._verrou:
        self._phase = phase
        self.journaliser("...")    # journaliser prend AUSSI le verrou
                                   # → interblocage
```

Le code correct sort l'appel du bloc :

```python
def definir_phase(self, phase):
    with self._verrou:
        self._phase = phase
    self.journaliser("Phase : {}".format(LIBELLES.get(phase, phase)))
```

### 4.4 Les verrous logiques

Au-delà du verrou technique, l'état porte trois **verrous logiques** qui
s'excluent mutuellement :

```python
_mission_active   # une mission tourne
_manuel_actif     # une commande manuelle s'exécute
_test_en_cours    # un test tourne en sous-processus
```

Chaque demande vérifie les trois autres avant d'accepter :

```python
def demarrer_mission(self):
    with self._verrou:
        if self._mission_active:
            return False
        if self._manuel_actif:
            return False
        if self._test_en_cours is not None:
            return False
        self._mission_active = True
        # ...
        return True
```

Le retour booléen permet à l'appelant de savoir si sa demande a été
acceptée, sans exception.

Ces trois vérifications ont été ajoutées après coup. La première version
ne vérifiait que `_mission_active`, ce qui laissait la possibilité de
lancer une mission pendant un test — et donc deux processus se disputant
le port série.

### 4.5 Le drapeau d'arrêt

```python
def demander_arret(self):
    with self._verrou:
        self._arret_demande = True

def arret_demande(self):
    with self._verrou:
        return self._arret_demande
```

C'est le mécanisme de **coopération** entre le serveur et la mission. Le
serveur ne peut pas tuer un thread proprement en Python ; il pose donc un
drapeau, et la mission le consulte volontairement.

```python
def _verifier_arret():
    if etat.arret_demande():
        etat.journaliser("Interruption — immobilisation du robot")
        try:
            esp32_link.stop()
        except Exception:
            pass
        return True
    return False
```

Ce modèle a une conséquence importante : **l'arrêt n'est pas
instantané**. Si la mission attend la fin d'un `FORWARD:30`, elle ne
verra le drapeau qu'après. C'est pourquoi il existe en plus un arrêt
d'urgence qui envoie `STOP` directement.

### 4.6 Le journal circulaire

```python
from collections import deque

TAILLE_JOURNAL = 60
self._journal = deque(maxlen=TAILLE_JOURNAL)
```

Un `deque` avec `maxlen` supprime automatiquement les plus anciens
éléments quand la limite est atteinte. Sans cette limite, une mission
longue ferait croître le journal indéfiniment — et chaque réponse HTTP
transporterait un historique de plus en plus lourd, quatre fois par
seconde.

### 4.7 L'export

```python
def exporter(self):
    with self._verrou:
        return {
            'phase'        : self._phase,
            'nb_points'    : len(self._points_scan),
            'points_scan'  : self._points_scan,
            'grille'       : self._grille,
            'journal'      : list(self._journal),
            # ...
        }
```

Une seule méthode produit tout ce dont le navigateur a besoin, sous forme
d'un dictionnaire sérialisable en JSON.

Le `list(self._journal)` fait une **copie**. Sans elle, le navigateur
recevrait une référence à la structure vivante, susceptible d'être
modifiée pendant la sérialisation.

---

## 5. La séquence de mission dans un thread

### 5.1 La structure

```python
def executer():
    try:
        etat.definir_phase(CONNEXION)
        esp32_link.connecter()
        etat.definir_connexion(True)

        if _verifier_arret():
            etat.terminer_mission(VEILLE)
            return

        points = _phase_scan()
        if points is None:
            etat.terminer_mission(ERREUR)
            return

        if _verifier_arret():
            etat.terminer_mission(VEILLE)
            return

        # ... traitement, collecte ...

        etat.terminer_mission(TERMINE)

    except Exception as e:
        etat.definir_erreur(str(e))
        etat.journaliser(traceback.format_exc())
        etat.terminer_mission(ERREUR)

    finally:
        try:
            esp32_link.deconnecter()
        except Exception:
            pass
        etat.definir_connexion(False)
```

### 5.2 Ne jamais laisser une exception s'échapper

Un thread dont la fonction lève une exception **meurt silencieusement**.
Le programme principal continue, sans aucune indication. Le symptôme
serait une mission qui s'arrête sans explication, l'interface restant
bloquée sur la dernière phase affichée.

D'où le `try / except` qui englobe tout, et le `traceback.format_exc()`
qui envoie la trace complète dans le journal — visible depuis le
téléphone.

### 5.3 Le finally libère toujours le port

Que la mission réussisse, échoue ou soit interrompue, le port série est
fermé. Sans cette garantie, une mission plantée laisserait le port ouvert
et bloquerait toute commande manuelle jusqu'au redémarrage du serveur.

### 5.4 Les points d'interruption

`_verifier_arret()` est appelé **entre** chaque phase, jamais pendant.
C'est le compromis du modèle coopératif : l'arrêt est propre — le robot
est immobilisé, l'état est cohérent — mais il n'est pas immédiat.

### 5.5 Les phases non encore branchées

```python
def _phase_traitement(points):
    etat.definir_phase(TRAITEMENT)
    led_traitement_debut()

    # ── À REMPLACER par les appels réels ──
    etat.journaliser("Modules mapping/ et navigation/ non branchés")
    etat.definir_grille(None)
    etat.definir_objets([], {})
    # ──────────────────────────────────────

    led_traitement_fin()
    return True
```

Les phases 3 et 4 contiennent des blocs marqués, avec en commentaire
**exactement les appels à écrire**. Cette approche a un mérite : la
structure complète est testable dès maintenant. On peut lancer une
mission, voir les phases défiler, vérifier que l'arrêt fonctionne — sans
que la cartographie soit terminée.

---

## 6. Le serveur Flask

### 6.1 Le minimum de Flask

```python
from flask import Flask, render_template, jsonify, request

app = Flask(__name__)

@app.route('/')
def accueil():
    return render_template('index.html')

@app.route('/api/etat')
def api_etat():
    return jsonify(etat.exporter())
```

Le décorateur `@app.route` associe une URL à une fonction. `jsonify`
convertit un dictionnaire Python en réponse JSON avec les bons en-têtes.

C'est tout ce qu'il faut connaître de Flask pour lire ce serveur.

### 6.2 La séparation des routes

```
GET  /                        → la page HTML
GET  /api/etat                → l'état complet, interrogé 2 fois/s
POST /api/mission/demarrer    → lancer
POST /api/mission/arreter     → arrêter proprement
POST /api/mission/urgence     → arrêt immédiat
POST /api/manuel/<action>     → commande manuelle
POST /api/manuel/bras         → angles précis
POST /api/connexion/fermer    → libérer le port série
POST /api/reinitialiser       → repasser en veille
GET  /api/tests               → catalogue des tests
POST /api/tests/<nom>         → lancer un test
```

La convention respecte les verbes HTTP : `GET` pour lire sans effet de
bord, `POST` pour agir.

### 6.3 Le lancement de la mission

```python
@app.route('/api/mission/demarrer', methods=['POST'])
def api_demarrer():
    if etat.manuel_actif():
        return jsonify({'ok': False,
                        'message': 'Commande manuelle en cours'}), 409

    if not etat.demarrer_mission():
        return jsonify({'ok': False,
                        'message': 'Mission déjà en cours'}), 409

    fil = threading.Thread(target=sequence.executer, daemon=True)
    fil.start()

    return jsonify({'ok': True, 'message': 'Mission lancée'})
```

Trois points.

Le code **409 Conflict** est le code HTTP approprié : la requête est
valide mais l'état actuel ne permet pas de la satisfaire.

Le thread est créé avec `daemon=True`, ce qui permet au programme de se
terminer sans attendre sa fin. Sans cela, un `Ctrl+C` laisserait le
processus suspendu.

La fonction **retourne immédiatement** après `fil.start()`. Elle
n'attend pas la fin de la mission — qui prendrait plusieurs minutes.
Le navigateur reçoit sa réponse instantanément, et suit la progression
par l'interrogation périodique de `/api/etat`.

### 6.4 L'arrêt d'urgence

```python
@app.route('/api/mission/urgence', methods=['POST'])
def api_urgence():
    etat.demander_arret()

    def _stopper():
        try:
            esp32_link.stop()
        except Exception as e:
            etat.journaliser("Échec arrêt d'urgence : {}".format(e))

    threading.Thread(target=_stopper, daemon=True).start()
    return jsonify({'ok': True, 'message': "Arrêt d'urgence envoyé"})
```

Deux actions simultanées : poser le drapeau, **et** envoyer `STOP`
directement sans attendre que la mission le consulte.

L'envoi se fait dans un thread séparé pour que la réponse HTTP soit
immédiate. Si le port série ne répond pas, la requête n'attend pas.

C'est la seule route qui contourne le modèle coopératif. Un arrêt
d'urgence doit être immédiat, et cela justifie l'exception.

---

## 7. Le mode manuel

### 7.1 Le dictionnaire d'actions

```python
ACTIONS_MANUELLES = {
    'avancer'     : (esp32_link.avancer,        'Avancer'),
    'reculer'     : (esp32_link.reculer,        'Reculer'),
    'gauche'      : (esp32_link.tourner_gauche, 'Rotation gauche'),
    'droite'      : (esp32_link.tourner_droite, 'Rotation droite'),
    'scan'        : (esp32_link.scanner,        'Scan'),
    'saisir'      : (esp32_link.saisir,         'Fermer la pince'),
    # ...
}
```

Un dictionnaire associe chaque nom d'action à la fonction et à son
libellé. En Python, une fonction est un objet qu'on peut stocker et
transmettre — c'est ce qui rend ce motif possible.

L'avantage sur une cascade de `if / elif` : ajouter une action demande une
ligne, et une seule route les gère toutes.

```python
@app.route('/api/manuel/<action>', methods=['POST'])
def api_manuel(action):
    if action not in ACTIONS_MANUELLES:
        return jsonify({'ok': False,
                        'message': 'Action inconnue'}), 400
    fonction, libelle = ACTIONS_MANUELLES[action]
    # ...
```

Le `<action>` dans l'URL est un paramètre que Flask extrait et passe à la
fonction.

### 7.2 L'exécution dans un thread court

```python
def _executer_manuel(action, fonction, libelle, valeur):
    try:
        if not etat.esp32_connecte():
            esp32_link.connecter()
            etat.definir_connexion(True)

        if action == 'scan':
            points = fonction()
            etat.definir_points_scan(points)
        elif valeur is not None:
            fonction(valeur)
        else:
            fonction()

    except Exception as e:
        etat.journaliser("Échec commande manuelle : {}".format(e))

    finally:
        etat.liberer_manuel()
```

Pourquoi un thread pour une commande courte ? Parce que `avancer(100)`
prend six secondes. Sans thread, la requête HTTP resterait ouverte tout ce
temps, et l'interface paraîtrait figée.

Le `finally` garantit la libération du verrou manuel. Sans lui, une
exception laisserait `_manuel_actif` à `True` définitivement — et tous les
boutons resteraient grisés.

### 7.3 La connexion à la demande

```python
if not etat.esp32_connecte():
    esp32_link.connecter()
    etat.definir_connexion(True)
```

Le mode manuel ouvre la connexion tout seul. Pas besoin de lancer une
mission d'abord.

C'est ce qui rend l'interface utilisable pour la **calibration** : on
appuie sur « Avancer 20 cm », on mesure au mètre, on ajuste. Sans SSH,
sans script.

### 7.4 Le bouton « Libérer le port série »

```python
@app.route('/api/connexion/fermer', methods=['POST'])
def api_fermer_connexion():
    if etat.mission_active():
        return jsonify({'ok': False, 'message': 'Mission en cours'}), 409

    esp32_link.deconnecter()
    etat.definir_connexion(False)
    return jsonify({'ok': True, 'message': 'Port série libéré'})
```

Ce bouton existe pour Thonny. Le serveur garde `/dev/ttyUSB0` ouvert entre
deux commandes manuelles, ce qui empêcherait de reflasher l'ESP32.

Ce bouton ferme la liaison **sans arrêter le serveur**. On reflashe, puis
la commande manuelle suivante rouvre le port automatiquement.

C'est un exemple d'ergonomie née de l'usage réel : personne ne l'aurait
prévu en concevant l'interface, mais il devient indispensable dès qu'on
travaille sur le terrain.

---

## 8. L'exécution des tests

### 8.1 Le besoin

Une fois le robot dans l'arène, on ne peut plus lancer un test au
clavier. D'où un panneau qui les exécute depuis l'interface.

### 8.2 Trois catégories de tests

```
Calcul pur    → aucun matériel, exécutable à tout moment
Port série    → besoin de /dev/ttyUSB0, refusé pendant une mission
GPIO          → INDISPONIBLE
```

Le troisième cas mérite explication. Le serveur détient déjà le
contrôleur GPIO via `status_leds`, et `lgpio` réserve les broches auprès
du noyau. Un sous-processus se ferait rejeter avec `GPIO busy`.

`test_leds.py` est donc exclu du catalogue, et l'interface l'indique
explicitement plutôt que de laisser l'utilisateur découvrir l'échec.

### 8.3 Le catalogue

```python
TESTS = {
    'grille': {
        'chemin'       : 'tests/pi/test_occupancy_grid.py',
        'titre'        : "Grille d'occupation",
        'description'  : '...',
        'besoin_serie' : False,
        'duree'        : '~5 s',
    },
    'scan': {
        'chemin'       : 'tests/pi/test_scan.py',
        'besoin_serie' : True,
        'duree'        : '~60 s',
    },
    # ...
}
```

Les métadonnées permettent à l'interface de construire ses boutons
automatiquement, avec la durée attendue et un badge « port série » quand
c'est le cas.

### 8.4 L'exécution en sous-processus

```python
processus = subprocess.Popen(
    [sys.executable, '-u', chemin_absolu],
    cwd                = RACINE_PROJET,
    stdout             = subprocess.PIPE,
    stderr             = subprocess.STDOUT,
    universal_newlines = True,
    bufsize            = 1,
)

for ligne in processus.stdout:
    etat.ajouter_sortie_test(ligne.rstrip('\n'))
```

Quatre éléments importants.

`sys.executable` désigne l'interpréteur Python **courant**. Quand le
serveur tourne dans l'environnement virtuel, cela pointe vers
`venv/bin/python3`, garantissant l'accès aux dépendances.

`cwd = RACINE_PROJET` définit le répertoire de travail. C'est ce qui
permet aux imports `from pi.mapping...` de fonctionner.

`-u` désactive la **mise en tampon** de la sortie Python. Sans cette
option, Python garderait tout en mémoire jusqu'à la fin du script, et on
ne verrait rien pendant soixante secondes sur un test de scan.

`stderr = subprocess.STDOUT` fusionne les deux flux, pour que les traces
d'erreur apparaissent au bon endroit dans la sortie.

La boucle `for ligne in processus.stdout` lit **au fur et à mesure** et
transmet chaque ligne à l'état. L'affichage est donc progressif.

### 8.5 La libération du port avant un test

```python
if info['besoin_serie'] and liberer_serie is not None:
    liberer_serie()
```

Un test qui a besoin du port série ne peut pas l'ouvrir si le serveur le
détient. La fonction `liberer_serie` est passée par le serveur :

```python
def _liberer():
    esp32_link.deconnecter()
    etat.definir_connexion(False)

ok, message = tests_runner.lancer(nom, liberer_serie=_liberer)
```

Ce motif — passer une fonction en argument — évite que `tests_runner`
importe `esp32_link`. Le module reste indépendant de ce qu'il libère,
et donc réutilisable.

C'est le même motif que le callback de `servo.scanner()`, rencontré au
cours 02. On le retrouve souvent : **injecter la dépendance plutôt que de
l'importer**.

---

## 9. Le client JavaScript

### 9.1 L'interrogation périodique

```javascript
const INTERVALLE_MS = 500;

async function rafraichir() {
  const reponse = await fetch('/api/etat');
  const etat    = await reponse.json();

  majEnTete(etat);
  majBoutons(etat);
  majIndicateurs(etat);
  majScan(etat);
  majTests(etat);
  majJournal(etat);
}

setInterval(rafraichir, INTERVALLE_MS);
```

Le navigateur demande l'état deux fois par seconde et redessine.

### 9.2 Pourquoi le polling et non WebSocket

Un WebSocket serait plus élégant : le serveur pousserait les mises à jour
au lieu d'être interrogé.

Nous avons choisi le polling pour trois raisons. Il est **plus simple** —
aucune dépendance supplémentaire, aucune gestion de reconnexion. La
**charge est négligeable** : deux requêtes par seconde sur un réseau local
avec un seul client. Et il est **plus robuste** : si le WiFi coupe une
seconde, la requête suivante repart comme si rien ne s'était passé, sans
logique de reconnexion à écrire.

### 9.3 Aucun état côté client

Le JavaScript ne conserve rien. À chaque rafraîchissement, il reconstruit
l'affichage depuis les données reçues.

La conséquence : on peut recharger la page, se connecter depuis un second
téléphone, ou fermer et rouvrir le navigateur — l'affichage sera toujours
correct. **La source de vérité est le Pi.**

Deux exceptions, uniquement pour l'optimisation :

```javascript
let dernierNbPoints = -1;
let dernierJournal  = 0;
```

Ces variables évitent de redessiner la vue polaire et le journal quand
rien n'a changé. Redessiner 181 cercles SVG deux fois par seconde
ralentirait un téléphone modeste inutilement.

### 9.4 Le dessin de la vue polaire

```javascript
const cx = 200;    // centre horizontal
const cy = 210;    // le robot, en bas
const distanceMax = Math.max(...points.map(p => p[1]), 50);
const echelle = 185 / distanceMax;

points.forEach(([angle, distance]) => {
  const rad = angle * Math.PI / 180;
  const r   = distance * echelle;
  const x   = cx + r * Math.cos(rad);
  const y   = cy - r * Math.sin(rad);
  // ...
});
```

Deux points à noter.

L'**échelle automatique** : `185 / distanceMax` adapte le dessin à la
portée réellement observée. Un scan dans un couloir étroit et un scan en
espace ouvert remplissent tous deux le cadre.

Le **signe moins** dans `cy - r * Math.sin(rad)`. En mathématiques, y
croît vers le haut ; en SVG, il croît vers le bas. Sans cette inversion,
le scan apparaîtrait retourné verticalement.

C'est le même piège que l'inversion des lignes dans
`occupancy_grid.exporter()`, rencontré au cours 04. Il revient dès qu'on
mélange convention mathématique et convention d'affichage.

### 9.5 L'échappement du texte

```javascript
function echapper(texte) {
  const div = document.createElement('div');
  div.textContent = texte;
  return div.innerHTML;
}
```

Le journal peut contenir des messages d'erreur avec des caractères
spéciaux. Insérer du texte brut dans du HTML permettrait à un `<` d'être
interprété comme une balise.

Cette fonction utilise le navigateur lui-même pour faire la conversion :
`textContent` traite la chaîne comme du texte pur, `innerHTML` la relit
sous sa forme échappée.

### 9.6 Le grisage des boutons

```javascript
function majBoutons(etat) {
  const testActif = etat.test_en_cours !== null
                 && etat.test_en_cours !== undefined;
  const occupe = etat.mission_active || etat.manuel_actif || testActif;

  document.getElementById('btn-demarrer').disabled = occupe;
  document.getElementById('bloc-manuel').disabled  = occupe;
}
```

Le `<fieldset>` du panneau manuel se désactive d'un coup, ce qui grise
tous les contrôles qu'il contient — c'est une propriété du HTML, pas du
JavaScript.

**Ce grisage est du confort, pas de la sécurité.** La vraie protection est
côté serveur, qui refuse la requête avec un code 409. Un appel direct à
l'API contournerait l'interface mais pas le verrou.

---

## 10. Le service systemd

### 10.1 L'unité

```ini
[Unit]
Description=Interface web Robot Voiture EEIA 2026
After=network.target NetworkManager.service

[Service]
Type=simple
User=pv
WorkingDirectory=/home/pv/voiture
Environment="PYTHONUNBUFFERED=1"
ExecStart=/home/pv/voiture/venv/bin/python3 -m pi.web.serveur
Restart=on-failure
RestartSec=5

[Install]
WantedBy=multi-user.target
```

### 10.2 Les directives qui comptent

`WorkingDirectory` règle définitivement le problème d'imports rencontré
pendant le développement. Le service démarre toujours depuis la racine du
projet, donc `import pi.communication.esp32_link` fonctionne sans
manipulation de `sys.path`.

`After=network.target NetworkManager.service` retarde le démarrage
jusqu'à ce que le réseau soit prêt. Sans cela, le serveur pourrait tenter
d'écouter avant que `wlan0` n'existe.

`Restart=on-failure` avec `RestartSec=5` relance le serveur cinq secondes
après un plantage. Utile le jour de la démonstration : une exception non
rattrapée ne laisse pas l'interface morte.

`User=pv` fait tourner le service sous un compte non privilégié.
L'appartenance au groupe `dialout` suffit pour accéder au port série.

`PYTHONUNBUFFERED=1` rend les `print()` visibles immédiatement dans
`journalctl`, au lieu d'être mis en tampon.

### 10.3 Les commandes utiles

```bash
sudo journalctl -u robot-web -f        # logs en direct
sudo systemctl restart robot-web        # redémarrer
sudo systemctl stop robot-web           # arrêter, pour développer à la main
sudo systemctl disable robot-web        # ne plus démarrer au boot
```

La deuxième est celle qu'on utilise le plus : après avoir modifié un
fichier Python, un redémarrage du service suffit. Les fichiers statiques —
CSS et JavaScript — ne demandent qu'un rafraîchissement du navigateur.

---

## Ce qu'il faut retenir

**Un seul processus, deux fils.** Contrainte imposée par le port série,
qui ne peut être ouvert qu'une fois. Les threads partagent la mémoire, ce
qui permet l'état commun.

**Le serveur ne touche jamais au matériel.** Il pose des drapeaux, la
mission les consulte. Ce découplage protège l'interface d'un plantage de
la mission, et inversement.

**Tout état partagé est verrouillé, et les sections critiques sont
courtes.** Aucun appel externe dans un bloc verrouillé, sous peine
d'interblocage.

**L'arrêt coopératif n'est pas instantané.** D'où un arrêt d'urgence
distinct, qui contourne le modèle.

**Le grisage des boutons est de l'ergonomie ; le refus serveur est de la
sécurité.** Les deux sont nécessaires, mais seul le second protège
réellement.

**Le client ne conserve aucun état.** La source de vérité est toujours le
Pi, ce qui rend l'interface robuste aux rechargements et aux
déconnexions.

---

## Fin de la série

| Fichier | Contenu |
|---|---|
| 00 | Vue d'ensemble, architecture, choix fondamentaux |
| 01 | Capteurs : physique, formules, avantages et limites |
| 02 | Drivers ESP32 expliqués module par module |
| 03 | Communication Pi ↔ ESP32, protocole et pièges |
| 04 | Cartographie, repères et géométrie |
| 05 | Interface web, threads et état partagé |

Les points restant ouverts, à traiter quand le code sera écrit :
l'algorithme A\* en détail, la localisation par recalage sur le mur des
poubelles, et l'identification des formes par réseau de neurones.
