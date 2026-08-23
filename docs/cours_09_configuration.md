# Cours 09 — Configuration et intégration

## Assembler, régler, vérifier

> **Mise à jour architecture.** Ce document suppose l'ancienne
> architecture : réglages exposés via l'interface web (retirée, voir
> cours 05), séquence de mission utilisant `astar`/`motion_planner`
> (retirés, voir cours 06), et le pipeline TF-Luna/A\* pour la
> cartographie (voir cours 04). Le mécanisme de config par défaut +
> surcharge JSON (sections 2-3) reste d'actualité dans `pi/config.py`,
> sans les routes web ni le panneau de réglage (section 5). Les sections
> 6-7 (assemblage de mission, interface du modèle RL) illustrent des
> principes toujours valables mais un code à réécrire pour la navigation
> ArUco.

Dernier document de la série. Il traite de ce qui reste quand tous les
modules existent : les faire fonctionner **ensemble**, permettre de les
régler sans reprogrammer, et vérifier que l'ensemble tient avant une
démonstration.

C'est aussi le document qui décrit comment la partie du collègue — le
modèle par renforcement du bras — se branche sur l'existant.

---

## Table des matières

1. [Pourquoi un système de configuration](#1-pourquoi-un-système-de-configuration)
2. [La structure de config.py](#2-la-structure-de-configpy)
3. [Le mécanisme de surcharge](#3-le-mécanisme-de-surcharge)
4. [La validation des paramètres](#4-la-validation-des-paramètres)
5. [Le panneau de réglage](#5-le-panneau-de-réglage)
6. [L'assemblage de la mission](#6-lassemblage-de-la-mission)
7. [L'interface du modèle par renforcement](#7-linterface-du-modèle-par-renforcement)
8. [La stratégie de test](#8-la-stratégie-de-test)
9. [La liste de vérification](#9-la-liste-de-vérification)
10. [Ce qui reste ouvert](#10-ce-qui-reste-ouvert)

---

## 1. Pourquoi un système de configuration

### 1.1 Les paramètres qu'on ne peut pas fixer d'avance

Le projet contient une quarantaine de valeurs numériques. Certaines sont
des constantes physiques — le diamètre des roues, le nombre de trous du
disque. D'autres sont des **réglages** qui dépendent des conditions
réelles.

```
        Kp du correcteur de trajectoire   → dépend du sol, du poids
        Marge d'inertie des rotations     → dépend de la vitesse
        Seuil de confiance de la vision   → dépend du modèle entraîné
        Rayon de dilatation               → dépend de la précision voulue
        Distance d'arrêt devant un objet  → dépend de la géométrie du bras
```

Aucune de ces valeurs ne peut être déterminée en théorie. Toutes
demandent des essais.

### 1.2 Le coût de l'ajustement sans système

Sans mécanisme dédié, ajuster `Kp` demande de sortir le robot de l'arène,
brancher un écran, éditer un fichier, redémarrer le service, remettre le
robot, refaire l'essai.

Cinq minutes par tentative. Vingt tentatives pour trouver la bonne valeur.

### 1.3 Ce qu'on veut

Modifier un paramètre **depuis le téléphone**, en dix secondes, sans
sortir le robot de l'arène ni redémarrer quoi que ce soit.

---

## 2. La structure de config.py

### 2.1 Le principe

Toutes les valeurs réglables au même endroit, groupées par domaine,
chacune documentée.

```python
# config.py
# Paramètres du Robot Voiture EEIA 2026
#
# Les valeurs ci-dessous sont les valeurs PAR DÉFAUT.
# Elles peuvent être surchargées par data/config_local.json,
# écrit depuis l'interface web.
#
# Chaque paramètre porte :
#   - sa valeur par défaut
#   - son unité
#   - la plage acceptable
#   - une note sur son effet
# ─────────────────────────────────────────────────────────────

# ═══════════════════════════════════════
# ARÈNE ET POUBELLES
# ═══════════════════════════════════════

ARENE_LARGEUR_CM = 200
ARENE_HAUTEUR_CM = 200

NB_POUBELLES            = 4
POUBELLE_LARGEUR_CM     = 22.4    # le long du mur
POUBELLE_PROFONDEUR_CM  = 21.5    # saillie depuis le mur
POUBELLE_ESPACEMENT_CM  = 30.0    # bord à bord

# Calculé, ne pas régler directement
ENTRAXE_POUBELLES_CM = POUBELLE_LARGEUR_CM + POUBELLE_ESPACEMENT_CM

# Correspondance position → forme, dans l'ordre du repère
ORDRE_POUBELLES = ['cube', 'pave', 'sphere', 'cylindre']


# ═══════════════════════════════════════
# GRILLE ET NAVIGATION
# ═══════════════════════════════════════

RESOLUTION_GRILLE_CM = 5.0
RAYON_DILATATION_CM  = 20.0       # demi-dimension robot + marge

DISTANCE_MANOEUVRE_CM   = 60.0    # avancée avant cartographie
DISTANCE_SAISIE_CM      = 15.0    # arrêt devant un objet
TOLERANCE_APPROCHE_CM   = 2.0

SEUIL_ROTATION_DEG  = 3.0         # rotation minimale émise
SEUIL_DISTANCE_CM   = 3.0         # avance minimale émise


# ═══════════════════════════════════════
# DÉTECTION
# ═══════════════════════════════════════

SEUIL_POINTS_MUR        = 15      # points alignés minimum
SEUIL_POINTS_OBJET      = 8       # points maximum pour un objet
POINTS_MIN_POUBELLE     = 5
TOLERANCE_ALIGNEMENT_CM = 5.0
TOLERANCE_ESPACEMENT_CM = 8.0


# ═══════════════════════════════════════
# VISION
# ═══════════════════════════════════════

MODE_VISION          = True
SEUIL_CONFIANCE      = 0.60
CAMERA_INDEX         = 0
CAMERA_LARGEUR_PX    = 640
CAMERA_HAUTEUR_PX    = 480
CAMERA_FOV_DEG       = 64.0       # à mesurer, voir cours 08
NB_VUES_VOTE         = 1          # 1 = pas de vote, 3 = vote
SAUVEGARDER_IMAGES   = True


# ═══════════════════════════════════════
# RECALAGE
# ═══════════════════════════════════════

RECALAGE_ACTIF          = True
RECALAGE_TOUS_LES_N     = 3       # recalage complet tous les N objets
SCAN_PARTIEL_SECTEUR_DEG = 60     # secteur du scan de recalage


# ═══════════════════════════════════════
# COMMUNICATION
# ═══════════════════════════════════════

PORT_USB  = '/dev/ttyUSB0'
BAUDRATE  = 115200
PORT_WEB  = 8080


# ═══════════════════════════════════════
# PARAMÈTRES ESP32
# Transmis à l'ESP32, ou dupliqués dans son propre config.py
# ═══════════════════════════════════════

KP_TRAJECTOIRE   = 5              # gain du correcteur proportionnel
SEUIL_CORRECTION = 1              # déviation minimale corrigée
MARGE_INERTIE    = 3              # degrés avant la cible en rotation
```

### 2.2 Les trois catégories

Il est utile de distinguer, dans la documentation de chaque paramètre :

**Les constantes physiques** — diamètre des roues, nombre de trous. Elles
ne changent que si on change le matériel. Elles ne devraient **pas** être
exposées dans l'interface : les modifier par erreur casserait tout.

**Les réglages d'ajustement** — Kp, seuils, marges. Ce sont eux qu'on veut
régler depuis le téléphone.

**Les valeurs calculées** — l'entraxe, la distance par impulsion. Elles
dérivent d'autres paramètres et ne doivent jamais être saisies
directement.

---

## 3. Le mécanisme de surcharge

### 3.1 Le principe

```
        config.py            valeurs par défaut, versionnées dans git
              │
              ▼
        config_local.json    surcharges, écrites par l'interface,
              │              NON versionnées
              ▼
        valeurs effectives
```

Le fichier JSON ne contient que les paramètres **modifiés**, pas tous.

```json
{
  "KP_TRAJECTOIRE": 8,
  "MARGE_INERTIE": 5,
  "SEUIL_CONFIANCE": 0.7
}
```

### 3.2 Le chargement

```python
import json
import os
import sys

FICHIER_LOCAL = 'data/config_local.json'


def _charger_surcharges():
    """
    Applique les surcharges du fichier JSON aux variables
    de ce module.

    Les valeurs par défaut définies plus haut restent en place
    pour tout paramètre absent du fichier.
    """
    if not os.path.exists(FICHIER_LOCAL):
        return {}

    try:
        with open(FICHIER_LOCAL, 'r') as f:
            surcharges = json.load(f)
    except (json.JSONDecodeError, OSError) as e:
        print("[CONFIG] Fichier local illisible : {}".format(e))
        print("[CONFIG] Valeurs par défaut conservées")
        return {}

    module = sys.modules[__name__]
    appliquees = {}

    for cle, valeur in surcharges.items():
        if not hasattr(module, cle):
            print("[CONFIG] Paramètre inconnu ignoré : {}".format(cle))
            continue
        setattr(module, cle, valeur)
        appliquees[cle] = valeur

    if appliquees:
        print("[CONFIG] {} surcharge(s) appliquée(s)".format(len(appliquees)))

    return appliquees


SURCHARGES_ACTIVES = _charger_surcharges()

# Recalculer les valeurs dérivées APRÈS les surcharges
ENTRAXE_POUBELLES_CM = POUBELLE_LARGEUR_CM + POUBELLE_ESPACEMENT_CM
```

### 3.3 Le point important sur les valeurs dérivées

`ENTRAXE_POUBELLES_CM` est calculé à partir de deux paramètres
surchargeables. Il **doit être recalculé après** l'application des
surcharges.

Si on le laissait uniquement en haut du fichier, modifier
`POUBELLE_ESPACEMENT_CM` depuis l'interface ne changerait pas l'entraxe —
et la détection utiliserait une valeur incohérente.

C'est un piège discret : le paramètre est bien modifié, mais son effet ne
se propage pas.

### 3.4 Le tolérance aux erreurs

Le chargement ne doit **jamais** empêcher le démarrage. Un fichier JSON
corrompu, un paramètre inconnu, une valeur du mauvais type — dans tous les
cas, on avertit et on continue avec les valeurs par défaut.

Un robot qui refuse de démarrer parce qu'un fichier de réglage est mal
formé serait bien plus gênant qu'un robot qui démarre avec des réglages
d'usine.

### 3.5 Le .gitignore

```
data/config_local.json
```

Ce fichier contient les réglages d'**un exemplaire** du robot, dans **une**
arène. Il n'a rien à faire dans le dépôt partagé : chaque participant aura
les siens.

---

## 4. La validation des paramètres

### 4.1 Le danger

Une valeur aberrante saisie depuis l'interface peut rendre le robot
inutilisable, voire endommager le matériel.

```
        RAYON_DILATATION_CM = 200   → toute la grille interdite
        KP_TRAJECTOIRE = 500        → oscillations violentes
        DISTANCE_SAISIE_CM = -5     → comportement indéfini
        SEUIL_CONFIANCE = 5         → aucune détection jamais acceptée
```

### 4.2 Les bornes déclarées

```python
BORNES = {
    'KP_TRAJECTOIRE'        : (1,    20,   'int'),
    'SEUIL_CORRECTION'      : (0.5,  10,   'float'),
    'MARGE_INERTIE'         : (0,    15,   'float'),
    'RAYON_DILATATION_CM'   : (5,    40,   'float'),
    'RESOLUTION_GRILLE_CM'  : (2,    20,   'float'),
    'DISTANCE_SAISIE_CM'    : (5,    40,   'float'),
    'SEUIL_CONFIANCE'       : (0.1,  0.95, 'float'),
    'POUBELLE_ESPACEMENT_CM': (5,    100,  'float'),
    'POINTS_MIN_POUBELLE'   : (2,    30,   'int'),
    'NB_VUES_VOTE'          : (1,    5,    'int'),
    # ...
}
```

Chaque entrée donne le minimum, le maximum et le type attendu.

### 4.3 La fonction de validation

```python
def valider(cle, valeur):
    """
    Vérifie qu'une valeur est acceptable pour un paramètre.

    Retourne (valide, valeur_convertie, message).
    """
    if cle not in BORNES:
        return False, None, "Paramètre non réglable : {}".format(cle)

    mini, maxi, type_attendu = BORNES[cle]

    try:
        if type_attendu == 'int':
            valeur = int(valeur)
        elif type_attendu == 'float':
            valeur = float(valeur)
    except (TypeError, ValueError):
        return False, None, "Valeur non numérique"

    if valeur < mini or valeur > maxi:
        return False, None, "Valeur hors bornes [{}, {}]".format(mini, maxi)

    return True, valeur, "OK"
```

### 4.4 La liste blanche

Le dictionnaire `BORNES` sert aussi de **liste blanche** : seuls les
paramètres qui y figurent sont modifiables depuis l'interface.

Les constantes physiques — diamètre des roues, pins GPIO, port série — n'y
sont pas, donc ne peuvent pas être touchées par erreur.

C'est une application du principe de moindre privilège : n'exposer que ce
qui doit l'être.

---

## 5. Le panneau de réglage

### 5.1 Les routes

```python
@app.route('/api/config')
def api_config():
    """Retourne les paramètres réglables et leurs valeurs actuelles."""
    parametres = []

    for cle, (mini, maxi, type_attendu) in config.BORNES.items():
        parametres.append({
            'cle'    : cle,
            'valeur' : getattr(config, cle),
            'min'    : mini,
            'max'    : maxi,
            'type'   : type_attendu,
            'defaut' : cle in config.SURCHARGES_ACTIVES,
        })

    return jsonify({'parametres': parametres})


@app.route('/api/config', methods=['POST'])
def api_config_modifier():
    """
    Modifie un ou plusieurs paramètres.
    Refusé si une mission est en cours.
    """
    if etat.mission_active():
        return jsonify({'ok': False,
                        'message': 'Mission en cours'}), 409

    donnees = request.get_json(silent=True) or {}
    acceptes = {}
    refuses  = []

    for cle, valeur in donnees.items():
        valide, convertie, message = config.valider(cle, valeur)
        if valide:
            acceptes[cle] = convertie
        else:
            refuses.append("{} : {}".format(cle, message))

    if acceptes:
        config.appliquer_et_sauvegarder(acceptes)
        etat.journaliser("Paramètres modifiés : {}".format(
            ', '.join(acceptes.keys())))

    return jsonify({
        'ok'       : len(refuses) == 0,
        'acceptes' : acceptes,
        'refuses'  : refuses,
        'message'  : "{} accepté(s), {} refusé(s)".format(
                        len(acceptes), len(refuses)),
    })


@app.route('/api/config/defaut', methods=['POST'])
def api_config_defaut():
    """Supprime toutes les surcharges et revient aux valeurs d'usine."""
    if etat.mission_active():
        return jsonify({'ok': False, 'message': 'Mission en cours'}), 409

    config.reinitialiser()
    return jsonify({'ok': True,
                    'message': 'Valeurs par défaut restaurées — '
                               'redémarrage nécessaire'})
```

### 5.2 L'application immédiate ou différée

Tous les paramètres ne se comportent pas de la même façon.

**Application immédiate.** Les paramètres lus à chaque usage prennent
effet dès la modification.

```python
if abs(deviation) > config.SEUIL_CORRECTION:     # relu à chaque appel
    correction = int(deviation * config.KP_TRAJECTOIRE)
```

**Application différée.** Les paramètres lus une fois à l'initialisation
demandent un redémarrage.

```python
_pwm = PWM(Pin(PIN_SERVO), freq=FREQUENCE_PWM)   # lu une seule fois
```

Il faut le signaler dans l'interface, sinon l'utilisateur croira que sa
modification n'a pas été prise en compte.

```python
NECESSITE_REDEMARRAGE = {
    'CAMERA_INDEX', 'CAMERA_LARGEUR_PX', 'CAMERA_HAUTEUR_PX',
    'PORT_USB', 'BAUDRATE', 'PORT_WEB',
}
```

### 5.3 La règle d'écriture du code

Pour qu'un paramètre soit modifiable à chaud, il faut le **lire au moment
de l'utiliser**, pas le capturer au chargement du module.

```python
# NON — capture la valeur à l'import
from pi.config import KP_TRAJECTOIRE
correction = deviation * KP_TRAJECTOIRE

# OUI — relit la valeur courante
import pi.config as config
correction = deviation * config.KP_TRAJECTOIRE
```

C'est une différence subtile mais déterminante. Le premier style
figerait tous les paramètres au démarrage.

### 5.4 Les paramètres de l'ESP32

Ceux-là posent un problème particulier : ils vivent dans un autre
microcontrôleur, avec son propre `config.py`.

Trois approches.

**Dupliquer et reflasher.** Simple mais lent — il faut brancher Thonny.

**Transmettre au démarrage.** Le Pi envoie les paramètres à l'ESP32 après
la connexion, via une commande dédiée.

```
        Pi → ESP32 : "CONFIG:KP=8,MARGE=5"
        ESP32      : "OK"
```

**Laisser figés.** Les paramètres ESP32 changent rarement une fois réglés.

La deuxième est la plus élégante et demande peu de travail — une commande
supplémentaire dans `pi_link.py`. C'est celle que je recommanderais.

---

## 6. L'assemblage de la mission

### 6.1 La séquence complète

Une fois tous les modules écrits, `sequence.py` prend sa forme finale.

```python
def executer():
    try:
        # ── Connexion ──
        etat.definir_phase(CONNEXION)
        esp32_link.connecter()
        etat.definir_connexion(True)
        if _verifier_arret(): return _fin(VEILLE)

        # ── Manœuvre initiale ──
        etat.definir_phase(MANOEUVRE)
        _degager_du_mur()
        if _verifier_arret(): return _fin(VEILLE)

        # ── Double scan ──
        etat.definir_phase(SCAN)
        points = _double_scan()
        if points is None: return _fin(ERREUR)
        if _verifier_arret(): return _fin(VEILLE)

        # ── Traitement ──
        etat.definir_phase(TRAITEMENT)
        grille, poubelles, candidats = _cartographier(points)
        if poubelles is None: return _fin(ERREUR)

        position = _recalage_complet(grille, poubelles)
        tournee  = _planifier_tournee(grille, position, candidats)

        if _verifier_arret(): return _fin(VEILLE)

        # ── Collecte ──
        etat.definir_phase(NAVIGATION)
        for index, objet in enumerate(tournee):
            if _verifier_arret(): return _fin(VEILLE)
            _traiter_objet(grille, poubelles, objet, index)

        return _fin(TERMINE)

    except Exception as e:
        etat.definir_erreur(str(e))
        etat.journaliser(traceback.format_exc())
        return _fin(ERREUR)

    finally:
        try:
            esp32_link.deconnecter()
        except Exception:
            pass
        etat.definir_connexion(False)
```

### 6.2 Le traitement d'un objet

```python
def _traiter_objet(grille, poubelles, objet, index):
    """
    Cycle complet pour un objet : navigation, identification,
    saisie, dépôt, mise à jour de la carte.
    """
    etat.journaliser("Objet {}/{}".format(index + 1, etat.objets_total()))

    # Navigation
    chemin = astar.calculer_chemin(grille, etat.cellule_robot(), objet)
    if chemin is None:
        etat.journaliser("Aucun chemin — objet ignoré")
        return

    chemin = astar.lisser_chemin(grille, chemin)
    commandes = motion_planner.chemin_vers_commandes(
        chemin, etat.cap(), config.RESOLUTION_GRILLE_CM)

    if not motion_planner.executer_commandes(commandes):
        etat.journaliser("Navigation interrompue — objet ignoré")
        return

    # Recalage léger
    if config.RECALAGE_ACTIF:
        localisation.recaler_partiel()

    # Approche finale
    if not motion_planner.approche_finale():
        etat.journaliser("Approche échouée — objet ignoré")
        return

    # Identification
    classe, confiance = vision.identifier()
    etat.journaliser("Identifié : {} ({:.2f})".format(classe, confiance))

    if classe not in config.ORDRE_POUBELLES:
        etat.journaliser("Non trié — objet suivant")
        return

    # Saisie
    esp32_link.bras_bas()
    esp32_link.saisir()
    esp32_link.bras_haut()

    # Transport et dépôt
    cible = poubelles[classe]
    chemin = astar.calculer_chemin(grille, etat.cellule_robot(), cible)
    if chemin is None:
        etat.journaliser("Poubelle inaccessible")
        esp32_link.relacher()
        return

    motion_planner.executer_commandes(
        motion_planner.chemin_vers_commandes(
            astar.lisser_chemin(grille, chemin),
            etat.cap(), config.RESOLUTION_GRILLE_CM))

    esp32_link.relacher()
    esp32_link.base_centre()
    etat.incrementer_traites()

    # Recalage complet — on est devant le mur, c'est le bon moment
    if config.RECALAGE_ACTIF and (index + 1) % config.RECALAGE_TOUS_LES_N == 0:
        localisation.recaler_complet(grille, poubelles)

    # Mise à jour de la carte
    grille.liberer_objet(objet, config.RAYON_DILATATION_CM)
    etat.definir_grille(grille.exporter())
```

### 6.3 Les principes appliqués

**Chaque échec fait passer à l'objet suivant**, jamais planter la
mission. Un objet inaccessible n'empêche pas de trier les autres.

**L'arrêt est vérifié entre chaque étape**, pas seulement au début.

**La carte est mise à jour** et renvoyée à l'interface après chaque
collecte, pour que l'opérateur voie la progression.

**Le recalage complet a lieu devant le mur**, où il est le moins coûteux
et le plus précis.

---

## 7. L'interface du modèle par renforcement

### 7.1 Ce que fait le collègue

Le bras est piloté par un agent entraîné par renforcement. Son travail
consiste à apprendre la séquence de mouvements qui saisit un objet — plutôt
que de la programmer explicitement.

```
        observation → agent → action → environnement → récompense
             ↑                                              │
             └──────────────────────────────────────────────┘
```

### 7.2 Ce que le projet lui fournit

**Les actions.** Trois angles commandables, avec garde-fous.

```python
from pi.communication.esp32_link import commander_bras_rl

commander_bras_rl(angle_bras, angle_pince)
```

Côté ESP32, `arm.py` applique un clamp automatique. L'agent peut proposer
n'importe quelle valeur sans jamais endommager le matériel — ce qui est
essentiel pendant la phase d'exploration.

**L'observation.** Trois dictionnaires exposés par `arm.py`.

```python
from drivers.arm import etat_base, etat_bras, etat_pince

observation = {
    'base_actuel'  : etat_base['actuel'],
    'bras_actuel'  : etat_bras['actuel'],
    'pince_actuel' : etat_pince['actuel'],
    'base_cible'   : etat_base['cible'],
    # ...
}
```

Les valeurs sont en **degrés**, ce qui évite à l'agent de connaître les
particularités de calibration.

**Le contexte.** La distance à l'objet par le TF-Luna, la classe et la
boîte englobante par la vision.

```python
observation['distance_objet'] = tf_luna.lire_distance_stable()
observation['classe']         = classe_detectee
observation['decalage_px']    = boite[0] - largeur_image / 2
```

### 7.3 Ce qui manque et qui compte

**Il n'existe aucun retour de succès.** Rien dans le robot ne permet de
savoir si la pince a effectivement saisi quelque chose.

C'est un problème réel pour l'apprentissage par renforcement, qui a besoin
d'une **récompense**. Sans signal de succès, l'agent ne peut pas apprendre.

Trois réponses possibles.

**Un capteur de contact dans la pince.** Un simple interrupteur, ou une
mesure du courant du servo qui augmente quand la pince serre quelque
chose. C'est la solution propre, et elle demande peu de matériel.

**Une vérification par la caméra.** Après la saisie, lever le bras et
photographier : si l'objet est dans la pince, il apparaît dans le champ.
Plus lent, mais sans matériel supplémentaire.

**Une vérification par le TF-Luna.** Après saisie, l'objet ne devrait plus
être au sol devant le robot. Un scan de la zone confirme sa disparition.

La première est de loin la meilleure. Il vaut la peine de la signaler tôt
au collègue, car elle conditionne la faisabilité de son travail.

### 7.4 Le problème du transfert simulation-réalité

Entraîner un agent directement sur le robot demanderait des milliers
d'essais physiques — plusieurs jours, avec usure du matériel.

La pratique courante est d'entraîner en **simulation**, puis de
transférer. Mais un modèle entraîné en simulation fonctionne rarement tel
quel dans la réalité : c'est le problème du *sim-to-real gap*.

Les écarts principaux dans notre cas seraient les frottements des servos,
la souplesse du bras imprimé en 3D, le glissement de l'objet dans la
pince, et les délais de communication.

Deux techniques atténuent le problème. La **randomisation de domaine** —
faire varier aléatoirement les paramètres de la simulation pendant
l'entraînement, pour que l'agent apprenne à être robuste. Et le
**réglage fin sur le réel** — quelques centaines d'essais physiques après
le transfert.

C'est un sujet à part entière, et il déborde de ce cours. Le point à
retenir pour l'intégration est que l'interface — trois angles en entrée,
trois états en sortie — doit être **identique en simulation et en réel**.
C'est ce qui rend le transfert possible.

### 7.5 Le repli

Si le modèle n'est pas prêt, les fonctions métier de `arm.py` prennent le
relais.

```python
if config.MODE_RL and agent is not None:
    _saisir_par_rl()
else:
    esp32_link.bras_bas()
    esp32_link.saisir()
    esp32_link.bras_haut()
```

Une séquence fixe, moins adaptative mais fiable. Comme pour la vision,
prévoir le mode dégradé permet de démontrer le reste du système.

---

## 8. La stratégie de test

### 8.1 La pyramide

```
                  ╱╲
                 ╱  ╲          Mission complète
                ╱────╲         rare, lente, difficile à déboguer
               ╱      ╲
              ╱────────╲       Tests d'intégration
             ╱          ╲      par phase
            ╱────────────╲
           ╱              ╲    Tests unitaires
          ╱────────────────╲   par module, rapides, nombreux
```

Le principe : **plus un test est bas dans la pyramide, plus il doit être
fréquent**. Un bug trouvé au niveau unitaire coûte une minute ; le même
bug trouvé pendant une mission complète coûte une heure.

### 8.2 Les tests unitaires

Un par module, sans matériel quand c'est possible.

| Test | Matériel requis | Durée |
|---|---|---|
| `test_occupancy_grid` | aucun | 5 s |
| `test_astar` | aucun | 2 s |
| `test_pattern_detector` | aucun, sur scan enregistré | 3 s |
| `test_motion_planner` | aucun | 2 s |
| `test_leds` | LEDs | 20 s |
| `test_camera` | caméra | 5 s |
| `test_vision` | caméra + modèle | 10 s |
| `test_communication` | ESP32 | 40 s |
| `test_scan` | ESP32 + TF-Luna + servo | 60 s |

Les cinq premiers ne demandent **aucun matériel**. Ils peuvent tourner sur
n'importe quel ordinateur, et devraient être lancés après chaque
modification.

### 8.3 Les jeux de données de test

Pour tester la détection sans robot, il faut des scans enregistrés.

```
        data/scans_test/
        ├── arene_vide.json
        ├── arene_4_poubelles.json
        ├── arene_poubelle_occultee.json
        ├── arene_3_objets.json
        └── scan_bruite.json
```

Ces fichiers sont **précieux**. Ils permettent de vérifier qu'une
modification n'a rien cassé, sans sortir le robot.

Il faut les constituer dès les premiers scans réussis dans l'arène, et les
verser dans le dépôt — ce sont des données de test, pas des données de
production.

### 8.4 Le cas de la poubelle occultée

Un scan où une poubelle est masquée par un objet est le test le plus
utile pour valider l'extrapolation. Il faut le fabriquer volontairement :
poser un objet devant une poubelle, scanner, enregistrer.

Sans ce cas de test, le code d'extrapolation ne serait jamais exercé avant
la démonstration.

### 8.5 Les tests d'intégration par phase

| Test | Vérifie |
|---|---|
| Phase 1 | le robot se dégage du mur correctement |
| Phase 2 | le double scan produit un nuage cohérent |
| Phase 3 | la carte, les poubelles et la tournée sont corrects |
| Phase 4 | un objet unique est trié de bout en bout |

Le dernier est le plus utile : **un seul objet**, du départ au dépôt. Il
exerce toute la chaîne en trois minutes au lieu de dix.

### 8.6 Le test de mission complète

À réserver aux dernières répétitions. Il est long, et un échec en fin de
parcours est difficile à diagnostiquer.

Une règle utile : **ne jamais lancer une mission complète tant qu'un test
de phase échoue**. Le débogage serait beaucoup plus coûteux.

---

## 9. La liste de vérification

À parcourir avant chaque démonstration.

### 9.1 Matériel

- [ ] Batterie du robot chargée, tension vérifiée
- [ ] Powerbank du Pi chargée
- [ ] ESP32 alimenté par la batterie, **pas** par l'USB du Pi
- [ ] Condensateur de découplage en place sur l'alimentation moteurs
- [ ] Câble USB Pi ↔ ESP32 bien enfoncé des deux côtés
- [ ] TF-Luna : broche 5 sur 3,3 V, connecteur en place
- [ ] Encodeur arrière : disque aligné, LED clignote quand la roue tourne
- [ ] Servo de scan libre de tourner, rien ne l'entrave
- [ ] Bras en position repos, pince fermée
- [ ] Caméra branchée et détectée
- [ ] LEDs d'état câblées, résistances en place
- [ ] Roues propres, pas de jeu excessif

### 9.2 Logiciel

- [ ] `sudo systemctl status robot-web` → actif
- [ ] Interface accessible sur `http://10.42.0.1:8080`
- [ ] LED bleue fixe → ESP32 connecté
- [ ] `config_local.json` contient les réglages voulus
- [ ] Modèle de vision présent dans `models/yolo/`
- [ ] `arm_etats.json` cohérent avec la position réelle du bras
- [ ] Aucun processus Thonny actif

### 9.3 Tests rapides depuis l'interface

- [ ] Test « Grille d'occupation » → passe
- [ ] Mode manuel : avancer 20 cm → distance vérifiée au mètre
- [ ] Mode manuel : tourner 90° → angle vérifié
- [ ] Mode manuel : scan → nombre de points cohérent
- [ ] Mode manuel : pince ouvre et ferme
- [ ] Arrêt d'urgence → le robot s'arrête immédiatement

### 9.4 Arène

- [ ] Quatre poubelles en place, espacement mesuré
- [ ] Espacement conforme à `POUBELLE_ESPACEMENT_CM`
- [ ] Poubelles bien collées au mur
- [ ] Objets à trier disposés, aucun contre un mur
- [ ] Robot placé contre un mur **autre** que celui des poubelles
- [ ] Éclairage directionnel, pas plat
- [ ] Sol propre, pas de poussière qui ferait patiner

### 9.5 Téléphone

- [ ] Connecté au réseau `ROBOT_EEIA`
- [ ] Données mobiles **désactivées**
- [ ] Page chargée et rafraîchie
- [ ] Luminosité de l'écran suffisante

### 9.6 Le point le plus souvent oublié

**La position de départ.** Le robot ne doit jamais être placé contre le
mur des poubelles — l'angle rasant rend leur détection impossible, et
toute la mission échouerait sans message d'erreur clair.

C'est le genre de contrainte qu'on connaît en théorie et qu'on oublie sous
la pression d'une démonstration.

---

## 10. Ce qui reste ouvert

### 10.1 Les limites connues

**La dérive de l'odométrie.** Le recalage l'atténue mais ne l'élimine pas.
Le glissement de roue reste indétectable.

**L'ambiguïté des formes.** Cube et pavé vus de face sont
informationnellement identiques. Aucun modèle ne peut les distinguer sans
information supplémentaire.

**L'absence de retour de saisie.** Rien ne permet de savoir si la pince a
attrapé quelque chose.

**Les zones d'ombre du scan.** Un objet derrière un autre est invisible, et
tourner sur place n'y change rien — il faut se déplacer.

**Le TF-Luna sous 20 cm.** Zone morte incompressible.

### 10.2 Les améliorations possibles, par rapport coût-bénéfice

| Amélioration | Coût | Bénéfice |
|---|---|---|
| Contact dans la pince | très faible | débloque le RL, détecte les échecs |
| Objets de couleurs distinctes | nul | supprime l'ambiguïté des formes |
| Scan partiel pour le recalage | faible | divise le temps de mission par deux |
| Second encodeur fiabilisé | faible | détecte la dérive latérale |
| Éclairage embarqué | faible | rend la vision indépendante de la salle |
| LIDAR 2D | élevé | supprime le double scan, SLAM possible |
| Roues à encodeur intégré | élevé | odométrie bien plus précise |

Les deux premières lignes méritent l'attention : coût quasi nul, bénéfice
important. Ce sont celles à traiter en priorité.

### 10.3 L'ordre de développement suggéré

```
1. pattern_detector.py     → sans lui, rien ne suit
2. astar.py                → testable sans matériel
3. motion_planner.py       → premier objet atteint
4. localisation.py         → sans lui, la dérive gâche tout
5. vision/                  → le tri devient possible
6. panneau de configuration → confort, mais gain de temps réel
7. arm_control/             → dépend du collègue
```

Les trois premiers sont testables **sans robot**, sur des scans
enregistrés. C'est un avantage à exploiter : plusieurs personnes peuvent y
travailler en parallèle pendant que le robot sert à autre chose.

---

## Récapitulatif de la série

| Fichier | Contenu |
|---|---|
| 00 | Vue d'ensemble, architecture, choix fondamentaux |
| 01 | Capteurs : physique, formules, avantages et limites |
| 02 | Drivers ESP32 expliqués module par module |
| 03 | Communication Pi ↔ ESP32, protocole et pièges |
| 04 | Cartographie, repères et géométrie |
| 05 | Interface web, threads et état partagé |
| 06 | A\*, heuristiques et problème de la tournée |
| 07 | Navigation, odométrie, dérive et recalage |
| 08 | Vision, jeu de données et identification |
| 09 | Configuration, intégration et mise en œuvre |

---

## Les dix principes du projet

En refermant cette série, dix idées reviennent d'un document à l'autre.
Elles valent au-delà de ce robot.

**Séparer par contrainte temporelle.** Ce qui doit réagir en moins de dix
millisecondes va sur le microcontrôleur ; ce qui demande de la mémoire va
sur l'ordinateur.

**Mesurer plutôt que supposer.** Chaque grandeur importante est confirmée
par un capteur. Le chronométrage a cédé la place aux encodeurs, l'angle
théorique à l'angle gyroscopique.

**Échouer bruyamment, jamais silencieusement.** Un robot qui s'arrête en
affichant une erreur est réparable ; un robot qui continue avec des
données fausses ne l'est pas.

**Toute attente doit avoir une issue.** Timeout, nombre maximal de
tentatives, marge d'inertie — aucune boucle ne peut tourner indéfiniment.

**Un seul accès au matériel à la fois**, avec double garde : l'interface
grise les boutons, le serveur refuse la requête.

**Nommer et justifier chaque constante.** Certaines se calculent, d'autres
se mesurent. Aucune n'est arbitraire, et aucune n'est un nombre magique
perdu dans le code.

**Découpler par injection.** Un module reçoit ce qu'il doit appeler plutôt
que de l'importer — le callback du scanner, la fonction de libération du
port.

**Conserver la trace de ce qui échoue.** Les images ratées deviennent des
données d'entraînement ; les scans difficiles deviennent des cas de test.

**Prévoir un mode dégradé.** Sans vision, sans modèle RL, sans recalage —
le système doit pouvoir démontrer ce qui fonctionne.

**Retirer le code mort.** La calibration de vitesse a été supprimée quand
les encodeurs l'ont rendue inutile. Un code qui ne sert plus trompe le
lecteur suivant.

---

*Fin de la série — projet Robot Voiture EEIA 2026*
