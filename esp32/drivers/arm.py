# arm.py
# Contrôle des servos du bras robotique
# Projet Robot Voiture EEIA 2026
#
# Architecture :
#   - Fonctions de base  : commander chaque servo par angle précis
#                          avec clamping automatique sur les limites physiques
#                          et mouvement progressif (pas de 1 duty, 10ms/pas)
#   - Fonctions métier   : positions prédéfinies pour le workflow
#                          (repos, saisie, dépôt...)
#   - États accessibles  : etat_base, etat_bras, etat_pince
#                          contiennent les angles précédent, actuel et cible
#   - Persistance        : seule la valeur précédente est sauvegardée
#                          dans arm_etats.json pour retrouver la position
#                          réelle au redémarrage
#
# Pins :
#   GPIO 2  → servo base  (rotation horizontale)
#   GPIO 21 → servo bras  (rotation verticale)
#   GPIO 22 → servo pince (ouverture/fermeture)
# ─────────────────────────────────────────────────────────────────

from machine import Pin, PWM
from time import sleep_ms
import json

# ─────────────────────────────────────────
# Configuration des pins
# ─────────────────────────────────────────
PIN_BASE  = 2
PIN_BRAS  = 21
PIN_PINCE = 22

FREQUENCE_PWM = 50  # 50Hz standard pour servos SG90
DELAI_PAS_MS  = 10  # délai entre chaque pas de duty (mouvement modéré)

# ─────────────────────────────────────────
# Fichier de sauvegarde des états
# ─────────────────────────────────────────
FICHIER_ETATS = 'arm_etats.json'

# ─────────────────────────────────────────
# Limites physiques de chaque servo
# Valeurs trouvées lors de la calibration
# ─────────────────────────────────────────

# Servo base — rotation horizontale
DUTY_MIN_BASE  = 35   # position gauche
DUTY_MAX_BASE  = 135  # position droite

# Servo bras — rotation verticale
DUTY_MIN_BRAS  = 30   # position couchée (repos/transport)
DUTY_MAX_BRAS  = 115  # position avant (saisie au sol)

# Servo pince — ouverture/fermeture
DUTY_MIN_PINCE = 90   # pince ouverte
DUTY_MAX_PINCE = 114  # pince fermée

# Position intermédiaire bras
DUTY_BRAS_DROIT = 55  # bras vertical

# ─────────────────────────────────────────
# Positions de départ après recalibration
# ─────────────────────────────────────────
ANGLE_DEPART_BASE  = 90   # base centrée
ANGLE_DEPART_BRAS  = 0    # bras couché
ANGLE_DEPART_PINCE = 180  # pince fermée (sécurité)

# ─────────────────────────────────────────
# Initialisation des servos
# ─────────────────────────────────────────
_pwm_base  = PWM(Pin(PIN_BASE),  freq=FREQUENCE_PWM)
_pwm_bras  = PWM(Pin(PIN_BRAS),  freq=FREQUENCE_PWM)
_pwm_pince = PWM(Pin(PIN_PINCE), freq=FREQUENCE_PWM)

# ─────────────────────────────────────────
# États des servos — accessibles depuis
# l'extérieur du driver
#
# precedent : dernier angle sauvegardé (chargé depuis le fichier)
# actuel    : angle courant du servo
# cible     : angle demandé pour le prochain mouvement
# ─────────────────────────────────────────
etat_base = {
    'precedent' : ANGLE_DEPART_BASE,
    'actuel'    : ANGLE_DEPART_BASE,
    'cible'     : ANGLE_DEPART_BASE,
}

etat_bras = {
    'precedent' : ANGLE_DEPART_BRAS,
    'actuel'    : ANGLE_DEPART_BRAS,
    'cible'     : ANGLE_DEPART_BRAS,
}

etat_pince = {
    'precedent' : ANGLE_DEPART_PINCE,
    'actuel'    : ANGLE_DEPART_PINCE,
    'cible'     : ANGLE_DEPART_PINCE,
}

# ─────────────────────────────────────────
# Fonctions de gestion du fichier d'états
# ─────────────────────────────────────────

def _sauvegarder_etats():
    """
    Sauvegarde uniquement les valeurs précédentes dans arm_etats.json.
    Appelée automatiquement après chaque mouvement.

    Format JSON :
      { "base": 90, "bras": 0, "pince": 180 }
    """
    try:
        donnees = {
            'base'  : etat_base['actuel'],
            'bras'  : etat_bras['actuel'],
            'pince' : etat_pince['actuel'],
        }
        with open(FICHIER_ETATS, 'w') as f:
            json.dump(donnees, f)
    except Exception as e:
        print(f"[ARM] Erreur sauvegarde états : {e}")

def _charger_etats():
    """
    Charge les positions précédentes depuis arm_etats.json.
    Met à jour precedent ET actuel pour que le servo parte
    de la bonne position au prochain mouvement.

    Si le fichier est absent ou corrompu → recalibration automatique
    vers les positions de départ connues.
    """
    try:
        with open(FICHIER_ETATS, 'r') as f:
            donnees = json.load(f)

        # precedent et actuel initialisés à la dernière position connue
        etat_base['precedent']  = donnees['base']
        etat_base['actuel']     = donnees['base']
        etat_bras['precedent']  = donnees['bras']
        etat_bras['actuel']     = donnees['bras']
        etat_pince['precedent'] = donnees['pince']
        etat_pince['actuel']    = donnees['pince']

        print("[ARM] États chargés depuis le fichier :")
        print(f"  base={donnees['base']}°  "
              f"bras={donnees['bras']}°  "
              f"pince={donnees['pince']}°")

    except:
        print("[ARM] Fichier états absent — recalibration en cours...")
        _recalibrer()

def _recalibrer():
    """
    Envoie tous les servos vers leurs positions de départ de façon brute
    sans dépendre des états (qui sont inconnus à ce stade).

    Séquence de sécurité :
      1. Fermer la pince  (éviter de lâcher un objet)
      2. Coucher le bras  (éviter les collisions)
      3. Centrer la base  (position neutre)

    Crée le fichier arm_etats.json avec les positions de départ.
    """
    print("[ARM] Recalibration — envoi en position de départ...")

    # 1. Fermer la pince
    for duty in range(DUTY_MIN_PINCE, DUTY_MAX_PINCE + 1):
        _pwm_pince.duty(duty)
        sleep_ms(DELAI_PAS_MS)

    sleep_ms(300)

    # 2. Coucher le bras
    for duty in range(DUTY_MAX_BRAS, DUTY_MIN_BRAS - 1, -1):
        _pwm_bras.duty(duty)
        sleep_ms(DELAI_PAS_MS)

    sleep_ms(300)

    # 3. Centrer la base
    duty_centre = _angle_vers_duty(ANGLE_DEPART_BASE, DUTY_MIN_BASE, DUTY_MAX_BASE)
    duty_actuel = DUTY_MIN_BASE  # on suppose la base à gauche au pire cas
    for duty in range(duty_actuel, duty_centre + 1):
        _pwm_base.duty(duty)
        sleep_ms(DELAI_PAS_MS)

    sleep_ms(300)

    # Mettre à jour les états avec les positions de départ
    etat_pince['precedent'] = ANGLE_DEPART_PINCE
    etat_pince['actuel']    = ANGLE_DEPART_PINCE
    etat_pince['cible']     = ANGLE_DEPART_PINCE

    etat_bras['precedent'] = ANGLE_DEPART_BRAS
    etat_bras['actuel']    = ANGLE_DEPART_BRAS
    etat_bras['cible']     = ANGLE_DEPART_BRAS

    etat_base['precedent'] = ANGLE_DEPART_BASE
    etat_base['actuel']    = ANGLE_DEPART_BASE
    etat_base['cible']     = ANGLE_DEPART_BASE

    # Créer le fichier avec les positions de départ
    _sauvegarder_etats()
    print("[ARM] Recalibration terminée")
    print(f"  base={ANGLE_DEPART_BASE}°  "
          f"bras={ANGLE_DEPART_BRAS}°  "
          f"pince={ANGLE_DEPART_PINCE}°")

# ─────────────────────────────────────────
# Fonctions internes
# ─────────────────────────────────────────

def _angle_vers_duty(angle, duty_min, duty_max):
    """
    Convertit un angle (0° à 180°) en valeur duty PWM.
    Formule linéaire entre duty_min et duty_max.
    """
    angle = max(0, min(180, angle))
    return int((angle / 180) * (duty_max - duty_min) + duty_min)

def _duty_vers_angle(duty, duty_min, duty_max):
    """
    Convertit une valeur duty PWM en angle (0° à 180°).
    """
    duty = max(duty_min, min(duty_max, duty))
    return int((duty - duty_min) / (duty_max - duty_min) * 180)

def _mouvement_progressif(pwm, duty_depart, duty_cible, duty_min, duty_max, nom):
    """
    Déplace un servo progressivement de duty_depart vers duty_cible.
    Pas de 1 duty à la fois avec DELAI_PAS_MS entre chaque pas.
    Clamping automatique si duty_cible dépasse les limites.

    Retourne le duty réellement atteint.
    """
    # Clamping avec avertissement
    if duty_cible < duty_min:
        print(
            f"[ARM] Avertissement servo {nom} : duty {duty_cible} "
            f"inférieur au min ({duty_min}) — min appliqué"
        )
        duty_cible = duty_min
    elif duty_cible > duty_max:
        print(
            f"[ARM] Avertissement servo {nom} : duty {duty_cible} "
            f"supérieur au max ({duty_max}) — max appliqué"
        )
        duty_cible = duty_max

    # Mouvement progressif
    if duty_depart < duty_cible:
        for duty in range(duty_depart, duty_cible + 1):
            pwm.duty(duty)
            sleep_ms(DELAI_PAS_MS)
    elif duty_depart > duty_cible:
        for duty in range(duty_depart, duty_cible - 1, -1):
            pwm.duty(duty)
            sleep_ms(DELAI_PAS_MS)

    return duty_cible

# ─────────────────────────────────────────
# Fonctions de base — pour le collègue RL
# ─────────────────────────────────────────

def bouger_base(angle):
    """
    Oriente la base du bras à l'angle donné (0° à 180°).
      0°   → position gauche
      90°  → position centrale
      180° → position droite

    Mouvement progressif, clamping automatique.
    Met à jour etat_base et sauvegarde dans le fichier.

    Paramètre :
      angle : int — angle cible en degrés (0 à 180)
    """
    duty_depart = _angle_vers_duty(
        etat_base['actuel'], DUTY_MIN_BASE, DUTY_MAX_BASE)
    duty_cible  = _angle_vers_duty(angle, DUTY_MIN_BASE, DUTY_MAX_BASE)

    etat_base['precedent'] = etat_base['actuel']
    etat_base['cible']     = angle

    duty_atteint = _mouvement_progressif(
        _pwm_base, duty_depart, duty_cible,
        DUTY_MIN_BASE, DUTY_MAX_BASE, 'BASE'
    )

    etat_base['actuel'] = _duty_vers_angle(
        duty_atteint, DUTY_MIN_BASE, DUTY_MAX_BASE)
    _sauvegarder_etats()

def bouger_bras(angle):
    """
    Déplace le bras à l'angle donné (0° à 180°).
      0°   → position couchée (repos/transport)
      30°  → position verticale
      180° → position avant (saisie au sol)

    Mouvement progressif, clamping automatique.
    Met à jour etat_bras et sauvegarde dans le fichier.

    Paramètre :
      angle : int — angle cible en degrés (0 à 180)
    """
    duty_depart = _angle_vers_duty(
        etat_bras['actuel'], DUTY_MIN_BRAS, DUTY_MAX_BRAS)
    duty_cible  = _angle_vers_duty(angle, DUTY_MIN_BRAS, DUTY_MAX_BRAS)

    etat_bras['precedent'] = etat_bras['actuel']
    etat_bras['cible']     = angle

    duty_atteint = _mouvement_progressif(
        _pwm_bras, duty_depart, duty_cible,
        DUTY_MIN_BRAS, DUTY_MAX_BRAS, 'BRAS'
    )

    etat_bras['actuel'] = _duty_vers_angle(
        duty_atteint, DUTY_MIN_BRAS, DUTY_MAX_BRAS)
    _sauvegarder_etats()

def bouger_pince(angle):
    """
    Ouvre ou ferme la pince à l'angle donné (0° à 180°).
      0°   → pince ouverte
      180° → pince fermée

    Mouvement progressif, clamping automatique.
    Met à jour etat_pince et sauvegarde dans le fichier.

    Paramètre :
      angle : int — angle cible en degrés (0 à 180)
    """
    duty_depart = _angle_vers_duty(
        etat_pince['actuel'], DUTY_MIN_PINCE, DUTY_MAX_PINCE)
    duty_cible  = _angle_vers_duty(angle, DUTY_MIN_PINCE, DUTY_MAX_PINCE)

    etat_pince['precedent'] = etat_pince['actuel']
    etat_pince['cible']     = angle

    duty_atteint = _mouvement_progressif(
        _pwm_pince, duty_depart, duty_cible,
        DUTY_MIN_PINCE, DUTY_MAX_PINCE, 'PINCE'
    )

    etat_pince['actuel'] = _duty_vers_angle(
        duty_atteint, DUTY_MIN_PINCE, DUTY_MAX_PINCE)
    _sauvegarder_etats()

# ─────────────────────────────────────────
# Fonctions métier — positions prédéfinies
# ─────────────────────────────────────────

def position_repos():
    """
    Met le bras en position de repos pour les déplacements.
    Séquence :
      1. Fermer la pince (sécurité)
      2. Coucher le bras (position basse)
      3. Centrer la base
    """
    bouger_pince(180)
    sleep_ms(300)
    bouger_bras(0)
    sleep_ms(300)
    bouger_base(90)
    sleep_ms(300)

def position_saisie():
    """
    Met le bras en position pour saisir un objet au sol.
    Séquence :
      1. Ouvrir la pince
      2. Dresser le bras verticalement
      3. Avancer le bras vers l'objet
    """
    bouger_pince(0)
    sleep_ms(300)
    bouger_bras(30)
    sleep_ms(300)
    bouger_bras(180)
    sleep_ms(300)

def ouvrir_pince():
    """Ouvre complètement la pince."""
    bouger_pince(0)
    sleep_ms(300)

def fermer_pince():
    """Ferme complètement la pince."""
    bouger_pince(180)
    sleep_ms(300)

def orienter_base_gauche():
    """Oriente la base complètement à gauche (vers poubelle gauche)."""
    bouger_base(0)
    sleep_ms(300)

def orienter_base_droite():
    """Oriente la base complètement à droite (vers poubelle droite)."""
    bouger_base(180)
    sleep_ms(300)

def orienter_base_centre():
    """Recentre la base (position neutre)."""
    bouger_base(90)
    sleep_ms(300)

def deposer():
    """
    Séquence complète de dépôt d'un objet dans la poubelle.
    Séquence :
      1. Lever le bras
      2. Ouvrir la pince → relâcher l'objet
      3. Reculer le bras
      4. Recentrer la base
      5. Retour position repos
    """
    bouger_bras(30)
    sleep_ms(500)
    bouger_pince(0)
    sleep_ms(500)
    bouger_bras(0)
    sleep_ms(300)
    orienter_base_centre()
    sleep_ms(300)
    position_repos()

# ─────────────────────────────────────────
# Chargement des états au démarrage
# Appelé automatiquement à l'import du driver
# ─────────────────────────────────────────
_charger_etats()