# encodeur.py
# Lecture des encodeurs de roues MH Sensor Series
# Projet Robot Voiture EEIA 2026
#
# Deux capteurs optiques montés en diagonale :
#   GPIO 34 → capteur avant
#   GPIO 35 → capteur arrière (capteur par défaut en mode 1)
#
# Deux modes disponibles :
#   MODE_CAPTEURS = 1 → capteur arrière uniquement (défaut)
#   MODE_CAPTEURS = 2 → moyenne des deux capteurs
#
# Calcul distance par impulsion :
#   Diamètre roue      = 65mm
#   Circonférence      = π × 65 = 204.2mm
#   Trous disque       = 20
#   Impulsions/tour    = 20 (IRQ_RISING uniquement)
#   Distance/impulsion = 204.2 / 20 = 10.21mm = 1.021cm
#
# Debouncing :
#   Les capteurs IR peuvent générer des rebonds (bouncing)
#   Un délai minimum DEBOUNCE_MS est appliqué entre deux
#   impulsions consécutives pour filtrer ces rebonds.
# ─────────────────────────────────────────────────────────────────

from machine import Pin
from time import ticks_ms, ticks_diff
import math

# ─────────────────────────────────────────
# Mode de fonctionnement
#
# MODE_CAPTEURS = 1 → capteur arrière seul (défaut, plus stable)
# MODE_CAPTEURS = 2 → moyenne avant + arrière
# ─────────────────────────────────────────
MODE_CAPTEURS = 1

# ─────────────────────────────────────────
# Configuration des pins
# ─────────────────────────────────────────
PIN_ENCODEUR_AVANT   = 34  # GPIO 34 — input only
PIN_ENCODEUR_ARRIERE = 35  # GPIO 35 — input only (capteur principal)

# ─────────────────────────────────────────
# Caractéristiques mécaniques
# ─────────────────────────────────────────
DIAMETRE_ROUE_MM     = 65  # diamètre des roues en mm
NB_TROUS_DISQUE      = 20  # nombre de trous sur le disque encodeur

# Calcul automatique de la distance par impulsion
# IRQ_RISING uniquement → 20 impulsions par tour
CIRCONFERENCE_MM          = math.pi * DIAMETRE_ROUE_MM
IMPULSIONS_PAR_TOUR       = NB_TROUS_DISQUE*2
DISTANCE_PAR_IMPULSION_CM = (CIRCONFERENCE_MM / IMPULSIONS_PAR_TOUR) / 10

# ─────────────────────────────────────────
# Debouncing
#
# Délai minimum entre deux impulsions consécutives
# pour filtrer les rebonds du signal IR.
#
# Trop petit → rebonds non filtrés → comptage excessif
# Trop grand → impulsions manquées → comptage insuffisant
# Valeur recommandée : 2ms (vitesse max roue ~5 tours/s
#                      → 100 impulsions/s → 10ms entre impulsions)
# ─────────────────────────────────────────
DEBOUNCE_MS = 2

# ─────────────────────────────────────────
# Compteurs et timestamps
# ─────────────────────────────────────────
_compteur_avant          = 0
_compteur_arriere        = 0
_dernier_ticks_avant     = 0
_dernier_ticks_arriere   = 0

# ─────────────────────────────────────────
# Initialisation des pins
# ─────────────────────────────────────────
_pin_avant   = Pin(PIN_ENCODEUR_AVANT,   Pin.IN)
_pin_arriere = Pin(PIN_ENCODEUR_ARRIERE, Pin.IN)

# ─────────────────────────────────────────
# Callbacks des interruptions avec debouncing
# ─────────────────────────────────────────

def _callback_avant(pin):
    """
    Interruption capteur avant avec debouncing.
    N'incrémente le compteur que si DEBOUNCE_MS ms
    se sont écoulés depuis la dernière impulsion.
    """
    global _compteur_avant, _dernier_ticks_avant
    maintenant = ticks_ms()
    if ticks_diff(maintenant, _dernier_ticks_avant) > DEBOUNCE_MS:
        _compteur_avant += 1
        _dernier_ticks_avant = maintenant

def _callback_arriere(pin):
    """
    Interruption capteur arrière avec debouncing.
    N'incrémente le compteur que si DEBOUNCE_MS ms
    se sont écoulés depuis la dernière impulsion.
    """
    global _compteur_arriere, _dernier_ticks_arriere
    maintenant = ticks_ms()
    if ticks_diff(maintenant, _dernier_ticks_arriere) > DEBOUNCE_MS:
        _compteur_arriere += 1
        _dernier_ticks_arriere = maintenant

# Activation des interruptions sur front montant uniquement
_pin_avant.irq(
    trigger=Pin.IRQ_RISING,
    handler=_callback_avant
)
_pin_arriere.irq(
    trigger=Pin.IRQ_RISING,
    handler=_callback_arriere
)

# ─────────────────────────────────────────
# Fonctions publiques
# ─────────────────────────────────────────

def reinitialiser():
    """
    Remet les deux compteurs à zéro.
    À appeler avant chaque déplacement mesuré.
    """
    global _compteur_avant, _compteur_arriere
    global _dernier_ticks_avant, _dernier_ticks_arriere
    _compteur_avant          = 0
    _compteur_arriere        = 0
    _dernier_ticks_avant     = 0
    _dernier_ticks_arriere   = 0

def lire_impulsions():
    """
    Retourne les compteurs d'impulsions actuels.

    Retourne un dictionnaire :
      'avant'   : impulsions capteur avant
      'arriere' : impulsions capteur arrière
    """
    return {
        'avant'   : _compteur_avant,
        'arriere' : _compteur_arriere,
    }

def lire_distance_moyenne():
    """
    Retourne la distance parcourue en cm selon le mode choisi.

    Mode 1 (défaut) :
      distance = impulsions_arriere × DISTANCE_PAR_IMPULSION_CM
      → capteur arrière uniquement

    Mode 2 :
      distance = moyenne(avant, arriere) × DISTANCE_PAR_IMPULSION_CM
      → moyenne des deux capteurs

    C'est la fonction principale utilisée par deplacement.py.
    """
    if MODE_CAPTEURS == 1:
        return _compteur_arriere * DISTANCE_PAR_IMPULSION_CM
    else:
        return (_compteur_avant + _compteur_arriere) / 2 * DISTANCE_PAR_IMPULSION_CM

def lire_distances():
    """
    Retourne les distances détaillées des deux capteurs en cm.
    Utile pour le debug et la surveillance.

    Retourne un dictionnaire :
      'avant'   : distance roue avant en cm
      'arriere' : distance roue arrière en cm
      'utilisee': distance utilisée selon MODE_CAPTEURS
    """
    dist_avant   = _compteur_avant   * DISTANCE_PAR_IMPULSION_CM
    dist_arriere = _compteur_arriere * DISTANCE_PAR_IMPULSION_CM

    return {
        'avant'    : dist_avant,
        'arriere'  : dist_arriere,
        'utilisee' : lire_distance_moyenne(),
    }

def lire_derive():
    """
    Retourne la dérive en nombre d'impulsions.
    Disponible même en mode 1 pour information.

    Formule :
      derive = impulsions_avant - impulsions_arriere

    Interprétation :
      derive > 0 → côté avant tourne plus → robot vire d'un côté
      derive < 0 → côté arrière tourne plus → robot vire de l'autre
      derive = 0 → trajectoire droite
    """
    return _compteur_avant - _compteur_arriere

def capteurs_ok():
    """
    Vérifie que les capteurs nécessaires fonctionnent.
    À appeler après ~300ms de mouvement.

    Mode 1 : vérifie uniquement le capteur arrière
    Mode 2 : vérifie les deux capteurs

    Retourne un dictionnaire :
      'avant'   : True si capteur avant a compté
      'arriere' : True si capteur arrière a compté
      'ok'      : True si les capteurs requis fonctionnent
    """
    avant_ok   = _compteur_avant   > 0
    arriere_ok = _compteur_arriere > 0

    if MODE_CAPTEURS == 1:
        ok = arriere_ok
    else:
        ok = avant_ok and arriere_ok

    return {
        'avant'   : avant_ok,
        'arriere' : arriere_ok,
        'ok'      : ok,
    }

def afficher_etat():
    """
    Affiche l'état complet des encodeurs.
    Utile pour le debug et la calibration.
    """
    distances = lire_distances()
    print(f"[ENCODEUR] Mode : {MODE_CAPTEURS} capteur(s)")
    print(f"  Impulsions avant   : {_compteur_avant}")
    print(f"  Impulsions arrière : {_compteur_arriere}")
    print(f"  Distance avant     : {distances['avant']:.2f} cm")
    print(f"  Distance arrière   : {distances['arriere']:.2f} cm")
    print(f"  Distance utilisée  : {distances['utilisee']:.2f} cm")
    print(f"  Dérive             : {lire_derive()} impulsions")
    print(f"  Dist/impulsion     : {DISTANCE_PAR_IMPULSION_CM:.4f} cm")
    print(f"  Debounce           : {DEBOUNCE_MS} ms")