# servo.py
# Contrôle du servo SG90 pour le scan TF-Luna
# Projet Robot Voiture EEIA 2026
#
# Le servo SG90 est contrôlé par un signal PWM :
#   - Fréquence : 50Hz (période de 20ms)
#   - Largeur d'impulsion :
#       0°   → 0.5ms → duty = 25  (sur 1023)
#       90°  → 1.5ms → duty = 77  (sur 1023)
#       180° → 2.5ms → duty = 128 (sur 1023)
#
# Formule : duty = (angle / 180) × (128 - 25) + 25
# ─────────────────────────────────────────────────────────────────

from machine import Pin, PWM
from time import sleep_ms

# ─────────────────────────────────────────
# Configuration
# ─────────────────────────────────────────
PIN_SERVO_SCAN  = 13    # GPIO du servo de scan
FREQUENCE_PWM   = 50    # fréquence PWM en Hz (standard servo)

DUTY_MIN        = 35    # duty correspondant à 0°   (0.5ms / 20ms × 1023)
DUTY_MAX        = 135   # duty correspondant à 180° (2.5ms / 20ms × 1023)

ANGLE_MIN       = 0     # angle minimum en degrés
ANGLE_MAX       = 180   # angle maximum en degrés

DELAI_PAS_MS    = 20    # délai entre chaque pas en millisecondes
                        # 20ms = laisser le temps au TF-Luna de mesurer

# ─────────────────────────────────────────
# Initialisation
# ─────────────────────────────────────────
_pwm = PWM(Pin(PIN_SERVO_SCAN), freq=FREQUENCE_PWM)

# Position actuelle du servo (en degrés)
_angle_actuel = 0

# ─────────────────────────────────────────
# Fonctions internes
# ─────────────────────────────────────────

def _angle_vers_duty(angle):
    """
    Convertit un angle en degrés vers une valeur duty PWM.

    Le SG90 attend un signal PWM à 50Hz avec une largeur d'impulsion
    entre 0.5ms (0°) et 2.5ms (180°). Sur une période de 20ms :
      duty_0°   = 0.5 / 20 × 1023 = 25
      duty_180° = 2.5 / 20 × 1023 = 128

    Formule linéaire :
      duty = (angle / 180) × (DUTY_MAX - DUTY_MIN) + DUTY_MIN
    """
    angle = max(ANGLE_MIN, min(ANGLE_MAX, angle))  # clamp entre 0 et 180
    return int((angle / ANGLE_MAX) * (DUTY_MAX - DUTY_MIN) + DUTY_MIN)

# ─────────────────────────────────────────
# Fonctions publiques
# ─────────────────────────────────────────

def aller_a(angle):
    """
    Déplace le servo directement à l'angle donné (en degrés).
    L'angle est contraint entre ANGLE_MIN et ANGLE_MAX.

    Paramètre :
      angle : int — angle cible en degrés (0 à 180)
    """
    global _angle_actuel
    angle = max(ANGLE_MIN, min(ANGLE_MAX, angle))
    _pwm.duty(_angle_vers_duty(angle))
    _angle_actuel = angle

def pas_suivant(pas=1):
    """
    Avance le servo d'un pas vers 180°.
    Utilisé pendant le scan pour progresser angle par angle.

    Paramètre :
      pas : int — nombre de degrés par pas (défaut 1°)

    Retourne l'angle actuel après le pas.
    """
    global _angle_actuel
    nouvel_angle = min(_angle_actuel + pas, ANGLE_MAX)
    aller_a(nouvel_angle)
    return _angle_actuel

def pas_precedent(pas=1):
    """
    Recule le servo d'un pas vers 0°.

    Paramètre :
      pas : int — nombre de degrés par pas (défaut 1°)

    Retourne l'angle actuel après le pas.
    """
    global _angle_actuel
    nouvel_angle = max(_angle_actuel - pas, ANGLE_MIN)
    aller_a(nouvel_angle)
    return _angle_actuel

def reinitialiser():
    """
    Remet le servo à 0° (position de départ du scan).
    À appeler avant chaque scan.
    """
    aller_a(ANGLE_MIN)
    sleep_ms(300)  # laisser le temps au servo d'atteindre 0°

def lire_angle():
    """
    Retourne l'angle actuel du servo en degrés.
    """
    return _angle_actuel

def scanner(callback, pas=1):
    """
    Effectue un scan complet de 0° à 180° pas à pas.
    À chaque pas, appelle la fonction callback avec l'angle courant.

    C'est ici que le TF-Luna doit être lu — le callback reçoit
    l'angle et peut déclencher la lecture de distance.

    Paramètres :
      callback : fonction appelée à chaque pas avec l'angle en argument
                 exemple : lambda angle: print(angle, tf_luna.lire_distance_stable())
      pas      : int — taille du pas en degrés (défaut 1°)

    Exemple d'utilisation :
      from drivers.servo   import scanner
      from drivers.tf_luna import lire_distance_stable

      def mesurer(angle):
          distance = lire_distance_stable()
          if distance != -1:
              print(f"{angle},{distance}")

      scanner(mesurer)
    """
    reinitialiser()

    while _angle_actuel < ANGLE_MAX:
        callback(_angle_actuel)
        sleep_ms(DELAI_PAS_MS)
        pas_suivant(pas)

    # Dernier point à 180°
    callback(_angle_actuel)

    #revenir au milieu
    aller_a(90)
    sleep_ms(300)  # laisser le temps d'atteindre 90°
