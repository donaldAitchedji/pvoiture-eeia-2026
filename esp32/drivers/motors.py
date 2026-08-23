# motors.py
# Contrôle des moteurs DC via PWM sur ESP32
# Projet Robot Voiture EEIA 2026

from machine import Pin, PWM

# ─────────────────────────────────────────
# Configuration des pins
# ─────────────────────────────────────────

# Moteur avant droit
avantDroitAVD = PWM(Pin(27), freq=1000)
avantDroitARR = PWM(Pin(23), freq=1000)

# Moteur arrière droit
arriereDroitAVD = PWM(Pin(33), freq=1000)
arriereDroitARR = PWM(Pin(32), freq=1000)

# Moteur avant gauche
avantGaucheAVD = PWM(Pin(18), freq=1000)
avantGaucheARR = PWM(Pin(19), freq=1000)

# Moteur arrière gauche
arriereGaucheAVD = PWM(Pin(26), freq=1000)
arriereGaucheARR = PWM(Pin(25), freq=1000)

# ─────────────────────────────────────────
# Constantes
# ─────────────────────────────────────────
VITESSE_MAX    = 1023
VITESSE_NORMAL = 1023
VITESSE_LENTE  = 1023
VITESSE_ARRET  = 0

# ─────────────────────────────────────────
# Fonctions utilitaires internes
# ─────────────────────────────────────────

def _moteur_droit(vitesse_avd, vitesse_arr):
    """Commande les deux moteurs du côté droit."""
    avantDroitAVD.duty(vitesse_avd)
    avantDroitARR.duty(vitesse_arr)
    arriereDroitAVD.duty(vitesse_avd)
    arriereDroitARR.duty(vitesse_arr)

def _moteur_gauche(vitesse_avd, vitesse_arr):
    """Commande les deux moteurs du côté gauche."""
    avantGaucheAVD.duty(vitesse_avd)
    avantGaucheARR.duty(vitesse_arr)
    arriereGaucheAVD.duty(vitesse_avd)
    arriereGaucheARR.duty(vitesse_arr)

def vitesse_droite(vitesse_avd, vitesse_arr):
    """Commande directe des deux moteurs du côté droit (PWM brut)."""
    _moteur_droit(vitesse_avd, vitesse_arr)

def vitesse_gauche(vitesse_avd, vitesse_arr):
    """Commande directe des deux moteurs du côté gauche (PWM brut)."""
    _moteur_gauche(vitesse_avd, vitesse_arr)

# ─────────────────────────────────────────
# Fonctions de déplacement
# ─────────────────────────────────────────

def avancer(vitesse=VITESSE_NORMAL):
    """Fait avancer le robot à la vitesse donnée."""
    _moteur_droit(vitesse, VITESSE_ARRET)
    _moteur_gauche(vitesse, VITESSE_ARRET)

def reculer(vitesse=VITESSE_NORMAL):
    """Fait reculer le robot à la vitesse donnée."""
    _moteur_droit(VITESSE_ARRET, vitesse)
    _moteur_gauche(VITESSE_ARRET, vitesse)

def tourner_droite(vitesse=VITESSE_NORMAL):
    """Fait tourner le robot sur place vers la droite."""
    _moteur_droit(VITESSE_ARRET, vitesse)
    _moteur_gauche(vitesse, VITESSE_ARRET)

def tourner_gauche(vitesse=VITESSE_NORMAL):+

    """Fait tourner le robot sur place vers la gauche."""
    _moteur_droit(vitesse, VITESSE_ARRET)
    _moteur_gauche(VITESSE_ARRET, vitesse)

def arreter():
    """Arrête tous les moteurs."""
    _moteur_droit(VITESSE_ARRET, VITESSE_ARRET)
    _moteur_gauche(VITESSE_ARRET, VITESSE_ARRET)