# test_encodeur.py
# Test individuel des encodeurs MH Sensor
# Projet Robot Voiture EEIA 2026

from drivers.encodeur import (
    reinitialiser, lire_impulsions,
    lire_distances, lire_distance_moyenne,
    lire_derive, afficher_etat,
    DISTANCE_PAR_IMPULSION_CM
)
from drivers.motors import avancer, arreter, VITESSE_MAX
from time import sleep_ms
# ─────────────────────────────────────────
# Test 2 — Avancer 30cm
# ─────────────────────────────────────────
print("\nTest 2 — Avancer jusqu'à 30cm mesurés")
reinitialiser()
avancer(VITESSE_MAX)

while lire_distance_moyenne() < 30:
    sleep_ms(10)

arreter()