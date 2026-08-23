# test_tf_luna.py
# Test individuel du TF-Luna
# Projet Robot Voiture EEIA 2026

from drivers.tf_luna import lire_distance, lire_mesure_complete
import time

print("Test TF-Luna démarré...")
print("Place ta main devant le capteur à différentes distances")
print("─" * 40)

while True:
    mesure = lire_mesure_complete()
    if mesure:
        print(f"Distance    : {mesure['distance']} cm")
        print(f"Amplitude   : {mesure['amplitude']}")
        print(f"Température : {mesure['temperature']} °C")
    else:
        print("Mesure ignorée (amplitude invalide ou erreur)")
    print("─" * 40)
    time.sleep_ms(500)