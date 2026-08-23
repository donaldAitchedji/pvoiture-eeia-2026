# test_tf_luna.py
# Test individuel du TF-Luna
# Projet Robot Voiture EEIA 2026

from drivers.tf_luna import lire_distance, lire_distance_stable
import time

print("Comparaison lecture simple vs lecture stable")
print("─" * 50)

while True:
    simple = lire_distance()
    stable = lire_distance_stable()

    print(f"Simple   : {simple} cm")
    print(f"Stable   : {stable} cm")
    if simple != -1 and stable != -1:
        print(f"Écart    : {abs(simple - stable)} cm")
    print("─" * 50)
    time.sleep_ms(500)