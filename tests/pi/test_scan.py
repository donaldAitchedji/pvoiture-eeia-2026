# test_scan.py
# Test du scan TF-Luna piloté depuis le Pi
# Projet Robot Voiture EEIA 2026
#
# Lance un scan complet 0°–180°, affiche un aperçu et sauvegarde
# les points dans data/maps/scan_brut.json.
#
# L'écriture est atomique : les données sont d'abord écrites dans un
# fichier temporaire, puis celui-ci remplace l'ancien en une seule
# opération. Si le test est interrompu en cours d'écriture, le fichier
# existant reste intact au lieu d'être tronqué.
#
# Lancement depuis la racine du projet :
#   cd ~/voiture && python3 tests/pi/test_scan.py
# ou depuis l'interface web, panneau Tests.

import sys, os
sys.path.insert(0, os.path.abspath(
    os.path.join(os.path.dirname(__file__), '../..')))

from pi.communication.esp32_link import connecter, deconnecter, scanner
import json
import time

FICHIER = 'data/maps/scan_brut.json'

print("Test scan TF-Luna")
print("─" * 55)

connecter()
print("─" * 55)

# ─────────────────────────────────────────
# Lancement du scan
# ─────────────────────────────────────────
print("\nEnvoi de la commande SCAN...")
debut  = time.time()
points = scanner()
duree  = time.time() - debut

# ─────────────────────────────────────────
# Analyse
# ─────────────────────────────────────────
print("\n" + "─" * 55)
print("RÉSULTATS")
print("─" * 55)
print("Durée du scan     : {:.1f} s".format(duree))
print("Points collectés  : {}".format(len(points)))

if points:
    angles    = [p[0] for p in points]
    distances = [p[1] for p in points]

    print("Angle min / max   : {:.0f}° / {:.0f}°".format(
        min(angles), max(angles)))
    print("Distance min      : {:.0f} cm".format(min(distances)))
    print("Distance max      : {:.0f} cm".format(max(distances)))
    print("Distance moyenne  : {:.0f} cm".format(
        sum(distances) / len(distances)))

    # Aperçu tous les 10°
    print("\nAperçu (tous les 10°) :")
    for angle, dist in points:
        if int(angle) % 10 == 0:
            barre = '#' * int(dist / 10)
            print("  {:3.0f}° | {:5.0f} cm | {}".format(angle, dist, barre))
else:
    print("Aucun point reçu — vérifier le TF-Luna et le servo.")

# ─────────────────────────────────────────
# Sauvegarde atomique
# ─────────────────────────────────────────
if points:
    os.makedirs(os.path.dirname(FICHIER), exist_ok=True)

    donnees = {
        'duree_s'   : round(duree, 1),
        'nb_points' : len(points),
        'points'    : [
            {'angle': a, 'distance': d}
            for a, d in points
        ],
    }

    # Écrire dans un fichier temporaire, puis le renommer.
    # os.replace() est atomique : soit l'ancien fichier reste
    # intact, soit le nouveau le remplace intégralement.
    temporaire = FICHIER + '.tmp'

    try:
        with open(temporaire, 'w') as f:
            json.dump(donnees, f, indent=2)
            f.flush()
            os.fsync(f.fileno())      # force l'écriture sur la carte SD

        os.replace(temporaire, FICHIER)
        print("\nDonnées sauvegardées dans {}".format(FICHIER))

    except Exception as e:
        print("\nÉchec de la sauvegarde : {}".format(e))
        if os.path.exists(temporaire):
            os.remove(temporaire)
else:
    print("\nAucune donnée à sauvegarder — fichier inchangé.")

deconnecter()
print("─" * 55)
