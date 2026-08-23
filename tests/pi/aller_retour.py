# aller_retour.py
# Test de bout en bout : partir de A, aller en B, revenir en A.
# Projet Robot Voiture EEIA 2026
#
# ─────────────────────────────────────────────────────────────────
#  BUT
#  Valider la chaine COMPLETE avant d'ajouter la moindre
#  complexite :
#
#      Pi (ce script) -> esp32_link -> USB -> ESP32 (pi_link)
#      -> drivers moteurs -> le robot bouge vraiment
#
#  On n'utilise NI A*, NI la carte, NI la vision, NI le recalage.
#  Juste : l'odometrie (deja ecrite) pour savoir ou on est, et
#  l'esp32_link (deja ecrit) pour envoyer les ordres.
#
#  Si ce test marche, la fondation est solide et on peut empiler
#  le reste. S'il ne marche pas, le probleme est ICI (comms,
#  main.py de l'ESP32, ou calibration moteurs) et nulle part
#  ailleurs.
#
#  A LANCER depuis la racine du projet, sur le Pi :
#      python3 -m tests.pi.aller_retour
#  ou directement :
#      python3 tests/pi/aller_retour.py
# ─────────────────────────────────────────────────────────────────

import os
import sys
import time

if __name__ == '__main__' and __package__ in (None, ''):
    sys.path.insert(0, os.path.abspath(
        os.path.join(os.path.dirname(__file__), '..', '..')))

from pi.communication import esp32_link
from pi.navigation._odometrie import Odometrie


# ═════════════════════════════════════════
# A REGLER  (tout est en centimetres et degres)
# ═════════════════════════════════════════

# Point de depart A : la pose OU TU POSES LA CAMERA physiquement
# (c'est elle le point suivi par l'odometrie — voir Odometrie).
# Le cap est la direction vers laquelle le robot regarde au
# demarrage. On a choisi cap = 0, ce qui veut dire "il regarde
# dans le sens +x de ton repere". Pose-le donc face a cette
# direction.
DEPART_X   = 100.0
DEPART_Y   = 32.0
CAP_DEPART = 90.0

# Distance entre la camera et l'essieu avant, mesuree sur CE
# robot (varie d'un chassis a l'autre, contrairement a
# l'empattement qui est fixe — voir EMPATTEMENT_CM dans
# pi/navigation/_odometrie.py).
DISTANCE_CAMERA_ESSIEU_AVANT_CM = 11.5

# Point B : ici, 60 cm DROIT DEVANT (meme y, x + 60). Comme le
# robot part cap = 0 (vers +x), il ira donc tout droit sans
# tourner au premier trajet, puis fera demi-tour pour revenir.
# Change ces valeurs pour tester d'autres trajets.
CIBLE_X = 100.0
CIBLE_Y = 160.0

# On ne bouge pas pour des micro-ecarts (evite les saccades).
SEUIL_ROTATION_DEG = 3.0
SEUIL_DISTANCE_CM  = 3.0


# ═════════════════════════════════════════
# Aller vers un point : tourner, puis avancer
# ═════════════════════════════════════════

def aller_vers(odo, cible):
    """
    Oriente le robot vers `cible` puis avance jusqu'a l'atteindre.

    C'est exactement la logique du Pilote, en version minimale et
    visible : on calcule la rotation, on l'envoie, on met a jour
    l'odometrie ; puis pareil pour la distance.

    Retourne True si les deux ordres ont reussi.
    """
    # ── 1. Rotation ──
    # rotation_vers donne un angle SIGNE : positif = tourner a
    # gauche, negatif = a droite. La valeur est deja normalisee,
    # donc on tourne toujours du plus petit cote.
    rotation = odo.rotation_vers(cible)

    if abs(rotation) > SEUIL_ROTATION_DEG:
        print("  -> rotation de {:+.1f} deg".format(rotation))
        if rotation > 0:
            ok = esp32_link.tourner_gauche(abs(rotation))
        else:
            ok = esp32_link.tourner_droite(abs(rotation))

        if not ok:
            print("  !! rotation refusee par l'ESP32")
            return False

        # On repercute le mouvement dans l'odometrie SEULEMENT si
        # l'ESP32 a confirme l'avoir execute.
        odo.tourner(rotation)

    # ── 2. Avance ──
    distance = odo.distance_vers(cible)

    if distance > SEUIL_DISTANCE_CM:
        print("  -> avance de {:.1f} cm".format(distance))
        if not esp32_link.avancer(distance):
            print("  !! avance refusee par l'ESP32")
            return False
        odo.avancer(distance)

    return True


# ═════════════════════════════════════════
# Programme principal
# ═════════════════════════════════════════

def main():
    depart = (DEPART_X, DEPART_Y)
    cible  = (CIBLE_X, CIBLE_Y)

    # L'odometrie demarre a la pose CONNUE ou on a pose le robot,
    # avec la distance camera->essieu avant propre a ce chassis.
    # C'est la "graine" dont on a parle : sans elle, impossible de
    # savoir ou on est.
    odo = Odometrie(depart, CAP_DEPART, DISTANCE_CAMERA_ESSIEU_AVANT_CM)

    print("Connexion a l'ESP32...")
    esp32_link.connecter()          # attend READY, leve si absent
    print("Connecte.\n")

    try:
        print("== ALLER : A {} -> B {} ==".format(depart, cible))
        if not aller_vers(odo, cible):
            print("Trajet aller interrompu.")
            return
        print("Arrive en B. Pose estimee : {}\n".format(odo.etat()))

        time.sleep(1.0)             # petite pause visible

        print("== RETOUR : B {} -> A {} ==".format(cible, depart))
        if not aller_vers(odo, depart):
            print("Trajet retour interrompu.")
            return
        print("Revenu en A. Pose estimee : {}\n".format(odo.etat()))

        # ── Le moment interessant ──
        # L'odometrie CROIT etre revenue a A. Mesure au metre l'ecart
        # REEL entre la position finale du robot et le point A : c'est
        # la DERIVE accumulee sur un aller-retour. C'est ce chiffre qui
        # dira si un recalage est necessaire, et a quelle frequence.
        ex = odo.position()[0] - DEPART_X
        ey = odo.position()[1] - DEPART_Y
        erreur = (ex ** 2 + ey ** 2) ** 0.5
        print("Ecart odometrie vs depart : {:.1f} cm".format(erreur))
        print("(Compare a l'ecart REEL mesure au sol pour juger la derive.)")

    finally:
        esp32_link.stop()
        esp32_link.deconnecter()
        print("\nTermine, connexion fermee.")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        esp32_link.stop()
        esp32_link.deconnecter()
        print("\nInterrompu par l'utilisateur.")
        sys.exit(0)
