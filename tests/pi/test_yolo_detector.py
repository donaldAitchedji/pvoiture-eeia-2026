# test_yolo_detector.py
# Test du detecteur YOLO : forme, distance et angle de l'objet le plus proche
# Projet Robot Voiture EEIA 2026
#
# Capture une image (camera en direct, ou dossier d'images de test si
# DOSSIER_TEST est renseigne), lance detection_yolo() et affiche le
# resultat : classe, confiance, distance estimee, angle et direction.
#
# Enregistre a chaque fois DEUX images dans DOSSIER_SORTIE :
#   - la brute      : l'image telle que capturee
#   - l'inference    : la meme image, avec la boite, l'axe optique et
#                       le resultat dessines dessus
# Meme quand rien n'est detecte, ce qui sert a comprendre les ratés
# (cours_08 §10.4 : chaque echec devient une donnee).
#
# Lancement depuis la racine du projet :
#   cd ~/voiture && python3 tests/pi/test_yolo_detector.py
# ou depuis l'interface web, panneau Tests.

import sys, os
sys.path.insert(0, os.path.abspath(
    os.path.join(os.path.dirname(__file__), '../..')))

import time
import cv2

from pi.vision.camera import Camera, CameraFactice
from pi.vision.yolo_detector import detection_yolo

# ── A REGLER ──
# Dossier d'images de test, pour rejouer le detecteur sans camera
# branchee (ex: 'data/images_test'). Laisser a None pour utiliser
# la camera en direct.
DOSSIER_TEST   = None
NB_IMAGES      = 1
DOSSIER_SORTIE = 'data/images'


def dessiner_boite(image, boite, classe, confiance, distance_cm,
                    couleur, epaisseur):
    """Dessine une boite englobante et son etiquette (classe, %, distance)."""
    x, y, w, h = boite
    x1, y1 = int(x - w / 2), int(y - h / 2)
    x2, y2 = int(x + w / 2), int(y + h / 2)

    cv2.rectangle(image, (x1, y1), (x2, y2), couleur, epaisseur)

    distance_txt = ("{:.0f}cm".format(distance_cm)
                     if distance_cm is not None else "?cm")
    etiquette = "{} {:.0f}% {}".format(classe, confiance * 100, distance_txt)

    cv2.putText(image, etiquette, (x1, max(12, y1 - 6)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.45, couleur, 1, cv2.LINE_AA)


def dessiner_annotation(image, resultat):
    """
    Copie l'image et y dessine tout ce que le detecteur a vu : toutes
    les boites au-dessus du seuil de confiance en vert fin, celle
    retenue comme la plus proche en rouge epais avec le detail du
    resultat (distance, angle, direction).

    Sert a verifier visuellement le choix du detecteur plutot qu'a le
    deviner a partir des seuls chiffres affiches dans la console.
    """
    annotee = image.copy()
    hauteur_image, largeur_image = annotee.shape[:2]

    # Axe optique : sert de repere visuel pour "tout droit"
    cv2.line(annotee, (largeur_image // 2, 0), (largeur_image // 2, hauteur_image),
              (255, 0, 0), 1)

    if resultat is None:
        cv2.putText(annotee, "Aucune detection", (10, 25),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2, cv2.LINE_AA)
        return annotee

    # Les autres candidats d'abord, en vert fin, pour que la boite
    # retenue (dessinee ensuite) reste bien visible par-dessus.
    for autre in resultat['autres']:
        dessiner_boite(annotee, autre['boite'], autre['classe'],
                        autre['confiance'], autre['distance_cm'],
                        couleur=(0, 200, 0), epaisseur=1)

    x, y, w, h = resultat['boite']
    dessiner_boite(annotee, resultat['boite'], resultat['classe'],
                    resultat['confiance'], resultat['distance_cm'],
                    couleur=(0, 0, 255), epaisseur=2)
    cv2.circle(annotee, (int(x), int(y)), 4, (0, 0, 255), -1)

    cv2.putText(annotee, resultat['direction'], (10, hauteur_image - 10),
                cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 255), 2, cv2.LINE_AA)

    return annotee


print("Test detecteur YOLO")
print("─" * 55)

if DOSSIER_TEST:
    print("Source : images du dossier '{}'".format(DOSSIER_TEST))
    camera = CameraFactice(DOSSIER_TEST)
else:
    print("Source : camera en direct")
    camera = Camera()

os.makedirs(DOSSIER_SORTIE, exist_ok=True)

try:
    for i in range(NB_IMAGES):
        print("\n" + "─" * 55)
        print("Image {}/{}".format(i + 1, NB_IMAGES))

        image = camera.prendre_image()
        if image is None:
            print("Echec de la capture — image ignoree")
            continue

        debut = time.time()
        resultat = detection_yolo(image)
        duree = time.time() - debut

        print("Temps d'inference : {:.0f} ms".format(duree * 1000))

        if resultat is None:
            print("Aucun objet detecte au-dessus du seuil de confiance")
        else:
            x, y, w, h = resultat['boite']

            print("Classe            : {}".format(resultat['classe']))
            print("Confiance         : {:.2f}".format(resultat['confiance']))
            print("Boite (px)        : centre=({:.0f}, {:.0f}) taille=({:.0f}x{:.0f})"
                  .format(x, y, w, h))

            if resultat['distance_cm'] is not None:
                print("Distance estimee  : {:.1f} cm".format(resultat['distance_cm']))
            else:
                print("Distance estimee  : indisponible (pas de calibration)")

            print("Angle             : {:.1f} deg".format(resultat['angle_deg']))
            print("Direction         : {}".format(resultat['direction']))
            print("Autres objets vus : {}".format(len(resultat['autres'])))

        # Deux fichiers partageant le meme horodatage, pour les
        # retrouver appaires facilement dans le dossier.
        horodatage = time.strftime('%Y%m%d_%H%M%S') + '_{:02d}'.format(i)
        chemin_brute     = os.path.join(DOSSIER_SORTIE, 'test_yolo_{}_brute.jpg'.format(horodatage))
        chemin_inference = os.path.join(DOSSIER_SORTIE, 'test_yolo_{}_inference.jpg'.format(horodatage))

        cv2.imwrite(chemin_brute, image)
        cv2.imwrite(chemin_inference, dessiner_annotation(image, resultat))

        print("Image brute       : {}".format(chemin_brute))
        print("Image inference   : {}".format(chemin_inference))

finally:
    camera.fermer()

print("\n" + "─" * 55)
print("Test termine.")
