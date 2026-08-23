# yolo_detector.py
# Detection des formes par YOLO + localisation angulaire par calibration camera
# Projet Robot Voiture EEIA 2026
#
# ─────────────────────────────────────────────────────────────────
#  Ce module repond a une seule question : dans une image, quel est
#  l'objet le plus proche, et de quel cote de l'axe de la camera
#  se trouve-t-il ?
#
#  "Le plus proche" est estime par la largeur de la boite englobante
#  la plus grande : a taille reelle supposee egale (config.OBJET_TAILLE_CM),
#  plus la boite est large, plus l'objet est proche — voir la formule
#  d = f x T / w documentee dans pi/config.py, section VISION.
#
#  "De quel cote" utilise la calibration produite par
#  calibration_camera.py (focale en pixels, centre optique, distorsion)
#  plutot que l'approximation par FOV du cours 08 : on corrige d'abord
#  la position du centre de la boite avec les coefficients de
#  distorsion, puis on applique la relation du stenope
#  angle = atan(ecart_px / focale_px). C'est plus precis pres des
#  bords de l'image, ce qui compte ici vu la distorsion mesuree.
# ─────────────────────────────────────────────────────────────────

import json
import math
import os
import sys

# Rend le fichier executable directement (python3 pi/vision/yolo_detector.py),
# sans rien changer quand il est importe normalement comme pi.vision.yolo_detector.
if __name__ == '__main__' and __package__ in (None, ''):
    sys.path.insert(0, os.path.abspath(
        os.path.join(os.path.dirname(__file__), '..', '..')))

import numpy as np

import pi.config as config

try:
    import cv2
    OPENCV_DISPONIBLE = True
except ImportError:
    OPENCV_DISPONIBLE = False

try:
    from ultralytics import YOLO
    ULTRALYTICS_DISPONIBLE = True
except ImportError:
    ULTRALYTICS_DISPONIBLE = False


DOSSIER_MODULE = os.path.dirname(os.path.abspath(__file__))


class DetecteurYolo:
    """
    Detecteur de formes (cube, sphere, cylindre, ...) par YOLO,
    combine a la calibration camera pour localiser l'objet le plus
    proche angulairement.

    Le chargement du modele (et l'inference a blanc qui l'accompagne)
    prend plusieurs secondes : une seule instance doit vivre pour
    toute la mission, pas une par appel — voir cours_08 §7.5.

    Usage :
        detecteur = DetecteurYolo()
        resultat = detecteur.detection_yolo(image)
    """

    def __init__(self, chemin_modele=None, chemin_calibration=None):
        if not ULTRALYTICS_DISPONIBLE:
            raise RuntimeError(
                "ultralytics absent. Installer avec : pip install ultralytics")
        if not OPENCV_DISPONIBLE:
            raise RuntimeError(
                "OpenCV absent. Installer avec : pip install opencv-python")

        self.chemin_modele = chemin_modele or _chemin_absolu(config.CHEMIN_MODELE_YOLO)
        if not os.path.exists(self.chemin_modele):
            raise RuntimeError(
                "Modele introuvable : {}".format(self.chemin_modele))

        self.modele = YOLO(self.chemin_modele, task='detect')

        self.chemin_calibration = chemin_calibration or _chemin_absolu(
            config.CHEMIN_CALIBRATION_CAMERA)
        self._charger_calibration(self.chemin_calibration)

        # Inference a blanc : precharge le modele en memoire maintenant
        # plutot qu'au premier objet rencontre, ou l'attente fausserait
        # les timeouts de la mission.
        image_factice = np.zeros((320, 320, 3), dtype=np.uint8)
        self.modele(image_factice, verbose=False)

    def _charger_calibration(self, chemin):
        """
        Charge la focale, le centre optique et la distorsion produits
        par calibration_camera.py.

        Sans fichier de calibration, on retombe sur l'approximation
        par FOV du cours 08 plutot que de refuser de fonctionner :
        mieux vaut un angle approximatif que pas de detection du tout.
        """
        if os.path.exists(chemin):
            with open(chemin, 'r') as f:
                donnees = json.load(f)
            self.matrice_camera = np.array(donnees['matrice_camera'])
            self.distorsion = np.array(donnees['distorsion'])
            self.focale_px = float(donnees['focale_fx'])
            self.centre_x = float(donnees['centre_cx'])
            self.calibree = True
        else:
            print("[YOLO] Calibration introuvable ({}) — angles estimes par FOV"
                  .format(chemin))
            self.matrice_camera = None
            self.distorsion = None
            self.focale_px = None
            self.centre_x = config.CAMERA_LARGEUR_PX / 2.0
            self.calibree = False

    # ═════════════════════════════════════════
    # Detection
    # ═════════════════════════════════════════

    def detection_yolo(self, image, seuil_confiance=None):
        """
        Detecte les objets dans l'image et retourne l'objet le plus
        proche : sa classe, sa distance estimee, et sa position
        angulaire par rapport a l'axe de la camera.

        Retourne un dictionnaire :
            {
                'classe'      : str,
                'confiance'   : float,
                'boite'       : (x_centre, y_centre, largeur, hauteur) en px,
                'distance_cm' : float ou None si non calibree,
                'angle_deg'   : float,  # >0 = a droite, <0 = a gauche
                'direction'   : "tout droit" | "gauche a X.X deg" | "droite a X.X deg",
                'autres'      : [{'classe', 'confiance', 'boite', 'distance_cm'}, ...],
            }
        `autres` liste les objets detectes mais non retenus (utile
        pour visualiser ou deboguer le choix du plus proche) ; vide
        s'il n'y en a pas.

        Retourne None si aucune detection au-dessus du seuil de confiance.
        """
        if seuil_confiance is None:
            seuil_confiance = config.SEUIL_CONFIANCE

        if image is None:
            return None

        image_pretraitee = self._pretraiter(image)
        resultats = self.modele(image_pretraitee, verbose=False)

        candidats = []
        for r in resultats:
            for boite in r.boxes:
                conf = float(boite.conf[0])
                if conf < seuil_confiance:
                    continue
                classe_idx = int(boite.cls[0])
                classe = self.modele.names[classe_idx]
                x, y, w, h = boite.xywh[0].tolist()
                candidats.append({
                    'classe'     : classe,
                    'confiance'  : conf,
                    'boite'      : (x, y, w, h),
                    'distance_cm': self._estimer_distance(w),
                })

        if not candidats:
            return None

        # Le plus proche = la distance estimee la plus faible. Sans
        # calibration, la distance est inconnue pour tous les
        # candidats : on retombe alors sur la boite la plus large
        # (equivalent a distance minimale, a taille reelle supposee
        # identique entre objets, cf. config.OBJET_TAILLE_CM).
        if self.calibree:
            plus_proche = min(candidats, key=lambda c: c['distance_cm'])
        else:
            plus_proche = max(candidats, key=lambda c: c['boite'][2])

        autres = [c for c in candidats if c is not plus_proche]

        x_centre, y_centre, _largeur, _hauteur = plus_proche['boite']
        angle_deg = self._calculer_angle(x_centre, y_centre)

        if abs(angle_deg) < config.SEUIL_ANGLE_DROIT_DEG:
            direction = "tout droit"
        elif angle_deg > 0:
            direction = "droite a {:.1f} deg".format(abs(angle_deg))
        else:
            direction = "gauche a {:.1f} deg".format(abs(angle_deg))

        return {
            'classe'     : plus_proche['classe'],
            'confiance'  : plus_proche['confiance'],
            'boite'      : plus_proche['boite'],
            'distance_cm': plus_proche['distance_cm'],
            'angle_deg'  : angle_deg,
            'direction'  : direction,
            'autres'     : autres,
        }

    # ═════════════════════════════════════════
    # Pretraitement
    # ═════════════════════════════════════════

    def _pretraiter(self, image):
        """
        Convertit l'image en niveaux de gris avant l'inference.

        Nos formes ne se distinguent pas par leur couleur mais par
        leur ombrage (cours_08 §3) : cube, sphere et cylindre sont
        censes etre identifiables sans la couleur. Passer par le
        gris empeche le modele de s'appuyer sur un indice de couleur
        qui ne serait pas fiable en dehors des conditions de prise
        de vue du jeu d'entrainement.

        Reconvertie en 3 canaux (gris duplique sur B, G, R) : le
        modele attend une image couleur en entree, seul son contenu
        doit etre monochrome.
        """
        gris = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        return cv2.cvtColor(gris, cv2.COLOR_GRAY2BGR)

    # ═════════════════════════════════════════
    # Geometrie
    # ═════════════════════════════════════════

    def _estimer_distance(self, largeur_boite_px):
        """d = f x T / w — voir pi/config.py, section VISION."""
        if not self.calibree or largeur_boite_px <= 0:
            return None
        return self.focale_px * config.OBJET_TAILLE_CM / largeur_boite_px

    def _calculer_angle(self, x_centre_px, y_centre_px):
        """
        Angle horizontal entre l'axe optique et le centre de la boite.

        Corrige d'abord la distorsion de l'objectif — la calibration
        mesure une erreur de reprojection faible mais des coefficients
        de distorsion importants (objectif grand-angle), donc la
        correction change reellement le resultat pres des bords —
        puis applique la relation du stenope angle = atan(ecart/focale).
        """
        if not self.calibree:
            # Repli : approximation lineaire par FOV (cours 08, §8.4).
            ecart_px = x_centre_px - config.CAMERA_LARGEUR_PX / 2.0
            return (ecart_px / config.CAMERA_LARGEUR_PX) * config.CAMERA_FOV_DEG

        point = np.array([[[x_centre_px, y_centre_px]]], dtype=np.float64)
        point_corrige = cv2.undistortPoints(
            point, self.matrice_camera, self.distorsion, P=self.matrice_camera)
        x_corrige = point_corrige[0, 0, 0]

        ecart_px = x_corrige - self.centre_x
        return math.degrees(math.atan2(ecart_px, self.focale_px))


def _chemin_absolu(chemin_relatif):
    """
    Resout un chemin relatif a la racine du projet (~/voiture), pour
    que le module fonctionne quel que soit le repertoire courant
    d'ou il est lance.
    """
    if os.path.isabs(chemin_relatif):
        return chemin_relatif
    racine = os.path.abspath(os.path.join(DOSSIER_MODULE, '..', '..'))
    return os.path.join(racine, chemin_relatif)


# ═════════════════════════════════════════
# Point d'entree du module
#
# Une seule instance de DetecteurYolo est creee, au premier appel,
# et reutilisee ensuite — le chargement du modele est trop lent pour
# le refaire a chaque image (cours_08 §7.5).
# ═════════════════════════════════════════

_detecteur = None


def detection_yolo(image, seuil_confiance=None):
    """
    Detecte l'objet le plus proche dans `image` et retourne sa classe,
    sa distance estimee et sa position angulaire par rapport a l'axe
    de la camera (tout_droit / gauche / droite).

    Retourne None si aucune detection ne depasse le seuil de confiance.
    """
    global _detecteur
    if _detecteur is None:
        _detecteur = DetecteurYolo()
    return _detecteur.detection_yolo(image, seuil_confiance)


# ─────────────────────────────────────────
# Test autonome
#
# python3 pi/vision/yolo_detector.py
# Capture une image depuis la camera, lance la detection, et affiche
# le resultat : classe, distance estimee, angle et direction.
# ─────────────────────────────────────────

if __name__ == '__main__':
    from pi.vision.camera import Camera

    print("[YOLO] Test autonome — detection sur une image de la camera")
    camera = Camera()
    try:
        image = camera.prendre_image()
        if image is None:
            print("[YOLO] Echec de la capture")
        else:
            resultat = detection_yolo(image)
            if resultat is None:
                print("[YOLO] Aucun objet detecte au-dessus du seuil de confiance")
            else:
                print("[YOLO] Objet le plus proche : {classe} "
                      "(confiance {confiance:.2f})".format(**resultat))
                if resultat['distance_cm'] is not None:
                    print("[YOLO] Distance estimee : {:.1f} cm"
                          .format(resultat['distance_cm']))
                print("[YOLO] Angle : {:.1f} deg -> {}".format(
                    resultat['angle_deg'], resultat['direction']))
    finally:
        camera.fermer()
