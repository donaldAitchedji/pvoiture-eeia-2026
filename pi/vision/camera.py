# camera.py
# Capture d'images depuis la caméra USB
# Projet Robot Voiture EEIA 2026
#
# ─────────────────────────────────────────────────────────────────
#  Fournit des images au module de vision. Ne fait aucune analyse :
#  son seul rôle est de livrer une image nette au bon moment.
#
#  Deux précautions y sont prises, qui ne se devinent pas :
#      - vider le tampon avant de capturer
#      - ne pas rouvrir la caméra à chaque appel
# ─────────────────────────────────────────────────────────────────

import os
import sys
import time

# Rend le fichier executable directement (python3 pi/vision/camera.py),
# sans rien changer quand il est importe normalement comme pi.vision.camera.
if __name__ == '__main__' and __package__ in (None, ''):
    sys.path.insert(0, os.path.abspath(
        os.path.join(os.path.dirname(__file__), '..', '..')))

import pi.config as config

try:
    import cv2
    OPENCV_DISPONIBLE = True
except ImportError:
    OPENCV_DISPONIBLE = False


class Camera:
    """
    Accès à la caméra USB.

    Une seule instance suffit pour toute la mission : l'ouverture
    d'un flux vidéo prend une à deux secondes, il ne faut pas la
    répéter à chaque photo.

    Usage :
        camera = Camera()
        image = camera.prendre_image()
        camera.fermer()
    """

    def __init__(self, index=None, largeur=None, hauteur=None):
        """
        Ouvre le flux vidéo.

        Lève une exception si la caméra n'est pas accessible — mieux
        vaut le savoir au démarrage qu'au premier objet rencontré.
        """
        if not OPENCV_DISPONIBLE:
            raise RuntimeError(
                "OpenCV absent. Installer avec : pip install opencv-python")

        self.index   = index   if index   is not None else config.CAMERA_INDEX
        self.largeur = largeur if largeur is not None else config.CAMERA_LARGEUR_PX
        self.hauteur = hauteur if hauteur is not None else config.CAMERA_HAUTEUR_PX

        self._capture = cv2.VideoCapture(self.index)

        if not self._capture.isOpened():
            raise RuntimeError(
                "Caméra {} inaccessible. Vérifier avec : ls /dev/video*"
                .format(self.index))

        self._capture.set(cv2.CAP_PROP_FRAME_WIDTH,  self.largeur)
        self._capture.set(cv2.CAP_PROP_FRAME_HEIGHT, self.hauteur)

        # Réduire le tampon interne : moins d'images périmées à jeter
        try:
            self._capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        except Exception:
            pass

        # Laisser l'exposition automatique se stabiliser
        time.sleep(0.5)
        for _ in range(5):
            self._capture.read()

    # ═════════════════════════════════════════
    # Capture
    # ═════════════════════════════════════════

    def prendre_image(self, nb_rejets=5):
        """
        Capture une image fraîche.

        OpenCV maintient un tampon d'images. Sans le vider, on
        récupère une image prise pendant le déplacement du robot —
        donc floue. Les `nb_rejets` premières lectures sont donc
        jetées.

        Retourne une image OpenCV, ou None en cas d'échec.
        """
        for _ in range(nb_rejets):
            self._capture.read()

        ok, image = self._capture.read()

        if not ok or image is None:
            return None

        return image

    def prendre_plusieurs(self, nombre=3, intervalle_s=0.2):
        """
        Capture plusieurs images espacées dans le temps.

        Utile pour un vote entre prédictions : de légères
        variations d'éclairage ou de bruit suffisent parfois à
        lever une ambiguïté de forme.

        Retourne une liste d'images, éventuellement plus courte
        que demandé si des captures échouent.
        """
        images = []

        for k in range(nombre):
            image = self.prendre_image(nb_rejets=2)
            if image is not None:
                images.append(image)
            if k < nombre - 1:
                time.sleep(intervalle_s)

        return images

    # ═════════════════════════════════════════
    # Sauvegarde
    # ═════════════════════════════════════════

    def sauvegarder(self, image, dossier='data/images',
                    prefixe='capture', suffixe=''):
        """
        Enregistre une image sur disque.

        Les images d'inférence ont deux usages : comprendre les
        erreurs après une démonstration, et enrichir le jeu de
        données d'entraînement. Chaque échec devient une donnée.

        Retourne le chemin du fichier, ou None en cas d'échec.
        """
        if image is None:
            return None

        try:
            os.makedirs(dossier, exist_ok=True)

            horodatage = time.strftime('%Y%m%d_%H%M%S')
            nom = "{}_{}{}.jpg".format(prefixe, horodatage,
                                       '_' + suffixe if suffixe else '')
            chemin = os.path.join(dossier, nom)

            cv2.imwrite(chemin, image)
            return chemin

        except Exception:
            return None

    # ═════════════════════════════════════════
    # Diagnostic
    # ═════════════════════════════════════════

    def resolution_reelle(self):
        """
        Résolution effectivement obtenue.

        Peut différer de celle demandée : toutes les caméras
        n'acceptent pas toutes les tailles. À vérifier avant de
        calibrer le champ de vision.
        """
        return (
            int(self._capture.get(cv2.CAP_PROP_FRAME_WIDTH)),
            int(self._capture.get(cv2.CAP_PROP_FRAME_HEIGHT)),
        )

    def etat(self):
        """Résumé pour le journal et l'interface."""
        largeur, hauteur = self.resolution_reelle()
        return {
            'index'             : self.index,
            'largeur_demandee'  : self.largeur,
            'hauteur_demandee'  : self.hauteur,
            'largeur_reelle'    : largeur,
            'hauteur_reelle'    : hauteur,
            'ouverte'           : self._capture.isOpened(),
        }

    # ═════════════════════════════════════════
    # Fermeture
    # ═════════════════════════════════════════

    def fermer(self):
        """Libère la caméra."""
        if self._capture is not None:
            self._capture.release()
            self._capture = None

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.fermer()


# ═════════════════════════════════════════
# Caméra factice
# ═════════════════════════════════════════

class CameraFactice:
    """
    Remplace la caméra pour les tests sans matériel.

    Retourne des images lues depuis un dossier, en boucle. Permet
    de valider le module de vision sans robot ni caméra branchée.

    Usage :
        camera = CameraFactice('data/images_test')
    """

    def __init__(self, dossier='data/images_test'):
        self.dossier = dossier
        self._fichiers = []
        self._index = 0

        if os.path.isdir(dossier):
            self._fichiers = sorted(
                os.path.join(dossier, f)
                for f in os.listdir(dossier)
                if f.lower().endswith(('.jpg', '.jpeg', '.png'))
            )

    def prendre_image(self, nb_rejets=0):
        """Retourne l'image suivante du dossier, en boucle."""
        if not self._fichiers or not OPENCV_DISPONIBLE:
            return None

        chemin = self._fichiers[self._index % len(self._fichiers)]
        self._index += 1

        return cv2.imread(chemin)

    def prendre_plusieurs(self, nombre=3, intervalle_s=0.0):
        return [img for img in
                (self.prendre_image() for _ in range(nombre))
                if img is not None]

    def sauvegarder(self, image, **kwargs):
        return None

    def resolution_reelle(self):
        return (config.CAMERA_LARGEUR_PX, config.CAMERA_HAUTEUR_PX)

    def etat(self):
        return {'factice': True, 'nb_images': len(self._fichiers)}

    def fermer(self):
        pass


# ─────────────────────────────────────────
# Test autonome
#
# python3 pi/vision/camera.py
# Ouvre la caméra, capture une image, l'enregistre dans data/images/,
# affiche l'état et la résolution obtenue.
# ─────────────────────────────────────────

if __name__ == '__main__':
    print("[CAMERA] Test autonome — capture d'une image")
    camera = Camera()
    try:
        print("[CAMERA] État : {}".format(camera.etat()))
        image = camera.prendre_image()
        if image is None:
            print("[CAMERA] Échec de la capture")
        else:
            chemin = camera.sauvegarder(image, suffixe='test_autonome')
            print("[CAMERA] Image enregistrée : {}".format(chemin))
    finally:
        camera.fermer()
