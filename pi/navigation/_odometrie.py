# _odometrie.py
# Suivi de la position et du cap du robot
# Projet Robot Voiture EEIA 2026
#
# ─────────────────────────────────────────────────────────────────
#  MODULE INTERNE — ne pas importer depuis l'extérieur du paquet
#
#  Le robot ne sait pas où il est. Il ne connaît que ses propres
#  mouvements. Ce module les cumule pour estimer une position.
#
#  Cette estimation DÉRIVE : chaque mouvement ajoute une petite
#  erreur, et rien ne la corrige. C'est le rôle du recalage (à
#  base de marqueurs ArUco) de la remettre à zéro périodiquement.
#
#  Voir cours_07_navigation.md, sections 4 et 5.
# ─────────────────────────────────────────────────────────────────

import math
import os
import sys

# Rend le fichier executable directement (python3 pi/navigation/_odometrie.py),
# sans rien changer quand il est importe normalement comme pi.navigation._odometrie.
if __name__ == '__main__' and __package__ in (None, ''):
    sys.path.insert(0, os.path.abspath(
        os.path.join(os.path.dirname(__file__), '..', '..')))

from pi.navigation import _geometrie as geo


class Odometrie:
    """
    Position et cap estimés du robot.

    Le cap est en degrés, compté depuis l'axe x de l'arène,
    positif dans le sens antihoraire.

                     90°
                      │
            180° ─────●───── 0°
                      │
                     270°
    """

    # Distance entre les deux essieux (avant <-> arrière), en cm.
    # Fixe pour tous les robots du projet — mesurée une fois.
    EMPATTEMENT_CM = 18.5

    def __init__(self, position_cm, cap_deg, distance_camera_essieu_avant_cm):
        """
        Paramètres :
          position_cm : (x, y) — position de départ DE LA CAMÉRA,
              pas des roues. C'est elle qui sert de point suivi,
              puisque c'est elle qui mesure les marqueurs ArUco.
          cap_deg : cap de départ, en degrés.
          distance_camera_essieu_avant_cm : distance entre la
              caméra et l'essieu avant, mesurée sur CE robot.
              Contrairement à EMPATTEMENT_CM, elle varie d'un
              robot à l'autre (position de montage de la caméra) —
              d'où le paramètre obligatoire plutôt qu'une constante
              de classe.
        """
        self._x   = float(position_cm[0])
        self._y   = float(position_cm[1])
        self._cap = float(cap_deg)

        # Distance totale caméra -> centre de rotation réel du
        # robot (le pivot d'un virage différentiel symétrique) :
        # demi-empattement + distance caméra -> essieu avant.
        # Calculée une fois, utilisée par tourner() pour que la
        # caméra reste le point suivi sans fausser les rotations.
        self._distance_camera_centre = (
            self.EMPATTEMENT_CM / 2.0 + float(distance_camera_essieu_avant_cm)
        )

        # Distance cumulée depuis le dernier recalage — sert à
        # estimer l'ampleur probable de la dérive
        self._distance_depuis_recalage = 0.0
        self._rotations_depuis_recalage = 0

    # ─────────────────────────────────────────
    # Lecture
    # ─────────────────────────────────────────

    def position(self):
        """Position estimée en centimètres."""
        return (self._x, self._y)

    def cap(self):
        """Cap estimé en degrés."""
        return self._cap

    def derive_estimee(self):
        """
        Estimation grossière de l'erreur accumulée, en centimètres.

        Deux contributions, mesurées empiriquement :
          - environ 2 % de la distance parcourue (glissement)
          - environ 1,5 cm par rotation (centre de rotation flottant)

        Sert à décider quand un recalage devient nécessaire.
        """
        return (0.02 * self._distance_depuis_recalage
                + 1.5 * self._rotations_depuis_recalage)

    # ─────────────────────────────────────────
    # Mise à jour après mouvement
    # ─────────────────────────────────────────

    def avancer(self, distance_cm):
        """
        Enregistre une avance dans la direction du cap actuel.

            x += d · cos(cap)
            y += d · sin(cap)
        """
        rad = math.radians(self._cap)
        self._x += distance_cm * math.cos(rad)
        self._y += distance_cm * math.sin(rad)

        self._distance_depuis_recalage += abs(distance_cm)

    def reculer(self, distance_cm):
        """Enregistre un recul — avance négative."""
        self.avancer(-distance_cm)

    def tourner(self, angle_deg):
        """
        Enregistre une rotation.

        Le point suivi est la caméra, PAS le centre de rotation
        réel du robot (voir __init__). Une rotation sur place fait
        donc bouger (x, y), même si le cap seul semble suffire :

          1. retrouver le centre réel — reculer de
             _distance_camera_centre depuis la position actuelle,
             le long du cap AVANT rotation
          2. tourner ce centre-là sur lui-même (il ne bouge pas)
          3. replacer la caméra à la même distance du centre,
             mais le long du cap APRÈS rotation

        Sans ces trois étapes, (x, y) resterait figé pendant la
        rotation — faux dès que le point suivi n'est pas exactement
        le pivot physique, ce qui est le cas ici (caméra à l'avant).

        Angle positif = sens antihoraire = vers la gauche.
        Le cap est normalisé dans ]-180°, +180°].
        """
        d = self._distance_camera_centre
        cap_avant_rad = math.radians(self._cap)

        centre_x = self._x - d * math.cos(cap_avant_rad)
        centre_y = self._y - d * math.sin(cap_avant_rad)

        self._cap = geo.normaliser_angle(self._cap + angle_deg)
        cap_apres_rad = math.radians(self._cap)

        self._x = centre_x + d * math.cos(cap_apres_rad)
        self._y = centre_y + d * math.sin(cap_apres_rad)

        self._rotations_depuis_recalage += 1

    # ─────────────────────────────────────────
    # Correction
    # ─────────────────────────────────────────

    def recaler(self, position_cm, cap_deg=None):
        """
        Remplace l'estimation par une mesure absolue.

        Remet les compteurs de dérive à zéro : c'est tout
        l'intérêt du recalage.
        """
        self._x = float(position_cm[0])
        self._y = float(position_cm[1])

        if cap_deg is not None:
            self._cap = geo.normaliser_angle(cap_deg)

        self._distance_depuis_recalage  = 0.0
        self._rotations_depuis_recalage = 0

    # ─────────────────────────────────────────
    # Calculs de trajectoire
    # ─────────────────────────────────────────

    def cap_vers(self, position_cible_cm):
        """
        Cap à prendre pour viser un point.

            cap = atan2(Δy, Δx)

        atan2 gère les quatre quadrants et le cas Δx = 0, ce qu'une
        simple division ne ferait pas.
        """
        dx = position_cible_cm[0] - self._x
        dy = position_cible_cm[1] - self._y
        return math.degrees(math.atan2(dy, dx))

    def rotation_vers(self, position_cible_cm):
        """
        Rotation à effectuer pour viser un point, en degrés signés.

        Positif = tourner à gauche. La valeur est normalisée, donc
        on tourne toujours du plus petit côté.
        """
        return geo.ecart_angulaire(self._cap, self.cap_vers(position_cible_cm))

    def distance_vers(self, position_cible_cm):
        """Distance en ligne droite jusqu'à un point."""
        return geo.distance(self.position(), position_cible_cm)

    # ─────────────────────────────────────────
    # Diagnostic
    # ─────────────────────────────────────────

    def etat(self):
        """Résumé pour le journal et l'interface."""
        return {
            'x'                : round(self._x, 1),
            'y'                : round(self._y, 1),
            'cap'              : round(self._cap, 1),
            'derive_estimee'   : round(self.derive_estimee(), 1),
            'distance_cumulee' : round(self._distance_depuis_recalage, 1),
            'rotations'        : self._rotations_depuis_recalage,
        }


# ─────────────────────────────────────────
# Test autonome
#
# python3 pi/navigation/_odometrie.py
# Simule une petite séquence de mouvements et affiche l'état estimé.
# ─────────────────────────────────────────

if __name__ == '__main__':
    print("[ODOMETRIE] Test autonome — séquence simulée")

    # 11.5 : valeur d'exemple (mesure caméra -> essieu avant donnée
    # pour ce robot) — à adapter si tu testes sur un autre châssis.
    odo = Odometrie((0.0, 0.0), 0.0, distance_camera_essieu_avant_cm=11.5)
    odo.avancer(50)
    odo.tourner(90)
    odo.avancer(30)

    print("  État après avancer(50), tourner(90), avancer(30) :")
    print("  {}".format(odo.etat()))

    cible = (100.0, 100.0)
    print("  Cap vers {} : {:.1f}°".format(cible, odo.cap_vers(cible)))
    print("  Distance vers {} : {:.1f} cm".format(
        cible, odo.distance_vers(cible)))
