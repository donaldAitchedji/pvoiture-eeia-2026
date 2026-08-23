# mpu6050.py
# Lecture du capteur MPU6050 via I2C soft
# Projet Robot Voiture EEIA 2026
#
# Ce driver est inspiré du travail de Warayut Poomiwatracanont (JAN 2023)
# Adapté et enrichi pour les besoins spécifiques du projet :
#   - Pins SDA=GPIO14, SCL=GPIO17
#   - Intégration gyroscope Z → angle cumulé (yaw)
#   - Calibration offset au démarrage
#   - Suppression des délais inutiles dans la boucle de lecture
# ─────────────────────────────────────────────────────────────────

from machine import Pin, SoftI2C
from time import sleep_ms, ticks_ms, ticks_diff

# ─────────────────────────────────────────
# Pins I2C
# ─────────────────────────────────────────
PIN_SDA = 14
PIN_SCL = 17

# ─────────────────────────────────────────
# Adresse I2C du MPU6050
# AD0 connecté à GND → adresse 0x68
# AD0 connecté à 3.3V → adresse 0x69
# ─────────────────────────────────────────
ADRESSE_MPU6050 = 0x68

# ─────────────────────────────────────────
# Registres MPU6050
# ─────────────────────────────────────────
_REG_PWR_MGMT_1   = 0x6B  # registre de gestion de l'alimentation
_REG_ACCEL_CONFIG = 0x1C  # configuration de l'accéléromètre
_REG_GYRO_CONFIG  = 0x1B  # configuration du gyroscope
_REG_ACCEL_XOUT0  = 0x3B  # premier registre données accéléromètre
_REG_GYRO_XOUT0   = 0x43  # premier registre données gyroscope

# ─────────────────────────────────────────
# Plages de mesure accéléromètre
# ─────────────────────────────────────────
_ACC_RNG_2G  = 0x00   # ±2g  → diviseur 16384.0
_ACC_RNG_4G  = 0x08   # ±4g  → diviseur 8192.0
_ACC_RNG_8G  = 0x10   # ±8g  → diviseur 4096.0
_ACC_RNG_16G = 0x18   # ±16g → diviseur 2048.0

_ACC_DIVISEURS = {
    _ACC_RNG_2G  : 16384.0,
    _ACC_RNG_4G  : 8192.0,
    _ACC_RNG_8G  : 4096.0,
    _ACC_RNG_16G : 2048.0,
}

# ─────────────────────────────────────────
# Plages de mesure gyroscope
# ─────────────────────────────────────────
_GYR_RNG_250DEG  = 0x00  # ±250  deg/s → diviseur 131.0
_GYR_RNG_500DEG  = 0x08  # ±500  deg/s → diviseur 65.5
_GYR_RNG_1000DEG = 0x10  # ±1000 deg/s → diviseur 32.8
_GYR_RNG_2000DEG = 0x18  # ±2000 deg/s → diviseur 16.4

_GYR_DIVISEURS = {
    _GYR_RNG_250DEG  : 131.0,
    _GYR_RNG_500DEG  : 65.5,
    _GYR_RNG_1000DEG : 32.8,
    _GYR_RNG_2000DEG : 16.4,
}

# ─────────────────────────────────────────
# Constantes
# ─────────────────────────────────────────
_GRAVITE_MS2      = 9.80665  # accélération gravitationnelle en m/s²
_NB_ESSAIS_MAX    = 3        # nombre maximum de tentatives de lecture I2C
_NB_ECHANTILLONS_CALIBRATION = 100  # nombre de mesures pour calibrer les offsets

# ─────────────────────────────────────────
# Fonctions utilitaires internes
# ─────────────────────────────────────────

def _entier_signe(octets):
    """
    Convertit deux octets en entier signé 16 bits (big endian).
    Le MPU6050 envoie les données en big endian (octet fort en premier).
    Plage : -32768 à +32767
    """
    valeur = int.from_bytes(octets, 'big')
    if valeur >= 0x8000:
        return -((65535 - valeur) + 1)
    return valeur

# ─────────────────────────────────────────
# Classe principale
# ─────────────────────────────────────────

class MPU6050:
    """
    Driver MPU6050 pour ESP32 en MicroPython.

    Fonctionnalités :
      - Lecture accéléromètre (x, y, z) en m/s²
      - Lecture gyroscope (x, y, z) en deg/s
      - Intégration gyroscope Z → angle yaw cumulé en degrés
      - Calibration automatique des offsets au démarrage

    Usage typique :
      mpu = MPU6050()
      mpu.calibrer()
      angle = mpu.lire_angle_z()
    """

    def __init__(self):
        """
        Initialise le bus I2C et réveille le MPU6050.
        Le MPU6050 démarre en mode veille par défaut — il faut
        écrire 0x00 dans PWR_MGMT_1 pour l'activer.
        """
        self._i2c = SoftI2C(
            scl=Pin(PIN_SCL),
            sda=Pin(PIN_SDA),
            freq=400000  # 400kHz — vitesse maximale supportée par le MPU6050
        )

        # Vérifier que le MPU6050 est bien détecté sur le bus I2C
        appareils = self._i2c.scan()
        if ADRESSE_MPU6050 not in appareils:
            raise Exception(
                f"MPU6050 non détecté sur le bus I2C (adresse 0x{ADRESSE_MPU6050:02X}). "
                f"Vérifier le câblage SDA=GPIO{PIN_SDA}, SCL=GPIO{PIN_SCL}."
            )

        # Réveiller le MPU6050 (sortir du mode veille)
        self._i2c.writeto_mem(ADRESSE_MPU6050, _REG_PWR_MGMT_1, bytes([0x00]))
        sleep_ms(50)  # laisser le temps au capteur de démarrer

        # Lire et stocker les plages de mesure actuelles
        self._plage_acc = self._i2c.readfrom_mem(
            ADRESSE_MPU6050, _REG_ACCEL_CONFIG, 1)[0]
        self._plage_gyr = self._i2c.readfrom_mem(
            ADRESSE_MPU6050, _REG_GYRO_CONFIG, 1)[0]

        # Offsets de calibration (initialisés à zéro)
        # Remplis par la méthode calibrer()
        self._offset_gyr_z = 0.0

        # Intégration angle Z (yaw)
        self._angle_z        = 0.0   # angle cumulé en degrés
        self._dernier_ticks  = ticks_ms()

    # ─────────────────────────────────────────
    # Lecture brute des registres
    # ─────────────────────────────────────────

    def _lire_registres(self, registre):
        """
        Lit 6 octets consécutifs depuis un registre du MPU6050.
        Retourne un dictionnaire {x, y, z} en entiers signés bruts.
        Réessaie jusqu'à _NB_ESSAIS_MAX fois en cas d'erreur I2C.
        """
        for essai in range(_NB_ESSAIS_MAX):
            try:
                donnees = self._i2c.readfrom_mem(
                    ADRESSE_MPU6050, registre, 6)
                return {
                    'x': _entier_signe(donnees[0:2]),
                    'y': _entier_signe(donnees[2:4]),
                    'z': _entier_signe(donnees[4:6]),
                }
            except Exception:
                if essai == _NB_ESSAIS_MAX - 1:
                    # Tous les essais ont échoué
                    return {'x': 0, 'y': 0, 'z': 0}
        return {'x': 0, 'y': 0, 'z': 0}

    # ─────────────────────────────────────────
    # Accéléromètre
    # ─────────────────────────────────────────

    def lire_acceleration(self):
        """
        Retourne l'accélération sur les trois axes en m/s².
        La plage par défaut est ±2g (diviseur 16384).

        Retourne un dictionnaire {'x': ..., 'y': ..., 'z': ...}
        """
        donnees = self._lire_registres(_REG_ACCEL_XOUT0)
        diviseur = _ACC_DIVISEURS.get(self._plage_acc, 16384.0)

        return {
            'x': (donnees['x'] / diviseur) * _GRAVITE_MS2,
            'y': (donnees['y'] / diviseur) * _GRAVITE_MS2,
            'z': (donnees['z'] / diviseur) * _GRAVITE_MS2,
        }

    # ─────────────────────────────────────────
    # Gyroscope
    # ─────────────────────────────────────────

    def lire_gyroscope(self):
        """
        Retourne la vitesse angulaire sur les trois axes en deg/s.
        Les offsets de calibration sont soustraits automatiquement.
        La plage par défaut est ±250 deg/s (diviseur 131.0).

        Retourne un dictionnaire {'x': ..., 'y': ..., 'z': ...}
        """
        donnees = self._lire_registres(_REG_GYRO_XOUT0)
        diviseur = _GYR_DIVISEURS.get(self._plage_gyr, 131.0)

        return {
            'x': donnees['x'] / diviseur,
            'y': donnees['y'] / diviseur,
            'z': (donnees['z'] / diviseur) - self._offset_gyr_z,
        }

    # ─────────────────────────────────────────
    # Angle Z (yaw) par intégration du gyroscope
    # ─────────────────────────────────────────

    def mettre_a_jour_angle_z(self):
        """
        Intègre la vitesse angulaire Z dans le temps pour obtenir
        l'angle de rotation cumulé (yaw) en degrés.

        Principe :
          angle += vitesse_z × dt
          où dt est le temps écoulé depuis le dernier appel en secondes.

        À appeler en boucle le plus souvent possible pendant un mouvement
        pour une intégration précise.

        Retourne l'angle Z cumulé en degrés.
        """
        maintenant = ticks_ms()
        dt = ticks_diff(maintenant, self._dernier_ticks) / 1000.0  # en secondes
        self._dernier_ticks = maintenant

        gyro = self.lire_gyroscope()
        self._angle_z += gyro['z'] * dt

        return self._angle_z

    def lire_angle_z(self):
        """
        Retourne l'angle Z cumulé actuel en degrés sans le mettre à jour.
        Utiliser mettre_a_jour_angle_z() pour l'actualiser en boucle.
        """
        return self._angle_z

    def reinitialiser_angle_z(self):
        """
        Remet l'angle Z à zéro.
        À appeler avant chaque rotation pour repartir d'un angle propre.
        """
        self._angle_z = 0.0
        self._dernier_ticks = ticks_ms()

    # ─────────────────────────────────────────
    # Calibration
    # ─────────────────────────────────────────

    def calibrer(self):
        """
        Calcule les offsets du gyroscope Z en position statique.
        Le robot doit être IMMOBILE pendant la calibration.

        Principe :
          En théorie, le gyroscope Z doit lire 0 deg/s quand le robot
          est immobile. En pratique, il y a un biais constant qu'on
          mesure ici pour le soustraire à chaque lecture.

        Durée : environ _NB_ECHANTILLONS_CALIBRATION × 10ms ≈ 1 seconde.
        """
        print("Calibration MPU6050 — ne pas bouger le robot...")

        somme_z = 0.0
        diviseur = _GYR_DIVISEURS.get(self._plage_gyr, 131.0)

        for _ in range(_NB_ECHANTILLONS_CALIBRATION):
            donnees = self._lire_registres(_REG_GYRO_XOUT0)
            somme_z += donnees['z'] / diviseur
            sleep_ms(10)

        self._offset_gyr_z = somme_z / _NB_ECHANTILLONS_CALIBRATION
        print(f"Calibration terminée — offset gyro Z : {self._offset_gyr_z:.4f} deg/s")