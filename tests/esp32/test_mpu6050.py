# test_mpu6050.py
# Test individuel du MPU6050
# Projet Robot Voiture EEIA 2026

from drivers.mpu6050 import MPU6050
import time

print("Test MPU6050 démarré...")
print("─" * 50)

# Initialisation
mpu = MPU6050()

# Calibration (robot immobile)
mpu.calibrer()
print("─" * 50)

print("\nTest 1 — Lecture accéléromètre et gyroscope")
print("─" * 50)
for _ in range(5):
    acc  = mpu.lire_acceleration()
    gyro = mpu.lire_gyroscope()
    print(f"Acc  (m/s²) : x={acc['x']:.2f}  y={acc['y']:.2f}  z={acc['z']:.2f}")
    print(f"Gyro (deg/s): x={gyro['x']:.2f}  y={gyro['y']:.2f}  z={gyro['z']:.2f}")
    print("─" * 50)
    time.sleep_ms(500)

print("\nTest 2 — Intégration angle Z (tourne le robot à la main)")
print("─" * 50)
mpu.reinitialiser_angle_z()

for _ in range(100):
    angle = mpu.mettre_a_jour_angle_z()
    print(f"Angle Z : {angle:.2f}°")
    time.sleep_ms(50)