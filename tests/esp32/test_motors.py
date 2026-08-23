# test_motors.py

from drivers.motors import avancer, reculer, tourner_droite, tourner_gauche, arreter
import time

# Test avancer
avancer()
time.sleep(2)
arreter()
time.sleep(1)

# Test reculer
reculer()
time.sleep(2)
arreter()
time.sleep(1)

# Test tourner droite
tourner_droite()
time.sleep(1)
arreter()
time.sleep(1)

# Test tourner gauche
tourner_gauche()
time.sleep(1)
arreter()
