import numpy as np
from mfac.plants.siso import MMC1DOF

plant = MMC1DOF(initial_state=np.matrix('0.0; 0.0'))

for t in range(80):
    plant.step(np.array([0.01]))

plant.render()
# print(plant.predict(np.zeros([1, 10])))
