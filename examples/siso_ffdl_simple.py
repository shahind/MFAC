import numpy as np
import matplotlib.pyplot as plt

# import the plant and controller from MFAC
from mfac.plants.siso import Model1
from mfac.controllers import FullFormDynamicLinearization

# define the model and set the initial values
model = Model1(initial_state=np.array([0]))

# desired output
total_steps = 800

y_d = np.zeros(total_steps + 1)
for k in range(total_steps + 1):
    y_d[k] = 0.5 + 0.5*np.power(-1, np.round(k/200))

# log function which will be run after each iteration
def log_function(ffdl):
    print('iteration: ', ffdl.iteration)


# define the controller
controller = FullFormDynamicLinearization(model=model,
                                          iteration_function=log_function,
                                          reference_output=y_d,
                                          max_steps=total_steps,
                                          labda=1,
                                          eta=1,
                                          mu=1,
                                          rho=0.45,
                                          ny=1,
                                          nu=2,
                                          )

# run the simulation
controller.run()

# plot the output
fig, ax = plt.subplots()
ax.plot(model.Y)
ax.plot(y_d)
ax.set(xlabel='time (k)', ylabel='output (y(k))',
       title='system output')
ax.grid()
plt.show()
