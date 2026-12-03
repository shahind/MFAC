import numpy as np
import matplotlib.pyplot as plt

# import the plant and controller from MFAC
from mfac.plants.siso import MMC1DOF
from mfac.controllers import CompactFormDynamicLinearization

# define the model and set the initial values
model = MMC1DOF(initial_state=np.matrix('0.0; 0.0'))

# desired output
total_steps = 1000

y_d = (5*np.pi/180)*np.ones(total_steps + 1)
# for k in range(total_steps + 1):
#     y_d[k] = 0.5 + 0.5*np.power(-1, np.round(k/200))

# log function which will be run after each iteration
def log_function(cfdl):
    print('iteration: ', cfdl.iteration)
    print('u: ', cfdl.model.u)


# define the controller
controller = CompactFormDynamicLinearization(model=model,
                                             iteration_function=log_function,
                                             reference_output=y_d,
                                             max_steps=total_steps,
                                             labda=1,
                                             eta=0.9,
                                             mu=1,
                                             rho=-0.9,
                                             f0=200,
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
# fig.savefig("test.png")
plt.show()
