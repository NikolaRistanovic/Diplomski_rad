import numpy as np
import matplotlib.pyplot as plt
import Siggen_driver
import time
import matplotlib

matplotlib.use("qt5agg")




print("Starting script........")
siggen = Siggen_driver.siggen()
siggen.reset()
print("Initiated equpment")

values = np.zeros(98)

for i in range(98):
    siggen.setDuty(i+1)
    print(siggen.read())
    time.sleep(0.5)

    time.sleep(0.5)



