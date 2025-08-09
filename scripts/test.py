import numpy as np

dt = np.dtype([('x', float), ('y', float)])
arr = np.array([(3, 4)], dtype=dt)
print(arr['x'])
