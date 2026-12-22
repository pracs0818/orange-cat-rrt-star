import numpy as np
from environment import Environment
from rrt_star import RRTStar

np.random.seed(42)

env = Environment()
rrt_star = RRTStar(env)

for i in range(500):

    rrt_star.expand_tree()

    if not rrt_star.validate_tree():

        print(f"Cost inconsistency at iteration {i+1}")
        break

else:

    print("All iterations passed!")

print("Total nodes:", len(rrt_star.nodes))
print("Cost consistency:", rrt_star.validate_tree())