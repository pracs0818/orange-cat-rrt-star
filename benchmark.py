import numpy as np
import time

from rrt_star import RRTStar
from environment import Environment
from rrt import RRT

def benchmark_rrt(seed, max_iterations=2000):

    np.random.seed(seed)

    env = Environment()
    rrt = RRT(env)

    success = False

    first_solution_iteration = None
    first_solution_time = None
    first_path_length = None
    final_path_length = None

    iterations = 0

    start_time = time.perf_counter()

    for i in range(max_iterations):

        # Expand the tree
        new_node = rrt.expand_tree()

        iterations += 1

        # Check whether the goal has been reached
        if rrt.check_goal(new_node):

            success = True

            first_solution_iteration = iterations

            first_solution_time = time.perf_counter() - start_time

            path = rrt.extract_path()

            first_path_length = rrt.calculate_path_length(path)

            final_path_length = first_path_length

            break

    total_runtime = time.perf_counter() - start_time

    

    return {
        "algorithm": "RRT",
        "seed": seed,
        "success": success,
        "first_solution_iteration": first_solution_iteration,
        "first_solution_time": first_solution_time,
        "first_path_length": first_path_length,
        "final_path_length": final_path_length,
        "total_runtime": total_runtime,
        "total_nodes": len(rrt.nodes),
        "iterations": iterations
    }

def benchmark_rrt_star(seed, max_iterations=2000):

    np.random.seed(seed)

    env = Environment()
    rrt = RRTStar(env)

    success = False

    first_solution_iteration = None
    first_solution_time = None
    first_path_length = None
    final_path_length = None

    cost_history = []

    iterations = 0

    start_time = time.perf_counter()

    for i in range(max_iterations):

        new_node = rrt.expand_tree()  # 1

        iterations += 1

        # Register goal candidate
        rrt.check_goal(new_node)  # 2

        # Check for an improved solution
        if rrt.update_best_goal():  # 3

            solution_time = time.perf_counter() - start_time

            path = rrt.extract_path()  # 4

            path_length = rrt.calculate_path_length(path)  # 5

            # Record first solution only once
            if not first_solution_iteration:  # 6

                success = True

                first_solution_iteration = iterations  # 7

                first_solution_time = solution_time

                first_path_length = path_length  # 8

            # Update final solution metrics
            final_path_length = path_length  # 9

            cost_history.append(path_length)  # 10

    total_runtime = time.perf_counter() - start_time

    return {
        "algorithm": "RRT*",
        "seed": seed,
        "success": success,
        "first_solution_iteration": first_solution_iteration,
        "first_solution_time": first_solution_time,
        "first_path_length": first_path_length,
        "final_path_length": final_path_length,
        "total_runtime": total_runtime,
        "total_nodes": len(rrt.nodes),
        "iterations": iterations,
        "cost_history": cost_history
    }

if __name__ == "__main__":

    result_rrt = benchmark_rrt(seed=42)
    result_rrt_star = benchmark_rrt_star(seed=42)

    for result in [result_rrt, result_rrt_star]:

        print("\n" + "=" * 40)

        for key, value in result.items():

            if key != "cost_history":
                print(f"{key}: {value}")