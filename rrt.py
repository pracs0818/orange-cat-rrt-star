import numpy as np
import pygame

class Node:

    def __init__(self, position, parent=None):

        self.position = np.array(position, dtype = float)
        self.parent = parent

class RRT:

    def __init__(self, environment):

        self.env = environment

        self.start = Node(self.env.cat_position)
        self.goal = self.env.mouse_position.copy()

        self.step_size = 0.5
        self.max_iterations = 2000

        self.nodes = [self.start]

        self.goal_radius = 0.5
        self.goal_node = None
        self.goal_reached = False

    def sample_random_configuration(self):

        x_rand = np.random.uniform(0, self.env.width)
        y_rand = np.random.uniform(0, self.env.height)

        return np.array([x_rand, y_rand])

    def find_nearest_node(self, q_rand):

        min_distance = float("inf")
        nearest_node = None

        for node in self.nodes:

            distance = np.linalg.norm(node.position - q_rand)

            if distance < min_distance:

                min_distance = distance
                nearest_node = node

        return nearest_node

    def steer(self, nearest_node, q_rand):

        q_near = nearest_node.position

        direction = q_rand - q_near

        distance = np.linalg.norm(direction)

        if distance <= self.step_size:
            return q_rand.copy()

        unit_direction = direction/distance

        q_new = q_near + self.step_size*unit_direction

        return q_new

    def expand_tree(self):

        q_rand = self.sample_random_configuration()

        nearest_node = self.find_nearest_node(q_rand)

        q_new = self.steer(nearest_node, q_rand)

        if np.linalg.norm(q_new - nearest_node.position) < 1e-9:
            return None

        if self.env.is_edge_collision_free(nearest_node.position, q_new):

            new_node = Node(q_new, nearest_node)

            self.nodes.append(new_node)

            return new_node

        return None

    def draw_tree(self, screen):

        for node in self.nodes:

            if node.parent is not None:

                start = self.env.world_to_screen(node.parent.position)

                end = self.env.world_to_screen(node.position)

                pygame.draw.line(screen, (56, 126, 156), start, end, 4)

    def check_goal(self, new_node):

        if new_node is None:
            return False

        distance = np.linalg.norm(new_node.position - self.goal)

        if distance <= self.goal_radius:

            if self.env.is_edge_collision_free(self.goal, new_node.position):

                self.goal_node = Node(self.goal, new_node)

                self.nodes.append(self.goal_node)

                self.goal_reached = True

                return True

        return False

    def extract_path(self):

        if not self.goal_reached:
            return []

        path = []

        current_node = self.goal_node

        while current_node is not None:

            path.append(current_node.position)

            current_node = current_node.parent

        path.reverse()

        return path

    def draw_path(self, screen, path):

        for i in range(len(path)-1):

            start = self.env.world_to_screen(path[i])

            end = self.env.world_to_screen(path[i+1])

            pygame.draw.line(screen, (255, 140, 0), start, end, 6)

    def calculate_path_length(self, path):

        total_length = 0.0

        for i in range(len(path)-1):

            distance = np.linalg.norm(path[i] - path[i+1])

            total_length += distance

        return total_length

if __name__ == "__main__":

    from environment import Environment

    env = Environment()
    rrt = RRT(env)

    for i in range(100):
        rrt.expand_tree()

    print("Total nodes:", len(rrt.nodes))
    print("Last node:", rrt.nodes[-1].position)
    print("Parent:", rrt.nodes[-1].parent.position)