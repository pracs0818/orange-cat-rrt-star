
import numpy as np
import pygame

class Node:

    def __init__(self, position, parent=None, cost = 0.0):

        self.position = np.array(position, dtype = float)
        self.parent = parent
        self.cost = cost

class RRTStar:

    def __init__(self, environment):

        self.env = environment

        self.start = Node(self.env.cat_position)
        self.goal = self.env.mouse_position.copy()

        self.step_size = 0.5
        self.max_iterations = 2000

        self.neighbour_radius = 1.0

        self.nodes = [self.start]

        self.goal_radius = 0.5
        self.goal_node = None
        self.goal_reached = False

        self.goal_candidates = []
        self.bestgoal_node = float("inf")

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

            near_nodes = self.find_near_nodes(q_new)

            best_parent, best_cost = self.choose_parent(q_new, nearest_node, near_nodes)

            new_node = Node(q_new, best_parent, best_cost)

            self.nodes.append(new_node)

            self.rewire(new_node, near_nodes)

            return new_node

        return None

    def find_near_nodes(self, q_new):

        near_nodes = []

        for node in self.nodes:

            distance = np.linalg.norm(q_new - node.position)

            if distance <= self.neighbour_radius:

                near_nodes.append(node)

        return near_nodes

    def choose_parent( self, q_new, nearest_node, near_nodes):

        best_parent = nearest_node

        best_cost = nearest_node.cost + np.linalg.norm(q_new - nearest_node.position)

        for node in near_nodes:

            candidate_cost = node.cost + np.linalg.norm(node.position - q_new)

            if candidate_cost < best_cost:

                if self.env.is_edge_collision_free(node.position, q_new):

                    best_parent = node

                    best_cost = candidate_cost

        return best_parent, best_cost

    def rewire(self, new_node, near_nodes):

        for node in near_nodes:

            if node is self.start:
                continue

            candidate_cost = new_node.cost + np.linalg.norm(node.position - new_node.position)

            if candidate_cost < node.cost:

                if self.env.is_edge_collision_free(node.position, new_node.position):

                    node.parent = new_node

                    node.cost = candidate_cost

                    self.propogate_cost(node)

    def propogate_cost(self, parent_node):

        for node in self.nodes:

            if parent_node is node.parent:

                node.cost = parent_node.cost + np.linalg.norm(parent_node.position - node.position)

                self.propogate_cost(node)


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

            if self.env.is_edge_collision_free(new_node.position, self.goal):

                self.goal_candidates.append(new_node)

                return True

        return False

    def update_best_goal(self):

        if not self.goal_candidates:
            return False

        best_parent = None

        best_cost = float("inf")

        for node in self.goal_candidates:

            candidate_cost = node.cost + np.linalg.norm(node.position - self.goal)

            if candidate_cost < best_cost:

                best_parent = node

                best_cost = candidate_cost

        if best_cost < self.bestgoal_node:

            self.goal_node = Node(self.goal, best_parent, best_cost)

            self.bestgoal_node = best_cost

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

    def validate_tree(self):

        for node in self.nodes:

            if node is self.start:
                continue

            expected_cost = node.parent.cost + np.linalg.norm(node.parent.position - node.position)

            if not np.isclose(node.cost, expected_cost):

                return False

        return True

if __name__ == "__main__":

    from environment import Environment

    env = Environment()
    rrt = RRT(env)

    for i in range(100):
        rrt.expand_tree()

    print("Total nodes:", len(rrt.nodes))
    print("Last node:", rrt.nodes[-1].position)
    print("Parent:", rrt.nodes[-1].parent.position)