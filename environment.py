import pygame
import numpy as np

class Environment:

    def __init__(self):

        self.width = 8.0
        self.height = 6.0

        self.scale = 100

        self.screen_width = int(self.width*self.scale)
        self.screen_height = int(self.height*self.scale)

        self.cat_position = np.array([0.5, 3.5])
        self.mouse_position = np.array([7.5, 5.5])

        self.cat_radius = 0.2
        self.mouse_radius = 0.1

        self.cat_color = (255, 140, 0)
        self.mouse_color = (110, 110, 110)

        self.obstacles = [
        (1.5, 4.5, 3.0, 1.0),
        (3.0, 2.0, 2.0, 1.5),
        (6.0, 1.5, 1.0, 3.0),
        (1.0, 1.2, 1.2, 1.3)
        ]

        self.obstacle_colors = [
            (119, 149, 138),
            (173, 140, 104),
            (146, 114, 90),
            (167, 160, 189)
        ]

    def world_to_screen(self, position):

        x, y = position

        x_screen = self.scale * x
        y_screen = self.screen_height - self.scale * y

        return (int(x_screen), int(y_screen))

    def screen_to_world(self, position):

        x, y = position

        x_world = x / self.scale
        y_world = (self.screen_height - y) / self.scale

        return np.array([x_world, y_world])

    def draw_obstacles(self, screen):

        for obstacles, color in zip(self.obstacles, self.obstacle_colors):
            x,y,w,h = obstacles

            top_left = (x,y + h)

            x_screen, y_screen = self.world_to_screen(top_left)

            w_screen = self.scale * w
            h_screen = self.scale * h

            pygame.draw.rect( screen, color, (x_screen, y_screen, w_screen, h_screen))

    def draw_characters(self, screen):

        cat_centre = self.world_to_screen(self.cat_position)
        cat_radius_px = self.cat_radius*self.scale

        mouse_centre = self.world_to_screen(self.mouse_position)
        mouse_radius_px = self.mouse_radius*self.scale

        pygame.draw.circle(screen, self.cat_color, cat_centre, cat_radius_px)

        pygame.draw.circle(screen, self.mouse_color, mouse_centre, mouse_radius_px)

    def is_collision_free(self, position):

        q_x, q_y = position

        r = self.cat_radius

        if q_x <= r or q_x >= self.width - r or q_y <= r or q_y >= self.height - r:
            return False

        for obstacle in self.obstacles:

            x,y,w,h = obstacle

            closest_x = np.clip(q_x, x, x+w)
            closest_y = np.clip(q_y, y, y+h)

            distance = np.sqrt((closest_x - q_x)**2 + (closest_y - q_y)**2)

            if distance <= self.cat_radius:
                return False

        return True

    def is_edge_collision_free(self, start, end):

        start = np.array(start, dtype = float)
        end = np.array(end, dtype = float)

        resolution = 0.05

        distance = np.linalg.norm(end - start)

        N = max(1, int(np.ceil(distance/resolution)))

        for t in np.linspace(0,1,N+1):
            position = start + t*(end - start)

            if not self.is_collision_free(position):
                return False

        return True

    def draw_edge(self, screen, start, end):

        if self.is_edge_collision_free(start, end):
            color = (0, 180, 0)
        else:
            color = (220, 0, 0)

        start_screen = self.world_to_screen(start)
        end_screen = self.world_to_screen(end)

        pygame.draw.line(
            screen, color, start_screen, end_screen, 4
        )

if __name__ == "__main__":
   env = Environment()
   print(env.is_edge_collision_free([2.5, 2.5], [5.5, 2.5]))
   print(env.is_edge_collision_free([0.5, 3.5], [0.5, 5.5]))
   print(env.is_edge_collision_free([0.5, 3.5], [7.5, 5.5]))
   print(env.is_edge_collision_free([0.5, 3.5], [0.5, 3.5]))
   
