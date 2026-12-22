import pygame

from environment import Environment

from rrt import RRT

from rrt_star import RRTStar

env = Environment()
rrt = RRTStar(env)

iterations = 0
path = []

pygame.init()

# Window dimensions
WIDTH = 800
HEIGHT = 600

# Create the window
screen = pygame.display.set_mode((WIDTH, HEIGHT))
pygame.display.set_caption("Operation catch the mouse")

#Frame rate controller
clock = pygame.time.Clock()

running = True

while running:

    # Handle events
    for event in pygame.event.get():
        if event.type == pygame.QUIT:
            running = False

    if iterations < rrt.max_iterations:

        new_node = rrt.expand_tree()

        iterations += 1

        # Register any new goal candidate
        rrt.check_goal(new_node)

        # Re-evaluate all goal candidates
        if rrt.update_best_goal():

            path = rrt.extract_path()

            path_length = rrt.calculate_path_length(path)

            print(f"Iteration: {iterations}")
            print(f"Improved path: {path_length:.3f} m")

    # background colour
    screen.fill((240, 230, 210))

    env.draw_obstacles(screen)

    rrt.draw_tree(screen)

    rrt.draw_path(screen, path)

    env.draw_characters(screen)


    # Update the display
    pygame.display.flip()

    # Limit to 60 fps
    clock.tick(60)

pygame.quit