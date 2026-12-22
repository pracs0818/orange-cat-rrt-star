# Orange Cat RRT* 🐈

A 2D motion planning simulation featuring an orange cat
navigating around obstacles to reach a mouse.

This project implements Rapidly-exploring Random Trees
(RRT) and RRT* from scratch using Python and Pygame.

## Features

- Interactive 2D environment
- Random configuration sampling
- Nearest-neighbour search and steering
- Obstacle and edge collision checking
- RRT* optimal parent selection
- Tree rewiring and recursive cost propagation
- Path extraction and visualization
- Tree cost consistency validation
- RRT vs RRT* performance benchmarking

## Installation

Clone the repository and create a virtual environment:

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
```

## Run the simulation

```bash
python main.py
```

## Run the benchmark

```bash
python benchmark.py
```

## Project structure

| File | Description |
|---|---|
| main.py | Simulation entry point |
| environment.py | Environment and collision checking |
| rrt.py | RRT implementation |
| rrt_star.py | RRT* implementation |
| benchmark.py | Algorithm performance comparison |
| test_rrt_star.py | RRT* validation |

## Example benchmark

Results from an example run using seed 42:

| Metric | RRT | RRT* |
|---|---:|---:|
| First solution iteration | 121 | 121 |
| First solution time | 14.3 ms | 33.9 ms |
| Initial path length | 8.898 m | 7.507 m |
| Final path length | 8.898 m | 7.335 m |
| Total iterations | 121 | 2000 |

RRT* produced a final path approximately 17.6% shorter
than RRT in this example.

RRT terminates at the first solution, while RRT* continues
optimizing. These results therefore use different iteration
budgets and represent a single illustrative trial.

## Technologies

Python, NumPy, Pygame, Matplotlib

## Author

Prachi Sahu
