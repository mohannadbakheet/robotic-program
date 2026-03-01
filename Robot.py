
import pygame
import sys
import math
import random
from collections import deque
from enum import Enum

# =========================
# CONFIGURATION
# =========================

CELL_SIZE = 50
GRID_WIDTH = 12
GRID_HEIGHT = 12
WINDOW_WIDTH = CELL_SIZE * GRID_WIDTH
WINDOW_HEIGHT = CELL_SIZE * GRID_HEIGHT
FPS = 6

WHITE = (255, 255, 255)
BLACK = (30, 30, 30)
GRAY = (200, 200, 200)
BLUE = (0, 100, 255)
GREEN = (0, 200, 0)
RED = (200, 0, 0)
YELLOW = (255, 200, 0)

# =========================
# ENUMS
# =========================

class CellType(Enum):
    EMPTY = 0
    OBSTACLE = 1
    GOAL = 2

class RobotState(Enum):
    IDLE = 0
    PLANNING = 1
    MOVING = 2
    REPLANNING = 3
    FINISHED = 4
    REPLAY = 5

# =========================
# ENVIRONMENT
# =========================

class Environment:
    def __init__(self, width, height):
        self.width = width
        self.height = height
        self.grid = [[CellType.EMPTY for _ in range(width)]
                     for _ in range(height)]

        self.dynamic_obstacles = []

    def is_valid(self, x, y):
        return 0 <= x < self.width and 0 <= y < self.height

    def is_obstacle(self, x, y):
        return self.grid[y][x] == CellType.OBSTACLE

    def is_goal(self, x, y):
        return self.grid[y][x] == CellType.GOAL

    def add_random_obstacles(self, count=15):
        for _ in range(count):
            x = random.randint(0, self.width-1)
            y = random.randint(0, self.height-1)
            self.grid[y][x] = CellType.OBSTACLE
            self.dynamic_obstacles.append((x, y))

    def move_dynamic_obstacles(self):
        new_positions = []
        for (x, y) in self.dynamic_obstacles:
            dx, dy = random.choice([(0,1),(0,-1),(1,0),(-1,0)])
            nx, ny = x+dx, y+dy
            if self.is_valid(nx, ny) and self.grid[ny][nx] == CellType.EMPTY:
                self.grid[y][x] = CellType.EMPTY
                self.grid[ny][nx] = CellType.OBSTACLE
                new_positions.append((nx, ny))
            else:
                new_positions.append((x, y))
        self.dynamic_obstacles = new_positions

    def draw(self, screen):
        for y in range(self.height):
            for x in range(self.width):
                rect = pygame.Rect(x*CELL_SIZE, y*CELL_SIZE,
                                   CELL_SIZE, CELL_SIZE)
                if self.grid[y][x] == CellType.OBSTACLE:
                    pygame.draw.rect(screen, BLACK, rect)
                elif self.grid[y][x] == CellType.GOAL:
                    pygame.draw.rect(screen, GREEN, rect)
                else:
                    pygame.draw.rect(screen, WHITE, rect)
                pygame.draw.rect(screen, GRAY, rect, 1)

# =========================
# ROBOT
# =========================

class Robot:
    def __init__(self, x, y):
        self.start = (x, y)
        self.x = x
        self.y = y
        self.state = RobotState.IDLE
        self.path = []
        self.history = []
        self.replay_index = 0
        self.steps_taken = 0

    def draw(self, screen):
        rect = pygame.Rect(self.x*CELL_SIZE, self.y*CELL_SIZE,
                           CELL_SIZE, CELL_SIZE)
        pygame.draw.rect(screen, BLUE, rect)

    # =========================
    # FSM UPDATE
    # =========================
    def update(self, env):

        if self.state == RobotState.IDLE:
            self.history = [(self.x, self.y)]
            self.state = RobotState.PLANNING

        elif self.state == RobotState.PLANNING:
            self.path = self.a_star(env)
            self.state = RobotState.MOVING

        elif self.state == RobotState.MOVING:
            if not self.path:
                self.state = RobotState.FINISHED
                return

            nx, ny = self.path.pop(0)

            if env.is_obstacle(nx, ny):
                self.state = RobotState.REPLANNING
                return

            self.x, self.y = nx, ny
            self.steps_taken += 1
            self.history.append((self.x, self.y))

        elif self.state == RobotState.REPLANNING:
            self.path = self.a_star(env)
            self.state = RobotState.MOVING

        elif self.state == RobotState.FINISHED:
            self.x, self.y = self.start
            self.replay_index = 0
            self.state = RobotState.REPLAY

        elif self.state == RobotState.REPLAY:
            if self.replay_index < len(self.history):
                self.x, self.y = self.history[self.replay_index]
                self.replay_index += 1

    # =========================
    # A* USING math
    # =========================
    def heuristic(self, a, b):
        return math.sqrt((a[0]-b[0])**2 + (a[1]-b[1])**2)

    def a_star(self, env):
        start = (self.x, self.y)
        goal = self.find_goal(env)
        open_list = [(0, start)]
        came_from = {}
        g_score = {start: 0}

        while open_list:
            open_list.sort()
            _, current = open_list.pop(0)

            if current == goal:
                return self.reconstruct(came_from, current)

            for neighbor in self.neighbors(current, env):
                temp_g = g_score[current] + 1
                if neighbor not in g_score or temp_g < g_score[neighbor]:
                    came_from[neighbor] = current
                    g_score[neighbor] = temp_g
                    f = temp_g + self.heuristic(neighbor, goal)
                    open_list.append((f, neighbor))
        return []

    # =========================
    # BFS USING collections
    # =========================
    def bfs(self, env):
        start = (self.x, self.y)
        goal = self.find_goal(env)
        queue = deque([start])
        came_from = {start: None}

        while queue:
            current = queue.popleft()
            if current == goal:
                return self.reconstruct(came_from, current)

            for neighbor in self.neighbors(current, env):
                if neighbor not in came_from:
                    queue.append(neighbor)
                    came_from[neighbor] = current
        return []

    def neighbors(self, pos, env):
        x, y = pos
        moves = [(0,1),(0,-1),(1,0),(-1,0)]
        result = []
        for dx, dy in moves:
            nx, ny = x+dx, y+dy
            if env.is_valid(nx, ny) and not env.is_obstacle(nx, ny):
                result.append((nx, ny))
        return result

    def reconstruct(self, came_from, current):
        path = []
        while current in came_from and came_from[current] is not None:
            path.append(current)
            current = came_from[current]
        path.reverse()
        return path

    def find_goal(self, env):
        for y in range(env.height):
            for x in range(env.width):
                if env.grid[y][x] == CellType.GOAL:
                    return (x, y)
        return None

# =========================
# MAIN
# =========================

def main():

    pygame.init()
    screen = pygame.display.set_mode((WINDOW_WIDTH, WINDOW_HEIGHT))
    pygame.display.set_caption("Advanced Robot Simulation")
    clock = pygame.time.Clock()

    env = Environment(GRID_WIDTH, GRID_HEIGHT)
    env.add_random_obstacles(20)
    env.grid[10][10] = CellType.GOAL

    robot = Robot(0, 0)

    step_counter = 0
    running = True
    while running:
        clock.tick(FPS)
        step_counter += 1

        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False

        # Move dynamic obstacles occasionally
        if step_counter % 10 == 0:
            env.move_dynamic_obstacles()

        robot.update(env)

        screen.fill(WHITE)
        env.draw(screen)
        robot.draw(screen)
        pygame.display.flip()

    pygame.quit()
    sys.exit()


if __name__ == "__main__":
    main()