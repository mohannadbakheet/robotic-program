# مهند سعيد بخيت 
# 220220072

#  Virtual Autonomous Robot Simulation

**Course:** Robotics Programming  
**Language:** Python  
**Project Type:** Individual  
**Libraries Used:** `math`, `random`, `collections`, `pygame`


#  Project Overview

This project implements a virtual autonomous robot operating in a simulated 2D grid environment using Python.

The robot:

- Navigates toward a goal
- Avoids static and dynamic obstacles
- Uses algorithmic path planning
- Adapts when the environment changes
- Records and replays its movement

The project focuses entirely on programming logic and algorithmic thinking, with no physical hardware involved.



#  Learning Objectives Achieved

This project demonstrates:

- Structured object-oriented Python programming
- Algorithm design and decision-making
- Implementation of path planning algorithms
- Finite State Machine (FSM) behavior modeling
- Simulation over time using a GUI
- Documentation and clean code organization



#  System Architecture

## 1 Environment

- Grid-based 2D map
- Configurable width and height
- Supports:
  - Empty cells
  - Obstacles
  - Goal location
- Dynamic obstacles move randomly over time



## 2 Robot Model

The robot includes:

- Position `(x, y)`
- Internal state (FSM)
- Path memory
- Movement history (for replay)
- Step counter (performance metric)



## 3 Movement System

The robot moves using:

- Grid-based cardinal movement (up, down, left, right)
- Collision detection
- Boundary validation
- Automatic replanning if blocked



## 4 Decision-Making Logic

The robot uses a Finite State Machine (FSM).

### Robot States

| State | Description |
|--------|------------|
| IDLE | Initialization state |
| PLANNING | Computes path using A* |
| MOVING | Executes path step-by-step |
| REPLANNING | Recalculates path if blocked |
| FINISHED | Goal reached |
| REPLAY | Replays recorded movement |



#  Algorithms Implemented

##  A* Path Planning

Used as the primary path planning algorithm.

### Heuristic:

```python
math.sqrt((x1-x2)**2 + (y1-y2)**2)


## Why A*?
 - Efficient
 -   Optimal path (with admissible heuristic)
 -  Faster than BFS in large grids

## BFS (Breadth-First Search)
    Implemented using:

```Python

 collections.deque
 Used for algorithm comparison and validation.

## Dynamic Obstacles

- Move randomly
- Use random.choice
- Force the robot to replan
- Simulate real-world unpredictability

####This demonstrates adaptive autonomous behavior.

##### Simulation Replay System
The robot:

-Stores every visited position
-Saves full trajectory
-Resets to start after reaching goal
-Replays entire movement automatically

####Why Replay?
-Debugging
-Performance analysis
-Demonstration clarity
-Professional simulation feature

## Graphical User Interface (GUI)
-Implemented using pygame.

###Features:
- Grid visualization
- Color-coded cells
- Animated robot movement
- Real-time obstacle updates

Color Legend
Color	Meaning
White	Empty cell
Black	Obstacle
Green	Goal
Blue	Robot

# Performance Considerations
The system tracks:
 
- Steps taken
- Path length
- Replanning events
- Potential extension:
- Measure execution time of BFS vs A*

# Project Structure

 robot_project/
├─ main.py
├─ README.mk

 How to Run
1- Install Requirements
```Bash
pip install pygame

2-  Run Program
```Bash  
python main.py

The simulation window will open automatically.

### Example Scenario
    Grid initializes with random obstacles.
    Robot starts at position (0,0).
    Goal is placed at bottom-right.
    Robot computes A* path.
    Obstacles move dynamically.
    Robot replans if necessary.
    Robot reaches goal.
    Replay system shows entire movement again.

## Constraint Compliance
    No robotics libraries
    No AI frameworks
    All logic implemented manually
    Only allowed libraries used:

1- math
2- random
3- collections
4- pygame

## Extensions Implemented
Extension	Implemented
A. Path Planning	 A* + BFS
B. Obstacle Avoidance	 Dynamic obstacles
C. Finite State Machine	
F. GUI Visualization	
Bonus: Replay System	


## Author
Student Name: Mohannd Saed Bakheet
ID : 220220072
Course: Robotics Programming
