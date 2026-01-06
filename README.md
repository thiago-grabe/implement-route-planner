# A* Route Planner

A Google Maps-style route planning algorithm implementation using A* search to find the shortest path between two points on a map.

## Project Overview

This project implements the A* (A-Star) search algorithm for finding optimal paths in a road network. The implementation includes:

- **A* Search Algorithm**: An informed search algorithm that combines the benefits of Dijkstra's algorithm (guaranteed shortest path) with heuristic-guided search (efficient exploration)
- **Admissible Heuristic**: Uses Euclidean (straight-line) distance as the heuristic, which never overestimates the true path cost
- **Efficient Data Structures**: Uses sets for O(1) membership checks and dictionaries for O(1) lookups

## Features

- Find shortest paths between any two intersections on a map
- Visualize the road network and computed paths using Plotly
- Support for maps of varying sizes (10 and 40 node examples included)
- Complete implementation of all A* search components

## Installation

### Prerequisites

- Python 3.13+
- uv (recommended) or pip

### Install Dependencies

Using uv (recommended):
```bash
uv sync
```

Using pip:
```bash
pip install -r requirements.txt
```

### Dependencies

- `ipykernel` - Jupyter notebook support
- `nbformat` - Notebook format handling
- `networkx` - Graph data structures
- `plotly` - Interactive visualizations

## Usage

### Running the Notebook

```bash
jupyter notebook project_notebook.ipynb
```

### Basic Usage

```python
from helpers import load_map_40, show_map
from pathplanner import PathPlanner

# Load the map
map_40 = load_map_40()

# Find the shortest path from intersection 5 to intersection 34
planner = PathPlanner(map_40, start=5, goal=34)
print(planner.path)  # Output: [5, 16, 37, 12, 34]

# Visualize the result
show_map(map_40, start=5, goal=34, path=planner.path)
```

### Running Tests

```bash
python -c "from test import test; from pathplanner import PathPlanner; test(PathPlanner)"
```

Expected output:
```
All tests pass! Congratulations!
```

## Project Structure

```
implement-route-planner/
├── project_notebook.ipynb  # Main Jupyter notebook with implementation
├── pathplanner.py          # Standalone PathPlanner class
├── helpers.py              # Map loading and visualization utilities
├── test.py                 # Test cases
├── requirements.txt        # Python dependencies
├── pyproject.toml          # Project configuration
└── README.md               # This file
```

## Implementation Details

### A* Algorithm Components

| Function | Purpose | Data Structure |
|----------|---------|----------------|
| `create_closedSet()` | Stores explored nodes | `set()` - O(1) membership |
| `create_openSet()` | Stores frontier nodes | `set()` - O(1) membership |
| `create_cameFrom()` | Tracks best path to each node | `dict()` - O(1) lookup |
| `create_gScore()` | Actual cost from start | `dict()` - O(1) lookup |
| `create_fScore()` | Total estimated cost (g + h) | `dict()` - O(1) lookup |
| `heuristic_cost_estimate()` | Euclidean distance to goal | Admissible heuristic |
| `get_current_node()` | Node with lowest f-score | `min()` over openSet |
| `record_best_path_to()` | Updates path tracking | Updates 3 dictionaries |

### Why Euclidean Distance is Admissible

The heuristic `h(n) = Euclidean distance from n to goal` is **admissible** because:
- The straight-line distance is always ≤ the actual path distance
- You cannot travel faster than a direct line between two points
- This guarantees A* will always find the optimal path

### Data Structure Choices

- **Sets for openSet/closedSet**: O(1) membership checks for `if node in openSet`
- **Dictionaries for scores**: O(1) access to g(n) and f(n) values
- **Dictionary for cameFrom**: O(1) path reconstruction

## Test Cases

| Start | Goal | Expected Path | Description |
|-------|------|---------------|-------------|
| 5 | 34 | [5, 16, 37, 12, 34] | Standard pathfinding |
| 5 | 5 | [5] | Start equals goal |
| 8 | 24 | [8, 14, 16, 37, 12, 17, 10, 24] | Longer path |

## Algorithm Complexity

- **Time Complexity**: O(E log V) where E is edges and V is vertices
- **Space Complexity**: O(V) for storing node information

## Theory Questions Covered

The notebook includes answers to key theoretical questions:

1. **Explaining A* to a layman**: A* is like a GPS that considers both distance traveled and direction to the goal
2. **A* vs UCS vs Best-First**: A* combines UCS's optimality with Best-First's efficiency
3. **What is a heuristic**: An educated estimate to guide search
4. **Consistent heuristic**: Satisfies triangle inequality h(n) ≤ cost(n,n') + h(n')
5. **Admissible heuristic**: Never overestimates true cost h(n) ≤ h*(n)
6. **Admissible → Consistent**: Some (not all) admissible heuristics are consistent
7. **Consistent → Admissible**: All consistent heuristics are admissible
