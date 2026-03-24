# CP_Collision-Engine

A **custom 2D physics & collision engine** written in C++ and rendered with OpenGL.  
Supports rigid-body dynamics, gravity, AABB and circle collision detection, impulse-based resolution with friction, and spatial partitioning for performance.

![C++17](https://img.shields.io/badge/C%2B%2B-17-blue) ![OpenGL](https://img.shields.io/badge/OpenGL-2.1-green) ![GLFW](https://img.shields.io/badge/GLFW-3.3-orange) ![GLM](https://img.shields.io/badge/GLM-0.9.9-purple)

## Features

| Feature | Details |
|---|---|
| **Rigid Body Dynamics** | Position, velocity, angular velocity, mass, inertia |
| **Gravity** | Configurable global gravity applied each time step |
| **Collision Detection** | Circle vs Circle, AABB vs AABB, Circle vs AABB |
| **Impulse-Based Resolution** | Restitution (bounce) + Coulomb friction model |
| **Positional Correction** | Baumgarte stabilisation prevents object sinking |
| **Stacking** | Iterative solver (10 iterations/step) for stable stacks |
| **Spatial Grid** | Uniform grid partitioning reduces broad-phase to ~O(n) |

## Controls

| Key / Mouse | Action |
|---|---|
| **Left Click** | Spawn a circle |
| **Right Click** | Spawn a box |
| **Space** | Rain 20 random objects |
| **R** | Reset scene |
| **G** | Toggle spatial-grid visualisation |
| **B** | Toggle AABB wireframes |
| **Esc** | Quit |

## Build & Run

```bash
mkdir build && cd build
cmake ..
make -j$(nproc)
./physics_engine
```

## Architecture

```
src/
├── main.cpp              Entry point, window, input
├── rigidbody.h           RigidBody struct (circle / box)
├── collision.h/cpp       Narrow-phase detection + impulse resolution
├── physics_world.h/cpp   World step, broad phase, solver loop
├── spatial_grid.h/cpp    Uniform spatial grid for broad phase
└── renderer.h/cpp        OpenGL 2.1 immediate-mode drawing
```
