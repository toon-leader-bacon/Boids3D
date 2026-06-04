# Boids 3D

A real-time 3D flocking simulation in Python, implementing Craig Reynolds' classic boid algorithm. One hundred agents navigate a toroidal 1km³ world, each steered by three rules: separation (avoid crowding neighbors), alignment (match neighbor headings), and cohesion (steer toward the local center of mass). The project follows an MVC architecture with an immutable model layer — each simulation step produces a new world snapshot rather than mutating state in place.

![Boids 3d Screenshot](./Boids.png)

## Setup

```bash
python3 -m venv venv
source venv/bin/activate
pip install -r requirements.txt
```

## Run

```bash
PYTHONPATH=src python src/main.py
```

## Tests

```bash
PYTHONPATH=src pytest tests/ -v
```
