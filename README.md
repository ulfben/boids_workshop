# Flocking and Steering Workshop

This is the C++ and [raylib](https://www.raylib.com/) demo for my two-day workshop in [Practical Game AI](https://www.uu.se/en/study/course?query=5SD822) at Uppsala University. We explore how simple steering rules combine to produce flocking, how agents interact with their environment, and how to keep the simulation efficient as the flock grows.

## Day 1: introducing steering behaviours and flocking

We build up the three classic flocking behaviours: separation, alignment and cohesion. After the introduction to flocking, students implement individual steering behaviours such as wander, evade, pursuit and arrive.

![Screenshot of the flocking demo during day 1](screenshot.jpg)

## Day 2: environment interactions and performance

On the second day we introduce obstacle avoidance and look at the cost of finding nearby agents. The demo uses a quadtree to find candidate neighbours, then checks which of them are within each boid's vision range. The sliders let students adjust steering weights and vision range while the simulation runs and observe how the flock responds.

![Quadtree adapting to the moving flock, with green partition boundaries and blue obstacles](quad_tree_demo.gif)

## Step by step

The demo grows in tagged steps. Check out a tag to see the flock at that stage.

| Tag | Step |
| --- | --- |
| [flocking-1-no-behaviors](https://github.com/ulfben/boids_workshop/tree/flocking-1-no-behaviors) | Boids moving with no steering behaviours. This is where the workshop starts. |
| [flocking-2-separation](https://github.com/ulfben/boids_workshop/tree/flocking-2-separation) | Separation: boids keep their distance from their neighbours. |
| [flocking-3-separation-alignment](https://github.com/ulfben/boids_workshop/tree/flocking-3-separation-alignment) | Alignment: boids match their neighbours’ heading. |
| [flocking-4-separation-alignment-cohesion](https://github.com/ulfben/boids_workshop/tree/flocking-4-separation-alignment-cohesion) | Cohesion: boids steer towards their neighbours, completing classic flocking. |
| [flocking-5-obstacle-avoidance](https://github.com/ulfben/boids_workshop/tree/flocking-5-obstacle-avoidance) | Wander and obstacle avoidance on top of flocking. |
| [flocking-6-spatial-partitioning](https://github.com/ulfben/boids_workshop/tree/flocking-6-spatial-partitioning) | Spatial partitioning, so each boid only checks the boids near it. |

## License
Released under the [MIT License](LICENSE.txt).
