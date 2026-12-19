# Flocking and Steering workshop

The workshop [slides are available here](https://docs.google.com/presentation/d/16s7chbrsmee56zuxw2G3M9JCvBaf5dSs_MCls67Ql80/edit?usp=sharing).

This repo is demonstration application for my C++ workshop on flocking and other steering behaviours

## Day 1: introducing steering behaviors and flocking
![Screenshot of the flocking demo during day 1](https://github.com/ulfben/boids_workshop/blob/master/screenshot.jpg?raw=true)
After an introduction to flocking the students are tasked with implementing individual steering behaviors like wander, evade, pursuit and arrive. 

## Day 2: environment interactions and performance
![Screenshot of the flocking demo during day 2](https://github.com/ulfben/boids_workshop/blob/master/screenshot_3.jpg?raw=true)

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

The [`simd-quadtree`](https://github.com/ulfben/boids_workshop/tree/simd-quadtree) branch is an experiment that uses SIMD for the quadtree’s intersection tests.

## License
Released under a permissive licence. See [LICENSE.txt](LICENSE.txt).
