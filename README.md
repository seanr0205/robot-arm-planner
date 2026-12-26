# Robot arm planner

Drag obstacles around in the browser and compare three ways of moving a two-joint arm to a target without hitting anything. Plain JavaScript, no dependencies and no build step. [Try it live](https://seanr0205.github.io/robot-arm-planner/).

![The arm on the left, its map of joint angles on the right](docs/screenshot.png)

The right-hand view is the interesting one. Each point is a pose: shoulder angle across, elbow angle up. Obstacles turn into odd dark shapes there, and moving the arm becomes finding a route for a single point around them.

## Results

The same 500 random scenes for every planner, each with 4 obstacles. At least one planner solved 392 of them, and "Solved" is a share of those.

| Planner | Solved | Median time | Path length vs A* |
|---|---|---|---|
| A*, 3 degree grid | 100.0% | 0.2 ms | 1.00x |
| RRT*, 500 samples | 99.2% | 14 ms | 1.04x |
| RRT*, 2500 samples | 100.0% | 252 ms | 1.00x |
| Gradient IK | 64.0% | 0.1 ms | 1.08x |

- **A\* wins here because there are only two joints.** Its grid has 14,400 cells. With six joints the same 3-degree grid would have about 3 trillion, which is where sampling planners like RRT* earn their keep.
- **Gradient IK is fast and short-sighted.** It pulls the tip straight at the target and fails about a third of the time, usually by running into something on the way.
- The other 108 scenes were not solved by any planner. Most likely the start and the target are cut off from each other, but none of these planners proves that.

Times are from Node 22 on one core of a cloud machine.

## Details worth a look

- **Collision checks between poses, not just at them** (`moveIsFree` in `src/arm.js`). If the arm has a 5 cm gap and no point on it can move more than 5 cm, the whole move is safe. Otherwise split the move in half and check again.
- **Angles wrap around**, so a route can leave one side of the map and come back on the other.
- **Both elbow positions count as goals.** A* and RRT* take whichever is cheaper to reach.

## Run it

```
npm start        # then open http://localhost:8000
npm test
npm run bench
```

## Limits

The arm is flat, has two joints and ignores its own weight and speed. It may fold through itself, since only obstacles are checked.

Built with Claude as a coding assistant.
