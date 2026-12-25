# First browser simulator

> The first version of this project, in JavaScript with its own simple flight controller. The real work is in [`flight/`](../flight/), which runs real ArduPilot. Kept for reference, and because it makes the mazes.

A simulated drone enters the NIDAR AirMouse maze without GPS, maps it, tags survivors and flies out. The mission and scoring are in [docs/PROBLEM.md](../docs/PROBLEM.md).

```
npm install       once
npm start          open http://localhost:5173
npm test           checks, about 15 seconds
npm run batch 300 20 my-run     20 mazes from number 300, saved to results/my-run.json
```

Maze 0 is the rulebook's reference drawing. Every other number is a random maze that follows the rulebook.

| File | What it does | On the real drone |
|---|---|---|
| `core/hardware.js` | Weights, sensor noise, dimensions. **Edit this first.** | – |
| `core/vehicle.js` | Physics, and the flight controller loop | Lucid H7 |
| `core/ekf.js` | Position from motion sensor, camera and laser | Jetson |
| `core/slam.js` | Laser map, lined up with the 1 m grid | Jetson |
| `core/planner.js` | Safe routes and speed | Jetson |
| `core/brain.js` | Where to search, survivor tags, safety returns | Jetson |
| `core/arena.js`, `core/world.js` | The maze, and what sensors would see | – |
| `core/score.js` | Referee: rulebook marks | – |

The software in `ekf`, `slam`, `planner` and `brain` never reads the true maze or true position. A test checks this.
