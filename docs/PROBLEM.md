# Problem statement: NIDAR AirMouse

Source: [NIDAR 2026-27 rulebook, version 2.2](https://www.nidar.org.in/NIDAR-26-27-Rulebook-Ver_2_2.pdf). If this page and the rulebook disagree, the rulebook wins.

## The problem

A building has partly collapsed. Survivors may be trapped inside, visibility is poor, more may fall, and GPS does not work indoors.

**Build one drone that enters a maze alone, maps it, finds up to six people, marks each on the map, and flies out through the same opening.**

## The arena

| Item | Rule |
|---|---|
| Size | Up to 15 × 15 m, on a 1 m grid |
| Corridors | At least 1 m wide, 8 ft high |
| Rooms | 2 × 2 m |
| Entry and exit | One shared opening |
| Launch pad | 2 × 2 ft, just outside the opening |
| Survivors | Up to six, real people or dummies |
| Time | 30 minutes at most; bonus under 15 |

## What the drone must do

1. Take off, search, and return with no pilot input. The operator may only start, abort or recall.
2. Use no GPS.
3. Show on the ground station, live: mission status, camera feed, drone position, 2D map, survivor tags, progress.
4. Carry full propeller guards.
5. Have emergency stop, mission abort, radio-loss recovery and low-battery return.

## How the flight is scored (600 marks)

| Item | Marks |
|---|---|
| Survivor tagged in the correct 1 m square | 40 each, 240 at most |
| Map squares correct (all four sides) | 220 across 225 squares |
| Ground station display | 50 |
| Leaves by the exit on its own | 50 |
| Finished within half the time | 25 |
| No crash or unsafe contact | 15 |

Penalties: crash −50, manual input −50, leaving the arena −20, landing off the pad −10. Design and business reviews add 400 more marks and are not simulated here.

## What the simulation proves

See the results and their limits in the [main README](../README.md#6--results), and [how it works](HOW_IT_WORKS.md).
Survivors in the simulator lie well inside a square. One lying across a grid line would be harder to score.
