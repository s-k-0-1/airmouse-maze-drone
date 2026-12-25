# How it works

## Finding its position without GPS

1. The **RPLIDAR A1** turns 5.5 times a second. Each turn is matched to the map drawn so far, which gives a new position.
2. The walls stand on a 1 m grid. The program lines its map up with that grid, so small errors do not add up over the flight.
3. Between two laser turns the **MTF-01** measures how fast the floor moves by, and how high the drone is.
4. ArduPilot's filter on the Lucid joins all of it with its own motion sensors, 400 times a second.

In the ten test missions the typical position error was about 2.5 cm, the largest 14 cm.

**Height** needs care: a person lying on the floor looks like the floor coming closer. The program knows that floor changes are gradual,
people are a sudden step, and nothing on the floor is wider than about a metre.

**If the position slips**, the walls no longer fit the grid. The program notices, tries nearby positions and repairs it.

## Choosing where to fly

- Every square of the 15 × 15 grid is unseen, seen or searched. The next target is the one that shows the most new floor for the shortest way.
- Routes keep as much room to walls as the corridor allows, and are smoothed so the drone never has to turn sharply.
- Speed falls gradually near walls and in turns. The drone looks where it flies.
- It flies home when every square is checked or the battery falls below 28 %, along the map it drew itself.

## Confirming a survivor

A single picture is never enough. A marker appears only when:

- the network saw a person there at least 10 times, and at least 5 times the middle of the body,
- in more than 55 % of the clear looks at that place,
- and all sightings lie within 25 cm of each other.

Later looks that see nothing can remove a marker again. The network searches each picture in four directions, because it misses people lying sideways otherwise.

## When something fails

| What fails | What the drone does |
|---|---|
| Laser gone for a moment | Holds still, then carries on |
| Laser gone for 3 seconds | Lands on clear floor close by |
| Height sensor | Moves to floor it knows to be empty and lands |
| Camera | Flies home |
| Battery low / nearly empty | Flies home / lands |
| Jetson or its program stops | The Lucid lands on optical flow alone after 2 seconds |
| Safety pilot changes the flight mode | The program lets go at once |

## The simulator

`flight/sim/` starts three programs: the real ArduPilot code built for a PC, a world that moves the drone and makes the sensor data, and the same
navigation program that runs on the Jetson. The laser data goes through the real RPLIDAR protocol, the rest through real MAVLink messages.

**Not real in it:** air, vibration, the weights marked "assumed", and person detection, which is a stand-in with 85 % success.
