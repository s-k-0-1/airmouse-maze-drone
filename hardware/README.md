# 3D model

<img src="../docs/images/drone.png" width="760">

A layout model: it shows where each part goes, drawn from the sizes in `flight/config/drone.yaml`. It is **not** a set of parts ready to print or cut.

| Measure | Value |
|---|---|
| Outside width with guards | 424 × 424 mm |
| Motor to motor, diagonal | 320 mm |
| Height, standing on its legs | 171 mm |
| Laser plane above the body centre | 70 mm |
| D455 | 120 mm forward, 24° down |
| MTF-01 | 50 mm back, 50 mm below the centre |

- `airmouse-drone.stl`: open it on GitHub to turn it with the mouse. Millimetres.
- `drone-model.js`: every part as code. Change `SIZE` at the top for a different frame.
- Viewer with a slider that takes the drone apart: in this folder run `python3 -m http.server 8000 --bind 127.0.0.1`, then open http://localhost:8000
