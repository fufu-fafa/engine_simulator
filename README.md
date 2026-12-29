# V10 engine simulator

A real-time simulation of a 4.8-litre, 72-degree V10 built to the published specification of the Lexus LFA's
1LR-GUE, with its intake, exhaust, cooling, oil and drivetrain. Written in C++20. The 3D model, the physics and the
sound are all generated from one table of dimensions ([src/core/spec.h](src/core/spec.h)): there are no meshes,
textures or recordings in this repository.

## Build and run

Needs CMake 3.20, a C++20 compiler, SDL3 and OpenGL 4.1.

```
brew install cmake sdl3
cmake -S . -B build
cmake --build build -j
./build/v10sim
```

Press **E** to start the engine and hold **Space** for full throttle. **?** lists every key. `--no-audio` runs it silently.

Things worth trying:

- *Cross-section*, then drag *Speed* down to 1/200 and watch a cylinder fire.
- *Exhaust* with *Pressure waves* at 1/100: the blue and red bands are real rarefaction and compression waves.
- *Exhaust: Straight pipe*, in the left panel, cuts out the catalysts and both silencers while the engine runs. Mind the
  volume.
- *Sweep* runs a full-load dyno pull and draws it against the published figures, with the metal at its steady
  temperature for every speed.
- *Road*: hold the brake, open the throttle, release the brake for a launch. The *Clutch* slider follows the gearbox; drag
  it to press the pedal yourself. With *Automatic shifting* off the clutch is yours alone, and the engine can stall.
- *Build*: change the bore or the bank angle and generate a different engine.
- *Cool to ambient*, then start it cold.

## What is simulated

| System | Model |
| --- | --- |
| Gas flow | One-dimensional compressible flow (Euler equations, MUSCL-Hancock with HLLC fluxes) in 54 pipes and chambers (772 cells), 48,000 steps a second, with friction, heat transfer, sound lost to the pipe walls, choked valves and radiating pipe ends |
| Cylinders | First-law energy balance with temperature-dependent gas properties and dissociation, turbulent flame front, knock (Livengood-Wu), Woschni heat loss, blow-by, cycle-to-cycle variation |
| Mechanics | Exact crank-slider motion, eight-mass torsional crankshaft, valves on springs that can float, friction from oil viscosity, engine rocking on its mounts |
| Fuel and control | Port injection with wall film, lambda and combustion-phasing feedback, knock control, dual variable cam timing, idle control, limiter, intake and muffler flaps |
| Heat | Coolant circuit with pump, wax thermostat, pressure cap and boiling; two radiators resolved on a grid; oil circuit; wall temperature along every exhaust pipe |
| Car | Clutch, gearbox, tyre slip, drag, load transfer, launch and traction control |
| Sound | Each opening radiates as a monopole driven by the simulated flow, plus surge-tank panels, block and valve noise, heard from the camera's position |

## How close is it?

`ctest --test-dir build` checks the solver against exact solutions and the engine against published figures.

| | Published | Simulated |
| --- | --- | --- |
| Peak torque | 480 N m at 6,800 rpm | 478 N m near 6,500 rpm (475 at 6,800) |
| Power at 8,700 rpm | 412 kW | 408 kW |
| At least 90 % of peak torque | 3,700 to 9,000 rpm | 3,700 to 9,000 rpm |
| Idle to 9,000 rpm | 0.6 s | 0.55 s |
| 0 to 100 km/h | 3.7 s | 3.8 s |
| Top speed | 325 km/h | 324 km/h |

These are not all independent predictions. Many dimensions were never published, so `spec.h` tags each value:
**[P]** published, **[D]** derived, **[E]** estimated, **[F]** fitted. Runner lengths, port sizes, cam durations,
heat loss, flywheel inertia and raised-wing drag were fitted to the torque curve, rev time and top speed above.
The launch control was developed with the published 0 to 100 km/h time in view, so that is not independent either.

The table is for metal at working temperature. In the first seconds of a run the pistons are cooler and the engine
reads about 3 % higher.

### Straight-piped

With the straight pipes each bank breathes through one open 66 mm pipe. Nothing was fitted to a real car here; this is
what the gas dynamics make of it, at steady full load:

| | Stock | Straight pipes |
| --- | --- | --- |
| Torque at 6,000 rpm | 462 N m | 496 N m |
| Power at 9,000 rpm | 410 kW | 423 kW |
| Loudest behind the tailpipes, 2 m away | 100 dB | 132 dB |

Around 3,000 and 4,750 rpm there is next to nothing to gain. The engine management keeps its stock cam timing and
the car its weight.

### The sound

What makes a V10 sound like one is its firing note, five per turn of the crank, with that note's harmonics and little in
between. This is how much of the engine's tone they carry at full load, against twelve pulls in a road recording of a
real LFA:

| | Real car | Behind the tailpipes | Beside the engine |
| --- | --- | --- | --- |
| 3,000 to 4,500 rpm | 91 % | 89 % | 88 % |
| 4,500 to 6,000 rpm | 81 % | 93 % | 88 % |
| 6,000 to 7,500 rpm | 92 % | 96 % | 78 % |
| 7,500 to 9,000 rpm | 95 % | 99 % | 95 % |

The sizes of the silencers and air cleaners, the strength of the block's noise and the differences between cylinders were
fitted to that recording, so this is a match and not a prediction. Where its microphone was, and whether the car's
exhaust was standard, is not known.

A leveler squeezes the engine's range, some 25 dB from idle to full load and far more with straight pipes, into what
speakers can play. *Volume leveler* under *Sound* switches it off.

Coasting down in gear, straight pipes swell and fade as the revs fall: the pulses pass through the resonances of the open
pipe, which lie higher the hotter its gas is.

Known simplifications: gas flow is one-dimensional, so there is no swirl or tumble field; each cylinder has two gas
zones, not a resolved flame; metal temperatures are lumped except along the exhaust; the castings are
original shapes drawn around the published layout, not measurements of the real parts. The firing order
(1-2-3-4-7-8-9-10-5-6) comes from a secondary source, not from the maker; it does fit a common-pin
72-degree crank exactly.

## Layout

```
src/core     physics, no graphics dependency
src/geom     procedural geometry: signed-distance castings, sweeps, pipe routing
src/render   OpenGL 4.1 renderer
src/app      window, panels, simulation thread, audio
tools        dyno, cam and throttle calibration, parameter fitting, WAV and screenshot rendering
tests        solver, engine, geometry, sound and robustness checks
```

On an M1 MacBook Air the full solver takes about 70 % of one core at 60 frames a second. If the processor becomes too
busy or too hot to keep up, the solver drops to 32,000 steps a second in mid-run, carrying the whole state over
(*Solver* in the left panel). Torque stays within about 1 %.

## Sources

Specification: [Lexus press kit, 2009](https://prensa.lexusauto.es/wp-content/uploads/2009/10/Dossier%20Lexus_LFA%20ingles.pdf),
[PistonHeads specification table](https://www.pistonheads.com/news/general-pistonheads/lexus-lfa-technical-specifications/22220),
[Wikipedia](https://en.wikipedia.org/wiki/Lexus_LFA). Firing order: [video demonstration](https://youtube.com/watch?v=o5eyOmf_NjU). Sound:
[road recording by Fastrmedia](https://www.youtube.com/watch?v=L7J_1MdjLqE), measured only; none of it is included here.

Third-party code, each under its own licence in `third_party/`: Dear ImGui, meshoptimizer, stb_image_write.
Not affiliated with Toyota, Lexus or Yamaha.
