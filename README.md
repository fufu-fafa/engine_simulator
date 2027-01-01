# V10 engine simulator

A real-time simulation of a 4.8-litre, 72-degree V10 built to the published specification of the Lexus LFA's
1LR-GUE, with its intake, exhaust, cooling, oil and drivetrain. A second program, `k24sim`, does the same for a Mazda
Miata with a Honda K24 in it, after a [track car that really was built](#the-miata), a third, `v4rsim`, for the desmodromic V4 of
the [Ducati Panigale V4 R](#the-panigale), a fourth, `s1000rrsim`, for the in-line four with ShiftCam of the
[BMW S 1000 RR](#the-s-1000-rr), and a fifth, `ca2006sim`, for a Formula One engine, the 2.4-litre
[Cosworth CA2006](#the-ca2006) that turned 20,000 rpm in the Williams FW28. Written in C++20. The 3D model, the physics
and the sound are all generated from one table of dimensions for each machine ([src/core/spec.h](src/core/spec.h)): there are
no meshes, textures or recordings in this repository.

## Build and run

Needs CMake 3.20, a C++20 compiler, SDL3 and OpenGL 4.1.

```
brew install cmake sdl3
cmake -S . -B build
cmake --build build -j
./build/v10sim      # the V10
./build/k24sim      # the Miata
./build/v4rsim      # the Panigale V4 R
./build/s1000rrsim  # the S 1000 RR
./build/ca2006sim   # the Cosworth CA2006
```

Press **E** to start the engine and hold **Space** for full throttle. **?** lists every key. `--no-audio` runs it silently.

Things worth trying:

- *Cross-section*, then drag *Speed* down to 1/200 and watch a cylinder fire.
- *Exhaust* with *Pressure waves* at 1/100: the blue and red bands are real rarefaction and compression waves.
- *Exhaust*, in the left panel, swaps the whole system while the engine runs. *Race* fits freer catalysts, or none, and
  straight-through silencers; *Straight* leaves nothing but open pipe. Mind the volume. *Headers and map to match* adds headers and
  an engine map made for whichever exhaust is fitted: run a *Sweep* with it and without. (The CA2006 has open pipes and nothing to swap.)
- *Sweep* runs a full-load dyno pull and draws it against the published figures, with the metal at its steady
  temperature for every speed.
- *Road*: hold the brake, open the throttle, release the brake for a launch. The *Clutch* slider follows the gearbox; drag
  it to press the pedal yourself. With *Automatic shifting* off the clutch is yours alone, and the engine can stall.
- *Build*: change the bore or the bank angle and generate a different engine.
- *Cool to ambient*, then start it cold.
- In `k24sim`, *X-ray* shows VTEC at work: above 6,000 rpm the rocker between each pair joins the other two, and the tall
  middle lobe takes over.
- In `v4rsim`, *X-ray* at 1/200 shows the two rockers of every valve: one pushes it open, the other, riding on a lobe of its
  own, pulls it shut. There are no valve springs. Raise the rev limiter to 18,000 and no valve floats.
- Its *Road*: hold the brake, open the throttle, let go. The electronics hold the front wheel down.
- In `s1000rrsim`, *ShiftCam* at 1/200: hold it at 8,800 rpm on the *Dyno*, full throttle, then raise the speed past 9,000. Two sleeves
  jump along the intake camshaft and put the sharp lobes over the valves; 500 rpm later the funnels lift off the throttles. *Build* moves
  either changeover.
- In `ca2006sim`, *X-ray* shows what stands in for valve springs: a small piston on every valve, in a cup full of gas. Raise the rev limiter to
  23,500 and open the throttle: only up there do the valves float.
- Its *Road*, throttle wide open: the seven gears go in without a gap in the drive. *Timing gears* shows how the camshafts are turned.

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

The numbers are the V10's. The Miata has 22 pipes and chambers (326 cells) and seven masses on its crank. Its one throttle
feeds a plenum, so its engine management goes by the pressure in there; its valves have two sets of lobes; and its header
joins four pipes into two and two into one.

The Panigale has 29 pipes and chambers (228 cells) and five masses. What is its own:

- **Desmodromic valves.** Each valve is held between two followers, one that opens and one that closes it, with a tenth of a
  millimetre to spare. What they push and pull goes back into the camshaft's torque and friction.
- **Twin Pulse firing.** The crank pins stand 70 degrees apart, so the cylinders fire at 0, 90, 290 and 380 degrees. The
  counterweights cancel the first order of the shaking forces altogether.
- **Movable intake horns** that lengthen the four trumpets by 55 mm until they are raised, leaving a gap for the air.
- **A motorcycle around it**: weight moves to the rear wheel with acceleration and with the wind, wheelie control, a
  quick-shifter, 500 rpm more in sixth gear, and ram air from the nose.

The S 1000 RR has 29 pipes and chambers (233 cells) and seven masses. It shares the Panigale's air path and motorcycle, and adds:

- **ShiftCam.** Every intake valve has two lobes side by side, a mild one for partial load and a sharp one from 9,000 rpm up. Each
  cylinder changes over while its valves are shut, as the sleeve on the camshaft can only move then.
- **Valve springs**, unlike the Ducati: with the limiter raised far enough its valves do float.
- **A silencer of two chambers under the gearbox and a small packed one at the end** of the pipe behind it.
- **An engine management that keeps it alive.** With hardly any flywheel, one or two lost charges stall it. A throttle snapped open therefore gets
  fuel only for the air that can still get in, every cylinder a spark that suits what it has drawn, and the slip controller has to leave it the air it idles on.

The CA2006 has 31 pipes and chambers (246 cells) and seven masses. What is its own:

- **Gas for valve springs.** It follows its isentrope, so it pushes the harder the further a valve is open. A valve is open for 2.6 thousandths of a
  second at 20,000 rpm: its motion is worked out to the second order in time, along the true shape of the lobe.
- **Injectors above the trumpets**, whose spray cools the air all the way down to the valves.
- **A light crank and no flywheel.** The free engine goes from idle to 19,000 rpm in 0.14 s. The limiter times the crank from firing to firing to
  see it coming.
- **A seamless gearbox**: the next gear is in before the last has let go, the clutch slips for a moment, and only the spark waits. Where braked
  wheels would drag the light engine down, an anti-stall throws the clutch open.

## How close is it?

`ctest --test-dir build -j3` checks the solver against exact solutions and the engines against published figures.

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

### Racing exhaust and straight pipes

The racing exhaust keeps catalysts, but metal ones with a third of the cells. The sub muffler is gone, and in place of the main
silencer each bank has a can of its own, a pipe full of holes with packing around it. With the straight pipes each bank breathes
through one open 66 mm pipe. Nobody publishes figures for either on this car, and nothing was fitted: the dimensions are
estimates, and this is what the gas dynamics make of them, at steady full load:

| | Stock | Race | Straight pipes |
| --- | --- | --- | --- |
| Torque at 6,000 rpm | 462 N m | 483 N m | 496 N m |
| Power at 9,000 rpm | 410 kW | 423 kW | 423 kW |
| Loudest behind the tailpipes, 2 m away | 100 dB | 118 dB | 132 dB |

At 9,000 rpm the racing exhaust gives all that open pipes do, and at 3,000 and 4,500 rpm it beats them by 16 and 13 N m. The engine
management keeps its stock cam timing and the car its weight.

### Headers and map to match

An engine is tuned to the exhaust it was sold with. *Headers and map to match* fits others, for each of the three exhausts its own:

- **headers** of other lengths and bores, within what can be laid out around the engine;
- **cam timing** every 500 rpm, on the two engines whose cams can be turned; on the motorcycles the speeds at which horns or funnels are raised
  and ShiftCam changes over;
- **fuel** after the air that then comes in at full load.

`tools/match` searched for them on this simulation, for the most torque at full load: seven tenths of it counts between the speeds of two
upshifts at the limiter, and a hole anywhere costs more than a gain elsewhere brings. This is what they add to the same engine with the same
exhaust, on average from low revs to the limiter, and where most:

| | Stock exhaust | Race | Straight pipes |
| --- | --- | --- | --- |
| LFA | +0.6 %; 4 % around 4,300 rpm | +2.8 %; 5 to 11 % from 2,400 to 3,500 rpm | +3.3 %; 4 to 8 % from 3,100 to 4,200 rpm |
| Miata | +1.0 %; 1.9 % at 8,000 rpm | +0.9 %; 2.0 % at 8,000 rpm | +1.0 %; 1.9 % at 8,000 rpm |
| Panigale | +0.6 %; 3.4 % at 15,900 rpm | +0.3 %; 1.2 % at 15,900 rpm | +0.2 %; 1.9 % at 12,700 rpm |
| S 1000 RR | +1.8 %; 11 % at 10,000 rpm | +1.1 %; 11 % at 10,000 rpm | +1.5 %; 9 % at 10,000 rpm |

Nowhere do they cost more than 2 %.

The LFA has the most to gain, as both its camshafts can be turned: with a free way out it pays to leave the valves open together for longer.
At 2,500 rpm the open pipes push back, and there the map does the opposite. The BMW's stock map raises its funnels at 9,500 rpm, where BMW does; here
that leaves a dip, and the matched ones wait until 10,900 or 12,400. The Miata had a race header and a map of its own to begin with. The Ducati, its
camshafts fixed and its spark held back by knock, has little left to find: with the racing exhaust 175 instead of 172 kW at 16,400 rpm, and no more
torque than before, against the 174 kW and 119 N m that Ducati quotes for its own.

Left alone on purpose: the mixture, since this model likes a lean one at full load better than a real engine's pistons would; the rev limits; and
everything about idling. Headers thinner by more than an eighth were ruled out, as a model in one dimension does not know what bends cost and flatters
thin pipes. With room for headers of any length and bore, the search found 2 to 3 % more at the very top.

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

### The Miata

A K24A2 out of a 2004 Acura TSX in a second-generation Mazda Miata (NB), after a track car that Honda-Tech wrote about. It uses
the parts of KMiata (now KPower), who sell this swap and publish a good deal about it. What is known:

- the engine is as Honda made it; KMiata intake manifold, cam gear and header; Hondata KPro
- **223 hp and 178 lb-ft at the wheels**, 2,060 lb with the interior out
- from KPower: 74 mm throttle, cam gear with 50 degrees of travel, three-inch intake pipe of at least 18 inches with its filter
  behind the left headlight, three-inch exhaust, limiter at 8,200 rpm for the track, a Miata gearbox, 3.9 or 4.1 final drive
- the header is a 4-2-1 of 1.88, 2.13 and 2.5-inch tube

The engine stands lengthwise, intake on the left, exhaust on the right. Behind it are the Miata's six-speed gearbox, a propeller
shaft, the differential, and the aluminium frame that ties gearbox and differential together.

| | Published | Simulated |
| --- | --- | --- |
| Power at the wheels | 223 hp | 217 hp (184 kW at the crank, near 7,700 rpm) |
| Torque at the wheels | 178 lb-ft | 170 lb-ft (261 N m at the crank) |
| Engine as Honda built it: torque at 4,500 rpm | 225 N m | 230 N m |
| Engine as Honda built it: power at 6,800 rpm | 149 kW (200 hp) | 148 kW |

The last two rows are the better test, since nothing was fitted to them. For the swapped engine the length and bore of the intake
runners, the plenum and the header's lengths were fitted, as nobody publishes them. It still falls 3 % short in power and 5 % in
torque, and was left there rather than given dimensions that no such part has. Both comparisons rest on the share of the crank's
power that reaches the rollers, 88 %, which is an estimate. A K24 with these camshafts is said to peak at about 7,000 rpm on the
dynamometer; this one holds on some 700 rpm longer.

Not known of this car, and assumed: its gearbox and final drive (the NB's six-speed and 3.909), its tyres (205/50-15), the
weight on its rear axle (48 %) and where VTEC changes over (4,500 rpm). With them, and with no published figure to hold it against:
0 to 100 km/h in 4.8 s, a quarter mile in 12.9 s, 260 km/h.

Neither of the other exhausts gains anything. A three-inch pipe with two silencers that are only packed tubes was never in the way.
KPower's own race system is just that, a resonator and a straight-through muffler, so *Race* goes one step further here: no
resonator, and one short can. Two metres behind the tailpipe that is up to 122 dB, against 119 as the car is and 127 straight-piped.

There was no recording of this car to compare its sound with. The tests only ask for what any four-cylinder with even
firing must do.

### The Panigale

The motorcycle is the V4 R of 2019, the 998 cc homologation special for the Superbike World Championship; there is no "V4 RR".
A good deal about it is published: bore, stroke, compression, rods, valve sizes, throttles,
the firing order in degrees, the rev limits, the gears. Valve timing, valve angles and the crank's journals are known for the
1,103 cc engine it is derived from.

| | Published | Simulated |
| --- | --- | --- |
| Power at 15,250 rpm | 162 kW (221 hp) | 163 kW |
| Peak torque | 112 N m at 11,500 rpm | 109 N m at 11,400 rpm |
| At the rear wheel, Cycle World's dynamometer | 152 kW at 15,820 rpm | 153 kW |
| Top speed, timed by MotoStatz | 198 mph (319 km/h) | 319 km/h, on the limiter in sixth |
| Quarter mile, likewise | 9.95 s at 159 mph (256 km/h) | 9.6 s at 258 km/h |
| 0 to 200 km/h, likewise | 7.1 s | 6.1 s |

The first two rows are not predictions: the ports, the trumpets' and pipes' lengths, the catalysts and the outlets were
fitted to them, for want of published dimensions, and so was the lift (0.3 mm) at which the published valve timing is
taken to hold. The share that reaches the rear wheel comes from the two dynamometer figures themselves. What was not fitted:

- **The racing exhaust** is laid out like the one Ducati sells, without catalysts and with two silencers under the seat. It gives 170 kW
  and 112 N m; Ducati quotes 174 kW and 119 N m for its own, which has its own headers and its own engine map. In the noise test
  at 5,500 rpm it makes 105 dB(A), where Ducati says less than 105.
- **The straight pipe** gives the same 170 kW, but only 108 N m.
- **Loudness.** In the noise test done at the gate of race tracks, half a metre from the outlet and at half the revs, it
  makes 107 dB(A). Owners of Panigale V4s report 103 to 107.
- **The speed at the end of the quarter mile**, which goes by power and drag. The time is better than a rider's, as the
  simulated one lets the clutch in perfectly.

Where it strays: the power curve is flat from 14,500 rpm to the limiter and has its highest point near 16,300, a thousand
later than Ducati's. The speed at which the horns are raised, 13,250 rpm, is where they stop being a loss in this simulation;
Ducati does not say. How the pipes, the gearbox and the castings really lie in the frame is not published either: they are
drawn to fit around the known layout.

At 14 to 1 it runs at the edge of knock around its torque peak, and the engine management holds the spark back there; more
octane in the left panel helps, less costs torque.

With so light a crank and camshafts that cannot be turned, it wants to be treated like the real thing. It idles at 1,650 rpm on
a late spark and lumpily, and the starter has to be held until it runs.

There is no recording of it here to compare with. The tests ask for what the firing order prescribes instead: where the four
exhausts meet, engine order 2, the note of an even-firing four, all but cancels, and order 1, the beat of a twin, leads.
The rattle of the dry clutch is missing.

### The S 1000 RR

The motorcycle is the S 1000 RR of 2019 (K67), the first with ShiftCam. BMW's manual and data sheet give bore, stroke, compression, valves,
throttles, idle, rev limit and every gear by its teeth. Cycle News adds that the cylinders lean 32 degrees ahead, that the rods are 4 mm
shorter than before and that the funnels move at 9,500 rpm; MCNews has the cam change over at 9,000.

| | Published | Simulated |
| --- | --- | --- |
| Power at 13,500 rpm | 152 kW (207 hp) | 150 kW |
| Peak torque | 113 N m at 11,000 rpm | 114 N m at 9,400 rpm |
| From 5,500 to 14,500 rpm | at least 100 N m | at least 96 N m |
| At the rear wheel, Cycle World's dynamometer | 136 kW at 13,580 rpm | 134 kW |
| Top speed without its limiter, timed by MotoStatz | 197 mph (318 km/h) | 311 km/h |
| Quarter mile, likewise | 10.1 s at 156 mph (251 km/h) | 9.7 s at 251 km/h |
| 0 to 200 km/h, likewise | 6.55 s | 6.3 s |
| Noise at 5,500 rpm, half a metre from the outlet, by Bennetts | 93 dB(A) | 96 dB(A) |
| The same with Akrapovic's racing exhaust, by its maker | 108 dB(A) | 111 dB(A) with *Race*, 121 dB(A) with *Straight* |

The first three rows are not predictions. Nobody publishes the lift and duration of the lobes, the ports, or the lengths and bores of
funnels and exhaust, so they were fitted to them, within what can be laid out under the engine. The lobes had to stay near those of the engine
before, which tuners have measured. The share that reaches the rear wheel comes from the two dynamometer figures themselves. What was not
fitted:

- **ShiftCam earns its keep.** At 6,000 rpm the mild lobes give 11 N m more than the sharp ones would, at 13,000 rpm the sharp ones
  19 N m more than the mild ones.
- **The noise** of the stock exhaust.
- **The racing exhaust**, four into two into one without catalysts and with one silencer, adds next to nothing at the top and 2 % to the
  highest torque. Bennetts found "almost identical" peak power and 3.5 % more torque with a complete Akrapovic system. At 8,500 rpm, where
  alpha Racing puts the largest gains of such a system at 7.7 kW and 9 N m, it is only 2.6 kW and 3 N m here: the header is still the stock one.
- **Its noise** is 3 dB more than Akrapovic states at 5,500 rpm and 5 dB more at 6,500 rpm. No packing would bring it down further in
  this simulation, so it was left there.
- **The straight pipe** adds nothing at the top either: 152 kW and 117 N m.
- **The speed at the end of the quarter mile**, which goes by power and drag. The time is better than a rider's, as the simulated one lets the clutch in perfectly.

Where it strays: torque at 5,500 rpm is 96 N m where BMW promises 100, and it dips by some 10 N m just after the funnels lift at 9,500 rpm: the
speed is BMW's, but the lengths they change between are not known. The highest torque so comes just before that dip; at 11,000 rpm it is
112 N m. The power curve is flat from 13,500 rpm to the limiter and highest near 14,400. Top speed is 2 % short: it runs into the rev limiter
in sixth, and its tyre does not grow with speed as a real one does.

The real motorcycle stops at 299 km/h by agreement among the makers; this one does not. Where the catalysts sit, how the exhaust runs,
what the gearbox and the castings look like inside and how the camshaft's sleeves are divided is not published: they are drawn to
fit around the known layout. There is no recording of it here to compare its sound with.

### The CA2006

The CA2006 is the 2.4-litre V8 that Cosworth built for the 2006 season, and the first Formula One engine to turn 20,000 rpm on the track.
The car around it is the only one that raced it, the Williams FW28. Bore, stroke, rods, compression, valve sizes and angles, power and torque
come from Derek Taulbut's notes on Grand Prix engines, the firing order and the loads at 20,000 rpm from Race Engine Technology, weights from a
piston and a rod of its successor on the scales. The rules of that year give the bore spacing and the height of the crank above the floor,
ask for two intake and two exhaust valves to a cylinder, and allow neither variable valve timing nor variable trumpets.

| | Published | Simulated |
| --- | --- | --- |
| Power at 19,250 rpm | 563 kW (755 hp) | 557 kW |
| Peak torque | 291 N m at 17,000 rpm | 291 N m near 16,500 rpm (289 at 17,000) |
| Piston's acceleration at 20,000 rpm | 10,616 g | 10,616 g |
| Pull of a piston on its rod at 18,000 rpm | "about 2.5 tons" | 2.45 tonnes |
| 0 to 100 km/h | 1.7 s | 2.3 s |
| 0 to 200 km/h | 3.8 s | 4.2 s |
| 0 to 300 km/h | 8.6 s | 8.9 s |

The first two rows are not predictions: ports, trumpets, headers and cam timing are secret, so they were fitted to them, within what leaves the
valves clear of the pistons and what can be laid out beside the engine. The acceleration is one: it follows from stroke and rod alone. The three
times are those quoted for a Renault R26 of the same season; nobody published any for the Williams. What was not fitted:

- **The valves follow their cams up to 22,000 rpm** on gas of 11 bar, squeezed to 23 at full lift; some 10 and 20 are said to be usual. With the
  springs of a road car they would float from 12,900 rpm. (Steel as strong as the gas would do as well here, since the simulated
  springs neither weigh anything nor break.)
- **The spark** has to come 50 degrees before dead centre at 19,000 rpm, or a wide and shallow chamber like this one would not burn out in time.
- **It shakes from side to side only**, twice a turn. The flat crank balances everything else: up and down there is next to nothing.
- **It sounds of even orders only.** Each bank fires as evenly as an in-line four and has a pipe of its own. With all cylinders alike nothing
  else is left; with their small differences 93 to 99 % is, from 13,000 rpm up. Just behind the pipes it reaches 144 dB.
- **The gearbox keeps pulling.** In a change up at 18,600 rpm the engine is down to its new speed after 4 ms, and what it gives up on the way drives
  the car: over 100 ms the drive is 15 % stronger than before the change. A gearbox that opens its clutch would lose two thirds of it.

Where it strays: it needs 0.6 s more to 100 km/h. That is the tyres, not the engine: their grip is an estimate. The torque
dips to 265 N m at 15,000 rpm, and the power creeps on to 568 kW at 19,750 rpm where the real curve has its peak at 19,250.

There is one exhaust only, open pipes, as there was nothing else on the car. The idle, near 4,000 rpm, is as high as it is because next to no
flywheel carries the engine from one firing to the next. The radiators cool it in the wind; standing still it needs the garage's blowers, and
without either it boils in spite of its pressure cap. A gear that would take the engine past its limit is turned down.

What the inside of the gearbox and the castings look like, how the compliant gears in the camshaft drive are made, where tanks and coolers sit and
how the headers run is not published: they are drawn to fit around the known layout. Nor is the car's drag known, or any of its gears.

### What is left out

Known simplifications: gas flow is one-dimensional, so there is no swirl or tumble field; each cylinder has two gas
zones, not a resolved flame; metal temperatures are lumped except along the exhaust; the castings are
original shapes drawn around the published layout, not measurements of the real parts. The firing order
(1-2-3-4-7-8-9-10-5-6) comes from a secondary source, not from the maker; it does fit a common-pin
72-degree crank exactly. The Miata's engine management is this program's own, not the maps of the real car, and its gears are
changed by the same robot as the LFA's, only slower.

## Layout

```
src/core     physics, no graphics dependency
src/geom     procedural geometry: signed-distance castings, sweeps, pipe routing
src/render   OpenGL 4.1 renderer
src/app      window, panels, simulation thread, audio
tools        dyno, cam and throttle calibration, parameter fitting, WAV and screenshot rendering; -car miata, v4r, s1000rr or ca2006 for the others,
             -race or -straight for the other exhausts, -matched for headers and map to go with them (dyno: -race 1 -matched 1)
tests        solver, engine, geometry, sound and robustness checks
```

A sixth engine would need: a function like `miataK24()` in `src/core/spec.h` with its dimensions; an `EcuMap` in
`src/core/ecu.cpp`, filled in with `tools/calibrate` (cam timing) and `tools/airmap` (air), and an `ExhaustMatch` for each exhaust from `tools/match`; a branch in
`Engine::build` if its pipes are laid out differently, and one in `src/core/layout.h` for where things are; the castings and
pipes in `src/geom`, where crank, pistons, valve gear and chains already follow the spec; and a program of its own in
`CMakeLists.txt`, three lines like those of `k24sim`. Another motorcycle can share a good deal: the gas network of the two there are, and
`src/geom/bike.h` with intake, gearbox, chain and radiator. An engine that raced with one exhaust sets `bare` and needs no `ExhaustMatch`.

On an M1 MacBook Air the full solver takes about 70 % of one core at 60 frames a second, those of the other machines about half of that. If the processor becomes too
busy or too hot to keep up, the solver drops to 32,000 steps a second in mid-run, carrying the whole state over
(*Solver* in the left panel). Torque stays within about 1 %.

## Sources

Specification: [Lexus press kit, 2009](https://prensa.lexusauto.es/wp-content/uploads/2009/10/Dossier%20Lexus_LFA%20ingles.pdf),
[PistonHeads specification table](https://www.pistonheads.com/news/general-pistonheads/lexus-lfa-technical-specifications/22220),
[Wikipedia](https://en.wikipedia.org/wiki/Lexus_LFA). Firing order: [video demonstration](https://youtube.com/watch?v=o5eyOmf_NjU). Sound:
[road recording by Fastrmedia](https://www.youtube.com/watch?v=L7J_1MdjLqE), measured only; none of it is included here.

The Miata: [K24-Swapped Mazda Miata on Track!](https://honda-tech.com/articles/k24-swapped-mazda-miata-on-track/) at Honda-Tech (read
through a search engine's summary, as the site turns programs away). KPower's
[planning guide](https://kpower.industries/pages/build-planning-guide) and
[installation guide](https://cdn.shopify.com/s/files/1/1109/4350/files/K24A2_Miata_Installation_Guide_-_January_2022_revision-compressed.pdf),
[its header](https://www.tegiwa.com/products/kpower-kmiata-race-header) and
[its race exhaust](https://www.tegiwa.com/products/kpower-3in-race-exhaust-system-version-2-mazda-mx-5-na-nb-90-05), the latter as a search engine quotes it.
[A K24 with stock camshafts in an S2000](https://nasaspeed.news/tech/engine/swapping-a-k24-into-a-honda-s2000/), NASA Speed News.
[Mazda MX-5 NB](https://en.wikipedia.org/wiki/Mazda_MX-5_(NB)), [its gearbox](https://mossmotors.com/miata-2001). The K24A2:
[MotoIQ on the cylinder head](https://motoiq.com/extreme-engine-tech-building-the-ultimate-k24-part-1-the-cylinder-head/) and
[on the TSX](https://motoiq.com/more-power-for-the-apd-acura-tsx-k24-a2-engine/),
[weights](https://www.k20a.org/threads/wieght-of-oem-piston-rod-of-k20a2-and-k24.23354/) and
[flow bench figures](https://www.k20a.org/threads/flowbench-data-k20a2-head.10689/) from k20a.org,
[another tuned K24A2 on the dyno](https://kpower.industries/blogs/news/k24a2-dyno-testing), stock TSXs on the dyno
([one](https://acurazine.com/forums/1g-tsx-performance-parts-modifications-126/my-04-stock-6mt-dyno-177-whp-also-compare-06-6mt-stock-dyno-666839/),
[two](https://acurazine.com/forums/1g-tsx-performance-parts-modifications-126/stock-dyno-06-pwp-tsx-6-speed-manual-189-whp-148-9-ft-lbs-666732/)).
The forum pages were read only in part, as a search engine quotes them.

The Panigale: [Ducati's brochure for the 2019 V4 R](https://assets.ctfassets.net/x7j9qwvpvr5s/78niuHcRyAx4HTPXT5zi9K/1af1772ea08dc2f9f723a9ec43631a43/Panigale_V4R_MY2019_ENG.pdf);
[MCNews](https://www.mcnews.com.au/2019-ducati-panigale-v4-r/) and
[Cycle News](https://www.cyclenews.com/2018/11/article/2019-ducati-panigale-v4-r-first-look/) on its launch (rods, valves, ignition points);
[Cycle World on the desmodromic Stradale engine](https://www.cycleworld.com/story/motorcycle-news/ducati-v-4-panigale-and-granturismo-engines-explained/)
(valve timing and angles, crank pins and journals); [Motorcycle.com](https://www.motorcycle.com/manufacturer/ducati/ducati-desmosedici-stradale-v-4-engine-revealed.html)
(which cylinder fires when); [Total Motorcycle](https://www.totalmotorcycle.com/motorcycles/2018/2018-ducati-desmosedici-stradale-v4-engine-review/)
(air box, camshaft drive, sump); [TopSpeed](https://www.topspeed.com/motorcycles/motorcycle-reviews/ducati/2019-ducati-panigale-v4-r-ar184457.html) and
[ThrottleCraze](https://www.throttlecraze.com/manufacturers/ducati/ducati-panigale-v4-r-2019-specifications/) (gears, exhaust layout);
[Cycle World's dynamometer run](https://www.cycleworld.com/how-much-power-does-2019-ducati-panigale-v4-r-make/);
[MotoStatz's timed runs](https://motostatz.com/ducati-panigale-vr-acceleation-top-speed/); owners on noise tests at
[Ducati Forum UK](https://www.ducatiforum.co.uk/threads/v4-track-noise.74170/) and
[ducatiforum.com](https://ducatiforum.com/t/v4-noise-level.31257/); Ducati's accessories pages on
[its racing exhaust](https://www.ducati.com/ww/en/accessories/ACC011056) (silencers, noise). Some of these were read only as a
search engine quotes them.

The S 1000 RR: [BMW's rider's manual, May 2020](https://manuals.bmw-motorrad.com/manuals/BA-Extern/IN/BA-INTERNET-COM/PDF/S_0E21_RM_0520_01.pdf)
(technical data, gears by their teeth, idle, launch control); BMW's data sheet and press text at
[motorcyclespecs.co.za](https://www.motorcyclespecs.co.za/model/bmw/bmw-s1000rr-19.html), [moto-data.net](https://www.moto-data.net/bmw/s-1000rr-2019) and
[MCNews](https://www.mcnews.com.au/2019-bmw-s-1000-rr/);
[Cycle News](https://www.cyclenews.com/2019/04/article/2019-bmw-s-1000-rr-first-review/) (lean, rods, crank, chain, funnels, exhaust, weight distribution) and
[MCNews](https://www.mcnews.com.au/2019-bmw-s-1000-rr-review-motorcycle-test/) (ShiftCam) on its launch; [AMCN on ShiftCam](https://amcn.com.au/?p=45635);
[Cycle World's dynamometer run](https://www.cycleworld.com/how-much-power-does-2020-bmw-s-1000-rr-make);
[MotoStatz's timed runs](https://motostatz.com/19bmw-s1000rr-acceleration/);
[Bennetts' tests](https://www.bennetts.co.uk/bikesocial/reviews/bikes/long-term-test-bikes/bmw-long-term-test-bikes/2019-bmw-s1000rr-performance-testing) (noise, open exhaust);
[alpha Racing on Akrapovic's Evolution Line](https://www.alpharacing.com/en/akrapovic-evolution-line/ak-s-b10e10-aplt-1) (layout, gains, noise).
Of the engine before it: [rods](https://www.ebay.co.uk/itm/404441456133) as sold for it, its camshafts at [Urge Designs](https://urgedesigns.com/jrrk-camshafts/)
and [s1000rrforum.com](https://www.s1000rrforum.com/threads/cam-specs-for-s1000rr.8134/), these three only as a search engine quotes them.

The CA2006: Derek Taulbut's [note 108](https://www.grandprixengines.co.uk/Note_108.pdf) on this engine (dimensions, power, torque);
Race Engine Technology's dossier, by way of [F1technical](https://www.f1technical.net/features/18858) and
[Yahoo](https://uk.news.yahoo.com/race-engine-technology-cosworth-2-4-litre-v8-072524401.html) (valves, firing order, loads); the FIA's
[technical regulations for 2006](https://argent.fia.com/web/fia-public.nsf/035E7BF2DE8E684CC12573290033747B/$FILE/07F1_TECHNICAL_REGULATIONS.pdf?Openelement=);
Modatek's [comparison with the DFV](https://modatek.co.uk/comparing-cosworth-formula-1-engines/), and the
[piston](https://modatek.co.uk/product/ca2010-formula-1-piston/), [rod](https://modatek.co.uk/product/mtk0074-cosworth-ca2010-formula-1-connecting-rod/) and
[trumpet](https://modatek.co.uk/product/ca2010-inlet-trumpet/) of the CA2010 that they sell; Cosworth on
[the CA2006](https://au.motorsport.com/f1/news/cosworth-launches-2006-campaign/1298463/) and
[the CA2010](https://www.sportnetwork.net/main/s107/st155786.htm); [MotoIQ's photographs](https://motoiq.com/cosworth-ca-f1-2-4l-v-8/) (headers, tank, pumps);
[Auto123](https://www.auto123.com/en/news/f1-technique-how-to-start-a-formula-1-engine-part-1/35675/) on starting an engine of these rules; posters at F1technical on
[cam timing](https://www.f1technical.net/forum/viewtopic.php?t=22062) and [the pressure of the gas](https://www.f1technical.net/forum/viewtopic.php?t=15385);
[the engine](https://en.wikipedia.org/wiki/Cosworth_TJ_/_CA_engine) and [the car](https://en.wikipedia.org/wiki/Williams_FW28) at Wikipedia;
[the FW28's launch](https://newatlas.com/the-launch-of-the-williams-f1-fw28/5100/); the times of the
[R26](https://automobile.fandom.com/wiki/Formula_One_car). Note 108, F1technical, Auto123 and the R26's
times were read only as a search engine quotes them.

Third-party code, each under its own licence in `third_party/`: Dear ImGui, meshoptimizer, stb_image_write.
Not affiliated with Toyota, Lexus, Yamaha, Honda, Ducati, BMW, Cosworth, Williams, Formula One or anyone else named here.
