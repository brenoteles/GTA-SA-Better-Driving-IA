# Handoff: Real Traffic Fix (GTA SA Better Driving IA)

State on 2026-12-08: read the next section first. Progress checklist: `docs/sensores.html` (published as
https://claude.ai/artifact/ApRAiDCM7Dbfki8r8famLs; NOT yet updated with the Brain / scenario suite work below).

## 2026-12-08: the player drives in the traffic (human drive) - read this first
- New AutoTest mode `Scenario = human` (HumanDrive.h): the user drives in the test town among HumanCars (50) brain cars.
  `pythonw tools/AutoTestUI.pyw --scenario human --humancars 50 --minutes 20 --car 495 --start`. F7: car back on the
  road, F8: end. HUD line + `[human]` log every 10 s; summary "HUMAN ..." at the end; collisions.csv tags "player ...".
- Baseline suite before today's Brain changes (1 run each): 0 collisions; ziper 36/36 (the zipper-flow commit works),
  avenida 20/34 with 138 hard brakes, ziper 89 hard brakes; parado/rampa failed only on time.
- First human drive (11 min, old build): 38 brain-brain collisions, 29 of them a gridlock in J8 after min 7 (the player
  stopped inside it; cars entered the junction behind the queue; the legacy unsticking after 30 s squeezed them);
  1.9 hard brakes/car-min.
- Changes since (built, NOT tested yet; the suite run was stopped by the user): yellow commitment + constant-decel stop
  at lights; own-braking safety for lane changes; blocked cars signal and the next lane lets them in; mirrors 300 m,
  sensors 120 m; non-brain yaw prediction fades in ~1 s, a non-brain car stopped 8 s = blocker; "don't block the box"
  (wait at the junction entry when cars stand on its way out, not on freeways; stat "box holds"); hard brakes logged
  with the hardest planned braking's limiter (new limiters: box guard, emergency, lane end); spawner keeps up with a
  fast player.
- Next: run the suite (all 6) and compare with the baseline; then another human drive (does J8 still lock up?); then
  the biggest hard-brake causes from the new attribution; replace the legacy hand-back after 30 s with a brain-native
  unlock.

## 2026-12-02/03: the Brain, the scenario suite, the freeway, the sensors
- The traffic AI is `RealTrafficFix2/source/Brain.h` (plan: `docs/plano_ia.md`). It takes the car from the game's AI
  (SteerAICarWithPhysics hooked, game manoeuvres/U-turns cancelled; found with REA).
- Testing is the **scenario suite** now (`Scenarios.h`, AutoTest `Scenario = suite`): placed traffic in the test town,
  fixed seeds, 3 runs each, a camera that follows the cars; scenarios.csv per test, `tools/scenario_compare.py` compares
  two. Run: `pythonw tools/AutoTestUI.pyw --scenario suite [--scenarios a,b] [--repeats n] --car 495 --drivers rapido --start`.
  Scenarios: retorno_j8, parado, fila, ziper (36 cars), avenida (34), rampa (18).
- **Never build normally while a test runs**: the .vcxproj post-build taskkills the game (silent "crashes" for an
  evening). During a test: `/p:PostBuildEventUseInBuild=false`.
- Freeway (make_town.py): exits from a deceleration lane, entries onto an acceleration lane that ends, a work zone
  3 -> 2 lanes (x 1100 -> 600 on the south side). make_town supports per link-end lane offsets and lane profiles.
- Lane lines (BuildLaneLine) are per-link lane lines with rounded corners and the links just driven remembered; a U-turn
  over a short link exits into the outer lane. J8's median links are always green.
- Sensors (Brain.h `Sensors`): 8 zones round each car by the bodies; lane changes only with the side free, aborted when
  someone comes beside, the nudge never towards a taken side; a box guard along the path; the end of a lane is an obstacle.
- Last results (with sensors): ziper 0 collisions (but slow: stop-and-go at the merge, 10-23 of 36 through in 60 s),
  avenida 0 collisions in 3 runs, rampa 0 collisions, J8 1 run 0 collisions. Built but NOT tested yet: the zipper flow
  change (the end of the lane brakes only when needed, the merging car drops behind the one level with it), a car stopped
  in a queue is no longer a "blocker", ziper time limit 90 s.
- Next: test those; smoother zipper (merge at speed, alternate); the city scenarios with sensors (parado, fila, J8 x3);
  fast drivers reach 135 km/h on Av. B (profile speeds); update docs/sensores.html.

## 2026-11-18: proving ground closed, back to the traffic

The race/proving-ground phase (2026-11-14 .. 2026-11-17) is paused, not deleted. Final state of the GA: generation 260,
500 neural2 cars, best lap 102.47 s (g225, mean offset 0.60 m, ScoreVersion 7), 300-470 of 500 home per generation in
the last ones; validation = median of 5 cars driving theta itself (ValCars), champion and candidate re-runs (7b2bc35).
Everything is saved in the game's `scripts\proving\` (ga_state.txt, nn2_central.txt, nn2_best.txt, nn2_norm.txt,
ga_best.ini, ga_generations.tsv, ga_report.html) and resumes with `python tools/proving.py start`.

Before any traffic test: `scripts\RealTrafficFix.proving.ini` must NOT be in the game folder (while it exists the bench
takes over: grid platform, 500 cars, no AutoTest). Move it aside (`python tools/proving.py stop` or rename it); the repo
copy `RealTrafficFix2/RealTrafficFix.proving.ini` stays.

How the phase went (details in the sections below):
1. Race mode (11-14): the user raced the AI side by side; race_learn.py took the player's grip and line (ghost).
   The AI still lost ~30 s a lap to the player, braking in curves and losing the line.
2. Physics bench (11-14, later session): flat grid platform 300 m above the sea, CJ driving with the AI's physics, A/B cars. Found how
   GTA SA's AI grip really works (no slip below the grip, turn = v tan(steer)/L, grip = 10 x adhesive x tractionMult,
   front axle goes first, brakes lock past ~70% pedal, no ABS). Ported to traffic: KinematicSteer, SteerBandwidth 1.5,
   AiABS, RacerGripShare 0.42 (all on in RealTrafficFix.ini; tested only without traffic).
3. Genetic algorithm (11-15..11-17): 10 -> 40 -> 60 -> 100 -> 300 -> 500 cars on a 5.1 km circuit with every hard case
   (slalom, moose at 300 km/h, spirals, U-turn, crosswind, humps); 7 steering algorithms competed (kinematic, stanley,
   pursuit, mod, gt4, mpc, neural); pursuit won every generation, then all cars became neural2 (residual net on
   pursuit, 80 -> 48 -> 24 -> 8) with a TUM-style minimum-curvature/minimum-time line and speed profile. Gemini
   reviewed every 5 generations, every claim validated into ga.sqlite; later the ASI ran alone (no LLM).
   Best lap: g110 129.6 s -> g147 112.2 s -> g225 102.5 s.

What can go to the traffic AI (none of it ported yet beyond item a):
a. Physics model and kinematic steering + ABS: ported, must be proven WITH traffic (Cadrona regression, below).
b. Speed profile along the route (TUM calc_vel_profile: forward accel pass, backward brake pass, friction ellipse)
   instead of the curve scan: smoother braking before curves and junctions.
c. Steer-based turn speed cap v <= sqrt(G L / tan|steer|) for junction turns the game steers (spin at (1793, 892)).
d. Pursuit with a speed-scaled lookahead (LookaheadTime >= 0.3 s) + yaw-damping reflex: the steering that won the GA.
e. Grip per kind of curve learned by result (5 radius bands), capped by the formula grip.
f. Not for traffic: the neural net, racing line and track-limit score (racing only; traffic keeps its lane centre).

Traffic next steps, in order: (1) full Cadrona FAST Grove -> Bayside with the current ini (compare 7.19-8.72 min of
02/11); if worse, KinematicSteer = 0, then AiABS = 0, one per run; (2) then the Sandking 495 FAST reference run;
(3) items c and b above, one per test; (4) the open list at the end of this file (CityGapFactor, CARLA 4-7, lane
additions, traps).

## 2026-11-16/17: every AI a neural network, TUM line, sectors - read this first

State (commit after 0d2b983): one generation at a time (SteadyState 0), 500 cars, all `neural2` (Modes = neural2), lane
6 m (Width 6), ScoreVersion 7, best 113.38 s at g163 (356/500 home), ~44 fps. The ASI alone runs everything
(scripts\proving\ga_state.txt, nn2_central.txt, nn2_best.txt, ga_report.html every generation).

- neural2 = residual on pursuit: 80 inputs (Neural2InputsTo, into a buffer with room; the count logged if off) -> 48 ->
  24 -> 8 outputs: wheel (+-1/4 lock), pedal (+-0.5 over the teacher's), line (across, within raceRoom), TC (x e^0.7o),
  ABS (x e^0.5o), handbrake (share of frames, only < 80 km/h, o^2), lookahead (x e^0.5o), aggressiveness (profile x
  e^0.25o). Zero outputs = the teacher. A theta with other output counts is padded/trimmed (PadTheta); InitTheta makes
  one when none fits. ES over all 500 cars (Nn2Alpha 0.01, Sigma 0.02); best-theta guard (nn2_best.txt: kept at >=80%
  home, back to it under 50%).
- Teacher (Neural2Snapshot): PursuitSteer (lookahead genes now neural2's, LookaheadTime >= 0.3 s: frozen at 0.003 s it
  aimed 4.3 m ahead at 450 km/h, the g149-155 collapse) + yaw-damping reflex (CounterSteer gene; the slip-angle term was
  removed: a crosswind read as a slide) + crosswind feedforward (-wheelbase x wind / v^2, 0.15 s early).
- Speed: SpeedProfile (TUM calc_vel_profile style) for neural2: grip GripFactor (<= 0.70) x aiGripG x CurveGrip, brake
  up to the grip, accel GtAccel x grip, the wind counted in the friction ellipse; the old curve-scan planner not used.
  LearnByResult off for neural2 (the user disliked the in-run multipliers).
- Line: RaceLine = elastic band -> minimum curvature (projected gradient, Nesterov, every 2 m) -> minimum-time rounds
  ([Steer] LineTime 2: curvature weighted by (40/v)^2, kept only if the estimated lap is shorter; ~0.4 s gain).
  [Steer] LineRate (curvature-change term) = 0: 3 measured worse. Only the J/X stretches pinned to the middle (moose,
  gusts), room opening over 80 m. The slalom's sine eased in/out (it began at full slope: the user's "horrible join").
- Score (v7): finishers time + 20 x m.s of the innermost wheel past the edge (EdgeComfort 0, EdgePenalty 20) + 40 x s
  with all four wheels out (marginNow by the tyres' inner edges, F1 rule: 1-3 wheels out cost nothing); not home:
  400 + 600 x lap left + 1/4 of the projected time (<= 100); CUT <= 399.
- Report: per-generation table + charts + sector table (best of each part vs the winner; secT per runner).
- Obstacles: tapered (no walls), ripples 3 cm (24 m field, one object), humps 7 cm, 7 m wide; object pool guard.
- Lessons: test one change at a time (several bundled changes cost generations to untangle); genes whose Uses mask
  excludes the mode stay frozen at old values; the heredoc mangles \\n in Python edit scripts (write the scripts with the
  Write tool); `Format` truncates at 4096 chars.
- Next: watch GripFactor (GA exploring to 0.70: g163 had more OFF); FPS (~10 ms "controle": the 5k-weight net x 500,
  could use SIMD); tools/nn2_train.py does not match the current net size.

## 2026-11-15 (evening): the GA runs with no LLM

The proving ground's GA is entirely in the ASI: start the game (scripts\RealTrafficFix.proving.ini present, [GA]
Enabled = 1, SteadyState = 1, Resume = 1) and it drives 500 cars, breeds, and saves its state every generation
(scripts\proving\ga_state.txt, written to .tmp then renamed: closing the game at any time is safe; the next start
resumes). No Python, Gemini or Claude needed. Optional helpers: `python tools/proving_watch.py` (restarts the game after
a crash, i.e. a new crash log; Gemini reviews every 5 generations), `[GA] Trace = 1` for the trace files the analysis
tools (viewer, ga_review.py, nn2_train.py) read (~50 MB a generation; off by default: it caused the freezes).

What changed this evening (commits f5d7aca, ba8fa0b and the neural2 one after them):
- Generations by birth: exactly Runners (500) brains each, closing when all of their runs ended; HUD bars per open
  generation (born / ended). Score = time x (1 + DevWeight 0.3 x mean deviation from the car's own line) + OffPenalty
  x s outside; not home = 1000 + 0.5 x m left (outside time no longer counted: crashing early scored better), CUT <= 999.
  The score change reset the best ever and history (state line "scoring").
- Evolution was stuck at 138-140 s for 8 generations: parents now from the best ParentTop (20%) of their algorithm,
  elites re-run (none ever had been), sigma adaptive (x0.9 on progress, x1.5 after 3 generations without, SigmaMax).
- Freezes (3.5-16 s): summary/state/history/trace writes moved to a disk thread (files kept open), the road cached per
  lane (a new brain rebuilt it: 15-65 ms each), trail a deque. Perf lines in summary.txt every 10 s ("perf:"): 49-56
  fps, the mod ~5 ms of ~19 ms a frame; the rest is GTA's own single-threaded physics of 500 cars (why CPU reads <50%).
- HUD compact by default (F9: compact / full / off). Camera follows the best-pace car of the newest generation to the
  end of its run (PgUp/PgDn: those cars, Home: auto).
- neural2 (Fable's patch on Gemini's diagnosis): residual on pursuit (wheel +-25% of the lock) and on the planner's
  target speed (+-30%); zero output weights = pursuit; the trace logs the inputs the net saw (the old n49..n51 leaked
  the label); the 64th input written past the array removed; ES pairs share genes; Nn2Alpha 0.01. Reset with
  `python tools/nn2_train.py --residual --epochs 0` (old theta: proving\nn2_central_before_residual.txt).

## 2026-11-15 (second session): proving ground genetic algorithm

The user's goal now: an AI that drives the proving ground's circuit fast AND close to the line, found by a genetic
algorithm (GA) the user watches in the game. Stopped by the user at the end of generation 8 (game closed, the state
saved); resume with `python tools/proving.py start` (it copies `RealTrafficFix2/RealTrafficFix.proving.ini`) and
`python tools/ga_review.py wait --every 5` in the background.

What runs (all in `ProvingGround.h`, settings in `RealTrafficFix.proving.ini`, `[GA]` and `[Test.circuit]`):
- 40 Infernus at once (`Runners = 40`), 10 lanes 115 m apart on each of 4 decks of the proving grid (z 300/380/460/540;
  `tools/make_gridmap.py` DECKS, platform now x -100..2900, y -2950..-1750). 60 FPS with 40.
- One 5.1 km circuit with every test (track pieces: S, L/R, W slalom, J lane change/moose, B sudden brake, X
  crosswind, V posted limit (not used: the user wants no speed per section), N section name): slalom, moose, tight
  chicane, brake in a curve, fast straight with 1200 m bends + a lane change at 300+ km/h + crosswind gusts, a double
  spiral (Debian swirl, 45 m down to 7 m and out), 7 m U-turn, zig-zag, tight Z, double 90, fast chicane, brake in a
  tight curve, variable slalom. Standing start.
- Score (lower is better, the user's rule: precise first, still fast): time + 100 x mean offset (m) + 5 x s beyond
  2 m; not finished: 1000 + 0.5/m short. A genome's rank is its average over the generations it drove (physics noise:
  the same genome scored 156.8 and 158.2).
- Genome: Mode (kinematic / stanley / pursuit / mod) + 25 genes: steering (Bandwidth, Damping, Preview,
  LookaheadTime/Min, StanleyK, Gain, Smoothing), speed (GripFactor, GripTight, GripFast, BrakeG, Kp, BrakeKp,
  CruiseGas), learning (LearnRate), ABS (AbsMargin, AbsDrop, AbsRecover, AbsCircle), TC (TcSlip, TcMinGas, TcDrop,
  TcRecover, TcCircle; up to no TC: sliding may be faster). Only the genes the car's mode reads mutate; crossover takes
  each gene from the parent whose mode reads it. Elite 4, tournament 3, 3 immigrants, the best finisher of every other
  mode kept + one child of its own a generation.
- Learning by result while driving (`LearnByResult`): per kind of curve (5 radius bands) the car tries a step of its
  grip or its TC's gas, keeps it if speed/tyre limit - 0.67 x mean offset beat its average for that kind; ABS the same
  per braking. The user's point: no rules against sliding, judge by the result.
- HUD: standings by score (24 rows), GA panel (best of this generation / best ever: score, time, mean, max offset),
  telemetry of the followed car with what it learned; camera on the leader (PageUp/PageDown/Home).
- Pilot profiles from the runs (`python tools/ga_review.py pilots [--seed]`): Equilibrado, Preciso, Veloz, Agressivo,
  best of each mode -> `RealTrafficFix2/RealTrafficFix.pilots.ini`, names kept by elites.

Gemini reviews, our validation (the user's request): `tools/ga_review.py wait --every 5` (in the background) asks
Gemini (agy, gemini-4-argon-high) after generation 0 and every 5th: (A) is the score making cars faster AND closer to
the line, (B) is the evolution healthy or stuck on a local peak; it reads a report with the "Evolution" table. Then we
check each claim in the data and store the verdict: `python tools/ga_review.py show <id>`, `validate <id> --verdict
valid|partial|rejected --notes ... --claim "n|ok|evidence"`. 4 reviews so far (3 partial, 1 valid); typical: numbers
right, inferences from 3 samples or counts off by one; accepted suggestions are in the commits.

Data: `scripts/proving/ga.sqlite` (generations, individuals, trace, sections, reviews, claims, pilots),
`ga_history*.csv` (a new file when the genes change), `ga_trace/gen_NNNN.csv`, `ga_state.txt`, `ga_best.ini`; older
runs in `ga_archive_*`. Viewer: `docs/ga_viewer.html` (`python tools/ga_review.py html`): course, every car's line,
playback, section times, reviews.

Where it stands (generation 8, the first with learning by result and averaged elites): best average 159.3 (152.6 s,
mean offset 0.066 m, the most precise yet), best ever 156.8 (gen 3, single runs then). Diversity up 0.08 -> 0.17,
kinematic 3 -> 13 of 40. Pursuit led every generation.

Update, 2026-11-15 third session (paused by the user, game closed, GA state at generation 7):
- Now: 60 cars on 6 decks; a one-way 4 m lane drawn as a race track (kerbs); score = time + 5 x m.s closer than 0.3 m
  to the edge + 40 x s with the body outside (the centre line no longer counts); each brain its own line inside the
  lane (LineBias, LineCut); ABS/TC fixed during a run; gentle evolution (sigma 0.05, no immigrants/mode jumps); no top
  speed (2 km braking horizon); no sudden brakes; 350 m start straight.
- Algorithms: kinematic, stanley, pursuit, mod, gt4 (precomputed speed profile, GT4 style), mpc (15 simulated wheel
  angles), neural (11 rays -> 10 tanh -> wheel/pedal, weights evolved; after LucasHJin/self-play-racing); islands of
  at least 7 cars per algorithm (MinPerMode).
- Driver = human: the user drives car A (countdown, logged as HUMANO, never selected). Test car: the Solair (458),
  handling edited by the user several times (last: 2000 kg, turn mass 5500, traction 0.9, accel 240, top 600, 4x4).
  Each handling change: best/history cleared in ga_state.txt, brains kept.
- Gemini: 6 reviews validated in SQLite (none pending); the loop (ga_review.py wait) is stopped.

Next:
0. Restart (`python tools/proving.py start`, the loop in the background), let the user drive a lap, then write
   tools/nn_clone.py: fit the neural driver's weights to the human's lap (trace columns in0..in17 + steer/gas/brake of
   car A, mode "human") and save them to scripts\proving\nn_seed.txt (the neural island starts from it).
1. Resume, let generations 9+ run; validate Gemini's review of 5-9 (the first with the learning by result): is
   learning by result helping (trials kept, learned values), does sliding pay (TC genes loosening)?
2. The best brain into the mod's own driving (LaneControllerSteer is kinematic; pursuit won here) - not started.
3. Port the learned per-curve-kind grip idea to the traffic AI.

## 2026-11-15 session: Cadrona with traffic regressed

Report page: `docs/avancos.html` (published https://claude.ai/artifact/5P8pM1RmV3BGzL4974qwYt): physics findings, what was
ported, every test since 25/10 (data: `docs/test_history.json`, from `python tools/test_history.py`, written by Gemini).

Done this session:
- `HoldUntilCollision` (RealTrafficFix.cpp): the race mode's fix generalised. AI cars with physics, over 120 m from the
  player, where `CColStore::HasCollisionLoaded` is false, are frozen (at most 10 s, then 30 s free), and the IPL/
  collision/path loading is asked for at one of them per frame. Near the player it held a car for good (the queue behind
  it never moved), hence the 120 m.
- Ambient spawn: a model not loaded is requested and another spot tried (it used to end the spawn turn); `AmbientSpawnAhead`
  skips 3 of 4 spots behind a moving player; spots need `HasCollisionLoaded`; the start speed is the mean speed of the cars
  going that way within 120 m. `SET_LOAD_COLLISION_FOR_CAR_FLAG` on spawned cars made them appear inside the ground: removed.
- Gemini (agy, gemini-3.8-flash-high) now has write access to this repo and command(*) in
  `~/.gemini/antigravity-cli/settings.json` (the user asked for full rights). It wrote the history JSON and the HTML; its
  draft had invented notes and wrong car models in the trip table, corrected before publishing: check its numbers.

Results (Cadrona 527, FAST, Grove -> Bayside, traffic):
- Before (02/11, 5 runs): 7.19-8.72 min, 1-2 test-car collisions, 0.67-4.62 traffic collisions/min.
- 15/11 00:06, everything on: 13.66 min, 14 collisions, 5.78/min (79); 867 holds for 946 cars made. Regression.
- 15/11 00:21, HoldUntilCollision and AmbientSpawnAhead off, stopped at 2.86 km: 3.39 min there with 0 collisions (the run
  with everything on was at 4.55 min with 2). Better, still slower than 02/11 (~89 km/h average then).

State: both new features are OFF in RealTrafficFix.ini (`HoldUntilCollision = 0`, `AmbientSpawnAhead = 0`); the other spawn
changes stay on. KinematicSteer and AiABS (from the proving ground, tested without traffic only) are on for all traffic.

Next:
1. Full Cadrona FAST run with the current ini; if still over ~8.7 min, try `KinematicSteer = 0`, then `AiABS = 0` (or keep
   both only for racing drivers).
2. Then retry HoldUntilCollision for far cars only if they really sink (it is only needed where the player is not).
3. The steer-based turn speed cap for the off-route spots (see the proving ground section below).

## Proving ground (2026-11-14, second session)

A new flat test platform and a bench to learn GTA SA's real car physics, then the results ported to the AI.

- Platform: `tools/make_gridmap.py` writes `modloader/RealTrafficFix ProvingGrid/` (model 19400 `pg_grid`, 100 m tiles
  with a 10 m grid texture, tarmac collision overlapping 0.5 m, `Loader.txt` with the gta.dat lines: modloader needs it
  for new .ide/.ipl). x 500..2900, y -2950..-2150, z 300, above the sea south of LS.
- Bench: `ProvingGround.h`, active only while `scripts/RealTrafficFix.proving.ini` exists. `python tools/proving.py
  start|push|stop|report`; `push` reloads the ini in the running game (no rebuild). Driver `cjai` = CJ at the wheel with
  the AI's physics (status forced to STATUS_PHYSICS; the AI's SteerAICarWithPhysics call 0x6B52A8 is replaced). `AB = 1`:
  a second car 40 m to the right with `[Steer.B]`/`[Speed.B]` (two hypotheses per run). Tests: slalom, zig-zag, moose,
  Z turns, chicanes, hairpin after top speed, brake, top speed, open-loop steps/ramps. Logs: `scripts/proving/<stamp>/`.
- What the physics is (code: gta-reversed CAutomobile::ProcessControl/ProcessCarWheelPair, CVehicle::ProcessWheel; and
  measured): below the grip each wheel cancels its contact's sideways speed every frame: no slip, the car turns at
  exactly v tan(steer)/L with no lag (measured L = wheelbase). AI grip = 10 x adhesive(4.5 tarmac) x tractionMult m/s2,
  load-independent (the player's grip depends on suspension load and the game scales the player's steering down with
  speed); in practice the front axle gives way first, ~1.6-2 g on an Infernus. No ABS: brake past a wheel's adhesion
  locks it (Infernus from ~70% pedal) and it loses its steering. The AI Infernus reaches 385 km/h.
- Best bench result (Infernus, kinematic steering, 42% of the formula grip, ABS, traction control): max offset 0.2-0.6 m
  on zig-zag/slalom/Z/chicanes/hairpin.
- Ported to the mod (ini: KinematicSteer, SteerBandwidth 1.5, AiABS, RacerGripShare 0.42): kinematic steering in
  LaneControllerSteer, ABS for every AI car, racers' curve grip from the formula, learned grip capped by it (this also
  lowers the stored limits file).
- Grove -> Bayside, Infernus `maximo`, no traffic: 3.53 min, 0 collisions, 188 km/h average (route 11 km). Still leaves
  the route at (2751, -1663), (1793, 892) and (-2743, 2336). At (1793, 892) the junction turn is steered by the game and
  is not in the speed plan: it accelerated on full lock at 2.3 g, understeered 37 m and spun. Next step (written, not
  tested, reverted): cap the speed to the turn the wheel asks for, v <= sqrt(G L / tan|steer|), in the AI hook.

## Where things stand (before the proving ground)

The user's current goal: an AI that races like they do. They race the AI side by side (race mode below), and the AI
should learn from their driving. Their verdict on the last versions:

- "freia demais nas curvas, precisa aprender a manter a velocidade, seguir melhores linhas"
- "nao consegue seguir a minha linha, nao e agressiva o suficiente e acaba perdendo a linha; quando perde, o carro vai
  muito mal e nao consegue voltar a ela"

The last commit (racer steering more aggressive + ghost only where it follows the route + FORCED fix) was tested once
(183122, Bullet, AI alone): it went off the route at (2790, -413) and (1792, 891), spun at (1788, 900) (slip 0.8 rad,
yaw 2 rad/s) and the game closed with no summary and no watchdog entry. Full gas 23% of the time (worse than 50%
before). **Treat the last commit as unproven, possibly a regression.** Next step: rerun it, read `drive.csv` around
those points, and if it's worse, revert the racer weights in `LaneControllerSteer` (line error x4, wheel cost 15,
candidate span 0.04, maxSteer 0.45) one at a time.

## What this is

An ASI mod (plugin-sdk, GTA San Andreas 1.0 US HOODLUM) that drives every AI car: car following, curves, lane
changes, overtaking, routes, junctions, actuated traffic lights. The goal is realistic traffic, few crashes and a fast
Grove Street to Bayside trip, proven by the in-game AutoTest.

- Repo: https://github.com/brenoteles/GTA-SA-Better-Driving-IA (branch `main`; this folder is its own repo).
- Game: `C:\Users\death\Games\GTA\GTA San Andreas`. The build copies `RealTrafficFix.SA.asi` to its `scripts` folder.
- Main code: `RealTrafficFix2/source/RealTrafficFix.cpp` (~7,500 lines) and `AutoTest.h` (~1,900).
- Settings: `RealTrafficFix2/RealTrafficFix.ini`. The test launcher copies it over the game's ini at every test start,
  so change the repo ini, not the game's.

## Working rules the user set

- Commit and push after every change.
- Keep `docs/sensores.html` as a checklist map grouped by area. Update items in place (status, result, commit). Do not
  append paragraphs. Republish the artifact.
- Work with Gemini through the Antigravity CLI (read-only for Gemini). Check every Gemini claim in the code first:
  about 1 in 4 suggestions was wrong.
- Study the code and game data before a long in-game test.
- The traffic light poles added by the mod stay floating (5.5 m up) until the user says otherwise.
- Never overwrite another mod's files; never use `--dangerously-skip-permissions`; never store the Gemini API key.
- No MTA: the user chose local races over installing MTA (MTA doesn't load ASI/modloader).

## Build and test

```
MSBuild RealTrafficFix2/RealTrafficFix.vcxproj "-p:Configuration=Release GTA-SA" -p:Platform=Win32
```

The game must be closed (it locks the ASI; the post-build step kills a running game and then fails to copy).

```
pythonw tools/AutoTestUI.pyw --car 495 --drivers rapido --start                        # Sandking, fast driver, traffic
pythonw tools/AutoTestUI.pyw --car 560 --drivers sozinho --notraffic --start           # Sultan, 'alone', no traffic
pythonw tools/AutoTestUI.pyw --car 541 --drivers maximo --notraffic --start            # Bullet, fastest, AI alone
pythonw tools/AutoTestUI.pyw --car 541 --drivers maximo --notraffic --race --start     # the user races the AI
```

- With `--start` the launcher closes itself when the test ends. Never start a second one while a test runs (two once
  overlapped). Check `tasklist | grep gta_sa` first. If you kill a test, also delete
  `scripts/RealTrafficFix.autotest.ini`.
- Never chain a launcher after `git push` in one command: the push once hung, and the launcher started later on its
  own and overlapped the next test.
- MixSets `NoPauseWhenUnfocus = 1` stays on (the user wants the game running when minimised).
- `--notraffic`: the game's random car limit 0 and the mod's spawner off, every frame. `[pulse]` lines show
  `random cars 0 ... ambient created 0` when it works.
- Logs in `scripts/autotest_<date>_<time>/`: `autotest.log` (summary at the end; `=== OFF ROAD` dumps a 15 s trace),
  `drive.csv` (the AI test car every 0.1 s: speed, target, planned curve speed, limiter, pedals, yaw, g, off-route),
  `race.csv` (race mode: both cars every 0.1 s).

Git push (the stored https credential expired; `gh` is logged in):

```
git -c credential.helper= -c "credential.helper=!gh auth git-credential" push origin HEAD
```

Gemini: `C:/Users/death/AppData/Local/agy/bin/agy -p "<prompt with file paths>" --model gemini-4-argon-high
--print-timeout 400s` (pass paths, not code; write `git diff` to a file for reviews).

## Race mode and learning from the player

- `--race`: the player in a second car beside the AI's (after MTA's race gamemode): frozen 3-2-1 countdown with sounds,
  place/gap on screen, back on the road at the last good spot (AI: on its route, heading along it, 30+ km/h) after a
  fall/roll/sink/8 s stuck/4 s lost, further back each time it repeats. The AI's reverse manoeuvre is cleared at GO.
- Away from the player the game unloads the map: the AI's car gets `SET_LOAD_COLLISION_FOR_CAR_FLAG`, and every frame
  `CIplStore::AddIplsNeededAtPosn`, `CColStore::AddCollisionNeededAtPosn`, `ThePaths.SetPathsNeededAtPosition`, and
  is held (frozen) until the collision there is loaded. Before this it fell through elevated roads.
- `tools/race_learn.py <race.csv> <model> <scripts> [--write] [--ghost]` (game closed: the mod rewrites the limits file
  every minute):
  - `--write`: the model's learned grip raised to the player's 75th percentile g in 30-250 m curves x 0.85 (never
    lowered; ceiling 3 g). Now: Infernus 411 2.59 g, Bullet 541 2.30 g.
  - `--ghost`: the player's line and speeds (every ~3 m) to `scripts/RealTrafficFix.ghost.<model>.txt`. Written from
    the best races: Bullet 180612 (3.44 min), Infernus 175443 (2.71 min).
- Ghost line (`UpdateGhost`, `GhostLine`): a racing driver on the player's line (within 12 m to start, 20 m to keep,
  same direction, and the line 40/80 m ahead within 8 m of its route) steers along it with the predictive steering
  and takes the player's speeds x 0.95 (braking for slower points ahead) instead of its own curve and heading limits.
  Summary line: `on the player's line (ghost)`.

Results:

| Race / test | Car | Player | AI | Notes |
|---|---|---|---|---|
| 173316 | Infernus | 2.79 min | stuck | fell off a bridge, respawn loop under it |
| 174918 | Infernus | 2.84 min | - | hit something on the SF bridge at 180 km/h, into the water |
| 175951 | Bullet | 3.45 min | 4.25 min | player full gas 89% / braking 1%; AI 51% / 18% |
| 180612 | Bullet | 3.44 min | 4.23 min | |
| 181747 | Bullet, AI alone | | 4.06 min | junction turns + start fix |
| 182318 | Bullet, AI alone | | 3.96 min | racers ignore lights; braking 13% (curve 9%) |
| 183122 | Bullet, AI alone | | did not finish | aggressive steering + ghost gate; see the top |

Where the AI loses to the player (race 180612, by 100 m bins): ~30 s in the first km (junction turns at 34 vs 70-85
km/h; ~1 s of reverse at GO, both since fixed), then 2-3 s in many curves. The player steers ~10x more than the AI at
130-220 km/h (p99 0.42 vs 0.043 rad at 130-170).

## Steering and lane keeping

- The game steers by heading error with the same gain at every speed (lock-to-lock weaving at 170 km/h), and moved
  every AI car a lane left/right at random every 4-7 nodes (`NoRandomLaneChanges = 1` patches 0x427655, 0x42E962,
  0x427C7C `jne` -> `jmp`).
- `LaneControllerSteer`: predictive steering on the car's own model, after
  [ten-tenths](https://github.com/antoniooodev/ten-tenths): a Catmull-Rom lane-centre line (extended 30 m back), ~40
  wheel angles simulated 1.2 s ahead (yaw lag 0.2 s, measured L/K, learned grip cap, curvature preview), held 0.4 s
  then following the road's curvature; cost on offset and lateral speed plus a wheel-change cost. `lkGain` learned
  while driving. Lane changes use the target lane's line with the S as the reference. The game steers only into sharp
  turns (over 40 degrees within 1.5 s), without road data, or below 29 km/h. While the controller drives, the game's
  lane is held to the lane the car is in.
- Racing drivers (last commit, unproven): line error x4, wheel cost 15 (others 60), candidates +-0.32 rad, up to 0.45
  rad of steering at speed (the game holds its AI to 0.2 from 126 km/h), ghost offset tolerated to 16 m.
- Racing line (`RacingLine`) is off: it cut off the side of a bridge at 200 km/h twice.
- Steering low-pass 0-0.08 s by speed (a rate limit made the weaving worse).

## Speed (curves) for racing drivers

- Fast-curve grip boost capped at the learned grip; the road's curvature where the car is (from the lane line) in the
  heading limit; an understeer aid (full lock, turning under 75% of the road: off the gas, braking).
- Junction turns: radius also from the turn's angle (racers 16 m for 90 degrees, others 10 m), 90% of the grip for
  racers (75% others), also for tight turns in the heading limit. Gentle bends near junction nodes use the long window
  (a 12 m window on node corners read a 220 m curve as ~100 m).
- Racers flat out (no jerk ramp, no speed-scaled ceiling; traction and stability control stay on), run red lights
  without slowing for any light (cross traffic still slows them).
- FORCED obstacle (a drop/wall from the ground under the sensors) only from the front rays and off the route: the side
  rays past bridge edges made walls that braked racers on bridges.

## Open issues and next steps

1. The last commit (see the top): rerun, check, revert parts if it's worse.
2. The interchange at (2790, -413) and the junction at (1788-1792, 880-900): every test leaves the route there, and the
   last one spun at (1788, 900). Look at the route and the lane line there.
3. The AI should keep speed in curves like the player: compare `drive.csv` (AI) with `race.csv` (player) per 100 m;
   where the ghost is on, the AI should be within ~5% of the player's speed.
4. More races with the user, then `race_learn.py --write --ghost` from their best one per car.
5. Traffic (non-racers): confirm the steering with traffic (Sandking test) and watch `weaving`, `lane controller`,
   `game lane put back`. "Back to the right" fires hundreds of times per test, most phantom.
6. From before: CityGapFactor 0.7 -> 1.05 (SUMO: -15% collisions at no cost), the extra lanes (uninstalled: one in LS
   ran on the pavement; fix the width measurement), CARLA ideas 4-7, the FLA4 path format, dead-end "traps".
7. `docs/sensores.html` is behind: add the race/ghost/steering items.

## SUMO

`tools/sa_to_sumo.py` (network), `tools/sumo_profiles.py` (the mod's driver profiles x car classes from
handling.cfg/cargrp.dat), `tools/sumo_compare.py`. City time gap 1.5x: same time loss, -15% collisions, -40% emergency
braking.
