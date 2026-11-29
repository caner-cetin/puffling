# The routing playbook

`README.md` says what the tools do. This file says how to run a routing task:
what a result is, which search to choose, what is already settled, and how
to leave a course in a state someone else can continue.

## Start here

Read these before any routing task. They exist because agents kept
re-deriving the same facts and re-running the same failed searches.

- `docs/cpm-physics.md`: every CPM mechanic the sim models, with numbers,
  code locations and whether the engine has confirmed it; the techniques
  that are not implemented.
- `docs/maps.md`: how to read a map before searching it: teleport nets as
  skips, walls, items and counts, the record's implied speed.
- `docs/tools-and-traps.md`: the index conventions, the lattice's flags
  and its heuristic trap, rulers with teleports, splicing, the gate, and the
  claims in older notes that turned out wrong.
- `docs/research.md`: the published methods behind our failures
  (chaotic whole-section searches, narrow passages, discarded plans) and
  the tools they suggest building next.
- `data/<map>.md`: the current state of a routed map. Kragle's is
  `data/kragle-funrun.md`.

## Work without a demo

Assume no demo exists. Most courses we run have a handful of runners on
the leaderboard and no published demo, so a method that needs one does not
apply to them.

- **Do not ask the user for a demo.** Not at the start, and not when a
  search stalls. Route from the map: `info`, `platforms`, the auto ruler,
  the lattice, the beam, `optim`.
- **A demo the user supplies is a check, not a line.** Use it to confirm
  map facts (which skips and nets exist, where the items are, the record's
  average speed) and to measure the gap. Do not trace its trajectory into
  a ruler or refs file and follow it tick by tick unless the user asks for
  exactly that. A copied line cannot beat the record it copies, and it
  teaches the tools nothing for the next course.
- **The record time is enough to diagnose.** Divide your plan's distance
  by the record time ("Compare speeds" below). That needs no demo.
- **When the tools cannot find the line, say which primitive is missing.**
  A stalled search on a demo-free course is a tool gap. Report it with the
  numbers instead of asking for a recording to follow.

## Diagnose before you search

A long search on a wrong premise is the most expensive mistake here. Before
running anything longer than a minute:

1. **Compare speeds, not times.** Measure your plan's distance and average
   speed per segment from its rollout CSV (`just tas-sql slowest`). Divide the same distance by the
   record time. If the record's speed is far above yours, the problem is
   the movement law or a missing technique, not the route. Kragle's 65.6 s
   plan was 74,877 units at 1,141 ups; at the record's 1,580 ups the same
   line is 47.4 s. The cause was a hop air law that only side-strafed.
2. **Read the map** (`docs/maps.md`): every teleport destination, every
   net, every closed section, every item count. The biggest kragle gain
   (13 s) was a net nobody had connected to the route.
3. **Attack the slowest segment by average speed**, not the longest.
4. **Run a 15-second version first.** Check the root, the heuristic line
   ("ruler arc" or "Recast field"), the expansion rate and whether
   `--h-speed` is above the run's speed. Profile (`sample`) if it is slow.
5. **Splice instead of re-searching** when a teleport fixes the state.
6. **Gate each gain** and find the first real divergence. Do not stack
   three sim-only improvements on an engine-invalid prefix.
7. **Write down the negative results** with numbers in `data/<map>.md`.
   The next agent will otherwise run them again.

Stop and report instead of looping when:

- a search reaches its time limit twice with the same frontier;
- a threshold is derived from a placed state rather than the real prefix
  state (`launch` without `--prefix`);
- a "validated" edge in a note is a graph sum, not a rollout;
- the sim and engine disagree on a mechanic you have not looked at in the
  code.

## What a result is

A result is a plan plus the engine's own timer print. The simulator is a
filter, not the proof.

- The plan is CPM at 8 ms: `SIM_STEP_MS 8`, `pmove_msec 8`,
  `sv_usercmdStep 8`, 125 fps, rules key `df19125-cpm-8ms-v1`.
- `puffling rollout` must print `finished 1` and the run time.
- `puffling compare` must report zero divergent moves against an engine
  run's `tas-inputs.csv`. That is what `VALIDATION PASS` means.
- The finish trigger adds up to one 8 ms tick of difference between the sim
  and the engine. A plan that diverges by whole moves is wrong; a plan that
  differs by one tick at the line is the trigger.
- A plan and its numbers are local artifacts under `build/plans/`. Only
  fixtures and the course metadata are tracked.

"Fast" and "clean" are different products. A fast plan may take wall
contacts; a clean plan may not. Decide which one the task wants before
writing a row. A brief that says "fast clean" without naming the wall
budget will spend its time on the wrong problem.

## Writing a task brief

A useful brief has six sections.

```
STATE:
  - The plan's path, sim ms, engine ms, wall count and contact classes.
    The clean or alternative plan and its numbers.
  - A split table by ruler arc or by 10% intervals, and how it was made.
  - The negative results already measured, with numbers.
  - The detector and physics facts that are settled. Say not to re-derive
    them.

GOAL:
  - One sentence. Name the product (fast or clean) and the target.
  - The acceptance test: zero wall contacts, a named slam budget, or a
    beat of a named engine time.

TOOLS:
  - Exact commands, ruler paths, reference plans, and where the gate's CSV
    and log appear.
  - The searches that have not been tried.

CONSTRAINTS:
  - The change surface. Name any knobs that are settled and off limits.
  - "Default output byte-identical; new behavior opt-in."
  - What may be committed.

REPORT:
  - Plan paths, sim and engine times, contact classification, the mechanism
    that replaced a loss. If nothing wins, the numbers and the primitive
    that is missing.
```

The parts that save the most time are the baseline, the negative results,
and the exact commands. "Make it faster" with no baseline cannot separate
an 8 ms win from noise. A sweep of the settled knobs is not a route.

## The pipeline for a new stage

The full commands are in `README.md`. This is the order and the decisions.

1. **Extract the map.** `just tas-map <map>`, then `puffling info` for the
   spawn, the start and finish triggers, and the post-settle rest state.
2. **Read the map.** `puffling platforms build/data/<map>.bsp --sweep --route
   --report build/plans/plat-<map>.md --top build/plans/plat-<map>.png
   --ruler-out build/plans/plat-<map>.txt`. The report lists floors,
   ledges, drops and catwalks. Its ruler is a second line to try next to
   the auto ruler.
3. **Build the ruler.** `puffling ruler build/data/<map>.bsp --out
   build/plans/auto-<map>.txt`. Read the finish offset and the clearance
   column. A zero clearance means a jump arc would clip. The strict line
   tracks the interpolated height and refuses a shortcut through a pit
   maze. Use `--loose` only when the strict line is wrong for the course,
   and record why.
4. **Baseline the lattice.** `puffling lattice ... --time 60 --bucket 0.5
   --headings 21 --h-speed auto`, then `contacts --ruler` and `rollout
   --csv`. Gate the plan before believing the time. `--h-speed` is the
   heuristic's divisor, not a cap on the runner: never set it from the
   record's pace.
5. **Find the line.** The auto ruler and the `platforms` ruler are the
   first lines. Compare both by the lattice time. After that the best plan
   is the line: `just tas-iterate <map> <plan>` samples its ruler
   (`ruler --from-plan`), searches cuts along it and keeps only faster
   plans. Do not ask for a demo, and do not trace a supplied one into a
   refs file unless the user asks ("Work without a demo").
6. **Beam the line.** `puffling tbeam ... --width 4096 --ahead 0.8
   --ahead-steps 8 --aim 600`. The beam follows a curved human line; the
   hop lattice holds one aim for a whole hop and cuts corners.
7. **Suffix the beam.** Cut at the last landing where the beam grinds on
   the floor: `puffling lattice ... --prefix <beam> --cut-from <arc>
   --cut-step 600`. The suffix replaces ground-friction ticks with hops.
8. **Classify the contacts.** `puffling contacts ... --ruler <line>`. For
   every wall read the loss and the `pm` value. `pm 0` is a real cost;
   `pm > 0` is inside the landing window and is free.
9. **Decide what the walls are.** Trace the face. If it ends inside the
   window a skim can take it. If it runs past the contact for hundreds of
   units, the wall is a fixed cost or a deliberate wall turn.
10. **Gate and publish.** Engine print, `compare` with zero divergent
    moves, the plan under `build/plans/`, and the measured numbers in the
    task report. Add every gated plan to the map's archive (`puffling
    archive <bsp> add <plan>`), so later searches can merge into it
    (`lattice --archive auto`). Add a just recipe only when the command is
    reusable.

## Choosing the search

| search | what it is | when to use it | cost |
|---|---|---|---|
| `platforms` | platform graph: real pmove flights between floors, A* over landings | a new stage, or a course whose line is an air chain the ruler and nav cannot draw | under a minute |
| `tbeam` | per-tick beam, ranked by estimated finish | the auto or `platforms` ruler, for a first fast plan | tens of seconds at width 4096 |
| `lattice` | ARA* over closed-form hops, threaded | clean routes, slam budgets, suffixes, new maps; with `--goal-box` any partial stage | seconds to a minute |
| `arc` | one or a few flights from a real prefix state, or a `--hop` chain | a single jump, a rocket jump, a speed build to one takeoff | seconds |
| `stitch` | follows a demo line with per-tick control | only when the user asks to follow a supplied demo; never a record | seconds |
| `hops` | hop graph, one aim per hop | a quick shape or a sanity check | seconds |
| `dp` | per-tick window lattice | understanding a course, not routine records | minutes to hours |
| `refine` | per-flight timing after a plan | the last ticks of a plan | seconds |
| `tas-iterate` | ruler from the best plan, cut lattice, `optim`, repeat | after the first finished plan, instead of a demo line | minutes per round |
| `lattice --archive` | merge goals into archived finished runs | any search on a map with gated plans | a little per merge replay |

The decision rule:

- **The gap is the path** (the plan is longer or cuts a corner): beam the
  `platforms` ruler or a hand-corrected auto ruler.
- **The gap is legality** (a slam must go): lattice with `--crashjunk` or
  `--skims`, and accept the slower clean time.
- **The gap is one tick** (a ground-friction tick, a late trigger touch):
  suffix the beam, or move the jump pre-press with `tbeam --press`.
- **The gap is a new stage with no line**: auto ruler, lattice first, then
  the beam on the auto ruler.

Do not use the hop lattice to chase a fast line that the beam can follow.
Its closed-form hops cannot express the line's curvature; the beam can.
Do not use the stitcher for that either. Both are shape tools, not racing
tools.

## Movement facts that decide routes

These took the longest to establish. Re-measure a threshold before reusing
it, but do not re-derive the mechanism.

- **CPM air movement.** Air acceleration is 1, air control 150, the side
  strafe clamps at 30 wishspeed and 70 accel. Ground accelerate is 15,
  ground friction 6. The ground speed cap is 320. Jump velocity is 270.
  Gravity is 800 (750 on the 25.904 demo's server).
- **W+strafe gains, the side strafe turns.** At 1,000 ups the side strafe
  adds 0.36 ups a move, W+strafe 0.82 (1.38 with haste); the side strafe
  turns about 120 deg/s, W+strafe about 9. The hop picks per move. A
  search that only side-strafes cannot pass about 1,300 ups on a straight.
  Details in `docs/cpm-physics.md`.
- **A teleport fixes the state.** Position, 400 ups along the destination
  yaw, the view yaw. Everything after it depends only on the clock, so it
  is an exact splice point.
- **The acceleration boundary.** The ground and air moves add
  `accel * wishspeed * dt` per move. Steering at the clamp boundary is
  what makes a strafe turn without losing speed. At 8 ms the per-move push
  is a quarter of the 32 ms push; the per-second turn is the same.
- **HeroHits are legal and often fast.** A wall contact that kills the
  normal component and keeps the tangent is a turn, not a bug. The
  intentional version is a HeroHit. A clean route is a product choice, not
  the definition of a good route.
- **The landing window is free.** A landing faster than 200 ups down sets
  `pm_time` 250 and `PMF_TIME_LAND`. While it runs, `PM_SlideMove`
  restores the pre-collision velocity, so a wall contact loses nothing. At
  8 ms the window is 31 moves. The classifier reports these contacts with
  `pm > 0` and zero loss.
- **Only a face that ends inside the window is skimmable.** A wall that
  runs for hundreds of units past the contact cannot be skimmed, because
  no landing can put its end inside 250 ms.
- **The contact classifier.** `floor` has `normal.z >= 0.7`; `ceiling` has
  `normal.z <= -0.5`; `step` rose at least 2 units and lost less than the
  slam speed; `entity` is not world geometry; `wall` is a world face with
  a non-walkable normal that lost at least 150 ups along that normal;
  `graze` is any other blocking world contact. A restored clip loses zero
  and is a graze. The `pm` column is the `pm_time` at the contact.
- **The ground caps at 320.** A route that rides the floor loses hundreds
  of ups against a hopped line. Wall runs do not make that back.
- **Overbounce, circle jumps and ramps are real but local.** `puffling ob`
  certifies the band; the circle jump builds the start speed; a ramp ride
  can beat a jump where the walk move's redirect predicts more vertical
  speed. They are tools for one corner, not a substitute for the line.
- **The search saturates.** When the open list is empty, more seconds do
  not help. Widen the control set, change the ruler, or change the search.

## Reading a plan

Use the SQL queries before writing a script: `just tas-csv` once per plan,
then `just tas-sql splits|lead|slowest|contacts` (`docs/tools-and-traps.md`,
"Asking questions of runs with SQL"). Paste the query and its result into
`data/<map>.md`, so the next agent reruns it instead of re-deriving it.
When a search is slow, `just tas-profile` says where the time goes.

- **`rollout --csv`** writes one row per move with time, position,
  velocity, keys and view yaw. It runs past the finish; the `run time` line
  is the timer, not the last row.
- **The timer starts at the line.** Rows before the start move are the free
  windup; rows after the finish are the tail. Compare plans by arc and time
  from the start, never by row index.
- **Splits by arc** are the only fair comparison. Project each row onto
  the ruler and read the time at each tenth of the course.
- **`contacts --ruler`** prints one line per wall or entity contact with
  the face normal, the loss along it, the closing speed, the pre and post
  speed, and the `pm` timer.
- **`--all`** prints every blocking contact, including floors and steps.
  Use it to tell a wall from a landing or friction.
- **Trace flags.** `PUFFLING_LATTICE_TRACE=1` prints finish candidates,
  `PUFFLING_TRACE_HOPTICKS=1` prints per-hop ticks,
  `PUFFLING_TRACE_CLEAR=1` prints the headroom gate,
  `PUFFLING_DUMP_PRESTART=1` writes `build/plans/prestart-dump.tas`,
  `PUFFLING_TRACE_ROCKET=1` prints each rocket's muzzle, trace and push,
  `PUFFLING_TRACE_EXPAND=1` prints the first expansions' hops, and
  `TAS_DUMP=<file>` dumps a demo's trajectory.
- **Plans carry their switches.** A plan's `# env` header records the
  switches below that were set when it was written, and reading the plan
  sets them again. Do not re-export them by hand; a conflict is an error
  that names the fix.
- **Behavior switches.** `PUFFLING_THREADS` (lattice pool, default 8),
  `PUFFLING_SIDE_ONLY=1` (the old side-strafe-only hop),
  `PUFFLING_ROCKETS=1|jump` and `PUFFLING_ROCKET_PITCH` (hop rockets),
  `PUFFLING_SKIMS=1`, `PUFFLING_WALKOFF=1`, `PUFFLING_RAMP_JUMP=1` (jump
  on an up-slope instead of riding it), `PUFFLING_NO_MOVERS=1`,
  `PUFFLING_NAV_FIELD=0` (no nav field for the stitcher).
- **The engine log** is `native.log` under the run directory; the
  per-command trace is `defrag/tas-inputs.csv` next to it.

## Adding a primitive

1. Add a field to the search's config struct with a default that preserves
   the old behavior. Flags default to false, numbers to the old constant.
2. Parse a new CLI flag in `main.c`. Do not change an existing flag's
   meaning.
3. Gate the new branch on the field. The default path must execute the same
   code as before.
4. Keep the search deterministic: no RNG, no thread-order dependence, no
   time-dependent tie breaks.
5. Verify the default and the existing reference plans byte for byte. A
   changed byte is a bug.
6. Run `contacts` on the new plan and gate it in the engine. A primitive
   that only helps in the sim is not done.
7. Document the flag, the measured numbers and the negative results.

Most useful primitives so far came from a gap that the existing search
could not express: a windup, a handover, a landing restore, a measured
crash price, a beam press. Add one of those, not another knob.

## Known traps

- **Do not tune the classifier to make a route look clean.** A wall that
  loses 150 ups along its normal is a slam. A `PMF_TIME_LAND` contact
  restores the velocity and is a graze.
- **A crash price only orders the search.** It cannot create a turn the
  physics does not have.
- **Do not trust the auto ruler as the fast line.** It is collision-safe at
  the runner's box width, not a racing line. It hugs corridors and rides
  the floor.
- **Do not add a clean run to a fast task.** Two targets turn into two
  half-finished plans.
- **Check the first wall, not the last.** The first wall usually means the
  route's shape is wrong; later walls are often deliberate.

## Cost control

- A lattice run is seconds to a minute and deterministic. One run per
  configuration is enough.
- A width-4096 beam is the heavy run. Run it once per ruler, not once per
  knob.
- A suffix is cheap once the beam's cuts are resolved. The lattice's time
  budget is an upper bound, not a target.
- The C gate takes about half a minute and opens no port. The TypeScript
  report path in the other repository still holds 8086; kill a leftover
  report server before using it.
- Do not run `dp` for a record. It is a research baseline.

## Final checklist

- [ ] The plan is CPM at 8 ms and the rules key is `df19125-cpm-8ms-v1`.
- [ ] `rollout` prints `finished 1` and the run time.
- [ ] `contacts` reports the expected classes, and every wall has a `pm`
      value and a reason.
- [ ] The engine gate wrote `result.json` with the engine time and
      `VALIDATION PASS`.
- [ ] The default and the existing reference plans are byte-identical.
- [ ] The plan is under `build/plans/`, not in the source tree.
- [ ] The commit touches only this project.
- [ ] Only your own files are staged. Do not commit another thread's
      changes.

## Glossary

- **arc**: distance along the ruler, the search's progress coordinate.
- **ruler**: the polyline the search aims along. The auto ruler comes from
  the collision model; a demo line comes from a recorded run.
- **hop**: one jump-to-jump edge rolled by the closed-form controller.
- **beam**: a per-tick search that keeps the best N states each tick.
- **suffix**: a hop lattice run that starts from a cut on another plan.
- **cut**: a state on a prefix plan where the next search takes over.
- **HeroHit**: an intentional wall contact that trades normal speed for a
  turn.
- **skim**: a wall contact inside `PMF_TIME_LAND`, restored by
  `PM_SlideMove`, with zero loss.
- **pm**: `pm_time` at a contact. `0` means no restore window.
- **reopt**: the per-hop heading re-optimization after the lattice search.
- **crash loss**: the measured normal loss at a slam, used as a search
  price.
- **trigger touch**: the finish trigger's 8 ms quantization, the usual
  sim-to-engine difference.
