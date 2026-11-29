# Tools and their traps

How to drive the searches without losing a day to a flag, an index or a
heuristic. Every trap here has already cost at least one agent a session.

## Indices: rows, moves and ticks

Four counters, all different. Mixing them is the most common silent error.

| counter | what it counts | example |
|---|---|---|
| plan row | one `input` line of the `.tas` (each one tick here) | a plan with 2,578 rows |
| rollout CSV row | `rollout --csv` column 2: the state after plan row `r` (0-based) | landing at CSV row 2577 |
| move / step | `simPlayer.steps`: plan rows executed **plus the 200 settle moves** | that landing is move 2,778 |
| `arc --prefix-ticks N` | plan rows to replay before the arc | `--prefix-ticks 2578` |
| `lattice --cut-tick N` | moves (`q.steps`), settle included | `--cut-tick 2778` |

So: `cut-tick = CSV row + 201 = plan rows + 200`, and `prefix-ticks =
CSV row + 1`. `arc --prefix` needs a **grounded** state at the cut; pick a
CSV row whose z is the floor height (origin = floor + 24.125).

The engine gate's `defrag/tas-inputs.csv` row `R` holds the state after
command `R-1` next to command `R`. Compare the engine's row `R+1` with the
sim's row `R`. A "repeated row" in the gate's summary shifts this by one
more from that point on.

## The lattice

`puffling lattice` is ARA* over closed-form hops (`src/lattice.c`, the hop
controller in `src/hop.c`). What matters:

- **It rejects unknown options.** It used to ignore them; `--no-nav` was
  silently ignored for a whole project phase, so every kragle search ran
  on a heuristic nobody chose.
- **The heuristic.** With a nav cache present the lattice orders states by
  the Recast field's cost-to-go; `--no-nav` makes it use ruler arc.
  Neither is better everywhere: on kragle's last section the field found
  62.2 s and the ruler arc 73.3 s; on teleport chains the ruler arc with
  `# warp` markers is the only one that sees the skip.
- **`--h-speed V` must be above the speed the run reaches.** The heuristic
  is distance left over `V`. With the default 1,200 and a runner at 1,600,
  it overestimates, ARA* prunes good states and reports a poor route as
  converged at epsilon 1.00. Seen on kragle's start: 7 expansions
  "converged" at 12,856 ms; with 2,000 it found 12,504.
  - It is not a speed cap. A low value steers the search toward that pace.
    Do not set it from a human record: a TAS goes faster than the record,
    and a record-derived value prunes exactly those states.
  - Every run prints `fastest state N ups, h-speed V` and warns when a
    state outran `V`. `--h-speed auto` reruns the search above the fastest
    state (1.1x, rounded up to 100) until none outruns it, at most four
    times. On tatmt-s1's auto ruler the default 1,200 gave 11,904 ms with
    a slam; auto reran at 1,700 and found 11,656 with none, in 17 s
    instead of 2.
  - `--record-ms MS` only raises the value: if `V` is under the ruler
    length over that time, auto mode starts above it and plain mode warns.
- **It runs to `--time` unless it converges.** A search whose ruler ends
  before the finish can never converge. Give it a goal:
  - `--goal-box x0 x1 y0 y1 z0 z1`: a grounded landing in the box ends a
    route like the finish does;
  - `--goal-rl`, `--goal-ammo N`: only with the launcher, or N rockets;
  - `--goal-speed V`: only at V ups or more. A goal priced by time alone
    hands over standing still (seen: 200 ups at a launcher pickup);
  - `--stall S`: stop once the best has not improved for S seconds. The
    77 search found 65,712 ms at 7 s and spent 46 s gaining 72 ms.
- **`--max-cross U`** drops states farther than U from the ruler. Without
  it a runner that fell into a reset net projects onto the clamped end of
  some far segment and becomes "the frontier" (seen: 89 into t6, t3, the
  pit, all scored as full progress).
- **Threads.** Each expansion's hop chains roll on the shared pool
  (`PUFFLING_THREADS`, default 8, at most 8) and merge in a fixed order:
  identical plans at any thread count. About 10x the old serial speed.
- **`--cut-tick` without `--cut-step 1000000` takes several roots.** The
  first cut is the tick you named; more follow every cut step of ruler
  arc. With more than one root the lattice only rolls the hop controller
  from each root ("windup N runs ... ms") and writes the best of those, or
  nothing when every windup prints `-1 ms`. It never searches. Kragle's 89
  segment was recorded as "exhausted" this way; searched properly it gave
  1.7 s. Always pass `--cut-step 1000000` with `--cut-tick`.
- **`--goal-health N`** adds a health floor to the goal, for handovers
  before a rocket jump or a stretch of hard landings.
- **The state key** (`src/latticekey.c`) buckets arc, cross-track, speed,
  heading, vz, grounded, haste, timer, water, the launcher, up to three
  rockets, and health in tens (saturated at 150). Include capabilities
  needed later, or a cheaper state without them wins the bucket (the
  launcher was missing, so searches that needed the rocket never kept one).
- **Fan width.** `--headings 31 --heading-range 150` explores widely. A
  narrow fan (`--headings 1..5 --heading-range 10`) follows the ruler
  closely and threads small targets such as item pickups that the wide fan
  steers around. Try both when a goal needs a precise path.
- **Searches are chaotic.** A handover a few units different changed a
  24 s section by 2-3 s. When one handover's search stalls, try three.
- **Plans are written with round-trip floats.** The old 4-decimal yaw
  could cross a 16-bit view angle, so a plan replayed a different run than
  the search found. If a rollout does not reach where the search said, check
  the writer first.

## Rulers

A ruler is the polyline the hops aim along and the arc the search counts.

- **Format.** `x y z clear [air]` per line; `# nav ruler` marks a nav
  ruler (it loads the field for the stitcher; the lattice skips it).
- **The finish extension.** The loader appends a segment from the last
  point to the finish trigger. Across a big map that chord passes near
  unrelated floors and scores them as progress. End a partial ruler with
  `# end`.
- **Teleports.** Put `# warp` before the destination point. The chord into
  it then has no arc and no projection, and points past it only count
  within 600 units (`STITCH_WARP_REACH`). Without it, a runner beside the
  chord scores the far section as progress (kragle's 78 north bar, 3,000
  units from 89).
- **Rulers from a plan.** `puffling ruler <bsp> --from-plan P.tas --out R`
  replays the plan and writes its line, one point every 64 ms
  (`--sample-ms`) from the start crossing to the finish, with `# warp`
  before each teleport destination. `--with-spawn` puts the spawn first,
  for a lattice that runs its own windup. The next search can beat a
  plan's own line: bull-highway's 18640 came from the 18832 plan's ruler.
  Add waypoints through items the route must take.
- **The self-ruler loop.** `just tas-iterate <map> <seed.tas>` runs that
  idea to a fixed point (`tools/iterate.sh`): ruler from the best plan,
  suffix lattice from cuts along it (`--h-speed auto`), `optim`, and keep
  the result only if the simulator says it is faster. When a round gains
  nothing it shifts the cuts half a step once, then stops. Rounds and
  times go to `build/plans/<map>/iterate/progress.tsv`. tatmt-s1 from
  11,656: 11,384 after one round, two minutes. Sim times; gate the best.

## arc and launch

- `arc --prefix P --prefix-ticks N --yaw Y --policies --box ...` sweeps
  jump timings from a real state and reports landings in a box. The box is
  a **grounded landing** box; a teleport landing counts.
- `arc --hop --strafe`: re-jump on every landing with the W+strafe gainer
  toward the yaw. The tool for a straight speed build to a takeoff (the
  kragle hall's 1,100-ups jump into the t7 net).
- `arc --fire 0 --jump1 0` with `--prefix-weapon 5 --prefix-weapon-from T`
  is the rocket jump from a grounded cut.
- `launch` places a runner at a speed instead of replaying a prefix. Its
  sweep stops after 160 moves, too short for a teleport and its landing.
  A placed speed is not a reachable state: "44 to 60 at 1,500 ups" was
  recorded as validated while the real state carried 1,297.

## Trigger contact

Teleports use the engine's contact test: a zero-length
`CM_TransformedBoxTrace` of the player box against the trigger model, as
`SV_EntityContact` does. The box overlap against brush bounds alone said
"touch" for a kragle run grazing net 11 by 0.4 units, one move before the
engine. A plan that grazes a trigger is still worth a look in the gate.

## Splicing at teleports

A teleport fixes the state, so the rows after it can be moved onto any
prefix that reaches the same net:

1. Find the teleport row in both plans' rollout CSVs (the position jumps).
2. New plan = the new prefix's rows `0..T_new` plus the old plan's rows
   from `T_old + 1`.
3. Roll it out and compare the movement rows after the teleport with the
   old plan shifted by `T_old - T_new`. Check health and inventory
   separately: they carry over, as do item respawn timers. Movers depend on
   the shifted clock. Identical teleport movement does not imply identical
   survival or future pickups.

On kragle, both splices (t7 into section 4 and the rocket) compared
identical over 2,000+ rows.

## Repairing a fast plan instead of re-searching it

A fast plan that fails late (death, a missed item, a reset net) is usually
worth more than any fresh search of the same section. Repair it:

1. Change the prefix as little as the fix needs (kragle: +2 degrees of yaw
   for 23 rows to take a health item 5 units away).
2. Append the old plan's remaining rows verbatim and roll out. A small
   state difference often stays on the old line for hundreds of rows.
3. Find the first row where the open-loop suffix leaves the line (a slam,
   a speed drop, a growing position offset).
4. Hand the lattice the last landing before that row, with a ruler sampled
   from the old plan's CSV from that point and `--cut-step 1000000`.

On kragle this turned a 52.7 s plan that died into 52,144 ms engine-valid,
where whole-section searches with the same health had stalled at 60-65 s.
A search from the first changed landing, 1,500 rows earlier, drifted off
the line and finished at 61 s.

## optim: improving a finished plan

Every `lattice --out P.tas` also writes `P.tas.hops`: the ruler, look, tick
cap, the prefix length, and one line per hop (heading offset, side, jump
mode). `puffling optim <bsp> --plan P.tas` reads it and hill-climbs it the
way bxt-rs's Half-Life optimizer does (`docs/research.md`): change one hop,
or shift 2-5 consecutive hops together, re-roll from the cached state
before the change, keep only strict improvements. The hop controller
regenerates every later tick, so a change does not break the rest of the
run the way an open-loop row edit does. About 5,000 tries a second.

- **Finish time** (default) tunes the hops near the end. A change far from
  the finish rarely pays on finish time, because every hop after it was
  tuned for the old state.
- **`--at-tick T`** maximizes ruler progress at move T instead (alive, with
  `--min-health`, within `--max-cross` of the ruler). Use it for a problem
  in the middle of a run: a wall hit, a pool, a corner. A wall hit costs
  distance here, where a time-to-box goal can reward it (landing on the
  wall is sooner than clearing it). Then hand the improved state to a short
  lattice search to the finish, and run finish-time `optim` on that.
- **Fragility** (touching a .5 rounding tie) is printed, not ranked. With
  the 0.02 margin nearly every long run touches one, and ranking by it let
  a candidate that went nowhere win. The snap model is exact now
  (`docs/cpm-physics.md`).
- **`--to-teleport`** ends at the seed's own next teleport and minimizes
  its move. A teleport fixes the movement state, so a prefix that reaches
  it sooner splices onto any validated tail (`Splicing at teleports`).
  Other teleports, such as a reset net back to the section start, do not
  count. Kragle's start-to-t7 prefix went from row 1,828 to 1,674 this way.
- **`--floor-depth U`** (progress mode, default 300) rejects a state with
  no floor within U straight below (a box trace with the player box). A
  run beside a ramp at floor height over the void passes the height check
  and still falls.
- **`--goal-ammo N`** as in the lattice: a lip goal that forgets the
  launcher otherwise counts a run that skipped it.
- **`--max-drop U`** (progress mode, default 250) rejects a state more than
  U below its ruler segment. Without it a run that flies over the void
  past a corner scores as progress and then falls into a reset net.
- A seed that does not finish (or reach its goal) alive is refused.
- A hop list's `prefix-ticks` counts plan rows (moves minus the 200 settle
  moves). After splicing a shorter prefix in front, subtract the shift.
- **A multi-root lattice's hop list replays.** The forked windup and cut
  searches all wrote the same `.hops` path, so the file held whichever
  child exited last, and `optim`'s seed died. Each child now writes its own
  and the parent keeps the chosen one. The children also write exact
  floats now; the 4-decimal copy the parent re-rolled could differ from
  the run the child found.
- **A merged plan's hop list ends in `suffix <plan> <cmd>`.** `optim`
  rolls the hops, then the archived commands, so it tunes the hops before
  the merge point while the tail stays fixed (see the archive below).

Kragle, all sim then engine: the late-section seed 52,392 ms went to
52,032 in 60 s, better than the 150 s lattice (52,144). The 48,608 ms route
came from the chain progress `optim` -> lattice -> finish `optim`.

## The plan archive and merge goals

`puffling archive <bsp> add P.tas...` replays each finished plan and
stores a state every 2 commands (`--every`) from the start crossing to the
finish in `build/plans/<map>/archive.tsv`, with a copy of the plan under
`archive/` named by its run time and content hash. Re-adding a plan
replaces its rows. `archive <bsp> list` prints each plan's fastest state;
with `--near x y r` (and `--min-speed V`) it prints every state there,
fastest run first, with the `steps` that `lattice --prefix <plan>
--cut-tick <steps> --cut-step 1000000` hands over at.

`lattice --archive auto` (or a path) adds merge goals, the LMPC safe set
of `docs/research.md`. A search state within `--merge-pos` (24 units) and
`--merge-vel` (40 ups) of an archived state, with the same ground flag,
replays that run's remaining commands open loop. A finish from that replay
counts like any other, priced at its real time. Each archived state is
replayed again only when a cheaper search state arrives. The output plan
is the hops plus the archived tail, and its hop list ends in `suffix`.
Reopt is skipped for a merged plan: it would change the state the tail
was verified from.

- The archive keys each state by the replay rules (`PUFFLING_POWERUPS`,
  `PUFFLING_LOCKSTEP`, `PUFFLING_NO_SETTLE`, gravity) and the BSP
  checksum. A lattice loads only the rows recorded under its own rules.
  The hop-controller switches do not split it.
- A merge finds a run only where a new prefix reaches an archived state
  sooner. On tatmt-s1 it found the archived 11,384 ms run after 49
  expansions (0.14 s). On bull-highway the 18,832 plan never reaches an
  18,640 state sooner (the closest is 16 ms later), so cuts on it merge
  into nothing faster. That is the right answer, not a failure.
- Archive every gated plan. The archive is what lets the next agent
  continue from the best states instead of starting over.

## Plans carry their rules

Every plan writer records the switches set in the process under a
`# puffling env v1` header (`# env PUFFLING_RAMP_JUMP=1`, `# gravity 750`;
the list is `planEnvNames` in `src/plan.c`). Every command that reads a
plan argument applies its header first. A recorded switch the process
lacks is set, with a note on stderr. A different value, a switch the
plan was made without, or another gravity is an error that names the fix.
`PUFFLING_ENV_ANY=1` replays anyway, for a deliberate comparison. Plans
without the header are not checked. The engine skips the comment rows.
This exists because `PUFFLING_RAMP_JUMP`, `PUFFLING_POWERUPS` and
`PUFFLING_LOCKSTEP` had to be repeated by hand for search, `optim` and the
gate, and a forgotten one re-rolled the hops under other physics.

## Asking questions of runs with SQL

Splits, plan-against-plan leads and slow segments are queries, not
scripts. `just tas-csv <map> <plan> <ruler>` writes the plan's rows and
contacts under `build/plans/<map>/csv/`. Rollout rows carry `run` (ms from
the start line, empty before it), `started`, `finished`, `speed`,
`grounded`, and `arc` and `cross` along the ruler. `contacts --csv` writes
every blocking contact with its class, loss and `pm`. `tools/sql.sh` (`just
tas-sql`) runs a query in `queries/` through DuckDB, with name=value pairs
as its variables:

| query | variables | answers |
|---|---|---|
| `splits` | `csv` (a glob), `step` | ms at every `step` units of arc, one column per plan, and the finish |
| `lead` | `a`, `b`, `step` | B minus A at each mark, what A gained or lost per segment, both speeds, the five worst segments |
| `slowest` | `csv`, `step`, `top` | one plan's segments by average speed, slowest first, with ground share |
| `contacts` | `csv`, `top` | wall, entity and graze contacts after the start, worst loss first |
| `profile` | `csv`, `top` | a Tracy export's zones by self time |

Compare plans only on CSVs made with the same ruler. The arc is the
running maximum, so a projection that jumps back does not move a split.
An inline query works too: `tools/sql.sh "SELECT ..." csv=...`. The
archive (`archive.tsv`, tab-separated) and the gate's `result.json` read
straight into DuckDB with `read_csv` and `read_json`. On bull-highway,
`lead a=<18640 csv> b=<18832 csv> step=2000` shows the 18640 plan losing
128 ms before arc 2000 and gaining it back by arc 6000.

## Profiling with Tracy

`just tas-profile <name> <puffling args>` builds `build/profile/` with
Tracy zones (`-DPUFFLING_TRACY=ON`), records a trace with `tracy-capture`
on port 8099 (Tracy's 8086 is the arena's TAS report server), exports it
with `tracy-csvexport` and prints the zones by self time. Nothing opens a
window. The default build has no Tracy code (`src/prof.h`).

- Zones: `hop roll`, `lattice expand`, `lattice roll` (the parallel part;
  its self time is the main thread waiting for the slowest worker),
  `lattice merge`, `optim roll`, `optim round`, `tbeam expand`. Plots:
  `lattice open`, `lattice states`, `lattice best`, `optim best`,
  `tbeam layer`. Worker threads are named `par N`.
- `PROFILE_HOT=1` adds a `simStep` zone: about 5 million calls in a 2 s
  lattice, a 17 MB trace. It splits a hop roll into movement and the hop
  controller's own logic.
- `pct` sums over threads, so it passes 100 on a parallel search.
- A forked fan or multi-cut search profiles only its parent. Profile one
  root (`--windup K`, or `--cut-tick N --cut-step 1000000`).
- tatmt-s1's auto-ruler lattice (2.1 s): 49,321 hop rolls at 235 us each
  carry the run; the main thread waits 147 ms (7%) on the slowest worker.
  With `PROFILE_HOT=1`, `simStep` is 76% of a hop roll and the controller
  between moves 24%.

## The engine gate

```
PUFFLING_RENDERER=opengl ./build/release/puffling gate --map build/data/<map>.bsp \
  --map-name <map> --gravity 800 --plan <plan> \
  --client build/odfe/quake3e.aarch64.app/Contents/MacOS/quake3e.aarch64 \
  --movement-data gamedata/movement --work build/gate-<name> --quick --tolerance 0.02
```

- Use OpenGL; the Vulkan client fails on this host with "Couldn't get a
  visual".
- The summary counts matched and divergent rows. Divergences can be local:
  list the divergent rows as ranges and look at the first one after any
  known sub-tolerance row (a 0.05-ups vz at a rocket row is followed by
  identical rows).
- The engine log is `native.log`; the per-command trace is
  `defrag/tas-inputs.csv`; the summary is `result.json`.
- A plan that diverges is engine-invalid from that row on, however close
  the numbers look. The engine snaps velocity to integers each frame, so a
  0.06-ups difference across a .5 boundary becomes a whole ups.

## Cost and profiling

- Measure before optimizing: on macOS, `sample <pid> 8 -file out.txt`
  during a run and read the "Sort by top of stack" list. The lattice was
  70% overhead (ruler scans, point contents, getenv) before this was done.
- The first nav or platform build for a parameter set is a minute and
  several GB. They are cached; a cache miss on every run is a bug.
- Never start a long search without a 15-second version of the same command
  first: it shows the root, the heuristic line and the expansion rate.

## Claims in older notes that were wrong

- "82 to 89 in 760 ms, validated": a sum of swept graph flights, never a
  rollout.
- "44 to 60 validated at 944 ms": only from a placed 1,500-ups state.
- "The diagonal (W+strafe) has no meaningful gain at speed": wrong; it is
  the straight-line gainer (`src/cpmact.h` said so until this was fixed).
- "--no-nav" in older commands did nothing before the option existed.
- Lattice frontiers from rulers without `# end` or `--max-cross` may be a
  fall projected onto a far segment.

## The beam's score sort overflows against dead states

`searchNodeScore` returns -1e9 for a dead state, and the int score is that
times 16, which saturates to INT_MIN. `cmpNode` (`src/search.c`) sorts by
`nb->score - na->score`, which overflows whenever one side is INT_MIN and
the other is 0 or more: the dead sort first, and the beam's cull
(`score <= -1e9`) then stops at the first candidate and keeps nothing.
Seen on bull-highway's loop windup: 11,264 live candidates, kept 0. The
loop windup scores its dead at -1e8 to avoid it. The default path still
has the bug; fixing the comparator may change existing beam outputs, so
it needs its own change and a byte check of the reference plans.

## Several windup roots deadlock the forked search

With more than one root from `latticeEntry` the lattice forks one search
per root (`src/lattice.c`, "One search per windup"). A loop windup runs
the beam's thread pool before that fork, and the children start without
their worker threads: eight children sat at 0% CPU for 16 minutes. Use
`--windup K` to build and search one band at a time.

## optim's progress mode re-rolled unset hops

In `--at-tick` mode the seed caches states only for the hops it rolled
before the scoring tick (`best.used`). `--to-hop` past that let a mutation
re-roll from an unset cache entry, and the climber accepted garbage
(steps and arc -349807008) and then failed its final replay. The mutation
range is now clamped to `best.used`; finish-time runs are unchanged.
