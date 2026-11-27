# Reading a map before routing it

A search can only find what its ruler, its goal and its action set allow.
Most lost weeks on this project came from searching a map that nobody had
read: a skip nobody knew existed, a wall nobody traced, an item count
nobody checked. Do this first, write the answers down in `data/<map>.md`,
and only then search.

## The questions to answer

1. **Where are the start and finish, and where is the spawn?**
   `puffling info <bsp>`. The start trigger may float over a pit; the
   lattice then hands over on the last floor before it.
2. **What entities exist?** `puffling entities <bsp>` prints every
   teleport, mover, item, hurt volume, push pad and timer trigger, with the
   brush boxes from the model's own leaf brushes. `PUFFLING_VERBOSE=1
   puffling info` also lists them.
3. **Where does each teleport go, and what is it for?** See below. This is
   where the big shortcuts are.
4. **Which volumes are closed?** A section that looks open on a top view
   may be a box. Trace it (below).
5. **What items are there, how many, and with what count?** Weapons give
   their `count` as ammo on every touch; haste lasts its `count` in
   seconds. Several pickups of one weapon in a row mean several shots.
6. **What does the record imply?** Divide your route's length by the
   record time. If that average speed is close to the speed your plans
   reach, the gap is the route. If it is far above, the gap is speed. Do
   this before any search (see the method in `PLAYBOOK.md`).

## Teleports are the map's structure

DeFRaG run maps put a `trigger_teleport` net under each section's pit. A
fall sends the runner to the start of that section: it is a reset, a
respawn point. The nets' destinations are therefore the starts of the
sections, in order.

That makes them shortcuts too:

- **A net that belongs to a later section, reachable from an earlier one,
  skips everything in between.** On kragle the 78 hall's north edge sits
  beside the t7 net of section 4: a 1,100-ups jump north skips section 3
  entirely (13 s).
- **Falling into the current section's own net** is how a section ends on
  many maps: the net's destination is the next section's start.
- **The movement state is fixed:** position, 400 ups along the destination
  yaw, the view yaw, `pm_time` 160. Health, ammo and item respawn timers
  carry over. Check them when splicing a tail, together with mover phase.

For each net write down: its trigger boxes, its destination, which section
it resets, and which earlier floors could fall or jump into it. A fall
needs horizontal reach before the net's z band: with a jump's 270 ups up,
the time to drop `h` units is `(270 + sqrt(270^2 + 1600 h)) / 800` seconds,
and the speed needed is the horizontal distance over that time.

## Re-measure every "impossible" gap at the speed you now reach

Thresholds in the notes are measured at the speed and landing point of the
day. Kragle's lip-to-77 jump was "impossible, 1,770 ups needed" for weeks;
once the 89 segment reached the lip at 1,727 ups, a plain jump landed on
77's north tip, 3 units inside the floor, and the rocket jump (and its 50
damage, and the health detours it forced) dropped out of the route: 3.5 s.
After any segment gets faster, re-run `arc` for each gap after it before
assuming the old technique.

## Walls and enclosures

The top view shows floors, not walls. Sections are often closed boxes.
Trace before believing a fall or a jump is open:

```
puffling trace <bsp> x0 y0 z x1 y1 z      # a line; prints fraction, end, normal
puffling probe <bsp> x y [z]              # the floor under a point
puffling brushes <bsp> x0 y0 z0 x1 y1 z1  # every brush in a box, with planes
```

Sweep a few x values and z heights. A fraction below 1 at the same y for
every x and z is a wall the full width of the section (kragle's section 1
is walled at y -9920 and x 1024, so its south pit cannot reach the t9 net).

## Floors and the platform graph

`puffling platforms <bsp> --report F.md --top F.png` lists every floor,
its bounds, its height and the flights between floors. The first build is
about a minute and 443 MB on a big map and is cached under
`.cache/platforms/`. The graph's flight times are **graph estimates**: a
sum of swept flights from sampled edge sites at sampled speeds. They are
not a plan. Confirm any edge from the real prefix state with `arc` before
calling it a route link.

`puffling view <bsp> --top F.png --box x0 y0 x1 y1 --zmin Z --zmax Z
--scale U --csv plan.csv` draws one area's floors with a plan's track on
it. Use it to see a section's shape (a U-shaped hall, a column, a catwalk)
before writing a ruler.

## Items

`puffling entities` prints each item's origin and `count`. Touching uses
`BG_PlayerTouchesItem`: x -50..+44, y and z within 36 of the item origin.
A suspended item 24 units above the floor is reachable from a grounded
runner. A row of items 128 apart needs a run along the row to take them
all; a line across the row takes one.

## The nav field and its limits

`puffling nav <bsp>` builds a Recast field and a cost-to-go to the finish.
It is world-only: movers are not floors in it, and a teleport pad that no
floor touches adds no edge unless `--pads` is given. Its launch edges are
flights at a ladder of speeds from sites it chose, so a link that needs
2,000 ups is drawn even when no state reaches 2,000 there. Read its ruler
as a line, not as a plan. The first build per parameter set takes about a
minute and 3 GB; it is then cached under `.cache/nav/`.

## What to write down

`data/<map>.md` for each routed map, with:

- the entity table: teleports (boxes, destination, which section), movers,
  items with counts, hazards;
- the sections in order, with their floors and the nets under them;
- every skip tested, with the command and the threshold speed, including
  the ones that failed and why (walls, speed);
- the current best plan: path, sim time, gate result, a per-segment table
  with time, distance and average speed;
- what is blocked and the exact numbers.
