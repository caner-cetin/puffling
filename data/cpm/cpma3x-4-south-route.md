# df_cpma3x-4: the south pit jump and the gated prefix

The finish room's legal entrance is the south gap and the pit jump, not
the west/east window slots. The south platform (brush 93, x 224..480,
y -1536..-1472, top -704) sits south of the 576-unit pit. The room floor
is north of the pit at y -880..-896. A run at 900 ups north from the
platform clears the pit and lands on the room floor.

## The gated prefix

`build/data/cpm/cpma3x-4-prefix.tas` is the lattice plan from the map spawn,
double trace, `--time 120 --bucket 0.5 --headings 21`. 417 rows, 467
moves, plan sha256 `bab60acdc143fac870c805414a50aac5151af3069ed6dd6a2d18dc65bd446982`.
It ends airborne above the room at 327.661 -760.346 -266.288, yaw
-121.377, velocity -194 -514 486, jump window 400, pmflags 34, pmtime
154, 549 ups.

The gate: 417 of 417 moves matched, 0 divergent, VALIDATION PASS. 467
sim steps, 14.944 s, 21 jumps, max speed 1036.5. Contacts: 34 floor,
22 step, 6 wall, 6 graze, 6 slams, 2487 ups lost. Demo
`/private/tmp/full-frontier-gate/defrag/demos/tas.dm_68`.

`puffling state <bsp> <plan>` writes the prefix's end state in the
`stitch --from-state` line.

## The drop from the prefix is blocked

The release fall from 327.7 -760.3 -266.3 to the room floor at -703.88
passes through the room's ceiling. The prefix is above the ceiling slab,
not over a shaft.

    probe x y -380, x 280..380, y -800..-720: starts in solid

The room floor at y -760 is -703.88, but the slab above it at z -408..-400
is solid across the prefix's x/y. The finish trigger at y -577..-559 is
183 units north and 414 below, with no opening between. A fall from the
prefix lands on the upper level at about z -312, not on the room floor.

## The platform speed

The pit jump segment is `build/data/cpm/cpma3x-4-pit-finish.tas`. It starts on
the platform at y -1490 with 900 ups, jumps the 576-unit pit, lands on
the room floor at y -885.20, z -679.87, and ends at y -569.94, inside the
finish trigger. The sim rolls 50 moves, 31 floor contacts, 0 wall, 0
slams. The engine cannot place-gate it: `placeplayer` runs the flight
during its wait.

The northward approach does not build 900 ups on the platform:

- `puffling flat` from 352 -1500 facing 0: the beam reaches 472.6 ups after
  200 ticks, grounded 0; the fixed strafe base advances 851.5 at 112 ups.
  The platform is 256 wide and 64 long, not enough straight run-up.
- `tbeam` from 352 -1500 with a pit line, width 2048, 250 ticks: no
  terminal; the leader stalls at 465 -1461, speed 1, at the pit edge.
- `tbeam` from the south ramp top 352 -1800 -480 with the same pit line:
  no terminal; the leader stalls at 465 -1463, speed 1.

The 900 ups flight from the room (y -890 to -1450) is the southward
direction, with the room floor's 608-unit run-up. That is the room exit,
not the finish approach.

## Teleporter 2's gap

Teleporter 2 is two brushes, x 512..1344 and x -640..192, both
y -2048..-800, z -400..-384. They leave the centre x 192..512 open,
which is the strip over the south ramp. The sim used to union a
teleporter's brushes into one box, so it teleported a runner in that gap
and the nav marked the ramp approach transient. `simModelTriggerBoxes`
keeps each trigger brush separate; `simTeleport` and `simPush` carry the
box list and the touch loops test them one by one. The nav's teleport
edges do the same. Teleporter 0 still gates 24 of 24 moves.

## The open connection

The nav finish field covers the ramp, platform, pit and room (9753 of
188135 floors), but the upper level at 352 -1400 -336 is not in it. The
stitcher along the south line reaches the platform and stops at
329.5 -1455.3, speed 0, arc 695 of 1873. The missing nav edge is the
drop from the upper level to the south ramp. The 900 ups pit jump is the
next problem after that.
