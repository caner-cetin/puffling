# df_cpma3x-4 trigger gates

The two micro-gates for the room and course teleporters, at 32 ms CPM
with the oDFe double trace (`build/engine-cm/puffling`). Both run with
`PUFFLING_NO_SETTLE=1`, `--place`, `--quick` and
`--tolerance 0.15`, because `placeplayer` reports z 0.1 higher than the
requested origin.

## The trigger-bound fix

`sim.c` used the BSP model header bounds for `trigger_teleport` and
`trigger_push`. The engine's `SV_EntityContact` traces the trigger brush
itself, and on this map the two differ: teleporter 3's header ends at
z -751 while its brush ends at -736. The sim fired four moves late.

The trigger brushes are translucent water in the BSP (`0x20000020`, the
game sets `CONTENTS_TRIGGER` on the entity, not the brush), and the BSP
model leaf can point at a solid under-brush instead. `simModelTriggerBoxes`
(shim.c) returns each trigger-content brush that overlaps the model
header and keeps the header as one box when none does. `simFindGameTriggers`
uses the boxes for teleports and pushes, and the touch loops test them
one at a time: teleporter 2's east and west brushes leave the centre
x 192..512 open over the south ramp, so a union would fire in the gap.
The timer triggers still use `CM_ModelBounds`.

## Teleporter 0: the room pad

Plan `cpma3x-4-teleport-0.tas`, spawn `352 -470 -679.88` yaw 90, run
north into `x 291..413, y -413..-291, z -705..-535`.

    PUFFLING_NO_SETTLE=1 ./build/engine-cm/puffling gate --map build/data/df_cpma3x-4.bsp \
      --map-name df_cpma3x-4 --place --tolerance 0.15 \
      --plan build/data/cpm/cpma3x-4-teleport-0.tas --quick --work /tmp/teleport0-gate

Measured: **24 matched, 0 divergent, VALIDATION PASS**. The engine CSV
row is `352.00 32.00 -655.00`, velocity `0 400 0`, yaw `90.000`.

## Teleporter 3: the pit pad

Plan `cpma3x-4-teleport-3.tas`, spawn `352 -880 -679.88` yaw 270, run
south off the pit edge into `x -64..768, y -1536..-896, z -768..-736`.

Measured: **13 matched, 1 divergent**. The divergence is the pit-lip
fall one move before the teleport:

    engine  y -1006.45 z -713.51
    sim     y -996.21  z -706.45

The teleport row itself is the same in both: `352.00 32.00 -655.00`,
velocity `0 400 0`, yaw `90.000`. The one move is the fall off the room
floor edge, not the trigger. The gate ends before the post-teleport view
turn, which the sim and the engine express differently.

## Regressions

    ./build/release/puffling rollout build/data/tatmt-s1.bsp build/plans/tatmt-s1-14368.tas
    run time: 14368 ms

    ./build/engine-cm/puffling rollout build/data/tatmt-s1.bsp build/plans/tatmt-s1-cpm-15808.tas
    run time: 15808 ms

    # The 32 ms plans above are historical; the current suite is:
    just tas-test
