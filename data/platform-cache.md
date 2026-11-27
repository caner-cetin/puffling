# Platform graph and sweep cache

`platforms` builds the standing grid, the platform graph and, with
`--sweep`, the 639k flight sweep. On kragle-funrun that is 5,004,948
cells, 1,255,967 sites and 639,656 flights. The first run paid 62 s of
build and sweep. The cache makes the later runs load the same graph.

The cache is one file per BSP and parameter set under `.cache/platforms`.
It is keyed by the BSP checksum, cell size, air constants, wall-turn
settings, the nav switch, the sweep flag and the compile-time flight
ladder, headings and modes. The format is 4; changing any of those inputs
changes the file name, and an old file is simply not opened.

## Layout

The header is followed by the key and then page-aligned sections, hot
data first:

| section | contents |
|---|---|
| header, key | magic, format 4, checksum, counts, section offsets |
| edges | the swept platform edges, 313 pairs |
| flights | every rolled flight |
| sites | route nodes |
| siteFaces, siteFaceStart | wall faces per site |
| faces, faceSamples | wall planes and probes |
| plats | platform summary |
| colStart, cells, nb | the standing grid and its neighbours |
| hazardZ | hazard floors for the pictures |

The flights are copied into malloc after the map. A later route or chain
may ask for a flight the sweep did not roll, and the memo table must be
able to append it. The other arrays stay read-only in the mapping.

## Read path

The file is opened read-only and mapped with `MAP_SHARED`. The header,
checksum and key are validated before any array offset is trusted. The
load asks the kernel to read the file with `F_RDADVISE`, in chunks because
the count is a 32-bit int, then `mmap` and `madvise(MADV_WILLNEED)`.
The chain and route call `platCacheAdvise(..., 1)` for `MADV_RANDOM`
before their random walk; the linear report pass can ask for
`MADV_SEQUENTIAL`. The small nav cache stays file-backed and untouched.

## Write path

The sections are written sequentially, with each section aligned to 4096
bytes, and the header is rewritten at offset zero with the final offsets.
The file is renamed into place atomically. There is no `fsync`: a lost
cache is rebuilt, not repaired, and the rename keeps readers from seeing a
partial file.

## Measurements

On the M4, kragle-funrun, 443 MB cache:

| run | wall | page reclaims | page faults | max RSS |
|---|---:|---:|---:|---:|
| first, build + sweep + write | 62.2 s | | | |
| warm, `--sweep --report` | 0.87 s | 1,143 | 27,929 minor | 466 MB |
| chain from the 77 landing | 90.6 s | 765,708 | 10 | 2.8 GB |

A cold purge was not available without root on this machine, so the cold
figure is the first build. The warm load's faults are mapping the file's
existing pages; the search itself did not add major faults. The 2 MB
superpage copy was not adopted: the file-backed load is already under a
second and the chain's search, not the load, dominates. The BSP is 6 MB
and stays in the OS page cache for the collision model.

The seed chain from the 77 landing stopped after four edges because the
coarse 313-edge sweep has no complete path to platform 58. The per-flight
hop refinement is fast (0.48 s for 32 x 20) but only changes 55 ticks,
because the 582 and 698 ups losses are ground-run wall contacts, not
flight timing.
