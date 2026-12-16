# Packed Roads, Dial Buckets

[![owner](https://img.shields.io/badge/owner-RizQ2023-blue)](https://github.com/RizQ2023)
[![repo](https://img.shields.io/badge/repo-packed--roads--dial-green)](https://github.com/RizQ2023/packed-roads-dial)
[![make.fun referral](https://img.shields.io/badge/make.fun-mpt45z64-purple)](https://make.fun/?ref=mpt45z64)

Multi-source shortest paths for up to 32 road maps, built for raw CPU
speed in pure Python 3.13 stdlib. Every integer is parsed in one pass
by the C JSON scanner, roads and heap entries are packed into single
ints so the C heap compares plain ints, and small-weight maps switch
to Dial's circular bucket ring to drop the heap log factor. Locally it
runs about 25% faster than a packed-heap variant with map(int) parsing
and roughly a third faster than a tuple-heapq reference on synthetic
profiles mirroring the hidden tests.

Run `python3 -P -s main.py`: it reads the single `/input/<id>.in`
file (or `MAKEFUN_INPUT_DIR`) and writes `/output/<id>.out` (or
`MAKEFUN_OUTPUT_DIR`), one `<reachable> <distance-sum>` line per map.
With no input directory it reads stdin and writes stdout instead.
