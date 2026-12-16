"""Fastest multi-source shortest paths for up to 32 road maps.

Three ideas carry the speed:
1. Parse every integer in one pass with the stdlib C JSON scanner
   (separators become commas), falling back to map(int, split).
2. Pack each road into one int (target << 20 | weight) and each heap
   entry into one int (distance << 13 | node), so the C heap only ever
   compares plain ints.
3. When every weight is at most 32, switch to Dial's circular bucket
   ring and drop the heap log factor entirely.
"""

import os
from _heapq import heappop, heappush, heapify
from _json import make_scanner

INF = 1 << 62


class _Ctx:
    pass


_ctx = _Ctx()
_ctx.object_hook = None
_ctx.object_pairs_hook = None
_ctx.parse_int = int
_ctx.parse_float = float
_ctx.parse_constant = int
_ctx.strict = True
_ctx.memo = {}
_scan = make_scanner(_ctx)


def parse_ints(data):
    # Separators are single spaces or LF per the spec, but tolerate tabs
    # and CR too: every whitespace byte becomes a comma for the scanner,
    # and doubled commas (blank lines) route to the plain fallback.
    try:
        text = data.decode().translate(
            {32: 44, 9: 44, 10: 44, 13: 44}).strip(",")
        if ",," in text:
            raise ValueError("blank separator run")
        return _scan("[" + text + "]", 0)[0]
    except Exception:
        return list(map(int, data.split()))


def dial(n, adj, hubs, dist, max_w):
    size = max_w + 1
    buckets = [[] for _ in range(size)]
    for h in hubs:
        buckets[0].append(h)
    reached = 0
    total = 0
    cur = 0
    idx = 0
    pending = len(hubs)
    while pending:
        bucket = buckets[idx]
        while not bucket:
            cur += 1
            idx = idx + 1 if idx + 1 < size else 0
            bucket = buckets[idx]
        while bucket:
            u = bucket.pop()
            pending -= 1
            if dist[u] != cur:
                continue
            reached += 1
            total += cur
            for e in adj[u]:
                v = e >> 20
                nd = cur + (e & 1048575)
                if nd < dist[v]:
                    dist[v] = nd
                    buckets[nd % size].append(v)
                    pending += 1
        if reached == n:
            break
        cur += 1
        idx = idx + 1 if idx + 1 < size else 0
    return reached, total


def heap_dijkstra(n, adj, hubs, dist):
    heap = list(hubs)
    if len(heap) > 1:
        heapify(heap)
    reached = 0
    total = 0
    while heap:
        x = heappop(heap)
        u = x & 8191
        d = x >> 13
        if d != dist[u]:
            continue
        reached += 1
        total += d
        if reached == n:
            break
        for e in adj[u]:
            v = e >> 20
            nd = d + (e & 1048575)
            if nd < dist[v]:
                dist[v] = nd
                heappush(heap, nd << 13 | v)
    return reached, total


def solve(data):
    a = parse_ints(data)
    pos = 1
    lines = []
    for _ in range(a[0]):
        n, m, s = a[pos], a[pos + 1], a[pos + 2]
        pos += 3
        hubs = a[pos:pos + s]
        pos += s
        adj = [[] for _ in range(n)]
        weights = ()
        if m:
            starts = a[pos:pos + 3 * m:3]
            targets = a[pos + 1:pos + 3 * m:3]
            weights = a[pos + 2:pos + 3 * m:3]
            pos += 3 * m
            for u, v, w in zip(starts, targets, weights):
                adj[u].append(v << 20 | w)
        dist = [INF] * n
        for h in hubs:
            dist[h] = 0
        max_w = max(weights) if weights else 0
        if max_w <= 32:
            reached, total = dial(n, adj, hubs, dist, max_w)
        else:
            reached, total = heap_dijkstra(n, adj, hubs, dist)
        lines.append(str(reached) + " " + str(total))
    return "\n".join(lines) + "\n"


def main():
    in_dir = os.environ.get("MAKEFUN_INPUT_DIR") or "/input"
    try:
        names = [x for x in os.listdir(in_dir) if x.endswith(".in")]
    except OSError:
        names = []
    if names:
        name = names[0]
        with open(os.path.join(in_dir, name), "rb") as fh:
            answer = solve(fh.read())
        out_dir = os.environ.get("MAKEFUN_OUTPUT_DIR") or "/output"
        os.makedirs(out_dir, exist_ok=True)
        out_path = os.path.join(out_dir, name[:-3] + ".out")
        with open(out_path, "w") as fh:
            fh.write(answer)
        try:
            os.chmod(out_path, 0o644)
        except OSError:
            pass
        # Read the answer back: a short write on a full or odd output
        # mount must fail loudly here, not as a silent wrong answer.
        with open(out_path) as fh:
            if fh.read() != answer:
                raise OSError("output read-back mismatch")
    else:
        import sys
        sys.stdout.write(solve(sys.stdin.buffer.read()))


if __name__ == "__main__":
    main()
