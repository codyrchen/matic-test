"""How long does planning take? Python reference vs the C++ port, on real
end-of-clean states, at 3 cm and at Matic's stated 1.5 cm map precision.

    python bench_latency.py

Run it on an idle machine. Writes results/latency.md.
"""
import os
import platform
import tempfile
import time
from dataclasses import replace

import numpy as np

from sim.config import CELL_M, Params
from sim.geometry import Space
from sim.planner import Run
from sim.revisit import plan_revisit
from sim.world import generate
from tests import cpp_io

P = replace(Params(), tau=0.05)
have_cpp = cpp_io.build() is not None
py, c3, c15, meta = [], [], [], []
tmp = tempfile.mkdtemp()
for seed in range(20):
    w = generate(seed)
    r = Run(w)
    r.main_pass()                                    # state at the end of a clean
    t0 = time.perf_counter()
    sp = Space(r.known_occ, w.dock)                  # config space + reachability
    t1 = time.perf_counter()
    plan = plan_revisit(r.known_occ, r.believed, r.pos, w.dock, P, elapsed_s=r.time_s, space=sp)
    t2 = time.perf_counter()
    py.append(((t1 - t0) * 1e3, (t2 - t1) * 1e3))
    meta.append((w.static.size, sp.cleanable.sum() * CELL_M ** 2, len(plan)))
    if not have_cpp:
        continue
    path = os.path.join(tmp, "p.bin")
    cpp_io.write_problem(path, r.known_occ, r.believed, r.pos, w.dock, P, r.time_s)
    _, s_ms, p_ms = cpp_io.run(path, repeats=5)
    c3.append((s_ms, p_ms))
    # Same home on a grid twice as fine: every cell becomes 2 x 2.
    up = lambda a: np.kron(a, np.ones((2, 2), dtype=bool))
    # The dock sits as close to a wall as the turning disc allows, and that
    # disc is 2 cm larger at this resolution, so nudge it away from the wall.
    for off in [(k, j) for k in range(0, 13, 2) for j in (0, -6, 6)]:
        dock = (2 * w.dock[0] + off[0], 2 * w.dock[1] + off[1])
        cpp_io.write_problem(path, up(r.known_occ), up(r.believed), (2 * r.pos[0], 2 * r.pos[1]),
                             dock, P, r.time_s, scale=2)
        try:
            _, s_ms, p_ms = cpp_io.run(path, repeats=3)
            c15.append((s_ms, p_ms))
            break
        except RuntimeError:
            continue

row = lambda name, a, k: f"| {name} | {np.median(a[:, k]):.1f} ms | {a[:, k].max():.1f} ms |\n"
py, m = np.array(py), np.array(meta)
out = (f"Planner latency on {len(py)} end-of-clean states, one core, "
       f"{platform.processor() or platform.machine()}. C++ built with g++ -O2.\n\n"
       "| Step | Median | Worst |\n|---|---|---|\n"
       + row("Python, 3 cm grid: build config space", py, 0)
       + row("Python, 3 cm grid: plan revisit pass", py, 1))
if c3:
    c3, c15 = np.array(c3), np.array(c15)
    out += (row("C++, 3 cm grid: build config space", c3, 0)
            + row("C++, 3 cm grid: plan revisit pass", c3, 1)
            + row(f"C++, 1.5 cm grid ({len(c15)} homes): build config space", c15, 0)
            + row(f"C++, 1.5 cm grid ({len(c15)} homes): plan revisit pass", c15, 1))
    out += (f"\nC++ vs Python, planning step, 3 cm: {np.median(py[:, 1]) / np.median(c3[:, 1]):.0f}x faster (median).\n")
out += (f"\nGrid: {m[:, 0].mean() / 1e3:.0f}k cells mean at 3 cm ({4 * m[:, 0].mean() / 1e3:.0f}k at 1.5 cm); "
        f"{m[:, 1].mean():.0f} m2 cleanable; {m[:, 2].mean():.0f} gaps planned per home.\n"
        "The 1.5 cm rows time the same homes upsampled 2x with the robot at 19 x 16 cells "
        "and a 7-cell head; they measure speed only, not plan quality.\n")
open("results/latency.md", "w").write(out)
print(out)
