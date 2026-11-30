import csv, os, statistics, time

from astar_scheduler import Params, run, metrics
from annealing import anneal
from ga import genetic
from routes import ROUTES

# One planner, many trips: every route in routes.py at four departure times.
# A* gives the optimum for each trip; UCS and greedy are the uninformed / heuristic-only
# baselines; SA and both GA modes are scored by their gap to that optimum.
DEPARTURES = (6, 12, 18, 22)
SEEDS = range(5)
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "results", "benchmark.csv")


def timed(fn):
    t0 = time.perf_counter()
    r = fn()
    return r, (time.perf_counter() - t0) * 1000


def rest_stops(res, route):
    return [route[a[1]][0].split(",")[0] for a in res["actions"] if a[0] == "REST"]


def solve(route, hr, p):
    clk = hr * 4
    opt, t_a = timed(lambda: run(route, clk, p, "astar"))
    if opt is None:
        return None
    m = metrics(opt, route, clk, p)
    ucs = run(route, clk, p, "ucs")
    greedy = run(route, clk, p, "greedy")
    row = dict(depart=f"{hr:02d}:00", optimum=round(opt["cost"], 2), trip_h=m["T_total"],
               fatigue=round(m["S_fatigue"], 2), night_h=m["circ_hours"], rests=m["rests"],
               rest_at=" / ".join(rest_stops(opt, route)), astar_ms=round(t_a, 2),
               astar_nodes=opt["expanded"], ucs_nodes=ucs["expanded"],
               ucs_same_cost=abs(ucs["cost"] - opt["cost"]) < 1e-9,
               greedy_gap=round(100 * (greedy["cost"] / opt["cost"] - 1), 1),
               astar_legal=m["compliance"] == 100.0)
    methods = (("sa", lambda sd: anneal(route, clk, p, seed=sd)),
               ("ga_repair", lambda sd: genetic(route, clk, p, "repair", seed=sd)),
               ("ga_penalty", lambda sd: genetic(route, clk, p, "penalty", seed=sd)))
    for name, fn in methods:
        runs = [timed(lambda: fn(sd)) for sd in SEEDS]
        legal = [r for r, _ in runs if r is not None and metrics(r, route, clk, p)["compliance"] == 100.0]
        costs = [r["cost"] for r in legal]
        row[f"{name}_legal"] = f"{len(legal)}/{len(runs)}"
        row[f"{name}_hits"] = sum(abs(c - opt["cost"]) < 1e-9 for c in costs)
        row[f"{name}_gap"] = round(100 * (statistics.mean(costs) / opt["cost"] - 1), 2) if costs else None
        row[f"{name}_ms"] = round(statistics.median(t for _, t in runs), 1)
    return row


if __name__ == "__main__":
    p = Params()
    rows = []
    for name, route in ROUTES.items():
        print(f"\n=== {name} | {route[-1][1]} mi | {len(route) - 2} candidate stops ===")
        print(f"{'Depart':<8}{'Optimum':>8}{'Trip h':>8}{'Night h':>8}  {'A* rests at':<34}"
              f"{'A* ms':>7}{'SA gap':>8}{'GA-r gap':>9}{'GA-p gap':>9}")
        for hr in DEPARTURES:
            r = solve(route, hr, p)
            if r is None:
                print(f"{hr:02d}:00   no legal schedule (needs the 34-hour restart)")
                continue
            r = dict(route=name, miles=route[-1][1], stops=len(route) - 2, **r)
            rows.append(r)
            print(f"{r['depart']:<8}{r['optimum']:>8.2f}{r['trip_h']:>8.2f}{r['night_h']:>8.2f}  "
                  f"{(r['rest_at'] or '-'):<34}{r['astar_ms']:>7.1f}{r['sa_gap']:>7.2f}%"
                  f"{r['ga_repair_gap']:>8.2f}%{r['ga_penalty_gap']:>8.2f}%")

    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    with open(OUT, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)

    n, runs = len(rows), len(rows) * len(SEEDS)
    print(f"\n=== SUMMARY: {n} trips ({len(ROUTES)} routes x {len(DEPARTURES)} departures) ===")
    print(f"A* legal on {sum(r['astar_legal'] for r in rows)}/{n} trips; "
          f"UCS matched A*'s cost on {sum(r['ucs_same_cost'] for r in rows)}/{n}")
    print(f"A* time: median {statistics.median(r['astar_ms'] for r in rows):.1f} ms, "
          f"max {max(r['astar_ms'] for r in rows):.1f} ms; nodes expanded vs UCS: "
          f"{sum(r['astar_nodes'] for r in rows):,} vs {sum(r['ucs_nodes'] for r in rows):,}")
    print(f"Greedy: mean gap {statistics.mean(r['greedy_gap'] for r in rows):.1f}%, "
          f"worst {max(r['greedy_gap'] for r in rows):.1f}%")
    for key, label in (("sa", "SA"), ("ga_repair", "GA (repair)"), ("ga_penalty", "GA (penalty)")):
        legal = sum(int(r[f"{key}_legal"].split("/")[0]) for r in rows)
        hits = sum(r[f"{key}_hits"] for r in rows)
        found = sum(r[f"{key}_hits"] > 0 for r in rows)
        print(f"{label:<13} legal {legal}/{runs} runs; hit optimum in {hits}/{runs} runs, "
              f"on {found}/{n} trips at least once; mean gap "
              f"{statistics.mean(r[f'{key}_gap'] for r in rows):.2f}% "
              f"(worst trip {max(r[f'{key}_gap'] for r in rows):.2f}%); "
              f"median {statistics.median(r[f'{key}_ms'] for r in rows):.0f} ms")
    print(f"Results written to {os.path.relpath(OUT)}")
