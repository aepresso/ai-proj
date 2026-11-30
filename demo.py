import sys, time
from datetime import datetime

from astar_scheduler import Params, run, metrics, print_schedule
from annealing import anneal
from ga import genetic
from routes import ROUTES

# Live demo: plan one trip with all three methods.
#   python3 demo.py                      list the routes
#   python3 demo.py seattle 22:00        plan Seattle -> Los Angeles leaving at 22:00
#   python3 demo.py atlanta 06:00 3      same, with fatigue weight lambda = 3


def timed(fn):
    t0 = time.perf_counter()
    r = fn()
    return r, (time.perf_counter() - t0) * 1000


if __name__ == "__main__":
    if len(sys.argv) < 2:
        print("Routes:")
        for name, route in ROUTES.items():
            print(f"  {name:<42}{route[-1][1]:>6} mi")
        print('\nUsage: python3 demo.py <part of a route name> [HH:MM] [lambda]')
        sys.exit()

    matches = [n for n in ROUTES if sys.argv[1].lower() in n.lower()]
    if not matches:
        sys.exit(f"No route matches '{sys.argv[1]}'. Run python3 demo.py to list them.")
    name, route = matches[0], ROUTES[matches[0]]
    hh, mm = map(int, (sys.argv[2] if len(sys.argv) > 2 else "06:00").split(":"))
    p = Params(lam=float(sys.argv[3])) if len(sys.argv) > 3 else Params()
    clk = hh * 4 + mm // 15
    depart = datetime(2026, 9, 27, hh, mm)

    print(f"\n{name} | {route[-1][1]} mi | {len(route) - 2} candidate stops | "
          f"depart {depart:%a %H:%M} | lambda = {p.lam}")
    opt, t = timed(lambda: run(route, clk, p, "astar"))
    if opt is None:
        sys.exit("No legal schedule: this trip needs the 34-hour restart.")
    m = metrics(opt, route, clk, p)
    print("\nA* schedule (optimal):")
    print_schedule(m, depart)
    print(f"\n   Trip {m['T_total']:.2f} h | night driving {m['circ_hours']:.2f} h | "
          f"fatigue-related cost {m['S_fatigue']:.2f} | total cost {opt['cost']:.2f}")
    print(f"   {opt['expanded']:,} nodes expanded in {t:.1f} ms | "
          f"independent HOS check: {'PASSED' if m['compliance'] == 100.0 else 'FAILED'}")

    print(f"\n{'Method':<14}{'Cost':>8}{'Gap':>8}{'Time':>10}  HOS check")
    print(f"{'A*':<14}{opt['cost']:>8.2f}{'0.0%':>8}{t:>8.1f}ms  PASSED")
    for label, fn in (("SA", lambda: anneal(route, clk, p, seed=0)),
                      ("GA repair", lambda: genetic(route, clk, p, "repair", seed=0)),
                      ("GA penalty", lambda: genetic(route, clk, p, "penalty", seed=0))):
        r, t = timed(fn)
        ok = r is not None and metrics(r, route, clk, p)["compliance"] == 100.0
        gap = f"{100 * (r['cost'] / opt['cost'] - 1):.1f}%" if r else "-"
        print(f"{label:<14}{(r['cost'] if r else float('nan')):>8.2f}{gap:>8}{t:>8.1f}ms  "
              f"{'PASSED' if ok else 'FAILED'}")
