import math, random, statistics, time
from datetime import datetime

from astar_scheduler import (ROUTE, DAY, STEP_H, SPEED_MPH, BREAK_STEPS, REST_STEPS,
                             LIM_BREAK, LIM_DRIVE, LIM_WINDOW, LIM_WEEK,
                             Params, drive_fatigue, run, metrics, print_schedule)
from annealing import PASS, BREAK, REST, decode, initial_plan, anneal

# A chromosome is the same decision vector SA uses: one gene per intermediate stop
# (route[1] .. route[-2]), each gene PASS, BREAK or REST. Two ways to handle HOS rules:
#   "repair"  - a gene that makes the schedule illegal is changed to the first legal
#               choice at that stop (PASS, then BREAK, then REST), so every individual is legal
#   "penalty" - illegal schedules are kept and scored cost + PENALTY x hours over the limits
PENALTY = 50.0


# ---------------------------------------------------------------- fitness
def repair(genes, route, depart_clk, p):
    """Left-to-right repair. Returns (legal genes, actions, cost) or None if no repair exists."""
    full = decode(genes, route, depart_clk, p)
    if full is not None:
        return list(genes), full[0], full[1]
    fixed = []
    for i, g in enumerate(genes):
        for dec in (g,) + tuple(d for d in (PASS, BREAK, REST) if d != g):
            if decode(fixed + [dec], route[:i + 3], depart_clk, p) is not None:
                fixed.append(dec)
                break
        else:
            return None
    acts, cost = decode(fixed, route, depart_clk, p)
    return fixed, acts, cost


def penalized(genes, route, depart_clk, p):
    """Replay the genes WITHOUT enforcing HOS limits; count hours over each limit.
    For a legal schedule the cost equals decode()'s cost exactly."""
    clk, b, d, w, W = depart_clk % DAY, 0, 0, 0, 0
    acts, cost, over, last = [], 0.0, 0, 0

    def excess(old, new, lim):
        return max(0, new - lim) - max(0, old - lim)

    stops = [(i + 1, g) for i, g in enumerate(genes) if g != PASS] + [(len(route) - 1, PASS)]
    for j, g in stops:
        k = math.ceil((route[j][1] - route[last][1]) / SPEED_MPH / STEP_H - 1e-9)
        cost += k * STEP_H + p.lam * drive_fatigue(clk, b, k, p)
        over += (excess(b, b + k, LIM_BREAK) + excess(d, d + k, LIM_DRIVE)
                 + excess(w, w + k, LIM_WINDOW) + excess(W, W + k, LIM_WEEK))
        b, d, w, W, clk = b + k, d + k, w + k, W + k, (clk + k) % DAY
        acts.append(("DRIVE", last, j, k)); last = j
        if g == BREAK:
            over += excess(w, w + BREAK_STEPS, LIM_WINDOW)
            cost += BREAK_STEPS * STEP_H
            b, w, clk = 0, w + BREAK_STEPS, (clk + BREAK_STEPS) % DAY
            acts.append(("BREAK", j))
        elif g == REST:
            cost += REST_STEPS * STEP_H
            b = d = w = 0
            clk = (clk + REST_STEPS) % DAY
            acts.append(("REST", j))
    return acts, cost, over * STEP_H


# ---------------------------------------------------------------- operators
def tournament(pop, fit, rng, k=3):
    return min(rng.sample(range(len(pop)), k), key=lambda i: fit[i])


def crossover(a, b, rng):
    """Shift-boundary crossover: cut right after a REST in either parent when one exists,
    so the child takes whole legal shifts from each parent; otherwise a random one-point cut."""
    cuts = [i + 1 for i in range(len(a) - 1) if a[i] == REST or b[i] == REST]
    c = rng.choice(cuts) if cuts else rng.randrange(1, len(a))
    return a[:c] + b[c:]


def mutate(genes, rng, rate):
    """Shift a break/rest to the adjacent stop, or change the decision at one stop."""
    g = genes[:]
    if rng.random() >= rate:
        return g
    i = rng.randrange(len(g))
    if g[i] != PASS and len(g) > 1 and rng.random() < 0.5:
        j = min(len(g) - 1, max(0, i + rng.choice((-1, 1))))
        g[i], g[j] = g[j], g[i]
    else:
        g[i] = rng.choice([d for d in (PASS, BREAK, REST) if d != g[i]])
    return g


# ---------------------------------------------------------------- search
def genetic(route, depart_clk, p, mode="repair", pop_size=40, gens=100,
            cx_rate=0.9, mut_rate=0.3, elite=2, seed=0):
    """Generational GA with elitism. pop_size x gens = 4000 evaluations, the same budget
    as SA's 4000 iterations. Returns the best schedule found (legal in repair mode)."""
    rng = random.Random(seed)
    n = len(route) - 2
    if n < 1:
        return None
    cache = {}

    def evaluate(genes):
        key = tuple(genes)
        if key not in cache:
            if mode == "repair":
                r = repair(genes, route, depart_clk, p)
                cache[key] = (r[0], r[1], r[2], 0.0) if r else (genes, None, math.inf, math.inf)
            else:
                acts, cost, over = penalized(genes, route, depart_clk, p)
                cache[key] = (list(genes), acts, cost, over)
        return cache[key]

    def fitness(e):
        return e[2] + PENALTY * e[3]

    seed_plan = initial_plan(route, depart_clk, p)
    pop = [seed_plan] if seed_plan else []
    while len(pop) < pop_size:
        pop.append([rng.choice((PASS, PASS, PASS, BREAK, REST)) for _ in range(n)])
    evals = [evaluate(g) for g in pop]
    if mode == "repair":
        pop = [e[0] for e in evals]                         # write repairs back (Lamarckian)
    fit = [fitness(e) for e in evals]
    best = min(evals, key=fitness)

    for _ in range(gens - 1):
        order = sorted(range(pop_size), key=lambda i: fit[i])
        nxt = [pop[i] for i in order[:elite]]
        while len(nxt) < pop_size:
            a = pop[tournament(pop, fit, rng)]
            b = pop[tournament(pop, fit, rng)]
            child = crossover(a, b, rng) if rng.random() < cx_rate and n > 1 else a[:]
            nxt.append(mutate(child, rng, mut_rate))
        evals = [evaluate(g) for g in nxt]
        pop = [e[0] for e in evals] if mode == "repair" else nxt
        fit = [fitness(e) for e in evals]
        gen_best = min(evals, key=fitness)
        if fitness(gen_best) < fitness(best):
            best = gen_best

    genes, acts, cost, over = best
    if acts is None:
        return None
    return dict(actions=acts, cost=cost, plan=genes, over_hours=over, evaluated=len(cache))


# ---------------------------------------------------------------- evaluation
def synthetic_route(miles, spacing=60):
    """Straight route with a candidate stop every `spacing` miles (for scaling tests)."""
    stops = [(f"Stop {i}", i * spacing) for i in range(miles // spacing + 1)]
    if stops[-1][1] != miles:
        stops.append((f"Stop {len(stops)}", miles))
    return stops


def compare(title, route, depart_dt, p, seeds=range(10)):
    """A* (optimal reference) vs. SA vs. GA (repair) vs. GA (penalty) on one trip."""
    depart_clk = depart_dt.hour * 4 + depart_dt.minute // 15
    t0 = time.perf_counter(); opt = run(route, depart_clk, p, "astar"); t_a = time.perf_counter() - t0
    m_a = metrics(opt, route, depart_clk, p)

    print(f"\n=== {title} | depart {depart_dt:%a %H:%M} | {route[-1][1]} mi | "
          f"{len(route) - 2} stops | lambda={p.lam} ===")
    print(f"{'Algorithm':<18}{'Legal %':>8}{'Time (ms)':>10}{'Best':>8}{'Mean':>8}"
          f"{'Gap %':>7}{'Hits':>6}{'Trip h':>8}{'S_fat':>8}")
    print(f"{'A* (optimal)':<18}{m_a['compliance']:>8.0f}{t_a*1000:>10.2f}{opt['cost']:>8.2f}"
          f"{opt['cost']:>8.2f}{0:>7.1f}{'-':>6}{m_a['T_total']:>8.2f}{m_a['S_fatigue']:>8.2f}")

    methods = (("SA", lambda sd: anneal(route, depart_clk, p, seed=sd)),
               ("GA (repair)", lambda sd: genetic(route, depart_clk, p, "repair", seed=sd)),
               ("GA (penalty)", lambda sd: genetic(route, depart_clk, p, "penalty", seed=sd)))
    out = {}
    for name, fn in methods:
        runs = []
        for sd in seeds:
            t0 = time.perf_counter(); r = fn(sd); t = time.perf_counter() - t0
            runs.append((r, metrics(r, route, depart_clk, p), t))
        legal = [x for x in runs if x[1]["compliance"] == 100.0]
        costs = [r["cost"] for r, _, _ in legal]
        if legal:
            br, bm, _ = min(legal, key=lambda x: x[0]["cost"])
            mean = statistics.mean(costs)
            hits = sum(abs(c - opt["cost"]) < 1e-9 for c in costs)
            print(f"{name:<18}{100*len(legal)/len(runs):>8.0f}"
                  f"{statistics.median(t for *_, t in runs)*1000:>10.2f}{br['cost']:>8.2f}{mean:>8.2f}"
                  f"{100*(mean/opt['cost']-1):>7.1f}{f'{hits}/{len(runs)}':>6}"
                  f"{bm['T_total']:>8.2f}{bm['S_fatigue']:>8.2f}")
            out[name] = br
        else:
            print(f"{name:<18}{0:>8.0f}  no legal schedule in any run")
    print("   Legal % = share of runs whose returned schedule passes the independent HOS check;")
    print("   Best/Mean/Gap/Hits over legal runs only. Time = median per run.")
    return opt, out


if __name__ == "__main__":
    p = Params()
    d0 = datetime(2026, 9, 27, 6, 0)

    # 1) Single shift: Atlanta -> Nashville
    compare("SINGLE SHIFT: Atlanta -> Nashville", ROUTE[:3], d0, p)

    # 2) Two shifts: Atlanta -> Chicago, with the GA schedule printed
    _, r = compare("TWO SHIFTS: Atlanta -> Chicago", ROUTE, d0, p)
    print("   GA (repair) best schedule:")
    print_schedule(metrics(r["GA (repair)"], ROUTE, 24, p), d0)

    # 3) Departure-time sweep on the real route
    for hr in (12, 18, 22):
        compare("TWO SHIFTS: Atlanta -> Chicago", ROUTE, d0.replace(hour=hr), p)

    # 4) Longer synthetic trips (stop every 60 mi): does the gap to A* grow with trip length?
    for miles in (1500, 2500):
        compare(f"SYNTHETIC {miles} mi", synthetic_route(miles), d0, p, seeds=range(5))
