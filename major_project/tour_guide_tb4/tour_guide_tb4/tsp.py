"""Pick the shortest order to visit a set of stops (a small traveling salesman problem).

The tour starts at one place (home, or the welcome stop), visits every chosen
stop once, and ends somewhere fixed (home, where the dock is). With 12 stops
or fewer we solve it exactly with Held-Karp dynamic programming. Past that
we use nearest neighbor and then clean it up with 2-opt swaps.

Held-Karp in plain words: the cheapest way to end at stop ``j`` after visiting
a set ``S`` of stops is the cheapest way to end at some other stop ``i`` in
``S`` plus the trip from ``i`` to ``j``::

    C(S, j) = min over i in S, i != j of [ C(S - {j}, i) + d(i, j) ]

That is about 2^n * n^2 work, which is instant for 6 to 12 stops.
"""

import math
from typing import List, Sequence, Tuple

Matrix = Sequence[Sequence[float]]

#: Largest number of stops solved exactly. 2^12 * 12^2 is about 600k steps.
EXACT_LIMIT = 12


def path_cost(cost: Matrix, start: int, order: Sequence[int], end: int) -> float:
    """Return the total cost of start -> order... -> end."""
    total = 0.0
    previous = start
    for node in order:
        total += cost[previous][node]
        previous = node
    return total + cost[previous][end]


def held_karp(cost: Matrix, start: int, end: int,
              nodes: Sequence[int]) -> Tuple[List[int], float]:
    """Return the exact cheapest order to visit ``nodes`` from ``start`` to ``end``."""
    n = len(nodes)
    if n == 0:
        return [], cost[start][end]
    full = (1 << n) - 1
    best = [[math.inf] * n for _ in range(1 << n)]
    parent = [[-1] * n for _ in range(1 << n)]
    for j in range(n):
        best[1 << j][j] = cost[start][nodes[j]]
    for mask in range(1, full + 1):
        for j in range(n):
            if not mask & (1 << j):
                continue
            here = best[mask][j]
            if here == math.inf:
                continue
            # Extend the partial tour that ends at j by one more stop k.
            for k in range(n):
                if mask & (1 << k):
                    continue
                nxt = mask | (1 << k)
                value = here + cost[nodes[j]][nodes[k]]
                if value < best[nxt][k]:
                    best[nxt][k] = value
                    parent[nxt][k] = j
    last, total = -1, math.inf
    for j in range(n):
        value = best[full][j] + cost[nodes[j]][end]
        if value < total:
            last, total = j, value
    if last < 0:
        return list(nodes), math.inf  # some stop is unreachable
    order = []
    mask = full
    while last >= 0:
        order.append(nodes[last])
        previous = parent[mask][last]
        mask &= ~(1 << last)
        last = previous
    order.reverse()
    return order, total


def nearest_neighbor(cost: Matrix, start: int, nodes: Sequence[int]) -> List[int]:
    """Greedy order: always drive to the closest stop not visited yet."""
    remaining = list(nodes)
    order = []
    current = start
    while remaining:
        nxt = min(remaining, key=lambda k: cost[current][k])
        remaining.remove(nxt)
        order.append(nxt)
        current = nxt
    return order


def two_opt(cost: Matrix, start: int, order: List[int], end: int) -> List[int]:
    """Improve an order by reversing chunks of it while that makes it cheaper."""
    best = list(order)
    best_cost = path_cost(cost, start, best, end)
    improved = True
    while improved:
        improved = False
        for i in range(len(best) - 1):
            for j in range(i + 1, len(best)):
                candidate = best[:i] + best[i:j + 1][::-1] + best[j + 1:]
                candidate_cost = path_cost(cost, start, candidate, end)
                if candidate_cost < best_cost - 1e-9:
                    best, best_cost = candidate, candidate_cost
                    improved = True
    return best


def best_order(cost: Matrix, start: int, end: int, nodes: Sequence[int],
               exact_limit: int = EXACT_LIMIT) -> Tuple[List[int], float]:
    """Return a short (exact when small) visiting order and its total cost."""
    if len(nodes) <= exact_limit:
        return held_karp(cost, start, end, nodes)
    order = two_opt(cost, start, nearest_neighbor(cost, start, nodes), end)
    return order, path_cost(cost, start, order, end)
