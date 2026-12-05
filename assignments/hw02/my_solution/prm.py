from dataclasses import dataclass
from cspace import CSpace
import numpy as np
import time

@dataclass
class Roadmap:
    points: np.ndarray # n by 2 matrix
    adjacency: list
    neighbors: int
    attempts: int = 0
    seconds: float = 0.0

    def nearest(self, q, count: int, excluded: int = None) -> np.ndarray:
        dist = np.sum((self.points - q) ** 2, axis=1)
        if excluded is not None:
            dist[excluded] = np.inf

            count = min(count, len(self.points) - 1) # 1 excluded point
        else:
            count = min(count, len(self.points))

        return np.argpartition(dist, count)[:count]

    def connect(self, cspace: CSpace, a, b):
        if a == b or any(i == b for i, _ in self.adjacency[a]):
            return
        if cspace.path_free(self.points[a], self.points[b]):
            weight = np.linalg.norm(self.points[a] - self.points[b])
            self.adjacency[a].append((b, weight))
            self.adjacency[b].append((a, weight))

    def get_edges(self) -> list[tuple[int, int]]:
        return [
            (i, j)
            for i, nbrs in enumerate(self.adjacency)
            for j, _ in nbrs
            if i < j
        ]


def make_prm(cspace: CSpace, samples=300, neighbors=10, seed=7, *, max_attempts=None) -> Roadmap:
    limit = samples * 100 if max_attempts is None else max_attempts

    begin = time.perf_counter()
    rng = np.random.default_rng(seed)
    points, idx, attempts = np.empty((samples, 2), dtype=np.float64), 0, 0

    while idx < samples and attempts < limit:
        qx = rng.uniform(low=0.0, high=8.0)
        qy = rng.uniform(low=0.0, high=6.0)
        q = np.array([qx, qy])
        attempts += 1
        if cspace.point_free(q):
            points[idx] = q
            idx += 1
            
    if idx < samples:
        raise RuntimeError(f'Sampling limit reached: accepted {idx} of {samples}.')

    graph = Roadmap(points, [[] for _ in points], neighbors, attempts, 0)

    examined = set()
    for i, q in enumerate(points):
        for j in graph.nearest(q, neighbors, excluded=i):
            pair = tuple(sorted((i, j)))
            if pair not in examined:
                examined.add(pair)
                graph.connect(cspace, i, j)

    graph.seconds = time.perf_counter() - begin
    return graph
