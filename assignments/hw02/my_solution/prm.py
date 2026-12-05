from dataclasses import dataclass
from cspace import world_to_grid_np, RESOLUTION
import numpy as np
import time

@dataclass
class Roadmap:
    points: np.ndarray # n by 2 matrix
    adjacency: list
    neighbors: int
    attempts: int = 0
    seconds: float = 0.0

    @property
    def edge_count(self):
        return sum(map(len, self.adjacency)) // 2

    def nearest(self, q, count: int, excluded: int = None) -> np.ndarray:
        dist = np.sum((self.points - q) ** 2, axis=1)
        if excluded is not None:
            dist[excluded] = np.inf

            count = min(count, len(self.points) - 1) # 1 excluded point
        else:
            count = min(count, len(self.points))

        return np.argpartition(dist, count)[:count]

    def connect(self, cspace, a, b):
        if a == b or any(i == b for i, _ in self.adjacency[a]):
            return
        if edge_free(cspace, self.points[a], self.points[b]):
            weight = np.linalg.norm(self.points[a] - self.points[b])
            self.adjacency[a].append((b, weight))
            self.adjacency[b].append((a, weight))

def edge_free(cspace, a, b) -> bool:
    dist = np.linalg.norm(b - a)
    steps = int(np.ceil(dist / (RESOLUTION / 2)))

    if steps <= 1:
        return True

    t = np.linspace(0.0, 1.0, steps + 1)[:, None] # reshape t into (len(t), 1)
    pts = a + t * (b - a)

    x, y = world_to_grid_np(pts)
    return not np.any(cspace[x, y])

def configuration_free(cspace, q) -> bool:
    return cspace[world_to_grid_np(q)] == 0

def make_prm(cspace, samples=300, neighbors=10, seed=7, *, max_attempts=None) -> Roadmap:
    limit = samples * 100 if max_attempts is None else max_attempts

    begin = time.perf_counter()
    rng = np.random.default_rng(seed)
    points, idx, attempts = np.empty((samples, 2), dtype=np.float64), 0, 0

    while idx < samples and attempts < limit:
        qx = rng.uniform(low=0.0, high=8.0)
        qy = rng.uniform(low=0.0, high=6.0)
        q = np.array([qx, qy])
        attempts += 1
        if configuration_free(cspace, q):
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
