import random
import math
from typing import List, Tuple, Optional, Dict, Any


def tour_length(tour: List[int], dist_matrix: List[List[float]]) -> float:
    """Tính tổng chiều dài tour khép kín. tour là hoán vị các index, bao gồm 0."""
    n = len(tour)
    if n == 0:
        return float("inf")
    total = 0.0
    for i in range(n):
        a = tour[i]
        b = tour[(i + 1) % n]
        d = dist_matrix[a][b]
        if math.isinf(d):
            return float("inf")
        total += d
    return total


def _swap_copy(tour: List[int], i: int, j: int) -> List[int]:
    t = tour[:]
    t[i], t[j] = t[j], t[i]
    return t


class DiscretePSOUAV:
    """
    Discrete PSO cho bài toán UAV đi qua nhiều waypoint (TSP dạng đóng).
    - Node 0 là depot (cố định ở vị trí đầu tour).
    - Các node còn lại là waypoint cần tối ưu thứ tự.
    """

    def __init__(
        self,
        dist_matrix: List[List[float]],
        num_particles: int = 30,
        max_iter: int = 300,
        w: float = 0.72,
        c1: float = 1.4,
        c2: float = 1.6,
        seed: Optional[int] = None,
    ):
        self.dist_matrix = dist_matrix
        self.n = len(dist_matrix)
        self.num_particles = max(4, int(num_particles))
        self.max_iter = max(1, int(max_iter))
        self.w = float(w)
        self.c1 = float(c1)
        self.c2 = float(c2)
        self._rng = random.Random(seed)

        self.iteration = 0
        self.particles: List[List[int]] = []      # mỗi phần tử là tour (bắt đầu bằng 0)
        self.velocities: List[List[Tuple[int, int]]] = []  # danh sách swap
        self.pbest: List[List[int]] = []
        self.pbest_cost: List[float] = []
        self.gbest_tour: List[int] = []
        self.gbest_cost: float = float("inf")
        self.history: List[Dict[str, Any]] = []
        self._no_improve = 0

        self._init_swarm()

    def _random_tour(self) -> List[int]:
        if self.n <= 1:
            return [0]
        rest = list(range(1, self.n))
        self._rng.shuffle(rest)
        return [0] + rest

    def _init_swarm(self) -> None:
        self.particles = []
        self.velocities = []
        self.pbest = []
        self.pbest_cost = []
        self.gbest_tour = []
        self.gbest_cost = float("inf")
        self.history = []
        self.iteration = 0
        self._no_improve = 0

        for _ in range(self.num_particles):
            tour = self._random_tour()
            cost = tour_length(tour, self.dist_matrix)
            self.particles.append(tour)
            self.velocities.append([])
            self.pbest.append(tour[:])
            self.pbest_cost.append(cost)
            if cost < self.gbest_cost:
                self.gbest_cost = cost
                self.gbest_tour = tour[:]

        if not self.gbest_tour:
            self.gbest_tour = [0]
            self.gbest_cost = tour_length(self.gbest_tour, self.dist_matrix)

        self.history.append({
            "iteration": 0,
            "gbest_cost": self.gbest_cost,
            "gbest_tour": self.gbest_tour[:],
        })

    def _swap_sequence_towards(self, source: List[int], target: List[int], prob: float) -> List[Tuple[int, int]]:
        """Tạo chuỗi swap (trên vùng 1..n-1) để kéo source về target."""
        if len(source) != len(target) or len(source) <= 2:
            return []
        pos = {val: i for i, val in enumerate(source)}
        seq: List[Tuple[int, int]] = []
        for i in range(1, len(source)):
            if source[i] == target[i]:
                continue
            if self._rng.random() > prob:
                continue
            j = pos.get(target[i])
            if j is None or j == i or j == 0:
                continue
            # swap positions i, j
            val_i, val_j = source[i], source[j]
            source[i], source[j] = val_j, val_i
            pos[val_i] = j
            pos[val_j] = i
            seq.append((i, j))
        return seq

    def _apply_swaps(self, tour: List[int], swaps: List[Tuple[int, int]]) -> List[int]:
        t = tour[:]
        for i, j in swaps:
            if 0 < i < len(t) and 0 < j < len(t) and i != j:
                t[i], t[j] = t[j], t[i]
        return t

    def _two_opt_once(self, tour: List[int]) -> Tuple[List[int], float]:
        """Một vòng cải thiện 2-opt (first improvement). Giữ index 0 cố định."""
        best = tour[:]
        best_cost = tour_length(best, self.dist_matrix)
        n = len(best)
        if n < 4:
            return best, best_cost
        for i in range(1, n - 1):
            for j in range(i + 1, n):
                new_tour = best[:i] + best[i:j + 1][::-1] + best[j + 1:]
                new_cost = tour_length(new_tour, self.dist_matrix)
                if new_cost + 1e-9 < best_cost:
                    return new_tour, new_cost
        return best, best_cost

    def step(self) -> bool:
        """Chạy 1 vòng lặp PSO. Trả về True nếu còn có thể chạy tiếp."""
        if self.iteration >= self.max_iter:
            return False
        if self.n <= 2:
            self.iteration = self.max_iter
            return False

        self.iteration += 1
        improved_global = False

        for idx in range(len(self.particles)):
            current = self.particles[idx][:]

            # giữ một phần vận tốc cũ
            new_vel = [s for s in self.velocities[idx] if self._rng.random() < self.w]

            # cognitive
            cog_source = current[:]
            cog_swaps = self._swap_sequence_towards(cog_source, self.pbest[idx], min(1.0, self.c1 * self._rng.random()))
            new_vel.extend(cog_swaps)

            # social
            soc_source = current[:]
            soc_swaps = self._swap_sequence_towards(soc_source, self.gbest_tour, min(1.0, self.c2 * self._rng.random()))
            new_vel.extend(soc_swaps)

            # mutation
            mutation_rate = 0.08 + min(0.25, self._no_improve * 0.002)
            if self._rng.random() < mutation_rate:
                i = self._rng.randrange(1, self.n)
                j = self._rng.randrange(1, self.n)
                if i != j:
                    new_vel.append((i, j))

            # giới hạn vận tốc
            if len(new_vel) > max(8, self.n * 2):
                new_vel = new_vel[: max(8, self.n * 2)]

            new_tour = self._apply_swaps(current, new_vel)
            # đảm bảo tour hợp lệ (là hoán vị)
            if sorted(new_tour) != list(range(self.n)) or new_tour[0] != 0:
                new_tour = self._random_tour()

            new_cost = tour_length(new_tour, self.dist_matrix)

            self.particles[idx] = new_tour
            self.velocities[idx] = new_vel

            if new_cost + 1e-9 < self.pbest_cost[idx]:
                self.pbest[idx] = new_tour[:]
                self.pbest_cost[idx] = new_cost

            if new_cost + 1e-9 < self.gbest_cost:
                self.gbest_tour = new_tour[:]
                self.gbest_cost = new_cost
                improved_global = True

        # 2-opt nhẹ cho gbest mỗi vài vòng để hội tụ đẹp hơn
        if self.iteration % 5 == 0 and len(self.gbest_tour) >= 4 and math.isfinite(self.gbest_cost):
            improved_tour, improved_cost = self._two_opt_once(self.gbest_tour)
            if improved_cost + 1e-9 < self.gbest_cost:
                self.gbest_tour = improved_tour
                self.gbest_cost = improved_cost
                improved_global = True

        if improved_global:
            self._no_improve = 0
        else:
            self._no_improve += 1

        self.history.append({
            "iteration": self.iteration,
            "gbest_cost": self.gbest_cost,
            "gbest_tour": self.gbest_tour[:],
        })
        return self.iteration < self.max_iter

    def solve(self) -> Tuple[List[int], float]:
        """Chạy đến hết max_iter và trả về (gbest_tour, gbest_cost)."""
        while self.iteration < self.max_iter:
            self.step()
        return self.gbest_tour[:], self.gbest_cost
