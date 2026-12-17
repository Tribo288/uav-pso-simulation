import random
from typing import List, Sequence, Tuple

Swap = Tuple[int, int]
SwapSequence = List[Swap]
Tour = List[int]  # Ví dụ: [0, 3, 1, 2, 4] (0 là Depot xuất phát)


class DiscretePSOUAV:
    def __init__(
        self,
        dist_matrix: Sequence[Sequence[float]],
        num_particles: int = 30,
        max_iter: int = 100,
        w: float = 0.7,
        c1: float = 1.5,
        c2: float = 1.5,
        closed_loop: bool = True,
    ):
        self.dist_matrix = dist_matrix
        self.num_nodes = len(dist_matrix)
        self.num_particles = num_particles
        self.max_iter = max_iter
        self.w = w
        self.c1 = c1
        self.c2 = c2
        self.closed_loop = closed_loop

        # Lưu lịch sử để giao diện Pygame vẽ quá trình hội tụ
        self.gbest_tour: Tour = []
        self.gbest_cost: float = float("inf")
        self.history_gbest_tours: List[Tour] = []
        self.history_gbest_costs: List[float] = []

    def calculate_fitness(self, tour: Tour) -> float:
        dist = 0
        n = len(tour)
        for i in range(n-1):
        # nodes = [(0, 0), (0, 3), (4, 3), (4, 0)]
            dist += self.dist_matrix[tour[i]][tour[i + 1]]
        if self.closed_loop:
            dist += self.dist_matrix[tour[-1]][0]
        return dist


    def get_swap_sequence(self, tour_current: Tour, tour_target: Tour) -> SwapSequence:
        temp = tour_current.copy()
        swaps = []
        # current tour = temp = [0, 1, 2, 3]
        # best tour = [2, 0, 3, 1]
        for i in range(1,len(temp)):
            if temp[i] != tour_target[i]:
                j = temp.index(tour_target[i])
                swaps.append((i, j))
                temp[i], temp[j] = temp[j], temp[i]
        return swaps

    def apply_swap_sequence(self, tour: Tour, swap_seq: SwapSequence) -> Tour:
        new_tour = tour.copy()
        for i, j in swap_seq:
            new_tour[i], new_tour[j] = new_tour[j], new_tour[i]
        return new_tour

    def multiply_velocity(self, coef: float, swap_seq: SwapSequence) -> SwapSequence:
        n = len(swap_seq)
        if coef <= 1:
            #[0, 1, 2, 3]
            
            return swap_seq[:int(n * coef)]
        repeats = int(coef)
        remainder = int(n * (coef - repeats))
        return swap_seq * repeats + swap_seq[:remainder]

    def solve(self) -> Tuple[Tour, float, List[Tour], List[float]]:
        self.gbest_tour = []
        self.gbest_cost = float("inf")
        self.history_gbest_tours = []
        self.history_gbest_costs = []

        particles: List[Tour] = []
        for _ in range(self.num_particles):
            nodes = list(range(1, self.num_nodes))
            random.shuffle(nodes)
            particles.append([0] + nodes)

        velocities: List[SwapSequence] = [[] for _ in particles]
        pbest_tours = [tour.copy() for tour in particles]
        pbest_costs = [self.calculate_fitness(tour) for tour in particles]

        best_index = min(range(self.num_particles), key=pbest_costs.__getitem__)
        self.gbest_tour = pbest_tours[best_index].copy()
        self.gbest_cost = pbest_costs[best_index]

        for _ in range(self.max_iter):
            iteration_gbest = self.gbest_tour.copy()

            for i, current_tour in enumerate(particles):
                r1 = random.random()
                r2 = random.random()
                inertia = self.multiply_velocity(self.w, velocities[i])
                cognitive = self.multiply_velocity(
                    self.c1 * r1,
                    self.get_swap_sequence(current_tour, pbest_tours[i]),
                )
                social = self.multiply_velocity(
                    self.c2 * r2,
                    self.get_swap_sequence(current_tour, iteration_gbest),
                )
                velocity = inertia + cognitive + social

                new_tour = self.apply_swap_sequence(current_tour, velocity)
                new_cost = self.calculate_fitness(new_tour)
                particles[i] = new_tour
                velocities[i] = velocity

                if new_cost < pbest_costs[i]:
                    pbest_tours[i] = new_tour.copy()
                    pbest_costs[i] = new_cost

                    if new_cost < self.gbest_cost:
                        self.gbest_tour = new_tour.copy()
                        self.gbest_cost = new_cost

            self.history_gbest_tours.append(self.gbest_tour.copy())
            self.history_gbest_costs.append(self.gbest_cost)

        return self.gbest_tour, self.gbest_cost, self.history_gbest_tours, self.history_gbest_costs


if __name__ == "__main__":
    sample_matrix = [
        [0, 10, 15, 20],
        [10, 0, 35, 25],
        [15, 35, 0, 30],
        [20, 25, 30, 0],
    ]
    pso = DiscretePSOUAV(sample_matrix, num_particles=10, max_iter=50)
    best_tour, best_cost, _, _ = pso.solve()
    print(f"Lộ trình tối ưu: {best_tour} | Chi phí: {best_cost}")