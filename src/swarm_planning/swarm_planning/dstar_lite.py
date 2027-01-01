import heapq
import math

from swarm_planning.global_planner import GlobalPlanner, Route


class DStarLitePlanner(GlobalPlanner):
    def __init__(self, grid, goal):
        super().__init__(grid, goal)
        self._g = [math.inf] * grid.size
        self._rhs = [math.inf] * grid.size
        self._keys = {}
        self._queue = []
        self._key_modifier = 0
        self._last_start = None
        self._changes = set()
        self._rhs[goal] = 0

    def notify_changes(self, indices):
        self._changes.update(indices)

    def search(self, start):
        self._move_start(start)
        self._apply_changes(start)
        expansions = self._compute_shortest_path(start)
        if math.isinf(self._rhs[start]):
            return None
        indices = self._extract(start)
        return Route(indices, self._rhs[start], expansions) if indices else None

    def _move_start(self, start):
        if self._last_start is None:
            self._push(self.goal, self._key(self.goal, start))
        else:
            self._key_modifier += self.grid.heuristic(self._last_start, start)
        self._last_start = start

    def _apply_changes(self, start):
        reach = [0, *(move[0] for move in self.grid.moves)]
        affected = {index + step for index in self._changes for step in reach}
        self._changes.clear()
        for index in affected:
            if 0 <= index < self.grid.size and index != self.goal:
                self._rhs[index] = self._best_successor_cost(index)
                self._refresh(index, start)

    def _key(self, index, start):
        best = min(self._g[index], self._rhs[index])
        return best + self.grid.heuristic(start, index) + self._key_modifier, best

    def _push(self, index, key):
        self._keys[index] = key
        heapq.heappush(self._queue, (key, index))

    def _refresh(self, index, start):
        if self._g[index] != self._rhs[index]:
            self._push(index, self._key(index, start))
        else:
            self._keys.pop(index, None)

    def _top(self):
        while self._queue:
            key, index = self._queue[0]
            if self._keys.get(index) == key:
                return key, index
            heapq.heappop(self._queue)
        return (math.inf, math.inf), None

    def _best_successor_cost(self, index):
        grid, g = self.grid, self._g
        if not grid.is_free(index):
            return math.inf
        return min(
            (
                step_cost + g[index + step]
                for step, horizontal, vertical, step_cost in grid.moves
                if grid.can_move(index, horizontal, vertical, step)
            ),
            default=math.inf,
        )

    def _compute_shortest_path(self, start):
        expansions = 0
        while True:
            key, index = self._top()
            if index is None:
                return expansions
            if key >= self._key(start, start) and self._rhs[start] == self._g[start]:
                return expansions
            expansions += 1
            current = self._key(index, start)
            if key < current:
                self._push(index, current)
            elif self._g[index] > self._rhs[index]:
                self._lower(index, start)
            else:
                self._raise(index, start)

    def _lower(self, index, start):
        cost = self._g[index] = self._rhs[index]
        del self._keys[index]
        for step, horizontal, vertical, step_cost in self.grid.moves:
            if not self.grid.can_move(index, horizontal, vertical, step):
                continue
            neighbour = index + step
            if cost + step_cost < self._rhs[neighbour]:
                self._rhs[neighbour] = cost + step_cost
                self._refresh(neighbour, start)

    def _raise(self, index, start):
        previous = self._g[index]
        self._g[index] = math.inf
        self._refresh(index, start)
        for step, horizontal, vertical, step_cost in self.grid.moves:
            neighbour = index + step
            if neighbour == self.goal or not self.grid.can_move(index, horizontal, vertical, step):
                continue
            if self._rhs[neighbour] == previous + step_cost:
                self._rhs[neighbour] = self._best_successor_cost(neighbour)
                self._refresh(neighbour, start)

    def _extract(self, start):
        grid, g = self.grid, self._g
        indices = [start]
        while indices[-1] != self.goal:
            index = indices[-1]
            options = [
                (step_cost + g[index + step], index + step)
                for step, horizontal, vertical, step_cost in grid.moves
                if grid.can_move(index, horizontal, vertical, step)
            ]
            cost, following = min(options, default=(math.inf, index))
            if math.isinf(cost) or len(indices) > grid.size:
                return None
            indices.append(following)
        return tuple(indices)
