import heapq

from swarm_planning.global_planner import GlobalPlanner, Route


class AStarPlanner(GlobalPlanner):
    def notify_changes(self, indices):
        return None

    def search(self, start):
        grid, goal = self.grid, self.goal
        if not (grid.is_free(start) and grid.is_free(goal)):
            return None
        costs = {start: 0}
        parents = {start: start}
        closed = set()
        queue = [(grid.heuristic(start, goal), 0, start)]
        while queue:
            _, _, index = heapq.heappop(queue)
            if index in closed:
                continue
            if index == goal:
                return Route(self._trace(parents, start), costs[goal], len(closed))
            closed.add(index)
            base = costs[index]
            for step, horizontal, vertical, step_cost in grid.moves:
                neighbour = index + step
                if neighbour in closed or not grid.can_move(index, horizontal, vertical, step):
                    continue
                cost = base + step_cost
                if cost < costs.get(neighbour, cost + 1):
                    costs[neighbour] = cost
                    parents[neighbour] = index
                    estimate = cost + grid.heuristic(neighbour, goal)
                    heapq.heappush(queue, (estimate, -cost, neighbour))
        return None

    def _trace(self, parents, start):
        indices = [self.goal]
        while indices[-1] != start:
            indices.append(parents[indices[-1]])
        return tuple(reversed(indices))
