import heapq
import math
import os
from flask import Flask, jsonify, request
from flask_cors import CORS

app = Flask(__name__)
CORS(app)


def parse_point(pt):
    if isinstance(pt, dict):
        return int(pt["x"]), int(pt["y"])
    return int(pt[0]), int(pt[1])


def heuristic_cost(a, b, mode="manhattan"):
    dx = abs(a[0] - b[0])
    dy = abs(a[1] - b[1])
    if mode == "euclidean":
        return round(math.hypot(dx, dy), 1)
    return float(dx + dy)


def run_astar(cols, rows, start, goal, walls, heuristic="manhattan", diagonal=False):
    wall_set = {parse_point(w) for w in walls}
    wall_set.discard(start)
    wall_set.discard(goal)

    if not (0 <= start[0] < cols and 0 <= start[1] < rows):
        return {"found": False, "cost": 0.0, "path": [], "visited": [], "frontier": [], "steps": [], "costs": {}}
    if not (0 <= goal[0] < cols and 0 <= goal[1] < rows):
        return {"found": False, "cost": 0.0, "path": [], "visited": [], "frontier": [], "steps": [], "costs": {}}

    dirs = [(1, 0), (-1, 0), (0, 1), (0, -1)]
    if diagonal:
        dirs += [(1, 1), (1, -1), (-1, 1), (-1, -1)]

    g_score = {start: 0.0}
    h0 = heuristic_cost(start, goal, heuristic)
    f_score = {start: h0}
    came_from = {}
    visited = set()
    frontier = {start}

    seq = 0
    heap = [(f_score[start], h0, seq, start)]
    steps = []

    def snapshot_costs():
        return {
            f"{p[0]},{p[1]}": {
                "g": round(g_score[p], 1),
                "h": round(heuristic_cost(p, goal, heuristic), 1),
                "f": round(f_score[p], 1),
            }
            for p in g_score
        }

    while heap:
        _, _, _, current = heapq.heappop(heap)
        if current in visited:
            continue

        frontier.discard(current)
        cur_g = round(g_score[current], 1)
        cur_h = round(heuristic_cost(current, goal, heuristic), 1)
        cur_f = round(f_score[current], 1)

        if current == goal:
            path = []
            node = goal
            while node in came_from:
                path.append([node[0], node[1]])
                node = came_from[node]
            path.append([start[0], start[1]])
            path.reverse()

            visited_list = [[p[0], p[1]] for p in sorted(visited)]
            frontier_list = [[p[0], p[1]] for p in sorted(frontier)]
            steps.append({
                "step": len(steps) + 1,
                "action": "GOAL",
                "x": current[0],
                "y": current[1],
                "g": cur_g,
                "h": cur_h,
                "f": cur_f,
                "visited": visited_list,
                "frontier": frontier_list,
                "visitedCount": len(visited_list),
                "frontierCount": len(frontier_list),
            })
            return {
                "found": True,
                "cost": cur_g,
                "path": path,
                "visited": visited_list,
                "frontier": frontier_list,
                "steps": steps,
                "costs": snapshot_costs(),
            }

        visited.add(current)
        visited_list = [[p[0], p[1]] for p in sorted(visited)]
        frontier_list = [[p[0], p[1]] for p in sorted(frontier)]
        steps.append({
            "step": len(steps) + 1,
            "action": "EXPAND",
            "x": current[0],
            "y": current[1],
            "g": cur_g,
            "h": cur_h,
            "f": cur_f,
            "visited": visited_list,
            "frontier": frontier_list,
            "visitedCount": len(visited_list),
            "frontierCount": len(frontier_list),
        })

        for dx, dy in dirs:
            nx, ny = current[0] + dx, current[1] + dy
            if not (0 <= nx < cols and 0 <= ny < rows):
                continue
            neighbor = (nx, ny)
            if neighbor in wall_set or neighbor in visited:
                continue

            move_cost = 1.4 if (dx != 0 and dy != 0) else 1.0
            tentative_g = round(g_score[current] + move_cost, 4)

            if tentative_g < g_score.get(neighbor, float("inf")):
                came_from[neighbor] = current
                g_score[neighbor] = tentative_g
                nh = heuristic_cost(neighbor, goal, heuristic)
                nf = round(tentative_g + nh, 4)
                f_score[neighbor] = nf
                frontier.add(neighbor)
                seq += 1
                heapq.heappush(heap, (nf, nh, seq, neighbor))

                f_snap = [[p[0], p[1]] for p in sorted(frontier)]
                steps.append({
                    "step": len(steps) + 1,
                    "action": "UPDATE",
                    "x": nx,
                    "y": ny,
                    "g": round(tentative_g, 1),
                    "h": round(nh, 1),
                    "f": round(nf, 1),
                    "visited": visited_list,
                    "frontier": f_snap,
                    "visitedCount": len(visited_list),
                    "frontierCount": len(f_snap),
                })

    return {
        "found": False,
        "cost": 0.0,
        "path": [],
        "visited": [[p[0], p[1]] for p in sorted(visited)],
        "frontier": [[p[0], p[1]] for p in sorted(frontier)],
        "steps": steps,
        "costs": snapshot_costs(),
    }


@app.get("/")
def health():
    return jsonify({"status": "ok", "service": "astar-backend"})


@app.post("/astar")
def astar_endpoint():
    data = request.get_json(silent=True) or {}
    try:
        cols = int(data.get("cols", 18))
        rows = int(data.get("rows", 12))
        start = parse_point(data.get("start", [2, 6]))
        goal = parse_point(data.get("goal", [15, 5]))
        walls = data.get("walls", [])
        heuristic = data.get("heuristic", "manhattan")
        diagonal = bool(data.get("diagonal", False))
    except (KeyError, TypeError, ValueError) as exc:
        return jsonify({"error": f"Invalid payload: {exc}"}), 400

    return jsonify(run_astar(cols, rows, start, goal, walls, heuristic, diagonal))


if __name__ == "__main__":
    port = int(os.environ.get("PORT", 8080))
    app.run(host="0.0.0.0", port=port)
