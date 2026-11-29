"""Topological graph representation and exploration router for eLLo maze navigation."""

import math
from collections import deque

class MazeNode:
    def __init__(self, node_id, x, y):
        self.id = node_id
        self.x = x
        self.y = y
        # exits: map cardinal_dir (0..3) -> {"state": 'UNVISITED'|'OPEN'|'BLOCKED', "target_id": None}
        self.exits = {}
        self.checkpoint = None

    def add_exit(self, cardinal_dir):
        if cardinal_dir not in self.exits:
            self.exits[cardinal_dir] = {
                "state": "UNVISITED",
                "target_id": None
            }

    def mark_edge(self, cardinal_dir, target_id, state="OPEN"):
        if cardinal_dir not in self.exits:
            self.add_exit(cardinal_dir)
        self.exits[cardinal_dir]["target_id"] = target_id
        self.exits[cardinal_dir]["state"] = state

    def mark_blocked(self, cardinal_dir):
        if cardinal_dir in self.exits:
            self.exits[cardinal_dir]["state"] = "BLOCKED"
        else:
            self.exits[cardinal_dir] = {"state": "BLOCKED", "target_id": None}

    def has_unvisited_exit(self):
        return any(edge["state"] == "UNVISITED" for edge in self.exits.values())

    def __repr__(self):
        return f"Node_{self.id}(x={self.x:.2f}, y={self.y:.2f}, cp={self.checkpoint})"


class MazeGraph:
    def __init__(self, cluster_radius=0.40):
        self.nodes = []
        self.cluster_radius = cluster_radius
        self.known_checkpoints = {}  # color_name -> node_id

    def get_or_create_node(self, x, y):
        """Find an existing node within cluster_radius, or create a new node."""
        best_node = None
        best_dist = self.cluster_radius
        for node in self.nodes:
            dist = math.hypot(node.x - x, node.y - y)
            if dist < best_dist:
                best_dist = dist
                best_node = node

        if best_node is not None:
            best_node.x = 0.8 * best_node.x + 0.2 * x
            best_node.y = 0.8 * best_node.y + 0.2 * y
            return best_node, False

        new_id = len(self.nodes)
        node = MazeNode(new_id, x, y)
        self.nodes.append(node)
        return node, True

    def connect(self, from_id, depart_dir, to_id, arrive_dir):
        """Connect from_node (via depart_dir) to to_node (arriving via arrive_dir)."""
        if from_id == to_id:
            return
        rev_dir = (arrive_dir + 2) % 4
        self.nodes[from_id].mark_edge(depart_dir, to_id, state="OPEN")
        self.nodes[to_id].mark_edge(rev_dir, from_id, state="OPEN")

    def mark_obstacle(self, from_id, depart_dir):
        """Mark the edge leaving from_id in depart_dir as BLOCKED."""
        self.nodes[from_id].mark_blocked(depart_dir)

    def record_checkpoint(self, color, node_id):
        """Record the location of a discovered checkpoint."""
        self.known_checkpoints[color] = node_id
        self.nodes[node_id].checkpoint = color

    def find_shortest_path(self, start_id, goal_id):
        """BFS shortest path finding across OPEN edges."""
        if start_id == goal_id:
            return []

        queue = deque([(start_id, [])])
        visited = {start_id}

        while queue:
            curr_id, path = queue.popleft()
            curr_node = self.nodes[curr_id]

            for c_dir, edge in curr_node.exits.items():
                if edge["state"] == "OPEN" and edge["target_id"] is not None:
                    nbr_id = edge["target_id"]
                    if nbr_id == goal_id:
                        return path + [c_dir]
                    if nbr_id not in visited:
                        visited.add(nbr_id)
                        queue.append((nbr_id, path + [c_dir]))
        return None

    def find_nearest_unvisited_path(self, start_id):
        """BFS across OPEN edges to find the shortest path to any node with an UNVISITED exit."""
        queue = deque([(start_id, [])])
        visited = {start_id}

        while queue:
            curr_id, path = queue.popleft()
            curr_node = self.nodes[curr_id]

            if curr_id != start_id and curr_node.has_unvisited_exit():
                return path

            for c_dir, edge in curr_node.exits.items():
                if edge["state"] == "OPEN" and edge["target_id"] is not None:
                    nbr_id = edge["target_id"]
                    if nbr_id not in visited:
                        visited.add(nbr_id)
                        queue.append((nbr_id, path + [c_dir]))
        return None

    def choose_next_direction(self, current_node_id, current_heading, target_color):
        """
        Choose the best cardinal direction to take from current_node_id.
        1. If target_color is known in the graph, pathfind directly to it.
        2. Otherwise, choose any UNVISITED exit at this node.
        3. If all exits here are explored/blocked, BFS to the nearest node with an UNVISITED exit.
        """
        curr_node = self.nodes[current_node_id]

        # 1. Goal-directed navigation if target location is known
        if target_color in self.known_checkpoints:
            target_node_id = self.known_checkpoints[target_color]
            path = self.find_shortest_path(current_node_id, target_node_id)
            if path and len(path) > 0:
                print(f"[ROUTER] Pathfinding to known {target_color} at Node {target_node_id}: next dir={path[0]}")
                return path[0]

        # 2. Explore unvisited branches at this node
        # Prefer Straight (0) when BLUE is already confirmed (heading toward YELLOW),
        # otherwise Left-hand priority: Left (1), Straight (0), Right (3)
        rel_order = [0, 1, 3] if target_color == "YELLOW" else [1, 0, 3]
        cand_dirs = [(current_heading + rel) % 4 for rel in rel_order]

        for d in cand_dirs:
            if d in curr_node.exits and curr_node.exits[d]["state"] == "UNVISITED":
                print(f"[ROUTER] Exploring unvisited exit from Node {current_node_id}: cardinal {d}")
                return d

        for d, edge in curr_node.exits.items():
            if edge["state"] == "UNVISITED":
                print(f"[ROUTER] Exploring remaining unvisited exit from Node {current_node_id}: cardinal {d}")
                return d

        # 3. All exits here are visited or blocked: BFS to nearest node with an UNVISITED exit
        unvisited_path = self.find_nearest_unvisited_path(current_node_id)
        if unvisited_path and len(unvisited_path) > 0:
            print(f"[ROUTER] BFS backtracking from Node {current_node_id} toward unexplored node: next dir={unvisited_path[0]}")
            return unvisited_path[0]

        # 4. Fallback: pick any open exit (prefer not reversing immediately)
        rev_dir = (current_heading + 2) % 4
        for d, edge in curr_node.exits.items():
            if edge["state"] == "OPEN" and d != rev_dir:
                print(f"[ROUTER] Fallback open exit: cardinal {d}")
                return d
        for d, edge in curr_node.exits.items():
            if edge["state"] == "OPEN":
                print(f"[ROUTER] Fallback reverse open exit: cardinal {d}")
                return d

        print(f"[ROUTER] Last resort reverse: cardinal {rev_dir}")
        return rev_dir
