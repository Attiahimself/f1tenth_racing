#!/usr/bin/env python3
"""Turn the raw centerline skeleton into an ordered, closed-loop list of waypoints.

skeletonize() gives a 1px-wide mask, not an ordered path, and it has small
dead-end spurs poking into wall notches (e.g. where the corridor mask has a
local alcove). We build a pixel-adjacency graph from the skeleton, repeatedly
strip degree-1 (leaf) nodes — this deletes every spur down to its branch
point without touching the actual loop, since loop pixels always keep
degree >= 2 — until only the single cycle remains. Then we walk that cycle
in order and convert pixel coords to world coords using the map yaml's
resolution/origin (ROS convention: pixel row 0 is the TOP of the image, but
origin is the world coord of the BOTTOM-LEFT pixel, so y is flipped).
"""
import numpy as np
import yaml
import networkx as nx
import csv

MAP_DIR = "/home/attiahimself/f1tenth_ws/src/slam_config"
YAML_PATH = f"{MAP_DIR}/levine_slam_map.yaml"


def build_skeleton_graph(skeleton):
    ys, xs = np.nonzero(skeleton)
    coords = set(zip(ys.tolist(), xs.tolist()))
    g = nx.Graph()
    g.add_nodes_from(coords)
    neighbor_offsets = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]
    for (y, x) in coords:
        for dy, dx in neighbor_offsets:
            n = (y + dy, x + dx)
            if n in coords:
                g.add_edge((y, x), n, weight=np.hypot(dy, dx))
    return g


def prune_to_cycle(g):
    g = g.copy()
    changed = True
    while changed:
        changed = False
        leaves = [n for n in g.nodes if g.degree[n] == 1]
        if leaves:
            g.remove_nodes_from(leaves)
            changed = True
    # Drop any now-isolated nodes / tiny disconnected debris, keep the largest component
    components = list(nx.connected_components(g))
    components.sort(key=len, reverse=True)
    main = components[0]
    return g.subgraph(main).copy()


def order_cycle(g):
    # Walk the loop starting from an arbitrary node, always to an unvisited
    # neighbor; works because after pruning every node has degree exactly 2
    # (a simple cycle) except possibly at thicker spots with degree 3+,
    # which we just walk through via the first unvisited neighbor.
    start = next(iter(g.nodes))
    path = [start]
    visited = {start}
    prev = None
    current = start
    while True:
        neighbors = [n for n in g.neighbors(current) if n != prev]
        unvisited = [n for n in neighbors if n not in visited]
        if not unvisited:
            break
        nxt = unvisited[0]
        path.append(nxt)
        visited.add(nxt)
        prev, current = current, nxt
        if len(visited) == g.number_of_nodes():
            break
    return path


def pixel_to_world(path, meta):
    res = meta["resolution"]
    ox, oy = meta["origin"][0], meta["origin"][1]
    height = np.load(f"{MAP_DIR}/centerline_skeleton.npy").shape[0]
    world = []
    for (row, col) in path:
        wx = ox + col * res
        wy = oy + (height - 1 - row) * res
        world.append((wx, wy))
    return world


def main():
    skeleton = np.load(f"{MAP_DIR}/centerline_skeleton.npy")
    with open(YAML_PATH) as f:
        meta = yaml.safe_load(f)

    g = build_skeleton_graph(skeleton)
    print(f"Raw skeleton graph: {g.number_of_nodes()} nodes")

    cycle_graph = prune_to_cycle(g)
    degrees = [d for _, d in cycle_graph.degree()]
    print(f"After pruning: {cycle_graph.number_of_nodes()} nodes, "
          f"degree distribution: {sorted(set(degrees))} "
          f"(want mostly 2s)")

    ordered_px = order_cycle(cycle_graph)
    print(f"Ordered path length: {len(ordered_px)} points "
          f"(graph has {cycle_graph.number_of_nodes()} — should match closely)")

    world_pts = pixel_to_world(ordered_px, meta)

    with open(f"{MAP_DIR}/centerline_raw.csv", "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["x", "y"])
        writer.writerows(world_pts)
    print(f"Saved {len(world_pts)} ordered centerline points to {MAP_DIR}/centerline_raw.csv")

    # Visualize ordering/direction with a color gradient
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from PIL import Image

    img = np.array(Image.open(f"{MAP_DIR}/levine_slam_map.pgm"))
    xs = [p[1] for p in ordered_px]
    ys = [p[0] for p in ordered_px]
    plt.figure(figsize=(10, 10))
    plt.imshow(img, cmap="gray", origin="upper")
    plt.scatter(xs, ys, c=range(len(xs)), cmap="rainbow", s=3)
    plt.title("Ordered centerline (color = order, blue->red = start->end)")
    plt.colorbar(label="point index")
    plt.savefig(f"{MAP_DIR}/centerline_ordered_debug.png", dpi=150)
    print(f"Saved debug overlay to {MAP_DIR}/centerline_ordered_debug.png")


if __name__ == "__main__":
    main()
