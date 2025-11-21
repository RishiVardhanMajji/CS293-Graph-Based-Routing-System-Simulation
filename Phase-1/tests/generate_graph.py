#!/usr/bin/env python3
import json, random, argparse
from math import sqrt

POI_TYPES = ["restaurant", "hospital", "pharmacy", "hotel", "petrol station", "atm"]
ROAD_TYPES = ["primary", "secondary", "tertiary", "local", "expressway"]

def generate_nodes(N):
    nodes = []
    for nid in range(N):
        lat = round(19.0 + random.uniform(-0.5, 0.5), 6)
        lon = round(72.85 + random.uniform(-0.5, 0.5), 6)

        pois = []
        if random.random() < 0.30:  # 30% nodes have a POI
            pois.append(random.choice(POI_TYPES))

        nodes.append({
            "id": nid,
            "lat": lat,
            "lon": lon,
            "pois": pois
        })
    return nodes


def euclidean(a, b):
    dx = a["lat"] - b["lat"]
    dy = a["lon"] - b["lon"]
    return sqrt(dx*dx + dy*dy)


def random_speed_profile():
    return [round(random.uniform(10, 60), 2) for _ in range(96)]


def generate_edges(nodes, M):
    N = len(nodes)
    edges = []

    # Step 1 — ensure the graph is connected: create a random spanning tree
    edge_id = 1000
    for i in range(1, N):
        u = i
        v = random.randint(0, i-1)

        length = round(euclidean(nodes[u], nodes[v]) * 1000, 2)  # meters
        avg_time = round(length / random.uniform(5, 20), 2)      # seconds

        edges.append({
            "id": edge_id,
            "u": u,
            "v": v,
            "length": length,
            "average_time": avg_time,
            "speed_profile": random_speed_profile(),
            "oneway": random.random() < 0.3,  # 30% one-way edges
            "road_type": random.choice(ROAD_TYPES)
        })
        edge_id += 1

    # Step 2 — add extra random edges
    while len(edges) < M:
        u = random.randint(0, N-1)
        v = random.randint(0, N-1)
        if u == v:
            continue

        length = round(euclidean(nodes[u], nodes[v]) * 1000, 2)
        avg_time = round(length / random.uniform(5, 20), 2)

        edges.append({
            "id": edge_id,
            "u": u,
            "v": v,
            "length": length,
            "average_time": avg_time,
            "speed_profile": random_speed_profile(),
            "oneway": random.random() < 0.3,
            "road_type": random.choice(ROAD_TYPES)
        })
        edge_id += 1

    return edges


def generate_graph(out_path, N, M):
    nodes = generate_nodes(N)
    edges = generate_edges(nodes, M)

    graph_json = {
        "meta": {
            "id": "generated_graph",
            "nodes": N,
            "description": "Auto-generated Phase-1 graph"
        },
        "nodes": nodes,
        "edges": edges
    }

    with open(out_path, "w") as f:
        json.dump(graph_json, f, indent=2)

    print(f"Generated graph: {N} nodes, {len(edges)} edges → {out_path}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("out", help="Output graph.json")
    parser.add_argument("--nodes", type=int, default=200, help="Number of nodes")
    parser.add_argument("--edges", type=int, default=400, help="Number of edges")
    args = parser.parse_args()

    generate_graph(args.out, args.nodes, args.edges)
