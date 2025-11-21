#!/usr/bin/env python3
import json, random, argparse

POI_TYPES = ["restaurant", "hospital", "pharmacy", "hotel", "petrol station", "atm"]
ROAD_TYPES = ["primary", "secondary", "tertiary", "local", "expressway"]

def load_graph(graph_path):
    with open(graph_path, "r") as f:
        G = json.load(f)
    nodes = [n["id"] for n in G["nodes"]]
    edges = [e["id"] for e in G["edges"]]
    return G, nodes, edges

def gen_knn_query(nodes, qid):
    return {
        "type": "knn",
        "id": qid,
        "poi": random.choice(POI_TYPES),
        "query_point": {
            "lat": round(18.5 + random.random() * 1.0, 6),
            "lon": round(72.5 + random.random() * 1.0, 6)
        },
        "k": random.randint(1, 10),
        "metric": random.choice(["euclidean", "shortest_path"])
    }

def gen_shortest_path_query(nodes, qid):
    src, tgt = random.sample(nodes, 2)
    mode = random.choice(["distance", "time"])

    q = {
        "type": "shortest_path",
        "id": qid,
        "source": src,
        "target": tgt,
        "mode": mode
    }

    # optional constraints
    if random.random() < 0.35:
        cons = {}
        if random.random() < 0.5:
            cons["forbidden_nodes"] = random.sample(nodes, 
                random.randint(1, min(3, len(nodes))))
        if random.random() < 0.5:
            cons["forbidden_road_types"] = random.sample(ROAD_TYPES, 
                random.randint(1, 2))
        q["constraints"] = cons

    return q

def gen_remove_edge(edges, qid):
    return {
        "type": "remove_edge",
        "id": qid,
        "edge_id": random.choice(edges)
    }

def gen_modify_edge(edges, qid):
    eid = random.choice(edges)
    patch = {}

    # ensure at least one field
    while not patch:
        if random.random() < 0.5:
            patch["length"] = round(random.uniform(50.0, 500.0), 2)

        if random.random() < 0.5:
            patch["average_time"] = round(random.uniform(5.0, 60.0), 2)

        if random.random() < 0.3:
            patch["road_type"] = random.choice(ROAD_TYPES)

        if random.random() < 0.2:
            patch["speed_profile"] = [round(random.uniform(10, 60), 2)
                                      for _ in range(96)]

    return {
        "type": "modify_edge",
        "id": qid,
        "edge_id": eid,
        "patch": patch
    }

def generate_queries(graph_path, out_path, N):
    G, nodes, edges = load_graph(graph_path)

    events = []
    qid = 1

    for _ in range(N):
        t = random.random()

        if t < 0.20:
            events.append(gen_knn_query(nodes, qid)); qid += 1

        elif t < 0.60:
            events.append(gen_shortest_path_query(nodes, qid)); qid += 1

        elif t < 0.75:
            events.append(gen_remove_edge(edges, qid)); qid += 1

        else:
            events.append(gen_modify_edge(edges, qid)); qid += 1

    output = {
        "meta": {"id": "auto_generated"},
        "events": events
    }

    with open(out_path, "w") as f:
        json.dump(output, f, indent=2)

    print(f"Generated {len(events)} queries → {out_path}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("graph", help="Path to graph.json")
    parser.add_argument("out", help="Output queries.json")
    parser.add_argument("--n", type=int, default=5000, help="Number of queries to generate")
    args = parser.parse_args()

    generate_queries(args.graph, args.out, args.n)
