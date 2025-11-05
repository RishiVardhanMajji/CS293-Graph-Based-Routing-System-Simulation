#!/usr/bin/env python3
import json, random, math, argparse

# allowed pois only from spec
POI_LIST = ["restaurant","hospital","pharmacy","hotel","atm","petrol station"]

def speed_profile(base=12.0, rush=6.0):
    prof = [base]*96
    for i in range(96):
        if 28 <= i <= 36 or 60 <= i <= 68:
            prof[i] = rush
    return prof

def make_graph(n, m, seed=0):
    rnd = random.Random(seed)
    nodes = []
    # random lat/lon around (19, 72) small bbox
    for i in range(n):
        lat = 19.0 + rnd.uniform(0, 0.01)
        lon = 72.0 + rnd.uniform(0, 0.01)

        pois = []
        # 100% valid POI categories
        if rnd.random() < 0.3: pois.append("restaurant")
        if rnd.random() < 0.1: pois.append("hospital")
        if rnd.random() < 0.15: pois.append("pharmacy")

        nodes.append({"id": i, "lat": lat, "lon": lon, "pois": pois})

    edges = []
    eid = 1001
    # ensure connectivity by linking a random spanning tree
    order = list(range(n))
    rnd.shuffle(order)
    for i in range(1, n):
        u = order[i]
        v = order[rnd.randrange(0, i)]
        length = rnd.randint(80, 250)
        oneway = rnd.random() < 0.2
        road_type = rnd.choice(["primary","secondary","tertiary","local","expressway"])
        avg_time = length / rnd.uniform(8, 15)
        edges.append({"id": eid, "u": u, "v": v, "length": float(length),
                      "average_time": float(avg_time), "speed_profile": speed_profile(),
                      "oneway": oneway, "road_type": road_type})
        eid += 1
    # add extra random edges
    for _ in range(m - (n - 1)):
        u = rnd.randrange(0, n)
        v = rnd.randrange(0, n)
        if u == v: continue
        length = rnd.randint(60, 300)
        oneway = rnd.random() < 0.3
        road_type = rnd.choice(["primary","secondary","tertiary","local","expressway"])
        avg_time = length / rnd.uniform(8, 15)
        edges.append({"id": eid, "u": u, "v": v, "length": float(length),
                      "average_time": float(avg_time), "speed_profile": speed_profile(),
                      "oneway": oneway, "road_type": road_type})
        eid += 1

    return {
        "meta": {"id": f"rand_{n}_{m}_{seed}", "nodes": n, "description": "Random Phase-1 graph"},
        "nodes": nodes,
        "edges": edges
    }

def make_queries(nq=10, n=20, seed=0):
    rnd = random.Random(seed)
    events = []
    # mix of shortest paths, time mode, constraints, knn, and updates
    for i in range(nq):
        t = rnd.random()
        if t < 0.4:
            # shortest path
            src = rnd.randrange(0, n)
            tgt = rnd.randrange(0, n)
            while tgt == src: tgt = rnd.randrange(0, n)
            mode = rnd.choice(["distance","time"])
            ev = {"type":"shortest_path","id": i+1, "source": src, "target": tgt, "mode": mode}
            if rnd.random() < 0.4:
                cons = {}
                if rnd.random() < 0.5: cons["forbidden_road_types"] = rnd.sample(["primary","secondary","local","expressway"], k=rnd.randrange(1,3))
                if rnd.random() < 0.3: cons["forbidden_nodes"] = [rnd.randrange(0,n)]
                if cons: ev["constraints"] = cons
            events.append(ev)

        elif t < 0.6:
            # knn
            lat = 19.0 + rnd.uniform(0, 0.01)
            lon = 72.0 + rnd.uniform(0, 0.01)
            metric = rnd.choice(["euclidean","shortest_path"])
            ev = {"type":"knn","id": i+1,"poi":"restaurant","query_point":{"lat":lat,"lon":lon},"k": rnd.randrange(1,5),"metric":metric}
            events.append(ev)

        elif t < 0.8:
            # modify edge
            eid = 1001 + rnd.randrange(0, max(1, n*2))
            patch = {}
            if rnd.random() < 0.5: patch["length"] = rnd.uniform(60, 320)
            if rnd.random() < 0.5: patch["average_time"] = rnd.uniform(5, 40)
            ev = {"type":"modify_edge","id": i+1, "edge_id": eid, "patch": patch}
            events.append(ev)

        else:
            # remove edge
            eid = 1001 + rnd.randrange(0, max(1, n*2))
            ev = {"type":"remove_edge","id": i+1, "edge_id": eid}
            events.append(ev)

    return {"meta":{"id":"rand_queries"},"events":events}

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--nodes", type=int, default=20)
    ap.add_argument("--edges", type=int, default=40)
    ap.add_argument("--queries", type=int, default=20)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--graph_out", default="graph_random.json")
    ap.add_argument("--queries_out", default="queries_random.json")
    args = ap.parse_args()

    g = make_graph(args.nodes, args.edges, seed=args.seed)
    q = make_queries(args.queries, n=args.nodes, seed=args.seed)
    with open(args.graph_out, "w") as f: json.dump(g, f, indent=2)
    with open(args.queries_out, "w") as f: json.dump(q, f, indent=2)

if __name__ == "__main__":
    main()
