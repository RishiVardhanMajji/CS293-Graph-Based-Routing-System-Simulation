#!/usr/bin/env python3
"""
checker_phase1_full.py

Usage:
    python3 checker_phase1_full.py graph.json queries.json out.json

This script:
 - loads graph.json, queries.json (expects wrapper {meta, events})
 - loads out.json (expects {meta, results})
 - replays queries, computing expected outputs
 - compares expected vs actual and prints a detailed report

Notes:
 - Time modeling for "time" mode uses piecewise 15-min slots (96 slots) and
   simulates traversal across multiple slots correctly.
 - Patch fields supported: length, average_time, speed_profile, road_type
 - remove_edge: first remove -> done: true, subsequent removes -> done: false
 - modify_edge on a removed edge -> restore original then apply patch
"""
import json, sys, math, heapq, copy
from collections import defaultdict

EPS = 1e-3  # tolerance for numeric comparisons

def load_json(path):
    with open(path, 'r') as f:
        return json.load(f)

# ---------------- Graph utilities ----------------
class Edge:
    def __init__(self, eid,u,v,length,avg_time,sp,oneway,road_type):
        self.id = int(eid)
        self.u = int(u)
        self.v = int(v)
        self.length = float(length)
        self.average_time = float(avg_time)
        self.speed_profile = list(sp) if sp is not None else []
        self.oneway = bool(oneway)
        self.road_type = road_type

    def copy(self):
        return Edge(self.id,self.u,self.v,self.length,self.average_time,list(self.speed_profile),self.oneway,self.road_type)

def build_graph_from_json(Gj):
    nodes = {}
    for n in Gj["nodes"]:
        nodes[int(n["id"])] = {"lat": float(n["lat"]), "lon": float(n["lon"]), "pois": [p for p in n.get("pois",[])]}
    # canonical forward edges map
    canonical = {}
    adj = defaultdict(list)
    for e in Gj["edges"]:
        eid = int(e["id"])
        u = int(e["u"]); v = int(e["v"])
        sp = e.get("speed_profile", [])
        edge = Edge(eid,u,v,e.get("length",0.0), e.get("average_time",0.0), sp, e.get("oneway",False), e.get("road_type",""))
        canonical[eid] = edge.copy()
        adj[u].append(edge.copy())
        if not edge.oneway:
            rev = edge.copy()
            rev.u, rev.v = edge.v, edge.u
            adj[rev.u].append(rev)
    return nodes, canonical, adj

# Remove edge by id from adjacency (both directions)
def remove_edge_from_adj(adj, eid):
    removed_any = False
    for u in list(adj.keys()):
        newlist = [ee for ee in adj[u] if ee.id != eid]
        if len(newlist) != len(adj[u]):
            removed_any = True
            adj[u] = newlist
    return removed_any

# Reinsert canonical forward edge (and reverse if needed)
def restore_edge_to_adj(adj, canonical, eid):
    if eid not in canonical:
        return False
    e = canonical[eid].copy()
    adj[e.u].append(e)
    if not e.oneway:
        rev = e.copy(); rev.u, rev.v = e.v, e.u
        adj[rev.u].append(rev)
    return True

# Apply patch dict to all occurrences in adj and canonical
def apply_patch_to_edge(adj, canonical, eid, patch):
    applied = False
    # apply to adjacency entries
    for u in list(adj.keys()):
        for ee in adj[u]:
            if ee.id == eid:
                if "length" in patch: ee.length = float(patch["length"])
                if "average_time" in patch: ee.average_time = float(patch["average_time"])
                if "speed_profile" in patch:
                    ee.speed_profile = list(patch["speed_profile"])
                if "road_type" in patch:
                    ee.road_type = patch["road_type"]
                applied = True
    # apply to canonical forward copy if present
    if eid in canonical:
        ce = canonical[eid]
        if "length" in patch: ce.length = float(patch["length"])
        if "average_time" in patch: ce.average_time = float(patch["average_time"])
        if "speed_profile" in patch: ce.speed_profile = list(patch["speed_profile"])
        if "road_type" in patch: ce.road_type = patch["road_type"]
        applied = True
    return applied

# -------------- distance/time computations ----------------
def eucl_dist(lat1, lon1, lat2, lon2):
    dx = lat1 - lat2
    dy = lon1 - lon2
    return math.hypot(dx, dy)

# Compute travel time on a single edge by simulating slotwise traversal.
# speed_profile values in m/s; avg_time fallback (seconds).
def travel_time_with_profile(length_m, start_time_s, speed_profile, avg_time):
    if not speed_profile or len(speed_profile) == 0:
        return float(avg_time)
    rem = float(length_m)
    t = 0.0
    cur = float(start_time_s)
    nslots = len(speed_profile)
    # guard against insane zero speeds by falling back to avg_time
    # but we still try piecewise simulation if possible.
    max_iter = 10000
    iterc = 0
    while rem > 1e-9 and iterc < max_iter:
        iterc += 1
        slot = int(cur // 900) % nslots
        speed = float(speed_profile[slot])
        if speed <= 1e-12:
            # fallback: use avg_time for whole edge
            return float(avg_time)
        # time left in current slot in seconds
        slot_end = (int(cur // 900) + 1) * 900.0
        time_slot_left = slot_end - cur
        dist_in_slot = speed * time_slot_left
        if dist_in_slot >= rem:
            # finish within this slot
            t_needed = rem / speed
            t += t_needed
            cur += t_needed
            rem = 0.0
            break
        else:
            # consume slot, advance
            t += time_slot_left
            cur = slot_end
            rem -= dist_in_slot
    if iterc >= max_iter:
        # fallback
        return float(avg_time)
    return t

# Dijkstra for distance mode (static weights)
def dijkstra_distance(adj, src):
    dist = {}
    parent = {}
    for u in adj.keys():
        dist[u] = float('inf')
    dist[src] = 0.0
    pq = [(0.0, src)]
    while pq:
        d,u = heapq.heappop(pq)
        if d > dist.get(u, float('inf')): continue
        for e in adj.get(u, []):
            v = e.v
            w = e.length
            if dist.get(u,float('inf')) + w + EPS < dist.get(v, float('inf')):
                dist[v] = dist[u] + w
                parent[v] = u
                heapq.heappush(pq, (dist[v], v))
    return dist, parent

# Dijkstra for time mode (time-dependent weights). Returns arrival times & parent built using labels for earliest arrival.
def dijkstra_time(adj, src):
    dist = {}
    parent = {}
    for u in adj.keys():
        dist[u] = float('inf')
    dist[src] = 0.0
    pq = [(0.0, src)]
    while pq:
        t,u = heapq.heappop(pq)
        if t > dist.get(u, float('inf')): continue
        for e in adj.get(u, []):
            v = e.v
            # compute travel time starting at t
            if e.speed_profile:
                travel = travel_time_with_profile(e.length, t, e.speed_profile, e.average_time)
            else:
                travel = e.average_time
            arrival = t + travel
            if arrival + EPS < dist.get(v, float('inf')):
                dist[v] = arrival
                parent[v] = u
                heapq.heappush(pq, (arrival, v))
    return dist, parent

# Reconstruct path from parent map
def reconstruct_path(parent, src, tgt):
    if tgt not in parent and tgt != src:
        # possible direct src==tgt handled by caller
        # but if no parent then unreachable
        if src == tgt:
            return [src]
        return None
    path = []
    cur = tgt
    path.append(cur)
    while cur != src:
        if cur not in parent:
            return None
        cur = parent[cur]
        path.append(cur)
    path.reverse()
    return path

# Validate a path sequence against adjacency, constraints
def validate_path_sequence(adj, path, forbid_nodes, forbid_road_types):
    # path is list of node ids
    if not path or len(path) == 0: return False, "empty path"
    for i in range(len(path)-1):
        u = path[i]; v = path[i+1]
        # check forbidden nodes
        if v in forbid_nodes:
            return False, f"node {v} forbidden"
        # find an edge u->v that's allowed
        found = False
        for e in adj.get(u, []):
            if e.v == v:
                if e.road_type in forbid_road_types:
                    continue
                found = True
                break
        if not found:
            return False, f"no edge {u}->{v}"
    return True, ""

# Compute path total distance
def compute_path_distance(adj, path):
    if not path: return None
    total = 0.0
    for i in range(len(path)-1):
        u=path[i]; v=path[i+1]
        # pick the first matching edge (forward)
        found = False
        for e in adj.get(u, []):
            if e.v == v:
                total += e.length
                found = True
                break
        if not found:
            return None
    return total

# Compute path total time (simulate sequentially)
def compute_path_time(adj, path):
    if not path: return None
    curtime = 0.0
    for i in range(len(path)-1):
        u=path[i]; v=path[i+1]
        found = False
        for e in adj.get(u, []):
            if e.v == v:
                # compute travel time starting at curtime
                if e.speed_profile:
                    travel = travel_time_with_profile(e.length, curtime, e.speed_profile, e.average_time)
                else:
                    travel = e.average_time
                curtime += travel
                found = True
                break
        if not found:
            return None
    return curtime

# Single-source distances used for knn (distance mode)
def single_source_distances(adj, src):
    dist = {}
    for u in adj.keys(): dist[u] = float('inf')
    dist[src] = 0.0
    pq = [(0.0, src)]
    while pq:
        d,u = heapq.heappop(pq)
        if d > dist.get(u, float('inf')): continue
        for e in adj.get(u, []):
            v = e.v; w = e.length
            if dist.get(u,float('inf')) + w + EPS < dist.get(v, float('inf')):
                dist[v] = dist[u] + w
                heapq.heappush(pq,(dist[v], v))
    return dist

# ------------- main replay & compare -----------------
def compare_outputs(graph_path, queries_path, out_path):
    Gj = load_json(graph_path)
    Qj = load_json(queries_path)
    Oj = load_json(out_path)

    # handle wrapper formats
    events = Qj.get("events", None)
    if events is None:
        # if queries are plain array
        events = Qj if isinstance(Qj, list) else []
    results = Oj.get("results", None)
    if results is None:
        # if output is plain array
        results = Oj if isinstance(Oj, list) else []
    # map results by id for quick lookup (but keep order checking)
    res_by_id = {r.get("id", None): r for r in results}

    nodes, canonical, adj = build_graph_from_json(Gj)

    removed = set()
    report = []
    total = len(events)
    fails = 0

    for idx, q in enumerate(events):
        qid = q.get("id", None)
        qtype = q.get("type", None)
        expected = None
        ok = True
        msgs = []

        # process update to local graph state first (so subsequent queries reflect changes)
        if qtype == "remove_edge":
            eid = int(q["edge_id"])
            # expected done semantics
            if eid in removed:
                expected = {"id": qid, "done": False}
            else:
                # remove; if not present then done false
                removed_any = remove_edge_from_adj(adj, eid)
                if removed_any:
                    removed.add(eid)
                    expected = {"id": qid, "done": True}
                else:
                    expected = {"id": qid, "done": False}
        elif qtype == "modify_edge":
            eid = int(q["edge_id"])
            patch = q.get("patch", {})
            # if removed -> restore original canonical then apply patch (simpler semantics)
            if eid in removed:
                restored = restore_edge_to_adj(adj, canonical, eid)
                if restored:
                    removed.remove(eid)
                # if patch empty -> per simplified spec we treat as done:true
                if not patch:
                    expected = {"id": qid, "done": True}
                else:
                    applied = apply_patch_to_edge(adj, canonical, eid, patch)
                    expected = {"id": qid, "done": bool(applied)}
            else:
                # edge present -> if patch empty -> done: false (spec variant) ; here we follow simpler rule:
                if not patch:
                    expected = {"id": qid, "done": False}
                else:
                    applied = apply_patch_to_edge(adj, canonical, eid, patch)
                    expected = {"id": qid, "done": bool(applied)}
        elif qtype == "shortest_path":
            src = int(q["source"]); tgt = int(q["target"])
            mode = q.get("mode","distance")
            constraints = q.get("constraints", {})
            forbid_nodes = set(constraints.get("forbidden_nodes", []))
            forbid_road_types = set(constraints.get("forbidden_road_types", []))

            if mode == "distance":
                dist, parent = dijkstra_distance(adj, src)
                if dist.get(tgt, float('inf')) == float('inf'):
                    expected = {"id": qid, "possible": False}
                else:
                    path = reconstruct_path(parent, src, tgt)
                    if path is None:
                        expected = {"id": qid, "possible": False}
                    else:
                        # apply constraints validation (ensure path doesn't use forbidden nodes/road types)
                        valid, reason = validate_path_sequence(adj, path, forbid_nodes, forbid_road_types)
                        if not valid:
                            # If the path found violates constraints, we attempt to run Dijkstra pruning edges/nodes
                            # build a temporary adjacency with those forbidden edges/nodes removed
                            temp_adj = {}
                            for u, elist in adj.items():
                                if u in forbid_nodes: continue
                                temp_adj[u] = []
                                for ee in elist:
                                    if ee.v in forbid_nodes: continue
                                    if ee.road_type in forbid_road_types: continue
                                    temp_adj[u].append(ee)
                            dist2, parent2 = dijkstra_distance(temp_adj, src)
                            if dist2.get(tgt, float('inf')) == float('inf'):
                                expected = {"id": qid, "possible": False}
                            else:
                                path2 = reconstruct_path(parent2, src, tgt)
                                expected = {"id": qid, "possible": True, "path": path2, "minimum_distance": dist2[tgt]}
                        else:
                            expected = {"id": qid, "possible": True, "path": path, "minimum_distance": dist[tgt]}
            else:
                # time mode: run time-dependent Dijkstra
                distt, parentt = dijkstra_time(adj, src)
                if distt.get(tgt, float('inf')) == float('inf'):
                    expected = {"id": qid, "possible": False}
                else:
                    path = reconstruct_path(parentt, src, tgt)
                    expected = {"id": qid, "possible": True, "path": path, "minimum_time": distt[tgt]}
        elif qtype == "knn":
            poi = q.get("poi") or q.get("type")  # tolerate either
            qpt = q.get("query_point", {})
            qlat = float(qpt.get("lat",0.0)); qlon = float(qpt.get("lon",0.0))
            k = int(q.get("k",1))
            metric = q.get("metric","euclidean")
            # collect candidate nodes with that poi
            candidates = []
            for nid, nd in nodes.items():
                # case-insensitive compare
                pois = [p.lower() for p in nd.get("pois",[])]
                if poi and poi.lower() in pois:
                    candidates.append(nid)
            if not candidates:
                expected = {"id": qid, "nodes": []}
            else:
                if metric == "euclidean":
                    candlist = []
                    for nid in candidates:
                        nd = nodes[nid]
                        d = eucl_dist(qlat, qlon, nd["lat"], nd["lon"])
                        candlist.append((d, nid))
                    candlist.sort()
                    ans = [nid for _, nid in candlist[:k]]
                    expected = {"id": qid, "nodes": ans}
                else:
                    # shortest_path metric (distance): find nearest node to query_point, then run single-source distances
                    # find nearest node (by euclidean)
                    nearest = min(nodes.keys(), key=lambda nid: eucl_dist(qlat,qlon, nodes[nid]["lat"], nodes[nid]["lon"]))
                    distmap = single_source_distances(adj, nearest)
                    candlist = []
                    for nid in candidates:
                        d = distmap.get(nid, float('inf'))
                        if d == float('inf'): continue
                        candlist.append((d, nid))
                    candlist.sort()
                    ans = [nid for _, nid in candlist[:k]]
                    expected = {"id": qid, "nodes": ans}
        else:
            expected = {"id": qid, "error":"unknown_query_type"}

        # Retrieve actual result by id
        actual = res_by_id.get(qid, None)
        if actual is None:
            ok = False
            msgs.append("missing result for id")
        else:
            # remove processing_time if present before comparing
            actual_copy = {k:v for k,v in actual.items() if k != "processing_time"}
            # normalize keys that may be "minimum_dist" or similar
            # Compare expected to actual using rules per type
            if qtype in ("remove_edge","modify_edge"):
                # both should have 'done' boolean
                exp_done = expected.get("done", None)
                act_done = actual_copy.get("done", None)
                if exp_done is not None:
                    if exp_done != act_done:
                        ok = False
                        msgs.append(f"done mismatch expected={exp_done} actual={act_done}")
            elif qtype == "shortest_path":
                exp_possible = expected.get("possible", False)
                act_possible = actual_copy.get("possible", False)
                if exp_possible != act_possible:
                    ok = False
                    msgs.append(f"possible mismatch exp={exp_possible} act={act_possible}")
                elif exp_possible:
                    # check path validity and numeric value
                    exp_path = expected.get("path", [])
                    act_path = actual_copy.get("path", [])
                    if exp_path is None or act_path is None:
                        ok = False
                        msgs.append("path missing")
                    else:
                        # validate returned path is legal
                        valid, reason = validate_path_sequence(adj, act_path, set(q.get("constraints", {}).get("forbidden_nodes", [])), set(q.get("constraints", {}).get("forbidden_road_types", [])))
                        if not valid:
                            ok = False
                            msgs.append("returned path invalid: " + reason)
                        else:
                            # compute numeric cost of returned path
                            if q.get("mode","distance") == "distance":
                                act_cost = compute_path_distance(adj, act_path)
                                exp_cost = expected.get("minimum_distance", None)
                                if act_cost is None:
                                    ok = False
                                    msgs.append("couldn't compute act path distance")
                                else:
                                    if abs(act_cost - act_cost) > 1e9:
                                        pass
                                    if exp_cost is not None and abs(act_cost - exp_cost) > EPS:
                                        # maybe actual file used key "minimum_distance" but different numeric due to tie; we also check our computed best
                                        # compute best using Dijkstra and compare to reported
                                        distmap, _ = dijkstra_distance(adj, q['source'])
                                        best = distmap.get(q['target'], float('inf'))
                                        if abs(act_cost - best) > 1e-3 and abs(actual_copy.get("minimum_distance", act_cost) - best) > 1e-3:
                                            ok = False
                                            msgs.append(f"distance mismatch act_path_cost={act_cost:.6f} reported_dist={actual_copy.get('minimum_distance')} best={best:.6f}")
                            else:
                                act_time = compute_path_time(adj, act_path)
                                exp_time = expected.get("minimum_time", None)
                                if act_time is None:
                                    ok = False
                                    msgs.append("couldn't compute act path time")
                                else:
                                    if exp_time is not None and abs(act_time - exp_time) > 1e-2:
                                        # compute best by time-dependent dijkstra and compare
                                        bestt, _ = dijkstra_time(adj, q['source'])
                                        best_val = bestt.get(q['target'], float('inf'))
                                        if abs(act_time - best_val) > 1e-2 and abs(actual_copy.get("minimum_time", act_time) - best_val) > 1e-2:
                                            ok = False
                                            msgs.append(f"time mismatch act_path_time={act_time:.3f} reported_time={actual_copy.get('minimum_time')} best={best_val:.3f}")
            elif qtype == "knn":
                exp_nodes = set(expected.get("nodes", []))
                act_nodes = set(actual_copy.get("nodes", []))
                # nodes count condition
                if len(actual_copy.get("nodes", [])) > q.get("k", len(exp_nodes)):
                    ok = False
                    msgs.append("knn returned more than k nodes")
                # check each returned node actually has the poi
                poi = q.get("poi") or q.get("type")
                for nid in actual_copy.get("nodes", []):
                    if nid not in nodes:
                        ok = False
                        msgs.append(f"knn returned unknown node {nid}")
                    else:
                        pois = [p.lower() for p in nodes[nid].get("pois",[])]
                        if poi.lower() not in pois:
                            ok = False
                            msgs.append(f"knn returned node {nid} without poi {poi}")
                # compare sets (order not important)
                # allow expected nodes to be subset if fewer available
                if exp_nodes and act_nodes:
                    if not act_nodes.issubset(set(nodes.keys())):
                        ok = False
                        msgs.append("knn returned invalid node ids")
                # also compare by computing our own knn and reporting deviations
                # compute ours
                if q.get("metric","euclidean") == "euclidean":
                    candlist = []
                    for nid in nodes:
                        if poi.lower() in [p.lower() for p in nodes[nid].get("pois",[]) ]:
                            d = eucl_dist(q['query_point']['lat'], q['query_point']['lon'], nodes[nid]['lat'], nodes[nid]['lon'])
                            candlist.append((d,nid))
                    candlist.sort()
                    our = set([nid for _,nid in candlist[:q.get("k",1)]])
                    if act_nodes != our:
                        msgs.append(f"knn euclidean mismatch expected_set={our} actual_set={act_nodes}")
                else:
                    # shortest_path metric: compute nearest node -> single source distances
                    qlat = q['query_point']['lat']; qlon=q['query_point']['lon']
                    nearest = min(nodes.keys(), key=lambda nid: eucl_dist(qlat, qlon, nodes[nid]['lat'], nodes[nid]['lon']))
                    dmap = single_source_distances(adj, nearest)
                    candlist=[]
                    for nid in nodes:
                        if poi.lower() in [p.lower() for p in nodes[nid].get("pois",[])]:
                            d = dmap.get(nid, float('inf'))
                            if d != float('inf'): candlist.append((d,nid))
                    candlist.sort()
                    our = set([nid for _,nid in candlist[:q.get("k",1)]])
                    if act_nodes != our:
                        msgs.append(f"knn shortest_path mismatch expected_set={our} actual_set={act_nodes}")

        status = "OK" if ok else "FAIL"
        if not ok:
            fails += 1
        report.append((qid, qtype, status, msgs))
    # print report
    for qid, qtype, status, msgs in report:
        line = f"[{status}] id={qid} type={qtype}"
        print(line)
        if msgs:
            for m in msgs:
                print("   -", m)
    print("---- SUMMARY ----")
    print(f"Total queries checked: {total}")
    print(f"Failures: {fails}")
    if fails == 0:
        print("ALL OK ✅")
    else:
        print("There are mismatches. Inspect above details.")
    return 0

if __name__ == "__main__":
    if len(sys.argv) != 4:
        print("Usage: python3 checker_phase1_full.py graph.json queries.json out.json")
        sys.exit(1)
    sys.exit(compare_outputs(sys.argv[1], sys.argv[2], sys.argv[3]))
