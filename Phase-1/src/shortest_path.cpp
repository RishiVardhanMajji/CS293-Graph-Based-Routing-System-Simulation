
#include "graph.hpp"
#include <cmath>
#include <algorithm>
#include <iostream>

using namespace std;

// ---------------- Constants ----------------

// Safe infinity value
const double INF = numeric_limits<double>::max();

// A* Heuristic Safety Constant (1000 m/s).
// This must be > any real speed on the map.
// It allows A* to run correctly (admissible) and efficiently (pruning) for time-based queries.
const double HEURISTIC_MAX_SPEED_MPS = 1000.0; 


// ---------------- Shortest Path (A* Search) ----------------

json Graph::shortest_path(const json& query) {
    int s = idToIdx[query["source"]];
    int t = idToIdx[query["target"]];
    string mode = query.value("mode", "distance");

    unordered_set<int> forbiddenNodes;
    unordered_set<string> forbiddenRoads;
    if (query.contains("constraints")) {
        if (query["constraints"].contains("forbidden_nodes"))
            for (int x : query["constraints"]["forbidden_nodes"])
                if (idToIdx.count(x)) forbiddenNodes.insert(idToIdx[x]);
        
        if (query["constraints"].contains("forbidden_road_types"))
            for (const auto& x : query["constraints"]["forbidden_road_types"])
                forbiddenRoads.insert(x);
    }

    // Lazy Reset (Fastest way to clear state)
    fill(dist.begin(), dist.end(), INF);
    fill(visited.begin(), visited.end(), false);
    parent.assign(n, -1);

    // A* Priority Queue: Stores {f_score, node_index}
    using P = pair<double, int>;
    priority_queue<P, vector<P>, greater<P>> pq;
    
    dist[s] = 0.0;
    
    // Initial Heuristic
    double h = 0.0;
    if (mode == "distance") {
        h = euclDist(nodes[s].lat, nodes[s].lon, nodes[t].lat, nodes[t].lon);
    } else {
        // A* Time Heuristic: Dist / MaxSpeed. Guaranteed admissible.
        h = euclDist(nodes[s].lat, nodes[s].lon, nodes[t].lat, nodes[t].lon) / HEURISTIC_MAX_SPEED_MPS;
    }
    
    pq.push({h, s});

    while (!pq.empty()) {
        auto [f, u] = pq.top(); pq.pop();

        if (visited[u]) continue;
        visited[u] = true;

        if (u == t) break; // Target reached

        for (const auto &edge : adj[u]) {
            if (!edge.active) continue;
            
            int v = edge.to;
            if (forbiddenNodes.count(v)) continue;
            if (forbiddenRoads.count(edge.road_type)) continue;

            double weight = (mode == "distance") ? edge.length : compTimeCost(dist[u], edge);
            double newDist = dist[u] + weight;

            if (newDist < dist[v]) {
                dist[v] = newDist;
                parent[v] = u;

                double heuristic = 0.0;
                if (mode == "distance") {
                    heuristic = euclDist(nodes[v].lat, nodes[v].lon, nodes[t].lat, nodes[t].lon);
                } else {
                    heuristic = euclDist(nodes[v].lat, nodes[v].lon, nodes[t].lat, nodes[t].lon) / HEURISTIC_MAX_SPEED_MPS;
                }

                pq.push({newDist + heuristic, v});
            }
        }
    }

    json res;
    res["id"] = query["id"];
    
    if (dist[t] >= INF) {
        res["possible"] = false;
    } else {
        vector<int> path;
        for (int cur = t; cur != -1; cur = parent[cur])
            path.push_back(nodes[cur].id);
        reverse(path.begin(), path.end());

        res["possible"] = true;
        if (mode == "distance") res["minimum_distance"] = dist[t];
        else res["minimum_time"] = dist[t];
        res["path"] = path;
    }
    return res;
}
