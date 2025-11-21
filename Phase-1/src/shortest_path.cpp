
#include "inc/graph.hpp"
#include <cmath>
#include <algorithm>
#include <iostream>

using namespace std;

/// ---------------- Constants ----------------

const double INF = numeric_limits<double>::max();
// FIX C: 1 Degree Lat ~= 111320 meters. 
const double METERS_PER_DEG = 111320.0; 
// Safe max speed for A* heuristic (approx 216 km/h)
const double MAX_SPEED_MPS = 60.0; 
/*
shortest_path()Function: Computes the optimal route between two nodes, minimizing either distance or travel time.
Algorithm: A Search Algorithm (A*); Efficiency: For time-based routing, it uses the heuristic ($h = distance / V_{max\_safe}$). 
Unlike Dijkstra’s algorithm, which expands in all directions like a circle, this heuristic directs the search towards the target. 
This prunes the search space significantly, resulting in faster execution while mathematically guaranteeing the correct optimal path.
*/

// ---------------- Shortest Path ----------------

json Graph::shortest_path(const json& query) {
    if (!query.contains("source") || !query.contains("target")) 
         return {{"id", query.value("id", -1)}, {"possible", false}};
         
    int s_id = query["source"];
    int t_id = query["target"];
    
    // FIX E: Safe check
    if (!idToIdx.count(s_id) || !idToIdx.count(t_id)) 
         return {{"id", query.value("id", -1)}, {"possible", false}};

    int s = idToIdx.at(s_id);
    int t = idToIdx.at(t_id);
    string mode = query.value("mode", "distance");

    unordered_set<int> forbiddenNodes;
    unordered_set<string> forbiddenRoads;
    
    if (query.contains("constraints")) {
        const auto& constraints = query["constraints"];
        if (constraints.contains("forbidden_nodes")) {
            for (int x : constraints["forbidden_nodes"]) 
                if (idToIdx.count(x)) forbiddenNodes.insert(idToIdx[x]);
        }
        if (constraints.contains("forbidden_road_types")) {
            for (const auto& x : constraints["forbidden_road_types"]) 
                forbiddenRoads.insert(x);
        }
    }
    
    if (forbiddenNodes.count(s) || forbiddenNodes.count(t)) 
         return {{"id", query["id"]}, {"possible", false}};

    fill(dist.begin(), dist.end(), INF);
    fill(visited.begin(), visited.end(), false);
    parent.assign(n, -1);

    using P = pair<double, int>;
    priority_queue<P, vector<P>, greater<P>> pq;
    
    dist[s] = 0.0;
    
    // Heuristic uses METERS now
    double h = 0.0;
    if (mode == "distance") {
        h = euclDist(nodes[s].lat, nodes[s].lon, nodes[t].lat, nodes[t].lon);
    } else {
        h = euclDist(nodes[s].lat, nodes[s].lon, nodes[t].lat, nodes[t].lon) / MAX_SPEED_MPS;
    }
    
    pq.push({h, s});

    while (!pq.empty()) {
        auto [f, u] = pq.top(); pq.pop();

        if (visited[u]) continue;
        visited[u] = true;
        if (u == t) break;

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
                    heuristic = euclDist(nodes[v].lat, nodes[v].lon, nodes[t].lat, nodes[t].lon) / MAX_SPEED_MPS;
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
