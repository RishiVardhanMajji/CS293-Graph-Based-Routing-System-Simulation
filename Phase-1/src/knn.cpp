#include "inc/graph.hpp"
#include <cmath>
#include <algorithm>
#include <iostream>

using namespace std;


// ---------------- Constants ----------------

const double INF = numeric_limits<double>::max();
// FIX C: 1 Degree Lat ~= 111320 meters. 
const double METERS_PER_DEG = 111320.0; 
// Safe max speed for A* heuristic (approx 216 km/h)
const double MAX_SPEED_MPS = 60.0; 


/*
knn() (Euclidean)Function: Finds the k nearest Points of Interest (POIs) based on straight-line distance.
Algorithm: Spatial Grid Expansion with a Max-Heap.Efficiency: It expands outward from the query's grid cell and maintains a Priority Queue of size k. 
By stopping early when the search radius exceeds the distance to the farthest node in the heap, 
it avoids sorting all candidates (O(N log N)) and processes only a tiny fraction of nodes (O(C log k)), providing near-instant results.

knn() (Shortest Path)Function: Finds the k nearest POIs based on actual road network travel distance.
Algorithm: Dijkstra’s Algorithm (Single-Source, Multi-Target).Efficiency: It starts the search from the nearest node (found instantly via the grid) and explores the network, adding POIs to a list as they are "settled." 
The algorithm terminates immediately after finding k POIs. This evaluation prevents exploring the entire graph, utilizing the property that Dijkstra visits nodes in strictly increasing order of distance.
*/

// ---------------- KNN (Spatial & Network) ----------------

json Graph::knn(const json& query) {
    string poiType = query["poi"];
    double qLat = query["query_point"]["lat"];
    double qLon = query["query_point"]["lon"];
    int k = query["k"];
    string metric = query.value("metric", "shortest_path");

    json res;
    res["id"] = query["id"];

    if (metric == "euclidean") {
        priority_queue<pair<double, int>> pq; 
        int radius = 0;
        const int MAX_UNBOUNDED_GUARD = 50; 

        while (true) { 
            bool foundInLayer = false;
            for (int dx = -radius; dx <= radius; dx++) {
                for (int dy = -radius; dy <= radius; dy++) {
                    if (radius > 0 && abs(dx) < radius && abs(dy) < radius) continue;

                    string key = cellKey(qLat + dx * cellSize, qLon + dy * cellSize);
                    if (!poiBucketsByType[poiType].count(key)) continue;

                    for (int idx : poiBucketsByType[poiType][key]) {
                        double d = euclDist(qLat, qLon, nodes[idx].lat, nodes[idx].lon);
                        if (pq.size() < k) {
                            pq.push({d, nodes[idx].id});
                            foundInLayer = true;
                        } else if (d < pq.top().first) {
                            pq.pop(); 
                            pq.push({d, nodes[idx].id}); 
                            foundInLayer = true;
                        }
                    }
                }
            }
            
            // Use METERS for boundary check
            if (pq.size() == k) {
                double farthest_found_dist = pq.top().first;
                double dist_to_boundary = (radius * cellSize) * METERS_PER_DEG;
                if (farthest_found_dist < dist_to_boundary) break; 
            }
            
            if (radius >= MAX_UNBOUNDED_GUARD) break; 
            radius++;
        }

        vector<pair<double, int>> temp;
        while (!pq.empty()) { temp.push_back(pq.top()); pq.pop(); }
        sort(temp.begin(), temp.end());

        vector<int> result;
        for (const auto &p : temp) result.push_back(p.second);
        res["nodes"] = result;
        return res;
    }

    // Metric 2: Shortest Path
    int src = findNearestNode(qLat, qLon); 
    if (src == -1) {
        res["nodes"] = json::array();
        return res;
    }
    unordered_set<int> targetPOIs;
    for (const auto &[cell, list] : poiBucketsByType[poiType])
        for (int idx : list) targetPOIs.insert(idx);

    fill(dist.begin(), dist.end(), INF);
    fill(visited.begin(), visited.end(), false);
    
    priority_queue<pair<double, int>, vector<pair<double, int>>, greater<pair<double, int>>> pq;
    dist[src] = 0.0;
    pq.push({0.0, src});

    vector<int> resultNodes;

    while (!pq.empty() && resultNodes.size() < k) {
        auto [d, u] = pq.top(); pq.pop();
        if (d > dist[u]) continue;
        if (visited[u]) continue;
        visited[u] = true;

        if (targetPOIs.count(u)) resultNodes.push_back(nodes[u].id);

        for (const auto &edge : adj[u]) {
            if (!edge.active) continue;
            double w = edge.length; 
            if (dist[u] + w < dist[edge.to]) {
                dist[edge.to] = dist[u] + w;
                pq.push({dist[edge.to], edge.to});
            }
        }
    }

    res["nodes"] = resultNodes;
    return res;
}
// ... Phase 2 stubs ...