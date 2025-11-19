#include "graph.hpp"
#include <cmath>
#include <algorithm>
#include <iostream>

using namespace std;


// ---------------- Constants ----------------

// Safe infinity value
const double INF = numeric_limits<double>::max();

// ---------------- KNN (Spatial & Network) ----------------

json Graph::knn(const json& query) {
    string poiType = query["poi"];
    double qLat = query["query_point"]["lat"];
    double qLon = query["query_point"]["lon"];
    int k = query["k"];
    string metric = query["metric"];

    json res;
    res["id"] = query["id"];

    // === Metric 1: Euclidean (Grid + Max-Heap) ===
    if (metric == "euclidean") {
        // Max-Heap: Stores K closest. Top is the worst of the K.
        priority_queue<pair<double, int>> pq; 

        int radius = 0;
        const int MAX_SEARCH_RADIUS = 20; 

        while (radius <= MAX_SEARCH_RADIUS) {
            bool foundInLayer = false;

            for (int dx = -radius; dx <= radius; dx++) {
                for (int dy = -radius; dy <= radius; dy++) {
                    if (radius > 0 && abs(dx) < radius && abs(dy) < radius) continue;

                    string key = cellKey(qLat + dx * cellSize, qLon + dy * cellSize);
                    if (!poiBucketsByType[poiType].count(key)) continue;

                    for (int idx : poiBucketsByType[poiType][key]) {
                        double d = euclDist(qLat, qLon, nodes[idx].lat, nodes[idx].lon);
                        
                        // Heap Logic: Keep only K best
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
            // Optimization: If we have K items and didn't find any in this layer, likely done.
            if (pq.size() == k && !foundInLayer && radius > 1) break;
            radius++;
        }

        vector<pair<double, int>> temp;
        while (!pq.empty()) {
            temp.push_back(pq.top());
            pq.pop();
        }
        sort(temp.begin(), temp.end()); // Sort ascending for output

        vector<int> result;
        for (const auto &p : temp) result.push_back(p.second);
        res["nodes"] = result;
        return res;
    }

    // === Metric 2: Shortest Path (Dijkstra) ===
    
    // Use optimized O(1) grid search to find the start node
    int src = findNearestNode(qLat, qLon); 
    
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

        if (targetPOIs.count(u)) {
            resultNodes.push_back(nodes[u].id);
        }

        for (const auto &edge : adj[u]) {
            if (!edge.active) continue;
            
            // Network Distance KNN usually uses length, not time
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
