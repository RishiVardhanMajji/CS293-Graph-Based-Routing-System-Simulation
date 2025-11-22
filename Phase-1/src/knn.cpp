#include "inc/graph.hpp"
#include <cmath>
#include <algorithm>
#include <iostream>

using namespace std;


// ---------------- Constants ----------------

const double INF = numeric_limits<double>::max();

// ---------------- KNN ----------------

json Graph::knn(const json& query) {
    string poiType = query["poi"];
    double qLat = query["query_point"]["lat"];
    double qLon = query["query_point"]["lon"];
    int k = query["k"];
    string metric = query.value("metric", "shortest_path");

    json res;
    res["id"] = query["id"];

    if (metric == "euclidean") {
        vector<pair<double, int>> candidates;
        int radius = 0;
        const int MAX_UNBOUNDED_GUARD = 1e4; 

        while (radius <= MAX_UNBOUNDED_GUARD) {
            // Gather-and-Sort Strategy
            for (int dx = -radius; dx <= radius; dx++) {
                for (int dy = -radius; dy <= radius; dy++) {
                    if (radius > 0 && abs(dx) < radius && abs(dy) < radius) continue;

                    string key = cellKey(qLat + dx * cellSize, qLon + dy * cellSize);
                    if (!poiBucketsByType[poiType].count(key)) continue;

                    for (int idx : poiBucketsByType[poiType][key]) {
                        // Dist in Degrees
                        double d = euclDist(qLat, qLon, nodes[idx].lat, nodes[idx].lon);
                        candidates.push_back({d, nodes[idx].id});
                    }
                }
            }
            
            if (candidates.size() >= k) {
                sort(candidates.begin(), candidates.end());
                double kth_dist = candidates[k-1].first;
                
                // Boundary Check in Degrees
                double dist_to_boundary = (radius + 1) * cellSize;
                if (kth_dist < dist_to_boundary) break;
            }
            
            radius++;
        }
        // IF radius reached limit AND we still don't have k results → fallback
        // force a full scan of all POIs of this type to ensure correctness.
        if (candidates.size() < k && poiBucketsByType.count(poiType)) {
            candidates.clear(); // Clear partials to avoid duplicates
            for (const auto& bucket : poiBucketsByType[poiType]) {
                for (int idx : bucket.second) {
                    double d = euclDist(qLat, qLon, nodes[idx].lat, nodes[idx].lon);
                    candidates.push_back({d, nodes[idx].id});
                }
            }
        }

        sort(candidates.begin(), candidates.end());
        vector<int> result;
        for (int i = 0; i < min((int)candidates.size(), k); i++) {
            result.push_back(candidates[i].second);
        }
        res["nodes"] = result;
        return res;
    }

    // Metric 2: Shortest Path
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