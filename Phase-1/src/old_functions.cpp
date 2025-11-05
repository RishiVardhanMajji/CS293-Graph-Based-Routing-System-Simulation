#include "graph.hpp"
#include <iostream>
#include <queue>
#include <cmath>
using namespace std;

Graph::Graph() {}

// Distance-Only Dijkstra for shortest_path:
json Graph::shortest_path(const json& query) {
    int src = query["source"];
    int tgt = query["target"];
    const int INF = 1e9;

    unordered_map<int, double> dist;
    unordered_map<int, int> parent;
    for (auto &n : nodes) dist[n.first] = INF;
    
    // Min-Heap for Dijkstra (sorted by min dist):
    priority_queue<pair<double, int>, vector<pair<double, int>>, greater<pair<double, int>>> pq;
    dist[src] = 0.0;
    pq.push({0.0, src});

    while (!pq.empty()) {
        auto [d, u] = pq.top(); pq.pop();
        if (d > dist[u]) continue;
        
        if (u == tgt) break;
        
        for (auto &edge : adj[u]) {
            int v = edge.v;            // changed from targetNodeID
            double w = edge.length;    // changed from len

            if (dist[u] + w < dist[v]) {
                dist[v] = dist[u] + w;
                parent[v] = u;
                pq.push({dist[v], v});
            }
        }
    }

    json res;
    res["id"] = query["id"];

    if (dist[tgt] >= INF) {
        res["possible"] = false;
        return res;
    }

    // reconstructing the path:
    vector<int> path;
    int cur = tgt;
    path.push_back(cur);
    while (cur != src) {
        cur = parent[cur];
        path.push_back(cur);
    }
    reverse(path.begin(), path.end());

    res["possible"] = true;
    res["minimum_dist"] = dist[tgt];   // unchanged name as per your version
    res["path"] = path;
    return res;
}


// Simple KNN, using Euclidean Metric only:
json Graph::knn(const json& query) {
    string poiType = query["type"];
    auto qp = query["query_point"];
    double qLat = qp["lat"];
    double qLon = qp["lon"];
    int k = query["k"];
    string metric = query["metric"]; // euclidean or shortest-path

    vector<pair<double, int>> cand;

    for (auto &p : nodes) {
        const Node &nd = p.second;
        for (auto &poi : nd.pois) {
            if (poi == poiType) {
                double d = euclDist(qLat, qLon, nd.lat, nd.lon);
                cand.push_back({d, nd.id});
                break;
            }
        }
    }

    json res;
    res["id"] = query["id"];
    if (cand.empty()) { // If no nodes are found
        res["nodes"] = vector<int>();
        return res;
    }

    sort(cand.begin(), cand.end());
    vector<int> ans;
    for (int i = 0; (i < (int)cand.size() && i < k); i++) ans.push_back(cand[i].second);

    res["nodes"] = ans;
    return res;
}
