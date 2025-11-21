#include "inc/graph.hpp"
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


// modify_edge:

// // If we have removed, then restoring first:
    // if (remEdges.count(edgeID)) {
    //     Edge e = orgEdges[edgeID];

    //     // reinserting
    //     adj[e.u].push_back(e);
    //     if (!e.oneway) {
    //         Edge rev = e; rev.u = e.v; rev.v = e.u;
    //         adj[rev.u].push_back(rev);
    //     }
    //     remEdges.erase(edgeID);
    //     // since patch is empty, restore is done fully
    //     if (patch.empty()) return { {"id", query["id"]}, {"done", true} };
    // }

    // bool found = false;
    // if (patch.empty()) return { {"id", query["id"]}, {"done", false} };

    // for (auto &it : adj) {
    //     for (auto &edge : it.second) {
    //         if (edge.id == edgeID) {
    //             found = true;
    //             if (patch.contains("length")) edge.length = patch["length"];
    //             if (patch.contains("average_time")) edge.average_time = patch["average_time"];
    //             if (patch.contains("road_type")) edge.road_type = patch["road_type"];
    //             if (patch.contains("speed_profile")) 
    //                 edge.speed_profile = patch["speed_profile"].get<vector<double>>();
    //         }
    //     }
    // }

    // if (!found) return { {"id", query["id"]}, {"done", false} };

    // return { {"id", query["id"]}, {"done", true} };







    // remove_edge:

    // if (remEdges.count(edgeID)) return {{"id", query["id"]}, {"done", false}};

    // bool rem = false;
    // for (auto &it : adj) {
    //     auto &lst = it.second;
    //     for (auto edgeIt = lst.begin(); edgeIt != lst.end();) {
    //         if (edgeIt->id == edgeID) {
    //             edgeIt = lst.erase(edgeIt);
    //             rem = true;
    //         }
    //         else ++edgeIt;
    //     }
    // }

    // if (!rem) return {{"id", query["id"]}, {"done", false}};
    // remEdges.insert(edgeID);
    // return {{"id", query["id"]}, {"done", true}};




    // Graph() {} Constructor:

    // populate nodes map
    // for (const auto &n : nodesVec) {
    //     nodes[n.id] = n;
    // }

    // // for updates to work, using old maps
    // for (const auto &e : edgesVec) {
    //     adj[e.u].push_back(e); // push edge u->v
    //     orgEdges[e.id] = e;
    //     if (!e.oneway) {
    //         Edge rev = e;
    //         rev.v = e.u;
    //         rev.u= e.v;
    //         adj[e.v].push_back(rev); // add reverse if not oneway
    //     }
    // }

    // // new method, building id->idx, and contiguous nodes array
    // nodesArr.clear();
    // nodesArr.reserve(nodesVec.size());
    // for (const auto &n : nodesVec) {
    //     int idx = (int)nodesArr.size();
    //     idToIdx[n.id] = idx;
    //     nodesArr.push_back(n);
    // }
    // N = (int)nodesArr.size();

    // // building contiguous adjacency using indices:
    // adjArr.assign(N, {});
    // for (const auto &e : edgesVec) {
    //     auto itU = idToIdx.find(e.u);
    //     if (itU == idToIdx.end()) continue;
    //     int ui = itU->second;
    //     adjArr[ui].push_back(e); // store as-is (u,v are ids; we’ll map on the fly)
    //     if (!e.oneway) {
    //         Edge rev = e;
    //         rev.u = e.v;
    //         rev.v = e.u;
    //         auto itV = idToIdx.find(rev.u);
    //         if (itV != idToIdx.end()) {
    //             int vi = itV->second;
    //             adjArr[vi].push_back(rev);
    //         }
    //     }
    // }



    // Assuming you have the nlohmann/json.hpp file in your include path
// Downloaded it from: https://github.com/nlohmann/json