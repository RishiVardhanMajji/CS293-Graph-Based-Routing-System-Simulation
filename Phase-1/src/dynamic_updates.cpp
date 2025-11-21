#include "inc/graph.hpp"
#include <cmath>
#include <algorithm>
#include <iostream>

using namespace std;

// ---------------- Dynamic Updates ----------------

json Graph::remove_edge(const json& query) {
    if (!query.contains("edge_id")) return {{"error", "Missing edge_id"}};
    int edgeid = query["edge_id"];
    
    // FIX A: Use .count() on map
    if (!edgeActive.count(edgeid) || !edgeActive[edgeid])
        return {{"id", query["id"]}, {"done", false}};

    // FIX B: Disable ALL instances (fwd and rev)
    for (auto& p : edgePos[edgeid]) {
        int u = p.first, idx = p.second;
        if (u >= 0 && u < (int)adj.size() && idx >= 0 && idx < (int)adj[u].size())
            adj[u][idx].active = false;
    }
    edgeActive[edgeid] = false;
    
    return {{"id", query["id"]}, {"done", true}};
}

json Graph::modify_edge(const json& query) {
    if (!query.contains("edge_id")) return {{"error", "Missing edge_id"}};
    int edgeid = query["edge_id"];
    
    if (!edgePos.count(edgeid)) return {{"id", query["id"]}, {"done", false}};

    json patch = query.value("patch", json::object());

    if (!edgeActive[edgeid]) {
        // Restore
        for (auto& p : edgePos[edgeid]) {
            int u = p.first, idx = p.second;
            if (u >= 0 && u < (int)adj.size() && idx >= 0 && idx < (int)adj[u].size())
                adj[u][idx].active = false;
        }
        edgeActive[edgeid] = true;
        if (patch.empty()) return {{"id", query["id"]}, {"done", true}};
    }

    if (patch.empty()) return {{"id", query["id"]}, {"done", false}};

    // Update ALL instances
    for (auto& p : edgePos[edgeid]) {
        AdjEdge &e = adj[p.first][p.second];
        
        if (patch.contains("length")) e.length = patch["length"];
        if (patch.contains("average_time")) e.average_time = patch["average_time"];
        if (patch.contains("road_type")) e.road_type = patch["road_type"];
        if (patch.contains("speed_profile"))
            e.speed_profile = patch["speed_profile"].get<vector<double>>();
    }

    return {{"id", query["id"]}, {"done", true}};
}
