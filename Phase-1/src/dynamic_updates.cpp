#include "inc/graph.hpp"
#include <cmath>
#include <algorithm>
#include <iostream>

using namespace std;

// ---------------- Dynamic Updates ----------------

json Graph::remove_edge(const json& query) {
    int edgeid = query.value("edge_id", -1);
    
    if (!edgeActive.count(edgeid) || !edgeActive[edgeid])
        return {{"id", query["id"]}, {"done", false}};

    for (auto& p : edgePos[edgeid]) {
        adj[p.first][p.second].active = false;
    }
    edgeActive[edgeid] = false;
    
    return {{"id", query["id"]}, {"done", true}};
}

json Graph::modify_edge(const json& query) {
    int edgeid = query.value("edge_id", -1);
    if (!edgePos.count(edgeid)) return {{"id", query["id"]}, {"done", false}};

    json patch = query.value("patch", json::object());

    // 1. Restoring if inactive
    if (!edgeActive[edgeid]) {
        for (auto& p : edgePos[edgeid]) adj[p.first][p.second].active = true;
        edgeActive[edgeid] = true;
        if (patch.empty()) return {{"id", query["id"]}, {"done", true}};
    }

    if (patch.empty()) return {{"id", query["id"]}, {"done", false}};

    // 2. Applying updates to ALL instances
    for (auto& p : edgePos[edgeid]) {
        AdjEdge &e = adj[p.first][p.second];
        if (patch.contains("length")) e.length = patch["length"];
        if (patch.contains("average_time")) e.average_time = patch["average_time"];
        if (patch.contains("road_type")) e.road_type = patch["road_type"];
        if (patch.contains("speed_profile")) e.speed_profile = patch["speed_profile"].get<vector<double>>();
    }

    return {{"id", query["id"]}, {"done", true}};
}
