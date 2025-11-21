#include "inc/graph.hpp"
#include <cmath>
#include <algorithm>
#include <iostream>

using namespace std;


// ---------------- Dynamic Updates ----------------

json Graph::remove_edge(const json& query) {
    int edgeid = query["edge_id"];
    if (!edgePos.count(edgeid) || !active[edgeid])
        return {{"id", query["id"]}, {"done", false}};

    auto [u, idx] = edgePos[edgeid];
    adj[u][idx].active = false;
    active[edgeid] = false;
    return {{"id", query["id"]}, {"done", true}};
}

json Graph::modify_edge(const json& query) {
    int edgeid = query["edge_id"];
    if (!edgePos.count(edgeid))//is edgeid present in edgePos
        return {{"id", query["id"]}, {"done", false}};

    auto [u, idx] = edgePos[edgeid];
    AdjEdge &e = adj[u][idx];
    json patch;
    if(query.contains("patch"))patch = query["patch"];
    else patch= json::object();

    if (!active[edgeid]) {
        e.active = true;
        active[edgeid] = true;
        if (patch.empty()) return {{"id", query["id"]}, {"done", true}};
    }

    if (patch.empty()) return {{"id", query["id"]}, {"done", false}};

    if (patch.contains("length")) e.length = patch["length"];
    if (patch.contains("average_time")) e.average_time = patch["average_time"];
    if (patch.contains("road_type")) e.road_type = patch["road_type"];
    if (patch.contains("speed_profile"))
        e.speed_profile = patch["speed_profile"].get<vector<double>>();

    return {{"id", query["id"]}, {"done", true}};
}
