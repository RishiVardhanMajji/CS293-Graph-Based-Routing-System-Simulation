#include "../inc/graph.hpp"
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

// ---------------- Helpers ----------------

// ---------------- Constructors ----------------

Graph::Graph() {}

Graph::Graph(const vector<Node>& nodesVec, const vector<Edge>& edgesVec) {
    n = nodesVec.size();
    nodes = nodesVec;
    adj.resize(n);
    dist.resize(n);
    parent.resize(n);
    visited.resize(n);

    for (int i = 0; i < n; i++) idToIdx[nodes[i].id] = i;

    for (const auto &e : edgesVec) {
        if (!idToIdx.count(e.u) || !idToIdx.count(e.v)) continue;
        int u = idToIdx.at(e.u);
        int v = idToIdx.at(e.v);

        // FIX A & B: Store both directions in edgePos and use edgeActive map
        AdjEdge fwd{v, e.id, e.length, e.average_time, e.road_type, e.speed_profile, true};
        adj[u].push_back(fwd);
        edgePos[e.id].push_back({u, (int)adj[u].size() - 1});
        edgeActive[e.id] = true;

        if (!e.oneway) {
            AdjEdge rev{u, e.id, e.length, e.average_time, e.road_type, e.speed_profile, true};
            adj[v].push_back(rev);
            edgePos[e.id].push_back({v, (int)adj[v].size() - 1});
        }
    }

    for (int i = 0; i < n; i++) {
        nodeBuckets[cellKey(nodes[i].lat, nodes[i].lon)].push_back(i);
    }
    for (int i = 0; i < n; i++) {
        for (const auto &poi : nodes[i].pois) {
            poiBucketsByType[poi][cellKey(nodes[i].lat, nodes[i].lon)].push_back(i);
        }
    }
}

// ---------------- Dynamic Updates ----------------

// ---------------- Shortest Path ----------------

// ---------------- KNN ----------------

