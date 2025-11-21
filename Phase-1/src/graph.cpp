#include "inc/graph.hpp"
#include <cmath>
#include <algorithm>
#include <iostream>

using namespace std;

// ---------------- Helpers ----------------  -> in helpers.cpp

// ---------------- Constructors ----------------

Graph::Graph() {}

Graph::Graph(const vector<Node>& nodesVec, const vector<Edge>& edgesVec) {
    n = nodesVec.size();
    nodes = nodesVec;
    adj.resize(n);
    
    // Pre-allocate working vectors
    dist.resize(n);
    parent.resize(n);
    visited.resize(n);

    // 1. Map ID -> Index
    for (int i = 0; i < n; i++) idToIdx[nodes[i].id] = i;

    // 2. Build Adjacency List & Spatial Grid for Nodes
    for (const auto &e : edgesVec) {
        if (!idToIdx.count(e.u) || !idToIdx.count(e.v)) continue;
        int u = idToIdx.at(e.u);
        int v = idToIdx.at(e.v);

        AdjEdge fwd{v, e.id, e.length, e.average_time, e.road_type, e.speed_profile, true};
        adj[u].push_back(fwd);
        edgePos[e.id] = {u, (int)adj[u].size() - 1};
        active.push_back(true);

        if (!e.oneway) {
            AdjEdge rev{u, e.id, e.length, e.average_time, e.road_type, e.speed_profile, true};
            adj[v].push_back(rev);
        }
    }

    // 3. Build Node Grid (for fast start-node snapping)
    for (int i = 0; i < n; i++) {
        nodeBuckets[cellKey(nodes[i].lat, nodes[i].lon)].push_back(i);
    }
    
    // 4. Build POI Grid (for fast KNN)
    for (int i = 0; i < n; i++) {
        for (const auto &poi : nodes[i].pois) {
            poiBucketsByType[poi][cellKey(nodes[i].lat, nodes[i].lon)].push_back(i);
        }
    }
}

// ---------------- Dynamic Updates ---------------- -> in dynamic_updates.cpp

// ---------------- Shortest Path (A* Search) ---------------- -> in shortest_path.cpp

// ---------------- KNN (Spatial & Network) ---------------- -> in knn.cpp

// ---------------- Phase 2 Placeholders ----------------

json Graph::k_shortest_paths(const json& query) {
    return {{"id", query["id"]}, {"paths", json::array()}};
}
json Graph::k_shortest_paths_heuristic(const json& query) {
    return {{"id", query["id"]}, {"paths", json::array()}};
}
json Graph::approx_shortest_path(const json& query) {
    return {{"id", query["id"]}, {"distances", json::array()}};
}



//Explanations
/*

1. Graph() ConstructorFunction: Initializes the Adjacency List and builds Spatial Indexes from the raw JSON data.Algorithm: Hash-based Spatial Indexing (Grid Partitioning).Efficiency: Besides standard graph building, it populates nodeBuckets and poiBuckets by hashing latitude/longitude into grid keys. This pre-processing takes $O(N)$ once but enables all future spatial lookups to run in $O(1)$ average time, avoiding the need to scan the entire node list for every query.

2. findNearestNode()Function: specific graph node ID closest to a user’s generic latitude/longitude query.Algorithm: Grid-Based Perimeter Search.Efficiency: Instead of calculating the distance to every node in the graph ($O(N)$), this function checks only the specific grid cell containing the coordinate and its immediate neighbors using nodeBuckets. This reduces the search space from $100,000+$ nodes to usually fewer than 50, making the start-node lookup effectively $O(1)$.

4. knn() (Metric: Euclidean)Function: Finds the $k$ nearest Points of Interest (POIs) based on straight-line distance.Algorithm: Spatial Grid Expansion with a Max-Heap.Efficiency: It expands outward from the query's grid cell and maintains a Priority Queue of size $k$. By stopping early when the search radius exceeds the distance to the farthest node in the heap, it avoids sorting all candidates ($O(N \log N)$) and processes only a tiny fraction of nodes ($O(C \log k)$), providing near-instant results.

5. knn() (Metric: Shortest Path)Function: Finds the $k$ nearest POIs based on actual road network travel distance.Algorithm: Dijkstra’s Algorithm (Single-Source, Multi-Target).Efficiency: It starts the search from the nearest node (found instantly via the grid) and explores the network, adding POIs to a list as they are "settled." The algorithm terminates immediately after finding $k$ POIs. This lazy evaluation prevents exploring the entire graph, utilizing the property that Dijkstra visits nodes in strictly increasing order of distance.

6. compTimeCost()Function: Calculates the time required to traverse an edge based on the current simulated time of day.Algorithm: Direct Lookup with Modular Arithmetic.Efficiency: It maps the current accumulated travel time to one of the 96 traffic slots (15-minute intervals) using modulo math. This allows for dynamic, traffic-aware routing in $O(1)$ constant time per edge relaxation, ensuring the A* search remains fast even with complex time-dependent weights.
*/