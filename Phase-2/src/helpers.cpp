#include "Phase-1/inc/graph.hpp"
#include <cmath>
#include <algorithm>
#include <iostream>
#include <numeric>
#include <set>

using namespace std;

// A safe value for the maximum number of edges in the graph, used for complexity calculations in the report.
const double INF = numeric_limits<double>::max();
const int MAX_NODES_PHASE2 = 5000; 

// ----------------------------------------------------------------------
// Helper: Modified Dijkstra for Yen's Algorithm
// Runs Dijkstra's on a graph with forbidden nodes/edges, returning the cost and path.
// ----------------------------------------------------------------------
pair<double, vector<int>> Graph::dijkstra_for_yen(int s, int t, const unordered_set<int>* excludedNodes, const unordered_set<string>* forbiddenRoads, const vector<pair<int, int>>* excludedEdges) {
    // Note: Since this is used within Yen's (where N <= 5000), using vectors for dist/parent/visited 
    // is acceptable, but we must reuse the main graph's arrays for size consistency.
    vector<double> current_dist(n, INF);
    vector<int> current_parent(n, -1);
    
    // Min-Heap: {distance, node_index}
    priority_queue<pair<double, int>, vector<pair<double, int>>, greater<pair<double, int>>> pq;

    current_dist[s] = 0.0;
    pq.push({0.0, s});

    // Helper set for fast edge exclusion lookup {u, v}
    unordered_set<long long> excluded_edge_set;
    if (excludedEdges) {
        for (const auto& p : *excludedEdges) {
            // Encode edge pair into a single long long for O(1) lookup
            excluded_edge_set.insert(((long long)p.first << 32) | p.second);
        }
    }

    while (!pq.empty()) {
        auto [d, u] = pq.top(); pq.pop();
        
        if (d > current_dist[u]) continue;
        if (u == t) break;

        // Skip forbidden nodes
        if (excludedNodes && excludedNodes->count(u)) continue;

        for (const auto &edge : adj[u]) {
            int v = edge.to;

            // Check if this edge (u -> v) is explicitly excluded for this iteration of Yen's
            if (excludedEdges) {
                if (excluded_edge_set.count(((long long)u << 32) | v)) continue;
            }
            // Check for general forbidden road types
            if (forbiddenRoads && forbiddenRoads->count(edge.road_type)) continue;

            // Note: Since K Shortest Paths requires path by distance, we use edge.length (not time)
            double w = edge.length;

            if (current_dist[u] + w < current_dist[v]) {
                current_dist[v] = current_dist[u] + w;
                current_parent[v] = u;
                pq.push({current_dist[v], v});
            }
        }
    }

    // Reconstruct path
    vector<int> path;
    if (current_dist[t] < INF) {
        for (int cur = t; cur != -1; cur = current_parent[cur])
            path.push_back(nodes[cur].id);
        reverse(path.begin(), path.end());
    }

    return {current_dist[t], path};
}

// ----------------------------------------------------------------------
// Phase 2 Helper: Calculates the percentage of overlapping edges between two paths
// ----------------------------------------------------------------------
double Graph::calculatePathOverlap(const vector<int>& p1, const vector<int>& p2) {
    if (p1.size() < 2 || p2.size() < 2) return 0.0;

    // Build edge set for p1 for O(1) lookup
    unordered_set<long long> p1_edges;
    for (size_t i = 0; i < p1.size() - 1; ++i) {
        // Encode edge: u -> v
        long long u_id = p1[i];
        long long v_id = p1[i+1];
        p1_edges.insert((u_id << 32) | v_id);
    }

    int common_edges = 0;
    for (size_t i = 0; i < p2.size() - 1; ++i) {
        long long u_id = p2[i];
        long long v_id = p2[i+1];
        if (p1_edges.count((u_id << 32) | v_id)) {
            common_edges++;
        }
    }

    // Overlap is measured against the shorter path's length to avoid division by zero
    // Total edges in the shorter path
    int total_edges = min((int)p1.size() - 1, (int)p2.size() - 1);
    if (total_edges == 0) return 0.0;
    
    // Percentage of common edges in p2 relative to p2's total length (for simple percentage)
    return (double)common_edges / ((double)p2.size() - 1) * 100.0;
}

