#include "../inc/graph.hpp"
#include <cmath>
#include <algorithm>
#include <iostream>
#include <numeric>
#include <set>
#include <vector>
#include <functional>

using namespace std;

const double INF = numeric_limits<double>::max();
const int MAX_NODES_PHASE2 = 5000; 
const double DEG_TO_METERS = 111000.0;   // keep as you had it (euclDist * DEG_TO_METERS -> meters)
const double BDA_EPS = 1e-9;
const double HEURISTIC_SCALE= 0.5;
inline unsigned long long packEdgeKey(int u, int v) {
    return ((long long)u << 32) | (unsigned int)v;
}

// ----------------------------------------------------------------------
// Helper: Build Reverse Graph (Local to Phase 2)
// ----------------------------------------------------------------------
void Graph::build_reverse_adj(int n, const vector<vector<AdjEdge>>& adj, vector<vector<AdjEdge>>& adj_rev) {
    adj_rev.assign(n, vector<AdjEdge>());
    for (int u = 0; u < n; ++u) {
        for (const auto& e : adj[u]) {
            AdjEdge rev_e = e;
            rev_e.to = u; // Point back to u (source of original)
            adj_rev[e.to].push_back(rev_e);
        }
    }
}

// ----------------------------------------------------------------------
// Phase 2 Helper: BIDIRECTIONAL A* for Yen's Algorithm (Corrected)
// ----------------------------------------------------------------------
// n, s, t, adj, adj_rev, nodes passed explicitly (local helper)
pair<double, vector<int>> Graph::bidirectional_astar_yen(
    int n, int s, int t,
    const vector<vector<AdjEdge>>& adj,
    const vector<vector<AdjEdge>>& adj_rev,
    const vector<Node>& nodes,
    function<double(int,int)> heuristicMeters, 
    const unordered_set<int>* excludedNodes,
    const vector<pair<int, int>>* excludedEdges
) {
    if (excludedNodes) {
        if (excludedNodes->count(s) || excludedNodes->count(t)) return {INF, {}};
    }

    // PQs: store f = g + h
    priority_queue<pair<double,int>, vector<pair<double,int>>, greater<pair<double,int>>> pq_f, pq_b;
    vector<double> g_f(n, INF), g_b(n, INF);
    vector<int> parent_f(n, -1), parent_b(n, -1);
    vector<char> closed_f(n, 0), closed_b(n, 0);

    unordered_set<long long> excluded_edge_set;
    if (excludedEdges) {
        for (const auto &p : *excludedEdges) excluded_edge_set.insert(packEdgeKey(p.first, p.second));
    }

    // init
    g_f[s] = 0.0;
    g_b[t] = 0.0;
    double h_s_t = heuristicMeters(s, t);
    double h_t_s = heuristicMeters(t, s);

    pq_f.push({g_f[s] + h_s_t, s});
    pq_b.push({g_b[t] + h_t_s, t});

    auto top_f = [&]() { return pq_f.empty() ? numeric_limits<double>::infinity() : pq_f.top().first; };
    auto top_b = [&]() { return pq_b.empty() ? numeric_limits<double>::infinity() : pq_b.top().first; };

    double best_mu = INF;
    int meet_node = -1;

    while (!pq_f.empty() && !pq_b.empty()) {
        // Stopping condition: if lower bounds can't improve best_mu
        if (top_f() + top_b() >= best_mu - BDA_EPS) break;

        // Expand side with smaller top f-value (balanced by f, not by size)
        if (top_f() <= top_b()) {
            auto [f_u, u] = pq_f.top(); pq_f.pop();

            // stale check BEFORE closing
            double h_u = heuristicMeters(u, t);
            if (f_u > g_f[u] + h_u + BDA_EPS) continue;
            if (closed_f[u]) continue;
            closed_f[u] = 1;

            // if backward closed already, potential meeting
            if (closed_b[u]) {
                double cand = g_f[u] + g_b[u];
                if (cand < best_mu) { best_mu = cand; meet_node = u; }
            }

            for (const auto &edge : adj[u]) {
                if (!edge.active) continue;
                int v = edge.to;

                if (excludedNodes && excludedNodes->count(v)) continue;
                if (excludedEdges && excluded_edge_set.count(packEdgeKey(u, v))) continue;

                double w = edge.length;
                if (g_f[u] + w < g_f[v]) {
                    g_f[v] = g_f[u] + w;
                    parent_f[v] = u;
                    double f_v = g_f[v] + heuristicMeters(v, t);
                    pq_f.push({f_v, v});

                    if (closed_b[v]) {
                        double cand = g_f[v] + g_b[v];
                        if (cand < best_mu) { best_mu = cand; meet_node = v; }
                    }
                }
            }
        } else {
            auto [f_v, v] = pq_b.top(); pq_b.pop();

            double h_v = heuristicMeters(v, s);
            if (f_v > g_b[v] + h_v + BDA_EPS) continue;
            if (closed_b[v]) continue;
            closed_b[v] = 1;

            if (closed_f[v]) {
                double cand = g_f[v] + g_b[v];
                if (cand < best_mu) { best_mu = cand; meet_node = v; }
            }

            // traverse incoming edges via adj_rev (edges u -> v in original)
            for (const auto &edge : adj_rev[v]) {
                if (!edge.active) continue;
                int u = edge.to; // source of original edge u->v

                if (excludedNodes && excludedNodes->count(u)) continue;
                if (excludedEdges && excluded_edge_set.count(packEdgeKey(u, v))) continue;

                double w = edge.length;
                if (g_b[v] + w < g_b[u]) {
                    g_b[u] = g_b[v] + w;
                    parent_b[u] = v;
                    double f_u = g_b[u] + heuristicMeters(u, s);
                    pq_b.push({f_u, u});

                    if (closed_f[u]) {
                        double cand = g_f[u] + g_b[u];
                        if (cand < best_mu) { best_mu = cand; meet_node = u; }
                    }
                }
            }
        }
    }

    vector<int> path;
    if (best_mu < INF && meet_node != -1) {
        // forward chain: s -> ... -> meet_node
        int cur = meet_node;
        vector<int> forward_nodes;
        while (cur != -1) { forward_nodes.push_back(nodes[cur].id); cur = parent_f[cur]; }
        reverse(forward_nodes.begin(), forward_nodes.end());
        path.insert(path.end(), forward_nodes.begin(), forward_nodes.end());

        // backward chain: meet_node -> ... -> t (skip meet_node duplicate)
        cur = parent_b[meet_node];
        while (cur != -1) { path.push_back(nodes[cur].id); cur = parent_b[cur]; }
    }

    return { best_mu < INF ? best_mu : INF, path };
}

// ----------------------------------------------------------------------
// Phase 2 Helper: Path Overlap
// ----------------------------------------------------------------------
double Graph::calculatePathOverlap(const vector<int>& p1, const vector<int>& p2) {
    if (p1.size() < 2 || p2.size() < 2) return 0.0;
    unordered_set<long long> p1_edges;
    for (size_t i = 0; i + 1 < p1.size(); ++i) p1_edges.insert(packEdgeKey(p1[i], p1[i+1]));
    int common_edges = 0;
    for (size_t i = 0; i + 1 < p2.size(); ++i) if (p1_edges.count(packEdgeKey(p2[i], p2[i+1]))) common_edges++;
    return (double)common_edges / (double)(p2.size() - 1) * 100.0;
}

