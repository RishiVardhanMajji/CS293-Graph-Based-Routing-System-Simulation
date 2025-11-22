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
// Constants
const double BDA_EPS = 1e-9;
const double DEG_TO_METERS = 111000.0; 

inline long long packEdgeKey(int u, int v) {
    return ((long long)u << 32) | (unsigned int)v;
}

// Helper to build local Reverse Graph
void build_reverse_adj(int n, const vector<vector<AdjEdge>>& adj, vector<vector<AdjEdge>>& adj_rev) {
    adj_rev.assign(n, vector<AdjEdge>());
    for (int u = 0; u < n; ++u) {
        for (const auto& e : adj[u]) {
            AdjEdge rev_e = e;
            rev_e.to = u; // Point back to source
            adj_rev[e.to].push_back(rev_e);
        }
    }
}

// ----------------------------------------------------------------------
// Phase 2 Helper: BIDIRECTIONAL A* for Yen's Algorithm (Corrected)
// ----------------------------------------------------------------------
pair<double, vector<int>> bidirectional_astar_yen(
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

    // Priority queues store f = g + h
    priority_queue<pair<double,int>, vector<pair<double,int>>, greater<pair<double,int>>> pq_f, pq_b;
    vector<double> g_f(n, INF), g_b(n, INF);
    vector<int> parent_f(n, -1), parent_b(n, -1);
    vector<char> closed_f(n, 0), closed_b(n, 0);

    unordered_set<long long> excluded_edge_set;
    if (excludedEdges) {
        for (const auto &p : *excludedEdges) excluded_edge_set.insert(packEdgeKey(p.first, p.second));
    }

    // Init
    g_f[s] = 0.0;
    g_b[t] = 0.0;
    
    double h_s_t = heuristicMeters(s, t);
    double h_t_s = heuristicMeters(t, s);
    
    pq_f.push({g_f[s] + h_s_t, s});
    pq_b.push({g_b[t] + h_t_s, t});

    double best_mu = INF;
    int meet_node = -1;

    auto top_f = [&]() { return pq_f.empty() ? numeric_limits<double>::infinity() : pq_f.top().first; };
    auto top_b = [&]() { return pq_b.empty() ? numeric_limits<double>::infinity() : pq_b.top().first; };

    while (!pq_f.empty() && !pq_b.empty()) {
        // Stopping condition: Lower bounds exceed best found path
        if (top_f() + top_b() >= best_mu + (h_s_t + h_t_s)*0.0 ) {
             // Standard approximation for stopping A* bidirectional
             // If min F values sum > best_mu, we can't find a better path.
             // (Using consistent Heuristic property).
             break;
        }

        // Expand smaller frontier
        if (pq_f.size() < pq_b.size()) { // Or compare top_f() <= top_b()
            auto [f_u, u] = pq_f.top(); pq_f.pop();
            
            if (closed_f[u]) continue;
            closed_f[u] = 1;

            // Check meeting
            if (closed_b[u]) {
                double cand = g_f[u] + g_b[u];
                if (cand < best_mu) { best_mu = cand; meet_node = u; }
            }
            
            double h_u = heuristicMeters(u, t);
            if (f_u > g_f[u] + h_u + BDA_EPS) continue;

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
            auto [f_v, v] = pq_b.top(); pq_b.pop(); // v is current node in backward search
            
            if (closed_b[v]) continue;
            closed_b[v] = 1;

            if (closed_f[v]) {
                double cand = g_f[v] + g_b[v];
                if (cand < best_mu) { best_mu = cand; meet_node = v; }
            }
            
            double h_v = heuristicMeters(v, s);
            if (f_v > g_b[v] + h_v + BDA_EPS) continue;

            // Traverse Reverse Graph: edges pointing TO v (u -> v)
            for (const auto &edge : adj_rev[v]) {
                if (!edge.active) continue;
                int u = edge.to; // Source of original edge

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

    // Reconstruct
    vector<int> path;
    if (best_mu < INF && meet_node != -1) {
        // Forward chain
        int cur = meet_node;
        while (cur != -1) { path.push_back(nodes[cur].id); cur = parent_f[cur]; }
        reverse(path.begin(), path.end());

        // Backward chain (meet_node -> ... -> t)
        cur = parent_b[meet_node];
        while (cur != -1) { path.push_back(nodes[cur].id); cur = parent_b[cur]; }
    }

    return { best_mu < INF ? best_mu : INF, path };
}

// ----------------------------------------------------------------------
// Phase 2 Helper: Overlap Calculation
// ----------------------------------------------------------------------
double Graph::calculatePathOverlap(const vector<int>& p1, const vector<int>& p2) {
    if (p1.size() < 2 || p2.size() < 2) return 0.0;
    unordered_set<long long> p1_edges;
    for (size_t i = 0; i < p1.size() - 1; ++i) p1_edges.insert(packEdgeKey(p1[i], p1[i+1]));
    
    int common_edges = 0;
    for (size_t i = 0; i < p2.size() - 1; ++i) {
        if (p1_edges.count(packEdgeKey(p2[i], p2[i+1]))) common_edges++;
    }
    return (double)common_edges / (double)(p2.size() - 1) * 100.0;
}

// ----------------------------------------------------------------------
// Phase 2: K Shortest Paths (Exact) - Yen's Algorithm
// ----------------------------------------------------------------------
json Graph::k_shortest_paths(const json& query) {
    if (!query.contains("source") || !query.contains("target") || !query.contains("k")) 
        return {{"id", query.value("id", -1)}, {"error", "Missing arguments"}};
    int s_id = query["source"]; int t_id = query["target"]; int k = query["k"];
    if (!idToIdx.count(s_id) || !idToIdx.count(t_id)) return {{"id", query.value("id", -1)}, {"paths", json::array()}};
    int s = idToIdx.at(s_id); int t = idToIdx.at(t_id);

    // Build Local Reverse Graph for Bidirectional A*
    vector<vector<AdjEdge>> adj_rev;
    build_reverse_adj(n, adj, adj_rev);
    
    // Heuristic Lambda
    auto heuristicMeters = [&](int u, int v) {
        return euclDist(nodes[u].lat, nodes[u].lon, nodes[v].lat, nodes[v].lon) * DEG_TO_METERS;
    };

    priority_queue<SimplePath, vector<SimplePath>, greater<SimplePath>> B;
    vector<PathResult> A;
    
    // 1. P1
    auto [cost1, path1_ids] = bidirectional_astar_yen(n, s, t, adj, adj_rev, nodes, heuristicMeters, nullptr, nullptr);
    if (path1_ids.empty()) return {{"id", query["id"]}, {"paths", json::array()}};
    A.push_back({path1_ids, cost1, 0.0});

    // 2. Yen's Iteration
    for (int k_idx = 1; k_idx < k; ++k_idx) {
        PathResult P_prev = A.back();
        vector<int> P_prev_indices;
        for (int id : P_prev.path) if(idToIdx.count(id)) P_prev_indices.push_back(idToIdx.at(id));
        
        for (size_t i = 0; i < P_prev_indices.size() - 1; ++i) {
            int spurNode = P_prev_indices[i];
            vector<int> rootPathIndices;
            for(size_t j=0; j<=i; ++j) rootPathIndices.push_back(P_prev_indices[j]);
            
            vector<pair<int, int>> excluded_edges;
            for (const auto& path_res : A) {
                vector<int> curr_p_indices;
                for (int id : path_res.path) if(idToIdx.count(id)) curr_p_indices.push_back(idToIdx.at(id));
                if (curr_p_indices.size() > i + 1) {
                    bool root_match = true;
                    for(size_t j=0; j<=i; ++j) if(curr_p_indices[j] != rootPathIndices[j]) { root_match = false; break; }
                    if (root_match) excluded_edges.push_back({curr_p_indices[i], curr_p_indices[i+1]});
                }
            }
            
            unordered_set<int> excluded_nodes;
            for(size_t j=0; j < i; ++j) excluded_nodes.insert(rootPathIndices[j]);

            auto [spurCost, spurPathIDs] = bidirectional_astar_yen(n, spurNode, t, adj, adj_rev, nodes, heuristicMeters, &excluded_nodes, &excluded_edges);

            if (spurCost < INF) {
                double rootCost = 0.0;
                for(size_t j=0; j<i; ++j) {
                    int u = rootPathIndices[j];
                    int v = rootPathIndices[j+1];
                    for(const auto& e : adj[u]) if(e.to == v) { rootCost += e.length; break; }
                }
                vector<int> candidatePath;
                for(size_t j=0; j < i; ++j) candidatePath.push_back(nodes[rootPathIndices[j]].id);
                if (spurPathIDs.size() > 0) candidatePath.insert(candidatePath.end(), spurPathIDs.begin(), spurPathIDs.end()); // Already removed duplicate in helper
                // Wait - bidirectional helper doesn't strip spurNode?
                // Bidirectional returns full path [s...t]. 
                // rootPath includes s...spurNode.
                // So we must remove the first node of spurPath (which is spurNode).
                // FIX:
                if (!spurPathIDs.empty()) candidatePath.insert(candidatePath.end(), spurPathIDs.begin() + 1, spurPathIDs.end());

                B.push({rootCost + spurCost, candidatePath});
            }
        }

        bool foundNew = false;
        while (!B.empty()) {
            SimplePath p = B.top(); B.pop();
            bool isDup = false;
            for(const auto& res : A) if(res.path == p.path) { isDup = true; break; }
            if(!isDup) {
                A.push_back({p.path, p.cost, 0.0});
                foundNew = true;
                break;
            }
        }
        if (!foundNew) break; 
    }
    
    json paths_array = json::array();
    for (const auto& result : A) paths_array.push_back({{"path", result.path}, {"length", result.length}});
    return {{"id", query["id"]}, {"paths", paths_array}};
}

// ----------------------------------------------------------------------
// Phase 2: K Shortest Paths (Heuristic)
// ----------------------------------------------------------------------
json Graph::k_shortest_paths_heuristic(const json& query) {
    if (!query.contains("source") || !query.contains("target") || !query.contains("k")) 
        return {{"id", query.value("id", -1)}, {"error", "Missing arguments"}};
    int s_id = query["source"]; int t_id = query["target"]; int k = query["k"];
    double overlap_threshold = query.value("overlap_threshold", 50.0);
    
    if (!idToIdx.count(s_id) || !idToIdx.count(t_id)) return {{"id", query.value("id", -1)}, {"paths", json::array()}};
    int s = idToIdx.at(s_id); int t = idToIdx.at(t_id);
    
    vector<vector<AdjEdge>> adj_rev;
    build_reverse_adj(n, adj, adj_rev);
    auto heuristicMeters = [&](int u, int v) { return euclDist(nodes[u].lat, nodes[u].lon, nodes[v].lat, nodes[v].lon) * DEG_TO_METERS; };

    struct HeuristicCandidate {
        double weighted_score;
        double actual_len;
        double penalty_val;
        vector<int> path;
        bool operator>(const HeuristicCandidate& other) const { return weighted_score > other.weighted_score; }
    };

    priority_queue<HeuristicCandidate, vector<HeuristicCandidate>, greater<HeuristicCandidate>> B;
    vector<PathResult> A; 

    auto [cost1, path1] = bidirectional_astar_yen(n, s, t, adj, adj_rev, nodes, heuristicMeters, nullptr, nullptr);
    if (path1.empty()) return {{"id", query["id"]}, {"paths", json::array()}};
    A.push_back({path1, cost1, 0.1});
    double optimal_len = cost1;

    for (int k_idx = 1; k_idx < k; ++k_idx) {
        PathResult P_prev = A.back();
        vector<int> P_prev_indices;
        for (int id : P_prev.path) if(idToIdx.count(id)) P_prev_indices.push_back(idToIdx.at(id));
        
        for (size_t i = 0; i < P_prev_indices.size() - 1; ++i) {
            int spurNode = P_prev_indices[i];
            vector<int> rootPathIndices(P_prev_indices.begin(), P_prev_indices.begin() + i + 1);
            vector<pair<int, int>> excluded_edges;
            for (const auto& res : A) {
                vector<int> curr = res.path;
                vector<int> curr_indices; for(int id : curr) if(idToIdx.count(id)) curr_indices.push_back(idToIdx.at(id));
                if (curr_indices.size() > i + 1) {
                    bool root_match = true;
                    for(size_t j=0; j<=i; ++j) if(curr_indices[j] != rootPathIndices[j]) { root_match = false; break; }
                    if (root_match) excluded_edges.push_back({curr_indices[i], curr_indices[i+1]});
                }
            }
            unordered_set<int> excluded_nodes;
            for(size_t j=0; j<i; ++j) excluded_nodes.insert(rootPathIndices[j]);
            
            auto [spurCost, spurPathIDs] = bidirectional_astar_yen(n, spurNode, t, adj, adj_rev, nodes, heuristicMeters, &excluded_nodes, &excluded_edges);

            if (spurCost < INF) {
                double rootCost = 0.0;
                for(size_t j=0; j<i; ++j) {
                    for(const auto& e : adj[rootPathIndices[j]]) if(e.to == rootPathIndices[j+1]) { rootCost += e.length; break; }
                }
                vector<int> candPath;
                for(size_t j=0; j < i; ++j) candPath.push_back(nodes[rootPathIndices[j]].id);
                if (!spurPathIDs.empty()) candPath.insert(candPath.end(), spurPathIDs.begin() + 1, spurPathIDs.end());

                double totalCost = rootCost + spurCost;
                double dist_penalty = (candPath.size() > 1 && optimal_len > 0) ? ((totalCost / optimal_len) - 1.0) * 100.0 : 0.0;
                dist_penalty = (dist_penalty / 100.0) + 0.1;
                int overlap_count = 1; 
                for(const auto& existing_path : A) {
                    double ov = calculatePathOverlap(existing_path.path, candPath); 
                    if (ov >= overlap_threshold) overlap_count++;
                }
                double overlap_penalty = (double)overlap_count;
                double score = totalCost * (1.0 + dist_penalty + (overlap_penalty * 0.5));
                B.push({score, totalCost, overlap_penalty * dist_penalty, candPath});
            }
        }
        bool found = false;
        while(!B.empty()) {
            auto best = B.top(); B.pop();
            bool dup = false;
            for(const auto& res : A) if(res.path == best.path) dup = true;
            if(!dup) {
                A.push_back({best.path, best.actual_len, best.penalty_val});
                found = true;
                break;
            }
        }
        if(!found) break;
    }

    std::sort(A.begin(), A.end(), [](const PathResult& a, const PathResult& b) { return a.length < b.length; });
    json paths_array = json::array();
    for (const auto& result : A) paths_array.push_back({{"path", result.path}, {"length", result.length}});
    return {{"id", query["id"]}, {"paths", paths_array}};
}

// ----------------------------------------------------------------------
// Phase 2: Approximate Shortest Path (Weighted A*)
// ----------------------------------------------------------------------
void Graph::buildContractionHierarchyStubs() { }

json Graph::approx_shortest_path(const json& query) {
    // ... (Weighted A* same as previous, safe/correct) ...
    // Copying previous weighted A* implementation
    json results_array = json::array();
    if (!query.contains("queries") || !query["queries"].is_array()) return {{"id", query.value("id", -1)}, {"error", "Missing queries"}};
    
    double error_pct = query.value("acceptable_error_pct", 20.0);
    const double WEIGHT = 1.0 + (error_pct / 100.0);

    for (const auto& q : query["queries"]) {
        if (!q.contains("source") || !q.contains("target")) continue;
        int s_id = q["source"]; int t_id = q["target"];
        if (!idToIdx.count(s_id) || !idToIdx.count(t_id)) {
             results_array.push_back({{"source", s_id}, {"target", t_id}, {"approx_shortest_distance", -1}});
             continue;
        }
        int s = idToIdx.at(s_id); int t = idToIdx.at(t_id);

        fill(dist.begin(), dist.end(), INF);
        fill(visited.begin(), visited.end(), false);
        using P = pair<double, int>;
        priority_queue<P, vector<P>, greater<P>> pq;
        dist[s] = 0.0;
        double h_start = euclDist(nodes[s].lat, nodes[s].lon, nodes[t].lat, nodes[t].lon) * DEG_TO_METERS;
        pq.push({h_start * WEIGHT, s}); 
        double best_dist = INF;

        while (!pq.empty()) {
            auto [f, u] = pq.top(); pq.pop();
            if (visited[u]) continue;
            visited[u] = true;
            if (u == t) { best_dist = dist[t]; break; }
            for (const auto &edge : adj[u]) {
                if (!edge.active) continue;
                int v = edge.to;
                double w = edge.length; 
                if (dist[u] + w < dist[v]) {
                    dist[v] = dist[u] + w;
                    double h_v = euclDist(nodes[v].lat, nodes[v].lon, nodes[t].lat, nodes[t].lon) * DEG_TO_METERS;
                    double f_v = dist[v] + (h_v * WEIGHT);
                    pq.push({f_v, v});
                }
            }
        }
        double final_val = (best_dist >= INF) ? -1.0 : best_dist;
        results_array.push_back({{"source", s_id}, {"target", t_id}, {"approx_shortest_distance", final_val}});
    }
    return {{"id", query["id"]}, {"distances", results_array}};
}