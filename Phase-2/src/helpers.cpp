#include "Phase-1/inc/graph.hpp"
#include <cmath>
#include <algorithm>
#include <iostream>
#include <numeric>
#include <set>
#include <chrono>
using namespace std;

// ---------------- Constants ----------------

const double INF = numeric_limits<double>::max();
const int MAX_NODES_PHASE2 = 5000; 

// Helper to pack edge U->V into a single unique long long key
inline long long packEdgeKey(int u, int v) {
    return ((unsigned long long)u << 32) | (unsigned int)v;
}

// ----------------------------------------------------------------------
// Phase 2 Helper: Modified Dijkstra for Yen's Algorithm
// ----------------------------------------------------------------------
pair<double, vector<int>> Graph::dijkstra_for_yen(int s, int t, const unordered_set<int>* excludedNodes, const unordered_set<string>* forbiddenRoads, const vector<pair<int, int>>* excludedEdges) {
    // Critical Fix 3: Respect excludedNodes for source/target immediately
    if (excludedNodes) {
        if (excludedNodes->count(s) || excludedNodes->count(t)) return {INF, {}};
    }

    vector<double> yen_dist(n, INF);
    vector<int> yen_parent(n, -1);
    
    // Min-Heap: {distance, node_index}
    priority_queue<pair<double, int>, vector<pair<double, int>>, greater<pair<double, int>>> pq;

    yen_dist[s] = 0.0;
    pq.push({0.0, s});

    // Helper set for fast edge exclusion lookup
    unordered_set<long long> excluded_edge_set;
    if (excludedEdges) {
        for (const auto& p : *excludedEdges) {
            excluded_edge_set.insert(packEdgeKey(p.first, p.second));
        }
    }

    while (!pq.empty()) {
        auto [dist_u, u] = pq.top(); pq.pop();
        
        if (dist_u > yen_dist[u]) continue;
        if (u == t) break;

        for (const auto &edge : adj[u]) {
            // Critical Fix 2: Respect edge activity status!
            if (!edge.active) continue;

            int v = edge.to;

            // 1. Global Node Exclusion (for loopless paths)
            if (excludedNodes && excludedNodes->count(v)) continue;

            // 2. Edge Exclusion (Specific to Yen's deviation)
            if (excludedEdges && excluded_edge_set.count(packEdgeKey(u, v))) continue;

            // 3. Road Constraints
            if (forbiddenRoads && forbiddenRoads->count(edge.road_type)) continue;

            double weight = edge.length; 

            if (yen_dist[u] + weight < yen_dist[v]) {
                yen_dist[v] = yen_dist[u] + weight;
                yen_parent[v] = u;
                pq.push({yen_dist[v], v});
            }
        }
    }

    vector<int> path;
    if (yen_dist[t] < INF) {
        for (int cur = t; cur != -1; cur = yen_parent[cur])
            path.push_back(nodes[cur].id); // Store External IDs
        reverse(path.begin(), path.end());
    }

    return {yen_dist[t], path};
}

// ----------------------------------------------------------------------
// Phase 2 Helper: Overlap Calculation
// ----------------------------------------------------------------------
double Graph::calculatePathOverlap(const vector<int>& p1, const vector<int>& p2) {
    if (p1.size() < 2 || p2.size() < 2) return 0.0;

    unordered_set<long long> p1_edges;
    for (size_t i = 0; i < p1.size() - 1; ++i) {
        // Callers pass external IDs, so we pack them directly.
        // (Assuming p1/p2 contain external IDs as per Yen's output)
        p1_edges.insert(packEdgeKey(p1[i], p1[i+1]));
    }

    int common_edges = 0;
    for (size_t i = 0; i < p2.size() - 1; ++i) {
        if (p1_edges.count(packEdgeKey(p2[i], p2[i+1]))) {
            common_edges++;
        }
    }

    return (double)common_edges / (double)(p2.size() - 1) * 100.0;
}

// ----------------------------------------------------------------------
// Phase 2: K Shortest Paths (Exact) - Yen's Algorithm
// ----------------------------------------------------------------------
json Graph::k_shortest_paths(const json& query) {
    if (!query.contains("source") || !query.contains("target") || !query.contains("k")) {
        return {{"id", query.value("id", -1)}, {"error", "Missing arguments"}};
    }

    int s_id = query["source"];
    int t_id = query["target"];
    int k = query["k"];
    
    if (!idToIdx.count(s_id) || !idToIdx.count(t_id)) {
        return {{"id", query.value("id", -1)}, {"paths", json::array()}};
    }
    int s = idToIdx.at(s_id);
    int t = idToIdx.at(t_id);

    // Constraints Check
    if (n > MAX_NODES_PHASE2 && k > 1) {
        auto [cost, path] = dijkstra_for_yen(s, t);
        json paths_array = json::array();
        if (!path.empty()) paths_array.push_back({{"path", path}, {"length", cost}});
        return {{"id", query["id"]}, {"paths", paths_array}};
    }

    priority_queue<SimplePath, vector<SimplePath>, greater<SimplePath>> B;
    vector<PathResult> A;
    
    // 1. Find Shortest Path P1
    auto [cost1, path1_ids] = dijkstra_for_yen(s, t);
    if (path1_ids.empty()) {
        return {{"id", query["id"]}, {"paths", json::array()}};
    }
    A.push_back({path1_ids, cost1, 0.0});

    // 2. Yen's Iteration
    for (int k_idx = 1; k_idx < k; ++k_idx) {
        PathResult P_prev = A.back();
        
        vector<int> P_prev_indices;
        for (int id : P_prev.path) {
            if(idToIdx.count(id)) P_prev_indices.push_back(idToIdx.at(id));
        }
        
        for (size_t i = 0; i < P_prev_indices.size() - 1; ++i) {
            int spurNode = P_prev_indices[i];
            vector<int> rootPathIndices;
            for(size_t j=0; j<=i; ++j) rootPathIndices.push_back(P_prev_indices[j]);
            
            vector<pair<int, int>> excluded_edges;
            for (const auto& path_res : A) {
                vector<int> curr_p_indices;
                for (int id : path_res.path) {
                    if(idToIdx.count(id)) curr_p_indices.push_back(idToIdx.at(id));
                }

                if (curr_p_indices.size() > i + 1) {
                    bool root_match = true;
                    for(size_t j=0; j<=i; ++j) {
                        if(curr_p_indices[j] != rootPathIndices[j]) {
                            root_match = false;
                            break;
                        }
                    }
                    if (root_match) {
                        excluded_edges.push_back({curr_p_indices[i], curr_p_indices[i+1]});
                    }
                }
            }
            
            unordered_set<int> excluded_nodes;
            for(size_t j=0; j < i; ++j) excluded_nodes.insert(rootPathIndices[j]);

            auto [spurCost, spurPathIDs] = dijkstra_for_yen(spurNode, t, &excluded_nodes, nullptr, &excluded_edges);

            if (spurCost < INF) {
                double rootCost = 0.0;
                for(size_t j=0; j<i; ++j) {
                    int u = rootPathIndices[j];
                    int v = rootPathIndices[j+1];
                    for(const auto& e : adj[u]) {
                        if(e.to == v) { rootCost += e.length; break; }
                    }
                }

                vector<int> candidatePath;
                for(size_t j=0; j < i; ++j) candidatePath.push_back(nodes[rootPathIndices[j]].id);
                candidatePath.insert(candidatePath.end(), spurPathIDs.begin(), spurPathIDs.end());

                double totalCost = rootCost + spurCost;
                B.push({totalCost, candidatePath});
            }
        }

        bool foundNew = false;
        while (!B.empty()) {
            SimplePath p = B.top(); B.pop();
            bool isDup = false;
            for(const auto& res : A) {
                if(res.path == p.path) { isDup = true; break; }
            }
            if(!isDup) {
                A.push_back({p.path, p.cost, 0.0});
                foundNew = true;
                break;
            }
        }
        if (!foundNew) break; 
    }
    
    json paths_array = json::array();
    for (const auto& result : A) {
        paths_array.push_back({{"path", result.path}, {"length", result.length}});
    }

    return {{"id", query["id"]}, {"paths", paths_array}};
}


// ----------------------------------------------------------------------
// Phase 2: K Shortest Paths (Heuristic)
// ----------------------------------------------------------------------
json Graph::k_shortest_paths_heuristic(const json& query) {
    if (!query.contains("source") || !query.contains("target") || !query.contains("k")) {
        return {{"id", query.value("id", -1)}, {"error", "Missing arguments"}};
    }

    int s_id = query["source"];
    int t_id = query["target"];
    int k = query["k"];
    double overlap_threshold = query.value("overlap_threshold", 50.0);
    
    if (!idToIdx.count(s_id) || !idToIdx.count(t_id) || n > MAX_NODES_PHASE2) {
        return {{"id", query["id"]}, {"paths", json::array()}};
    }
    int s = idToIdx.at(s_id);
    int t = idToIdx.at(t_id);
    
    struct HeuristicCandidate {
        double weighted_score;
        double actual_len;
        vector<int> path;
        bool operator>(const HeuristicCandidate& other) const {
            return weighted_score > other.weighted_score;
        }
    };

    priority_queue<HeuristicCandidate, vector<HeuristicCandidate>, greater<HeuristicCandidate>> B;
    vector<PathResult> A; 

    auto [cost1, path1] = dijkstra_for_yen(s, t);
    if (path1.empty()) return {{"id", query["id"]}, {"paths", json::array()}};
    
    A.push_back({path1, cost1, 0.0});
    double optimal_len = cost1;

    for (int k_idx = 1; k_idx < k; ++k_idx) {
        PathResult P_prev = A.back();
        vector<int> P_prev_indices;
        for (int id : P_prev.path) {
            if (idToIdx.count(id)) P_prev_indices.push_back(idToIdx.at(id));
        }
        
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

            auto [spurCost, spurPathIDs] = dijkstra_for_yen(spurNode, t, &excluded_nodes, nullptr, &excluded_edges);

            if (spurCost < INF) {
                double rootCost = 0.0;
                for(size_t j=0; j<i; ++j) {
                    int u = rootPathIndices[j];
                    int v = rootPathIndices[j+1];
                    for(const auto& e : adj[u]) {
                        if(e.to == v) { rootCost += e.length; break; }
                    }
                }
                double totalCost = rootCost + spurCost;
                
                vector<int> candPath;
                for(size_t j=0; j < i; ++j) candPath.push_back(nodes[rootPathIndices[j]].id);
                candPath.insert(candPath.end(), spurPathIDs.begin(), spurPathIDs.end());

                double dist_penalty = (candPath.size() > 1 && optimal_len > 0) ? 
                                          ((totalCost / optimal_len) - 1.0) * 100.0 : 0.0;
                dist_penalty = (dist_penalty / 100.0) + 0.1;

                int overlap_count = 1; 
                for(const auto& existing_path : A) {
                    double ov = calculatePathOverlap(existing_path.path, candPath); 
                    if (ov >= overlap_threshold) overlap_count++;
                }
                double overlap_penalty = (double)overlap_count;

                double score = totalCost * (1.0 + dist_penalty + (overlap_penalty * 0.5));
                B.push({score, totalCost, candPath});
            }
        }

        bool found = false;
        while(!B.empty()) {
            auto best = B.top(); B.pop();
            bool dup = false;
            for(const auto& res : A) if(res.path == best.path) dup = true;
            if(!dup) {
                A.push_back({best.path, best.actual_len, 0.0});
                found = true;
                break;
            }
        }
        if(!found) break;
    }

    // Sort output by distance (Required by spec)
    std::sort(A.begin(), A.end(), [](const PathResult& a, const PathResult& b) {
        return a.length < b.length;
    });

    json paths_array = json::array();
    for (const auto& result : A) {
        paths_array.push_back({{"path", result.path}, {"length", result.length}});
    }
    return {{"id", query["id"]}, {"paths", paths_array}};
}


// ----------------------------------------------------------------------
// Phase 2: Approximate Shortest Path (Weighted A*)
// ----------------------------------------------------------------------
void Graph::buildContractionHierarchyStubs() { }

json Graph::approx_shortest_path(const json& query) {
    json results_array = json::array();
    
    if (!query.contains("queries") || !query["queries"].is_array()) {
        return {{"id", query.value("id", -1)}, {"error", "Missing queries array"}};
    }
    
    // Fix 4: Read time_budget_ms
    long long time_budget_ms = query.value("time_budget_ms", 2000); 
    
    // Dynamic Weight based on error percentage allowed
    double error_pct = query.value("acceptable_error_pct", 20.0);
    const double WEIGHT = 1.0 + (error_pct / 100.0);

    for (const auto& q : query["queries"]) {
        auto q_start = chrono::high_resolution_clock::now();
        
        if (!q.contains("source") || !q.contains("target")) continue;
        int s_id = q["source"];
        int t_id = q["target"];

        if (!idToIdx.count(s_id) || !idToIdx.count(t_id)) {
             results_array.push_back({{"source", s_id}, {"target", t_id}, {"approx_shortest_distance", -1}});
             continue;
        }

        int s = idToIdx.at(s_id);
        int t = idToIdx.at(t_id);

        fill(dist.begin(), dist.end(), INF);
        fill(visited.begin(), visited.end(), false);

        using P = pair<double, int>;
        priority_queue<P, vector<P>, greater<P>> pq;

        dist[s] = 0.0;
        
        // Critical Fix 1: NO DEG_TO_METERS multiplication here.
        // Phase-1 euclDist now returns Meters. Multiplying again breaks heuristics.
        double h_start = euclDist(nodes[s].lat, nodes[s].lon, nodes[t].lat, nodes[t].lon);
        pq.push({h_start * WEIGHT, s}); 

        double best_dist = INF;
        int iter_count = 0;

        while (!pq.empty()) {
            // Fix 4: Periodic Time Budget Check (every 512 pops)
            if ((++iter_count & 511) == 0) {
                auto now = chrono::high_resolution_clock::now();
                auto ms = chrono::duration_cast<chrono::milliseconds>(now - q_start).count();
                if (ms > time_budget_ms) {
                    best_dist = -1.0; // Indicate Timeout failure
                    break; 
                }
            }

            auto [f, u] = pq.top(); pq.pop();

            if (visited[u]) continue;
            visited[u] = true;

            if (u == t) {
                best_dist = dist[t];
                break;
            }

            for (const auto &edge : adj[u]) {
                if (!edge.active) continue;
                
                int v = edge.to;
                double w = edge.length; 
                
                if (dist[u] + w < dist[v]) {
                    dist[v] = dist[u] + w;
                    
                    // Critical Fix 1: euclDist is already Meters
                    double h_v = euclDist(nodes[v].lat, nodes[v].lon, nodes[t].lat, nodes[t].lon);
                    double f_v = dist[v] + (h_v * WEIGHT);
                    
                    pq.push({f_v, v});
                }
            }
        }
        
        // Spec expects -1 or valid distance.
        // If loop finished without finding t and not timed out => disconnected => INF
        double final_val = (best_dist >= INF) ? -1.0 : best_dist;

        json result = {
            {"source", s_id},
            {"target", t_id},
            {"approx_shortest_distance", final_val}
        };
        results_array.push_back(result);
    }

    return {{"id", query["id"]}, {"distances", results_array}};
}