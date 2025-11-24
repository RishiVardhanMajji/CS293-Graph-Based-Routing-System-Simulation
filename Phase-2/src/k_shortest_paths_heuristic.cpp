#include "../inc/graph.hpp"
#include <cmath>
#include <algorithm>
#include <iostream>
#include <numeric>
#include <set>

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
// Phase 2: K Shortest Paths (Heuristic)
// ----------------------------------------------------------------------
json Graph::k_shortest_paths_heuristic(const json& query) {
    if (!query.contains("source") || !query.contains("target") || !query.contains("k"))
        return {{"id", query.value("id", -1)}, {"error", "Missing arguments"}};

    int s_id = query["source"];
    int t_id = query["target"];
    int k = query["k"];
    double overlap_threshold = query.value("overlap_threshold", 50.0);

    if (!idToIdx.count(s_id) || !idToIdx.count(t_id)) return {{"id", query.value("id", -1)}, {"paths", json::array()}};
    int s = idToIdx.at(s_id), t = idToIdx.at(t_id);

    // build reverse adj
    vector<vector<AdjEdge>> adj_rev;
    build_reverse_adj(n, adj, adj_rev);

    auto heuristicMeters = [&](int u, int v) {
         return 0.0;
       // return euclDist(nodes[u].lat, nodes[u].lon, nodes[v].lat, nodes[v].lon) * DEG_TO_METERS;
    };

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
        for (int id : P_prev.path) if (idToIdx.count(id)) P_prev_indices.push_back(idToIdx.at(id));

        for (size_t i = 0; i + 1 < P_prev_indices.size(); ++i) {
            int spurNode = P_prev_indices[i];
            vector<int> rootPathIndices(P_prev_indices.begin(), P_prev_indices.begin() + i + 1);

            vector<pair<int,int>> excluded_edges;
            for (const auto &res : A) {
                vector<int> curr_indices;
                for (int id : res.path) if (idToIdx.count(id)) curr_indices.push_back(idToIdx.at(id));
                if (curr_indices.size() > i + 1) {
                    bool root_match = true;
                    for (size_t j = 0; j <= i; ++j) if (curr_indices[j] != rootPathIndices[j]) { root_match = false; break; }
                    if (root_match) excluded_edges.push_back({curr_indices[i], curr_indices[i+1]});
                }
            }

            unordered_set<int> excluded_nodes;
            for (size_t j = 0; j < i; ++j) excluded_nodes.insert(rootPathIndices[j]);

            auto [spurCost, spurPathIDs] = bidirectional_astar_yen(n, spurNode, t, adj, adj_rev, nodes, heuristicMeters, &excluded_nodes, &excluded_edges);

            if (spurCost < INF && !spurPathIDs.empty()) {
                double rootCost = 0.0;
                for (size_t j = 0; j < i; ++j) {
                    for (const auto &e : adj[rootPathIndices[j]]) if (e.to == rootPathIndices[j+1]) { rootCost += e.length; break; }
                }

                vector<int> candPath;
                for (size_t j = 0; j <= i; ++j) candPath.push_back(nodes[rootPathIndices[j]].id);
                if (spurPathIDs.size() > 1) candPath.insert(candPath.end(), spurPathIDs.begin() + 1, spurPathIDs.end());

                double totalCost = rootCost + spurCost;
                double diff_pct = (totalCost - optimal_len) / optimal_len * 100.0;
                double dist_penalty = (diff_pct / 100.0) + 0.1;
                int overlap_count = 1;
                for (const auto &existing_path : A) {
                    double ov = calculatePathOverlap(existing_path.path, candPath);
                    if (ov >= overlap_threshold) overlap_count++;
                }
                double total_penalty = (double)overlap_count * dist_penalty;
                double score = totalCost * (1.0 + total_penalty);

                B.push({score, totalCost, total_penalty, candPath});
            }
        }

        bool found = false;
        while (!B.empty()) {
            auto best = B.top(); B.pop();
            bool dup = false;
            for (const auto &res : A) if (res.path == best.path) { dup = true; break; }
            if (!dup) { A.push_back({best.path, best.actual_len, best.penalty_val}); found = true; break; }
        }
        if (!found) break;
    }

    std::sort(A.begin(), A.end(), [](const PathResult& a, const PathResult& b) {
        if (std::abs(a.length - b.length) > 1e-9) {
            return a.length < b.length;
        }
        // Tie-breaker: purely deterministic based on path content to ensure consistent testing
        return a.path < b.path; 
    });
    json paths_array = json::array();
    for (const auto &res : A) paths_array.push_back({{"path", res.path}, {"length", res.length}});
    return {{"id", query["id"]}, {"paths", paths_array}};
}

