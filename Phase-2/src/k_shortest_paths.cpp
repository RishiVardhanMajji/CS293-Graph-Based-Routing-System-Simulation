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
//.----------------------------------------------------------------------
// Phase 2: K Shortest Paths (Exact) - Yen's Algorithm
// ----------------------------------------------------------------------
json Graph::k_shortest_paths(const json& query) {
    if (!query.contains("source") || !query.contains("target") || !query.contains("k")) 
        return {{"id", query.value("id", -1)}, {"error", "Missing arguments"}};

    int s_id = query["source"];
    int t_id = query["target"];
    int k = query["k"];
    if (!idToIdx.count(s_id) || !idToIdx.count(t_id)) return {{"id", query.value("id", -1)}, {"paths", json::array()}};

    int s = idToIdx.at(s_id);
    int t = idToIdx.at(t_id);

    // build reverse adj locally for directed graphs
    vector<vector<AdjEdge>> adj_rev;
    build_reverse_adj(n, adj, adj_rev);

    // heuristicMeters lambda (euclDist returns degrees in your previous code, so scale)
    auto heuristicMeters = [&](int u, int v) {
        return 0.0;
        //return euclDist(nodes[u].lat, nodes[u].lon, nodes[v].lat, nodes[v].lon) * DEG_TO_METERS;
    };

    priority_queue<SimplePath, vector<SimplePath>, greater<SimplePath>> B;
    vector<PathResult> A;

    // 1. P1
    auto [cost1, path1_ids] = bidirectional_astar_yen(n, s, t, adj, adj_rev, nodes, heuristicMeters, nullptr, nullptr);
    if (path1_ids.empty()) return {{"id", query["id"]}, {"paths", json::array()}};
    A.push_back({path1_ids, cost1, 0.0});

    // 2. Yen's iterations
    for (int k_idx = 1; k_idx < k; ++k_idx) {
        PathResult P_prev = A.back();
        vector<int> P_prev_indices;
        for (int id : P_prev.path) if (idToIdx.count(id)) P_prev_indices.push_back(idToIdx.at(id));

        for (size_t i = 0; i + 1 < P_prev_indices.size(); ++i) {
            int spurNode = P_prev_indices[i];
            vector<int> rootPathIndices(P_prev_indices.begin(), P_prev_indices.begin() + i + 1);

            vector<pair<int,int>> excluded_edges;
            for (const auto &path_res : A) {
                vector<int> curr_p_indices;
                for (int id : path_res.path) if (idToIdx.count(id)) curr_p_indices.push_back(idToIdx.at(id));
                if (curr_p_indices.size() > i + 1) {
                    bool root_match = true;
                    for (size_t j = 0; j <= i; ++j) {
                        if (curr_p_indices[j] != rootPathIndices[j]) { root_match = false; break; }
                    }
                    if (root_match) excluded_edges.push_back({curr_p_indices[i], curr_p_indices[i+1]});
                }
            }

            unordered_set<int> excluded_nodes;
            for (size_t j = 0; j < i; ++j) excluded_nodes.insert(rootPathIndices[j]);

            auto [spurCost, spurPathIDs] = bidirectional_astar_yen(n, spurNode, t, adj, adj_rev, nodes, heuristicMeters, &excluded_nodes, &excluded_edges);

            if (spurCost < INF && !spurPathIDs.empty()) {
                // compute rootCost (sum of lengths on rootPathIndices edges)
                double rootCost = 0.0;
                for (size_t j = 0; j < i; ++j) {
                    int u = rootPathIndices[j], v = rootPathIndices[j+1];
                    for (const auto &e : adj[u]) if (e.to == v) { rootCost += e.length; break; }
                }

                // Build candidatePath: rootPathIndices[0..i] (inclusive) + spurPathIDs[1..end]
                vector<int> candidatePath;
                for (size_t j = 0; j <= i; ++j) candidatePath.push_back(nodes[rootPathIndices[j]].id);
                // spurPathIDs is full path from spurNode..t, so append from index 1 to avoid duplicate spurNode
                if (spurPathIDs.size() > 1) candidatePath.insert(candidatePath.end(), spurPathIDs.begin() + 1, spurPathIDs.end());

                double totalCost = rootCost + spurCost;
                B.push({totalCost, candidatePath});
            }
        }

        bool foundNew = false;
        while (!B.empty()) {
            SimplePath p = B.top(); B.pop();
            bool isDup = false;
            for (const auto &res : A) if (res.path == p.path) { isDup = true; break; }
            if (!isDup) {
                A.push_back({p.path, p.cost, 0.0});
                foundNew = true;
                break;
            }
        }
        if (!foundNew) break;
    }
    std::sort(A.begin(), A.end(), [](const PathResult& a, const PathResult& b) {
        return a.length < b.length;
    });
    // format output
    json paths_array = json::array();
    for (const auto &result : A) paths_array.push_back({{"path", result.path}, {"length", result.length}});
    return {{"id", query["id"]}, {"paths", paths_array}};
}
