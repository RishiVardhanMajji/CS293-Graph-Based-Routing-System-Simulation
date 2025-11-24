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
// Phase 2: Approximate Shortest Path (Weighted A*)
// ----------------------------------------------------------------------

json Graph::approx_shortest_path(const json& query) {
    json results_array = json::array();
    if (!query.contains("queries") || !query["queries"].is_array()) return {{"id", query.value("id", -1)}, {"error", "Missing queries"}};

    double error_pct = query.value("acceptable_error_pct", 20.0);
    const double WEIGHT = 1.0 + (error_pct / 100.0);

    for (const auto &q : query["queries"]) {
        if (!q.contains("source") || !q.contains("target")) continue;
        int s_id = q["source"], t_id = q["target"];
        if (!idToIdx.count(s_id) || !idToIdx.count(t_id)) {
            results_array.push_back({{"source", s_id}, {"target", t_id}, {"approx_shortest_distance", -1}});
            continue;
        }

        int s = idToIdx.at(s_id), t = idToIdx.at(t_id);

        fill(dist.begin(), dist.end(), INF);
        fill(visited.begin(), visited.end(), false);

        using P = pair<double,int>;
        priority_queue<P, vector<P>, greater<P>> pq;

        dist[s] = 0.0;
        double h_start = euclDist(nodes[s].lat, nodes[s].lon, nodes[t].lat, nodes[t].lon) * DEG_TO_METERS*HEURISTIC_SCALE;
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
                    double h_v = euclDist(nodes[v].lat, nodes[v].lon, nodes[t].lat, nodes[t].lon) * DEG_TO_METERS *HEURISTIC_SCALE;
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