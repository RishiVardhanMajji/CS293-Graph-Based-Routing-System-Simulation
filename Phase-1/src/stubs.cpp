#include "graph.hpp"

json Graph::k_shortest_paths(const json& q) {
    return json{
        {"id", q.value("id", -1)},
        {"paths", json::array()},
        {"status", "phase2_not_enabled"}
    };
}

json Graph::k_shortest_paths_heuristic(const json& q) {
    return json{
        {"id", q.value("id", -1)},
        {"paths", json::array()},
        {"status", "phase2_not_enabled"}
    };
}

json Graph::approx_shortest_path(const json& q) {
    return json{
        {"id", q.value("id", -1)},
        {"path", json::array()},
        {"status", "phase2_not_enabled"}
    };
}

void Graph::buildContractionHierarchyStubs() {
    // do nothing
}