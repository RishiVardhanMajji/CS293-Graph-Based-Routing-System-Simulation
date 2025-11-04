#include "graph.hpp"
#include <iostream>
#include <queue>
#include <unordered_set>
#include <cmath>
using namespace std;

Graph::Graph() {}

// Implementing Build Graph from JSON:
void Graph::build_graph(const json& graphJSON) {

    // loading the nodes:
    for (auto &n : graphJSON["nodes"]) {
        int id = n["id"];
        double lat = n["lat"];
        double lon = n["lon"];
        vector<string> pois = n.contains("pois") ? n["pois"].get<vector<string>>() : vector<string>();
        nodes[id] = Node(id, lat, lon, pois);
    }

    // loading the edges:
    for (auto &e : graphJSON["edges"]) {
        int id = e["id"];
        int u = e["u"];
        int v = e["v"];
        double len = e["length"];
        double avg = e["average_time"];
        vector<double> profile;
        if (e.contains("speed_profile")) profile = e["speed_profile"].get<vector<double>>();
        bool oneway = e["oneway"];
        string rType = e["road_type"];

        Edge edge;
        edge.id = id;
        edge.targetNodeID = v;
        edge.len = len;
        edge.avgTime = avg;
        edge.speedProfile = profile;
        edge.oneway = oneway;
        edge.roadType = rType;

        adj[u].push_back(edge); // pushing edge (u->v)
        if (!oneway) {
            Edge rev = edge;
            rev.targetNodeID = u;
            adj[v].push_back(rev); // adding reverse if not oneway
        }
    }

}


// Dispatching incoming query:
// json Graph::handle_event(const json& eventJSON) {
//     string type = eventJSON["type"];

//     // Phase-1
//     if (type == "remove_edge") return remove_edge(eventJSON);
//     if (type == "modify_edge") return modify_edge(eventJSON);
//     if (type == "shortest_path") return shortest_path(eventJSON);
//     if (type == "knn") return knn(eventJSON);

//     // Phase-2
//     if (type == "k_shortest_paths") return k_shortest_paths(eventJSON);
//     if (type == "k_shortest_paths_heuristic") return k_shortest_paths_heuristic(eventJSON);
//     if (type == "approx_shortest_path") return approx_shortest_path(eventJSON);

//     // Phase-3
//     return delivery_scheduling(eventJSON);
// }

// General Helper Functions:
double Graph::euclDist(double lat1, double lon1, double lat2, double lon2) {
    double dx = lat1 - lat2;
    double dy = lon1 - lon2;
    return sqrt(dx*dx + dy*dy);
}

int Graph::findNearestNode(double lat, double lon) {
    double best = 1e18;
    int bestID = -1;
    for (auto &p : nodes) {
        double d = euclDist(lat, lon, p.second.lat, p.second.lon);
        if (d < best) {
            best = d;
            bestID = p.first;
        }
    }
    return bestID;
}


// Remove Edge Funtion:
json Graph::remove_edge(const json& query) {
    int edgeID = query["edge_id"];
    for (auto &it : adj) {
        auto &lst = it.second;
        for (auto edgeIt = lst.begin(); edgeIt != lst.end();) {
            if (edgeIt->id == edgeID) edgeIt = lst.erase(edgeIt);
            else ++edgeIt;
        }
    }

    json res;
    res["done"] = true;
    return res;
}


// Modifying Edge Function:
json Graph::modify_edge(const json& query) {
    int edgeID = query["edge_id"];
    auto patch = query["patch"];

    for (auto &it : adj) {
        for (auto &edge : it.second) {
            if (edge.id == edgeID) {
                if (patch.contains("length")) edge.len = patch["length"];
                if (patch.contains("average_time")) edge.avgTime = patch["average_time"];
                if (patch.contains("road_type")) edge.roadType = patch["road_type"];
                if (patch.contains("oneway")) edge.oneway = patch["oneway"];
                if (patch.contains("speed_profile")) 
                    edge.speedProfile = patch["speed_profile"].get<vector<double>>();
            }
        }
    }

    json res;
    res["done"] = true;
    return res;
}

// Dijkstra for shortest_path using time mode also:
json Graph::shortest_path(const json& query) {
    int s = query["source"];
    int t = query["target"];
    const int INF = 1e9;
    
    string mode = "distance"; // mode can be distance or time
    if (query.contains("mode")) mode = query["mode"];

    // applying the constraints:
    unordered_set<int> forbidNodes;
    unordered_set<string> forbidRoadTypes;
    if (query.contains("constraints")) {
        if (query["constraints"].contains("forbidden_nodes")) 
            for (int x : query["constraints"]["forbidden_nodes"]) forbidNodes.insert(x);
        if (query["constraints"].contains("forbidden_road_types"))
            for (string x : query["constraints"]["forbidden_road_types"]) forbidRoadTypes.insert(x);
    }

    unordered_map<int, double> dist;
    unordered_map<int, int> parent;
    for (auto &n : nodes) dist[n.first] = INF;
    
    // Min-Heap for Dijkstra (sorted by min dist):
    priority_queue<pair<double, int>, vector<pair<double, int>>, greater<pair<double, int>>> pq;
    dist[s] = 0.0;
    pq.push({0.0, s});

    while (!pq.empty()) {
        auto [d, u] = pq.top(); pq.pop();
        if (d > dist[u]) continue;
        if (u == t) break;
        
        for (auto &edge : adj[u]) {
            int v = edge.targetNodeID;
            // skipping forbidden nodes and road types
            if (forbidNodes.count(v)) continue;
            if (forbidRoadTypes.count(edge.roadType)) continue;

            double w;
            if (mode == "distance") w = edge.len;
            else {
                if (!edge.speedProfile.empty()) {
                    int slot = (int)(d / 900.0) % 96;
                    double speedMS = edge.speedProfile[slot];
                    if (speedMS > 0) w = edge.len / speedMS;
                    else w = edge.avgTime;
                }
                else w = edge.avgTime;
            }

            if (dist[u] + w < dist[v]) {
                dist[v] = dist[u] + w;
                parent[v] = u;
                pq.push({dist[v], v});
            }
        }
    }

    json res;
    res["id"] = query["id"];

    if (dist[t] >= INF) {
        res["possible"] = false;
        return res;
    }

    // reconstructing the path:
    vector<int> path;
    int cur = t;
    path.push_back(cur);
    while (cur != s) {
        cur = parent[cur];
        path.push_back(cur);
    }
    reverse(path.begin(), path.end());

    res["possible"] = true;
    if (mode == "distance") res["minimum_distance"] = dist[t];
    else res["minimum_time"] = dist[t];

    res["path"] = path;
    return res;
}


// KNN Function with both Euclidean and Shortest Path functioanlities:
json Graph::knn(const json& query) {
    string poiType = query["type"];
    auto qp = query["query_point"];
    double qLat = qp["lat"];
    double qLon = qp["lon"];
    int k = query["k"];
    string metric = query["metric"]; // euclidean or shortest-path

    vector<pair<double, int>> cand;

    for (auto &p : nodes) {
        const Node &nd = p.second;
        for (auto &poi : nd.pois) {
            if (poi == poiType) {
                double d = euclDist(qLat, qLon, nd.lat, nd.lon);
                cand.push_back({d, nd.id});
                break;
            }
        }
    }

    json res;
    res["id"] = query["id"];
    if (cand.empty()) { // If no nodes are found
        res["nodes"] = vector<int>();
        return res;
    }

    if (metric == "euclidean") sort(cand.begin(), cand.end()); // for euclidean
    else if (metric == "shortest_path") { // for shortest-path
        int s = findNearestNode(qLat, qLon);
        vector<pair<double, int>> newCand;

        for (auto &c : cand) {
            int nodeID = c.second;

            json spq;
            spq["id"] = -1;
            spq["type"] = "shortest_path";
            spq["source"] = s;
            spq["target"] = nodeID;
            spq["mode"] = "distance";

            json res = shortest_path(spq);
            if (res["possible"] == true) {
                double distV = res["minimum_distance"];
                newCand.push_back({distV, nodeID});
            }
        }
        sort(newCand.begin(), newCand.end());
        cand = newCand;
    }

    vector<int> ans;
    for (int i = 0; (i<(int)cand.size() && i<k); i++) ans.push_back(cand[i].second);

    res["nodes"] = ans;
    return res;
}

