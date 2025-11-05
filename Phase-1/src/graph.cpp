#include "graph.hpp"
#include <iostream>
#include <queue>
#include <unordered_set>
#include <unordered_map>
#include <cmath>
using namespace std;

Graph::Graph() {}

// New constructor to match the main program which passes vectors of Node and Edge
Graph::Graph(vector<Node>& nodesVec,vector<Edge>& edgesVec) {
    // populate nodes map
    for (const auto &n : nodesVec) {
        nodes[n.id] = n;
    }

    // populate adjacency list using fields as in the JSON/main (u,v,length,average_time,...)
    for (const auto &e : edgesVec) {
        adj[e.u].push_back(e); // push edge u->v
        orgEdges[e.id] = e;
        if (!e.oneway) {
            Edge rev = e;
            rev.v = e.u;
            rev.u= e.v;
            adj[e.v].push_back(rev); // add reverse if not oneway
        }
    }
}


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


// Remove Edge Function:
json Graph::remove_edge(const json& query) {
    int edgeID = query["edge_id"];
    if (remEdges.count(edgeID)) return {{"id", query["id"]}, {"done", false}};

    bool rem = false;
    for (auto &it : adj) {
        auto &lst = it.second;
        for (auto edgeIt = lst.begin(); edgeIt != lst.end();) {
            if (edgeIt->id == edgeID) {
                edgeIt = lst.erase(edgeIt);
                rem = true;
            }
            else ++edgeIt;
        }
    }

    if (!rem) return {{"id", query["id"]}, {"done", false}};
    remEdges.insert(edgeID);
    return {{"id", query["id"]}, {"done", true}};
}


// Modifying Edge Function:
json Graph::modify_edge(const json& query) {
    int edgeID = query["edge_id"];
    auto patch = query["patch"];
    // If we have removed, then restoring first:
    if (remEdges.count(edgeID)) {
        Edge e = orgEdges[edgeID];

        // reinserting
        adj[e.u].push_back(e);
        if (!e.oneway) {
            Edge rev = e; rev.u = e.v; rev.v = e.u;
            adj[rev.u].push_back(rev);
        }
        remEdges.erase(edgeID);
        // since patch is empty, restore is done fully
        if (patch.empty()) return { {"id", query["id"]}, {"done", true} };
    }

    bool found = false;
    if (patch.empty()) return { {"id", query["id"]}, {"done", false} };

    for (auto &it : adj) {
        for (auto &edge : it.second) {
            if (edge.id == edgeID) {
                found = true;
                if (patch.contains("length")) edge.length = patch["length"];
                if (patch.contains("average_time")) edge.average_time = patch["average_time"];
                if (patch.contains("road_type")) edge.road_type = patch["road_type"];
                if (patch.contains("speed_profile")) 
                    edge.speed_profile = patch["speed_profile"].get<vector<double>>();
            }
        }
    }

    if (!found) return { {"id", query["id"]}, {"done", false} };

    return { {"id", query["id"]}, {"done", true} };
}

// Helper for Dijkstra:
double compTimeCost(double startTime, const Edge &edge) {
    double remain = edge.length;
    double curTime = startTime;
    double total = 0.0;

    if(edge.speed_profile.empty()){ 
        return edge.average_time; 
    }

    while(remain > 1e-9) {
        int slot = (int)(curTime / 900.0) % 96;
        double speed = edge.speed_profile[slot];
        if(speed <= 0) speed = edge.average_time;

        // time left in this slot boundary
        double endSlotTime = ((int)(curTime/900.0)+1)*900.0;
        double timeLeftSlot = endSlotTime - curTime;

        double distPossible = speed * timeLeftSlot;

        if(distPossible >= remain) {
            total += remain / speed;
            remain = 0;
        } else {
            remain -= distPossible;
            total += timeLeftSlot;
            curTime = endSlotTime;
        }
    }
    return total;
}

// TODO::Resolve the issue with the tester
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
            int v = edge.v;
            // skipping forbidden nodes and road types
            if (forbidNodes.count(v)) continue;
            if (forbidRoadTypes.count(edge.road_type)) continue;

            double w;
            if (mode == "distance") w = edge.length;
            else {
                // if (!edge.speed_profile.empty()) {
                //     int slot = (int)(d / 900.0) % 96;
                //     double speedMS = edge.speed_profile[slot];
                //     if (speedMS > 0) w = edge.length / speedMS;
                //     else w = edge.average_time;
                // }
                // else w = edge.average_time;
                w = compTimeCost(d, edge);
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


// KNN Function with both Euclidean and Shortest Path functionalities:
json Graph::knn(const json& query) {
    string poiType = query["poi"];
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

// Stub Functions for Phase-2:
json Graph::k_shortest_paths(const json& query) {
    json res;
    res["id"] = query["id"];
    res["paths"] = json::array(); // empty
    return res;
}

json Graph::k_shortest_paths_heuristic(const json& query) {
    json res;
    res["id"] = query["id"];
    res["paths"] = json::array(); // empty
    return res;
}

json Graph::approx_shortest_path(const json& query) {
    json res;
    res["id"] = query["id"];
    res["distances"] = json::array(); // empty
    return res;
}
