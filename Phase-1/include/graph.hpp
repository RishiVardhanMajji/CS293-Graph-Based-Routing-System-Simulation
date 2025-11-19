#ifndef GRAPH_HPP
#define GRAPH_HPP

#include <string>
#include <vector>
#include <unordered_map>
#include <unordered_set>
#include <set> 
#include <queue>
#include <limits>

// JSON Library Include

// Assuming you have the nlohmann/json.hpp file in your include path
// Downloaded it from: https://github.com/nlohmann/json
#include "json.hpp" 
using json = nlohmann::json;
using namespace std;

// ------------------------- Data Structures -------------------------

struct Node {
    int id;
    double lat, lon;
    vector<string> pois;
};

struct Edge {
    int id;
    int u, v;
    double length;
    double average_time;
    bool oneway;
    string road_type;
    vector<double> speed_profile;
};

// Internal Edge representation for Adjacency List
struct AdjEdge {
    int to;              
    int id;              
    double length;
    double average_time;
    string road_type;
    vector<double> speed_profile;
    bool active = true;
};

// ------------------------- Graph Class -------------------------

class Graph {
private:
    // Helper functions
    double euclDist(double lat1, double lon1, double lat2, double lon2);
    double compTimeCost(double startTime, const AdjEdge& e);
    string cellKey(double lat, double lon);
    
    // O(1) Search for the nearest graph node to a lat/lon
    int findNearestNode(double lat, double lon); 

public:
    int n; 
    double cellSize = 0.001; // ~111 meters

    // Storage
    vector<Node> nodes;
    vector<vector<AdjEdge>> adj; 
    vector<Edge> edges; 

    // Fast Mappings
    unordered_map<int,int> idToIdx; // ID -> Internal Index
    unordered_map<int,pair<int,int>> edgePos; // ID -> {u, index_in_adj}
    vector<bool> active; // Edge ID -> is_active

    // --- Spatial Indexes ---
    // 1. Grid for ALL nodes (Used by findNearestNode for O(1) snapping)
    unordered_map<string, vector<int>> nodeBuckets;
    // 2. Grid for POIs (Used by Euclidean KNN for O(1) search)
    unordered_map<string, unordered_map<string, vector<int>>> poiBucketsByType;

    // Search Arrays (Pre-allocated)
    vector<double> dist;
    vector<int> parent;
    vector<bool> visited;

    // Constructors
    Graph();
    Graph(const vector<Node>& nodesVec, const vector<Edge>& edgesVec);

    // Queries
    json remove_edge(const json& query);
    json modify_edge(const json& query);
    json shortest_path(const json& query);
    json knn(const json& query);

    // Phase 2 Placeholders
    json k_shortest_paths(const json& query);
    json k_shortest_paths_heuristic(const json& query);
    json approx_shortest_path(const json& query);
};

#endif