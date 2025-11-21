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

// --- Structures for Phase 2: Contraction Hierarchies (CH) ---
// Used for the highly efficient Approximate Shortest Path query.
struct CHShortcut {
    int to;
    double distance;
    int from; // For path reconstruction in CH
};

// --- Structure for K-Shortest Paths Output ---
struct PathResult {
    vector<int> path; // list of node IDs
    double length;
    double penalty = 0.0; // Used for K Shortest Paths (Heuristic)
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

    // Phase 2 Helper for Yen's Algorithm: Runs Dijkstra's on a modified subgraph
    pair<double, vector<int>> dijkstra_for_yen(int s, int t, const unordered_set<int>* excludedNodes = nullptr, const unordered_set<string>* forbiddenRoads = nullptr, const vector<pair<int, int>>* excludedEdges = nullptr);
    
    // Internal path representation for Yen's algorithm
    struct SimplePath {
        double cost;
        vector<int> path;
        bool operator>(const SimplePath& other) const {
            return cost > other.cost;
        }
    };
    
    // Phase 2: Heuristic Overlap Calculation
    double calculatePathOverlap(const vector<int>& p1, const vector<int>& p2);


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

    // --- Phase 2: Contraction Hierarchies (CH) Pre-processed Graph ---
    vector<vector<CHShortcut>> ch_up;
    vector<vector<CHShortcut>> ch_down;
    void buildContractionHierarchyStubs(); // Placeholder pre-processing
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