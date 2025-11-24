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
#include "json.hpp" 
// Assuming you have the nlohmann/json.hpp file in your include path
// Downloaded it from: https://github.com/nlohmann/json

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

struct AdjEdge {
    int to;              
    int id;              
    double length;
    double average_time;
    string road_type;
    vector<double> speed_profile;
    bool active = true;
};

// --- Phase 2 Structures ---

struct PathResult {
    vector<int> path; 
    double length;
    double penalty = 0.0; 
};

// --- Phase 3 Structures ---
struct Order {
    int id;
    int pickup_node;
    int dropoff_node;

    double ready_time;       
    bool is_cancelled;       
    bool is_high_priority;  

    // State
    bool picked_up = false;
    bool delivered = false;
    double completion_time = 0.0;

    // Optional: who delivered this (for reporting/analysis)
    int delivered_by_driver = -1;
};

struct Driver {
    int id;
    int current_node;
    double current_time;
    bool active = true; // False if accident happens

    vector<int> route_path;
    vector<int> assigned_order_indices; // Indices into the main 'orders' vector
    vector<int> carried_order_indices;
};

// ------------------------- Graph Class -------------------------

class Graph {
private:
    // Phase 1 Helpers
    double euclDist(double lat1, double lon1, double lat2, double lon2);
    double compTimeCost(double startTime, const AdjEdge& e);
    string cellKey(double lat, double lon);
    int findNearestNode(double lat, double lon); 

    // Phase 2 Helpers
    pair<double, vector<int>> astar_for_yen(int s, int t, const unordered_set<int>* excludedNodes = nullptr, const unordered_set<string>* forbiddenRoads = nullptr, const vector<pair<int, int>>* excludedEdges = nullptr);
    struct SimplePath {
        double cost;
        vector<int> path;
        bool operator>(const SimplePath& other) const {
            return cost > other.cost;
        }
    };
    
    double calculatePathOverlap(const vector<int>& p1, const vector<int>& p2);
    void build_reverse_adj(int n, const vector<vector<AdjEdge>>& adj, vector<vector<AdjEdge>>& adj_rev);
    pair<double, vector<int>> bidirectional_astar_yen(
        int n, int s, int t,
        const vector<vector<AdjEdge>>& adj,
        const vector<vector<AdjEdge>>& adj_rev,
        const vector<Node>& nodes,
        function<double(int,int)> heuristicMeters, 
        const unordered_set<int>* excludedNodes,
        const vector<pair<int, int>>* excludedEdges
    ) ;

    // Phase 3 Helpers
    void cluster_orders(
        int num_drivers,
        const vector<Order>& orders,
        vector<vector<int>>& driver_assignments,
        const vector<Node>& nodes,
        const unordered_map<int,int>& idToIdx
    );
    double get_dist_meters(const Graph& G, int u_idx, int v_idx);
    void solve_single_driver_route(Driver& driver, vector<Order>& all_orders, Graph& G, int depot_node);
    void handle_driver_accident(
        int crashed_driver_idx,
        vector<Driver>& drivers,
        vector<Order>& orders,
        Graph& G,
        int depot_id
) ;

public:
    int n; 
    double cellSize = 0.001; 

    // Storage
    vector<Node> nodes;
    vector<vector<AdjEdge>> adj; 
    vector<Edge> edges; 

    // Fast Mappings
    unordered_map<int,int> idToIdx; 
    
    // edgePos now stores a LIST of locations (u, index) because 
    // a single edge_id might exist as (u->v) and (v->u) in the adjacency list.
    unordered_map<int, vector<pair<int,int>>> edgePos; 
    
    // Active status keyed by Edge ID, not insertion index
    unordered_map<int, bool> edgeActive; 

    // Spatial Indexes
    unordered_map<string, vector<int>> nodeBuckets;
    unordered_map<string, unordered_map<string, vector<int>>> poiBucketsByType;

    // Search Arrays 
    vector<double> dist;
    vector<int> parent;
    vector<bool> visited;


    // Constructors
    Graph();
    Graph(const vector<Node>& nodesVec, const vector<Edge>& edgesVec);

    // Queries (Phase 1)
    json remove_edge(const json& query);
    json modify_edge(const json& query);
    json shortest_path(const json& query);
    json knn(const json& query);

    // Queries (Phase 2)
    json k_shortest_paths(const json& query);
    json k_shortest_paths_heuristic(const json& query);
    json approx_shortest_path(const json& query);

    // Queries (Phase 3)
    json solve_delivery_scheduling(const json& query);
};

#endif