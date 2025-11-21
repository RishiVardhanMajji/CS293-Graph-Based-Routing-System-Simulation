#include "Phase-1/inc/graph.hpp"
#include <cmath>
#include <algorithm>
#include <iostream>
#include <numeric>
#include <set>
#include <map>
#include <random>

using namespace std;

// ---------------- Constants for Phase 3 ----------------
const double INF_P3 = numeric_limits<double>::max();

// ---------------- Helper Structures ----------------

struct Order {
    int id;
    int pickup_node;
    int dropoff_node;
    // State tracking
    bool picked_up = false;
    bool delivered = false;
    double completion_time = 0.0;
};

struct Driver {
    int id;
    int current_node;
    double current_time;
    vector<int> route_path; // Sequence of visited node IDs
    vector<int> assigned_order_indices; // Indices into the main 'orders' vector
    vector<int> carried_order_indices; // Indices of orders currently in the vehicle
};

// ----------------------------------------------------------------------
// Phase 3 Helper: Euclidean Distance between two Nodes
// ----------------------------------------------------------------------
double get_dist(const Graph& G, int u_idx, int v_idx) {
    double lat1 = G.nodes[u_idx].lat;
    double lon1 = G.nodes[u_idx].lon;
    double lat2 = G.nodes[v_idx].lat;
    double lon2 = G.nodes[v_idx].lon;
    // Euclidean calculation for heuristic scoring
    return sqrt(pow(lat1 - lat2, 2) + pow(lon1 - lon2, 2));
}

// ----------------------------------------------------------------------
// Phase 3: Clustering Helper (K-Means on Pickups)
// ----------------------------------------------------------------------
void cluster_orders(int num_drivers, const vector<Order>& orders, vector<vector<int>>& driver_assignments, const vector<Node>& nodes, const unordered_map<int,int>& idToIdx) {
    // Edge case handling
    if (num_drivers == 0) return;
    if (num_drivers == 1 || orders.empty()) {
        for (size_t i = 0; i < orders.size(); ++i) driver_assignments[0].push_back(i);
        return;
    }

    // 1. Initialize Centroids (Deterministic spread)
    struct Centroid { double lat, lon; };
    vector<Centroid> centroids;
    
    for(int i=0; i<num_drivers; ++i) {
        // Spread initial centroids evenly through the order list
        int order_idx = (i * (orders.size() / num_drivers)) % orders.size();
        int node_idx = idToIdx.at(orders[order_idx].pickup_node);
        centroids.push_back({nodes[node_idx].lat, nodes[node_idx].lon});
    }

    // 2. K-Means Iterations (10 is enough for spatial grouping)
    for(int iter=0; iter<10; ++iter) {
        // Clear previous assignments
        for(auto& vec : driver_assignments) vec.clear();
        
        vector<pair<double, double>> new_sums(num_drivers, {0.0, 0.0});
        vector<int> counts(num_drivers, 0);

        // Assignment Step
        for(size_t i = 0; i < orders.size(); ++i) {
            int u = idToIdx.at(orders[i].pickup_node);
            double best_dist = INF_P3;
            int best_driver = 0;

            for(int d=0; d<num_drivers; ++d) {
                double dist = pow(nodes[u].lat - centroids[d].lat, 2) + 
                              pow(nodes[u].lon - centroids[d].lon, 2);
                if(dist < best_dist) {
                    best_dist = dist;
                    best_driver = d;
                }
            }
            driver_assignments[best_driver].push_back(i); 
            new_sums[best_driver].first += nodes[u].lat;
            new_sums[best_driver].second += nodes[u].lon;
            counts[best_driver]++;
        }

        // Update Centroids
        for(int d=0; d<num_drivers; ++d) {
            if(counts[d] > 0) {
                centroids[d].lat = new_sums[d].first / counts[d];
                centroids[d].lon = new_sums[d].second / counts[d];
            }
        }
    }
}

// ----------------------------------------------------------------------
// Phase 3: Route Optimization (Greedy with Heuristic)
// ----------------------------------------------------------------------
// Simulates one driver's route.
// Heuristic: Prioritize Dropoffs to minimize "Sum of Completion Times".
void solve_driver_route(Driver& driver, vector<Order>& all_orders, Graph& G, int depot_node) {
    driver.current_node = depot_node;
    driver.current_time = 0.0;
    driver.route_path.push_back(depot_node); 

    // Total operations needed = 2 per order (Pickup + Dropoff)
    int remaining_tasks = driver.assigned_order_indices.size() * 2; 

    while (remaining_tasks > 0) {
        int best_target_node = -1;
        double best_score = INF_P3;
        string best_action = ""; 
        int best_order_index = -1;

        int u_idx = G.idToIdx.at(driver.current_node);

        // 1. Evaluate Potential Pickups (Only for orders assigned but not yet picked up)
        for (int order_idx : driver.assigned_order_indices) {
            Order& o = all_orders[order_idx];
            if (!o.picked_up) {
                int v_idx = G.idToIdx.at(o.pickup_node);
                double dist = get_dist(G, u_idx, v_idx);
                
                // Score = Distance. Lower is better.
                double score = dist;
                
                if (score < best_score) {
                    best_score = score;
                    best_target_node = o.pickup_node;
                    best_action = "pickup";
                    best_order_index = order_idx;
                }
            }
        }

        // 2. Evaluate Potential Dropoffs (Only for orders currently carried)
        for (int order_idx : driver.carried_order_indices) {
            Order& o = all_orders[order_idx];
            if (o.picked_up && !o.delivered) {
                int v_idx = G.idToIdx.at(o.dropoff_node);
                double dist = get_dist(G, u_idx, v_idx);

                // HEURISTIC: Prioritize Dropoffs!
                // We subtract a bias to make dropoffs appear "closer" than pickups.
                // This encourages finishing tasks early to minimize sum of completion times.
                // Bias 0.05 degrees is approx 5km.
                double score = dist - 0.05; 

                if (score < best_score) {
                    best_score = score;
                    best_target_node = o.dropoff_node;
                    best_action = "dropoff";
                    best_order_index = order_idx;
                }
            }
        }

        // 3. Execute the Best Move
        if (best_target_node != -1) {
            // Calculate travel time using simple Dijkstra
            // Since N <= 5000, running Dijkstra for each leg is acceptable and precise.
            int s_idx = G.idToIdx.at(driver.current_node);
            int t_idx = G.idToIdx.at(best_target_node);
            
            priority_queue<pair<double, int>, vector<pair<double, int>>, greater<pair<double, int>>> pq;
            vector<double> d_local(G.n, INF_P3);
            vector<int> p_local(G.n, -1);
            
            d_local[s_idx] = 0.0;
            pq.push({0.0, s_idx});
            
            double travel_time = 0.0;
            bool reachable = false;

            while(!pq.empty()){
                auto [cost, u] = pq.top(); pq.pop();
                if(cost > d_local[u]) continue;
                if(u == t_idx) { 
                    travel_time = cost; 
                    reachable = true; 
                    break; 
                }
                
                for(const auto& edge : G.adj[u]) {
                    // Phase 3 requirement: Use AVERAGE TIME
                    if(d_local[u] + edge.average_time < d_local[edge.to]) {
                        d_local[edge.to] = d_local[u] + edge.average_time;
                        p_local[edge.to] = u;
                        pq.push({d_local[edge.to], edge.to});
                    }
                }
            }

            if (!reachable) travel_time = 10000.0; 

            // Update State
            driver.current_time += travel_time;
            driver.current_node = best_target_node;
            
            // Append Path (excluding start node)
            vector<int> step_path;
            int curr = t_idx;
            while(curr != s_idx && curr != -1) {
                step_path.push_back(G.nodes[curr].id);
                curr = p_local[curr];
            }
            reverse(step_path.begin(), step_path.end());
            driver.route_path.insert(driver.route_path.end(), step_path.begin(), step_path.end());

            // Update Order
            Order& target_order = all_orders[best_order_index];
            if (best_action == "pickup") {
                target_order.picked_up = true;
                driver.carried_order_indices.push_back(best_order_index);
                remaining_tasks--; 
            } else {
                target_order.delivered = true;
                target_order.completion_time = driver.current_time;
                
                // Remove from carried list
                auto it = std::find(driver.carried_order_indices.begin(), driver.carried_order_indices.end(), best_order_index);
                if (it != driver.carried_order_indices.end()) {
                    driver.carried_order_indices.erase(it);
                }
                remaining_tasks--; 
            }
        } else {
            break; // Should not happen in a connected graph
        }
    }
}


// ----------------------------------------------------------------------
// Phase 3 Query Handler (Main Entry Point)
// ----------------------------------------------------------------------
json Graph::solve_delivery_scheduling(const json& query) {
    if (!query.contains("fleet") || !query.contains("orders")) {
        return {{"error", "Missing fleet or orders"}};
    }
    int num_drivers = query["fleet"].value("num_delivery_guys", 1);
    int depot_id = query["fleet"].value("depot_node", 0);
    
    if (!idToIdx.count(depot_id)) return {{"error", "Invalid depot"}};

    // Load Orders
    vector<Order> orders;
    for (const auto& o : query["orders"]) {
        orders.push_back({
            o.value("order_id", 0),
            o.value("pickup", 0),
            o.value("dropoff", 0)
        });
    }

    // 2. Cluster Orders (Assign spatial zones to drivers)
    vector<vector<int>> driver_assignments(num_drivers);
    cluster_orders(num_drivers, orders, driver_assignments, nodes, idToIdx);

    // 3. Solve Routes for Each Driver
    vector<json> assignments_json;
    double total_completion_time = 0.0;

    for (int i = 0; i < num_drivers; ++i) {
        if (driver_assignments[i].empty()) continue;

        Driver driver;
        driver.id = i;
        driver.assigned_order_indices = driver_assignments[i];
        
        // Run Greedy Solver
        solve_driver_route(driver, orders, *this, depot_id);

        // Collect Metrics
        vector<int> delivered_order_ids;
        for (int o_idx : driver.assigned_order_indices) {
            delivered_order_ids.push_back(orders[o_idx].id);
            total_completion_time += orders[o_idx].completion_time;
        }

        assignments_json.push_back({
            {"driver_id", i},
            {"route", driver.route_path},
            {"order_ids", delivered_order_ids}
        });
    }

    return {
        {"assignments", assignments_json},
        {"metrics", {
            {"total_delivery_time_s", total_completion_time}
        }}
    };
}