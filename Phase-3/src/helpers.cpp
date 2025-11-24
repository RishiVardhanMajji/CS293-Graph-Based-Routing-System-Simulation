#include "inc/graph.hpp"
#include <cmath>
#include <algorithm>
#include <iostream>
#include <numeric>
#include <set>
#include <map>
#include <random>

using namespace std;

// ---------------- Constants ----------------
const double INF_P3 = numeric_limits<double>::max();
// Heuristic Speed: ~40 km/h = 11.1 m/s
const double ESTIMATED_SPEED_MPS = 11.1;
const double DEG_TO_METERS_P3 = 111000.0;


// Helper: Distance in Meters for Cost Estimation
double Graph::get_dist_meters(const Graph& G, int u_idx, int v_idx) {
    double lat1 = G.nodes[u_idx].lat;
    double lon1 = G.nodes[u_idx].lon;
    double lat2 = G.nodes[v_idx].lat;
    double lon2 = G.nodes[v_idx].lon;

    // Using flat-earth approximation for local routing speed
    double dy = (lat1 - lat2);
    double dx = (lon1 - lon2);
    return std::sqrt(dx*dx + dy*dy) * DEG_TO_METERS_P3;
}

// ----------------------------------------------------------------------
// Phase 3: K-Means Clustering (Group by Pickup Location)
// ----------------------------------------------------------------------
void Graph::cluster_orders(
    int num_drivers,
    const vector<Order>& orders,
    vector<vector<int>>& driver_assignments,
    const vector<Node>& nodes,
    const unordered_map<int,int>& idToIdx
) {
    if (num_drivers == 0) return;

    // Filter out pre-cancelled orders from initial assignment
    vector<int> active_indices;
    active_indices.reserve(orders.size());
    for (size_t i = 0; i < orders.size(); ++i) {
        if (!orders[i].is_cancelled) active_indices.push_back(static_cast<int>(i));
    }

    if (num_drivers == 1 || active_indices.empty()) {
        if (!driver_assignments.empty())
            driver_assignments[0] = active_indices;
        return;
    }

    struct Centroid { double lat, lon; };
    vector<Centroid> centroids;
    centroids.reserve(num_drivers);

    // Step 1: Initialize Centroids (Deterministic spread, but guard small sizes)
    const int A = static_cast<int>(active_indices.size());
    for (int i = 0; i < num_drivers; ++i) {
        if (A > 0) {
            int pos;
            if (num_drivers <= A) {
                // spread by floor(A / num_drivers), but clamp to last index
                int step = max(1, A / num_drivers);
                pos = min(i * step, A - 1);
            } else {
                // more drivers than active orders: reuse some orders
                pos = i % A;
            }
            int order_idx = active_indices[pos];
            int node_idx = idToIdx.at(orders[order_idx].pickup_node);
            centroids.push_back({nodes[node_idx].lat, nodes[node_idx].lon});
        } else {
            centroids.push_back({0.0, 0.0});
        }
    }

    // Step 2: Iterate K-Means
    for (int iter = 0; iter < 15; ++iter) {
        for (auto& vec : driver_assignments) vec.clear();
        vector<pair<double, double>> new_sums(num_drivers, {0.0, 0.0});
        vector<int> counts(num_drivers, 0);

        for (int idx : active_indices) {
            int u = idToIdx.at(orders[idx].pickup_node);
            double best_dist = INF_P3;
            int best_driver = 0;

            for (int d = 0; d < num_drivers; ++d) {
                double dist = std::pow(nodes[u].lat - centroids[d].lat, 2) +
                              std::pow(nodes[u].lon - centroids[d].lon, 2);
                if (dist < best_dist) {
                    best_dist = dist;
                    best_driver = d;
                }
            }
            driver_assignments[best_driver].push_back(idx);
            new_sums[best_driver].first  += nodes[u].lat;
            new_sums[best_driver].second += nodes[u].lon;
            counts[best_driver]++;
        }

        for (int d = 0; d < num_drivers; ++d) {
            if (counts[d] > 0) {
                centroids[d].lat = new_sums[d].first  / counts[d];
                centroids[d].lon = new_sums[d].second / counts[d];
            }
        }
    }
}

// ----------------------------------------------------------------------
// Phase 3: Greedy Routing with Research Heuristics
// ----------------------------------------------------------------------
// This function plans the route for a single driver based on their assigned list.
void Graph::solve_single_driver_route(Driver& driver, vector<Order>& all_orders, Graph& G, int depot_node) {
    driver.current_node = depot_node;
    driver.current_time = 0.0;
    driver.route_path.clear();
    driver.route_path.push_back(depot_node);

    // Reset state of assigned orders (in case of re-calculation)
    driver.carried_order_indices.clear();
    for (int idx : driver.assigned_order_indices) {
        all_orders[idx].picked_up = false;
        all_orders[idx].delivered = false;
        all_orders[idx].delivered_by_driver = -1;
        all_orders[idx].completion_time = 0.0;
    }

    // Re-calculate task count
    int remaining_tasks = 0;
    for (int idx : driver.assigned_order_indices) {
        if (!all_orders[idx].is_cancelled) remaining_tasks += 2; // Pickup + Dropoff
    }

    while (remaining_tasks > 0) {
        int best_target_node = -1;
        double best_score = INF_P3;
        string best_action;
        int best_order_index = -1;

        int u_idx = G.idToIdx.at(driver.current_node);

        // --- A. Evaluate Pickups ---
        for (int order_idx : driver.assigned_order_indices) {
            Order& o = all_orders[order_idx];
            if (!o.picked_up && !o.is_cancelled) {
                int v_idx = G.idToIdx.at(o.pickup_node);
                double travel_dist = get_dist_meters(G, u_idx, v_idx);
                double travel_time = travel_dist / ESTIMATED_SPEED_MPS;
                double arrival = driver.current_time + travel_time;

                // Cooking Time: penalty if we arrive too early and have to wait.
                double wait_time = max(0.0, o.ready_time - arrival);

                // High Priority: bonus (negative cost) for picking up VIP orders.
                double priority_bonus = o.is_high_priority ? 500.0 : 0.0;

                double score = travel_time + wait_time - priority_bonus;

                if (score < best_score) {
                    best_score = score;
                    best_target_node = o.pickup_node;
                    best_action = "pickup";
                    best_order_index = order_idx;
                }
            }
        }

        // --- B. Evaluate Dropoffs ---
        for (int order_idx : driver.carried_order_indices) {
            Order& o = all_orders[order_idx];
            if (o.picked_up && !o.delivered) {
                int v_idx = G.idToIdx.at(o.dropoff_node);
                double travel_dist = get_dist_meters(G, u_idx, v_idx);
                double travel_time = travel_dist / ESTIMATED_SPEED_MPS;

                // HEURISTIC: Dropoff Bias
                double dropoff_bias = 300.0; 
                if (o.is_high_priority) dropoff_bias += 500.0; // High Priority Dropoff

                double score = travel_time - dropoff_bias;

                if (score < best_score) {
                    best_score = score;
                    best_target_node = o.dropoff_node;
                    best_action = "dropoff";
                    best_order_index = order_idx;
                }
            }
        }

        // --- C. Execute Move ---
        if (best_target_node == -1) break;

        // Local Dijkstra for accurate pathing to next target (using average_time)
        int s_idx = G.idToIdx.at(driver.current_node);
        int t_idx = G.idToIdx.at(best_target_node);

        priority_queue<pair<double, int>, vector<pair<double, int>>, greater<pair<double, int>>> pq;
        vector<double> d_local(G.n, INF_P3);
        vector<int> p_local(G.n, -1);

        d_local[s_idx] = 0.0;
        pq.push({0.0, s_idx});

        double actual_travel_time = 0.0;
        bool found = false;

        while (!pq.empty()) {
            auto [cost, u] = pq.top(); pq.pop();
            if (cost > d_local[u]) continue;
            if (u == t_idx) {
                actual_travel_time = cost;
                found = true;
                break;
            }

            for (const auto& edge : G.adj[u]) {
                // Use Average Time per spec (Phase 3)
                if (d_local[u] + edge.average_time < d_local[edge.to]) {
                    d_local[edge.to] = d_local[u] + edge.average_time;
                    p_local[edge.to] = u;
                    pq.push({d_local[edge.to], edge.to});
                }
            }
        }

        if (!found) actual_travel_time = 10000.0; // fallback

        driver.current_time += actual_travel_time;
        driver.current_node = best_target_node;

        // Reconstruct Path (list of node ids excluding source, which is already in route_path)
        vector<int> step_path;
        int curr = t_idx;
        while (curr != s_idx && curr != -1) {
            step_path.push_back(G.nodes[curr].id);
            curr = p_local[curr];
        }
        reverse(step_path.begin(), step_path.end());
        driver.route_path.insert(driver.route_path.end(), step_path.begin(), step_path.end());

        // Update Order
        Order& target_order = all_orders[best_order_index];

        if (best_action == "pickup") {
            // Wait for cooking if early
            if (driver.current_time < target_order.ready_time) {
                driver.current_time = target_order.ready_time;
            }
            target_order.picked_up = true;
            driver.carried_order_indices.push_back(best_order_index);
            remaining_tasks--;
        } else { // dropoff
            target_order.delivered = true;
            target_order.completion_time = driver.current_time;
            target_order.delivered_by_driver = driver.id;

            auto it = std::find(
                driver.carried_order_indices.begin(),
                driver.carried_order_indices.end(),
                best_order_index
            );
            if (it != driver.carried_order_indices.end()) {
                driver.carried_order_indices.erase(it);
            }
            remaining_tasks--;
        }
    }
}

// ----------------------------------------------------------------------
// Research Feature: Accident Recovery (Re-Assignment)
// ----------------------------------------------------------------------
// Here we model crash at t = 0: driver never moves; all their orders are reassigned.
void Graph::handle_driver_accident(
    int crashed_driver_idx,
    vector<Driver>& drivers,
    vector<Order>& orders,
    Graph& G,
    int depot_id
) {
    Driver& victim = drivers[crashed_driver_idx];
    victim.active = false;

    // Clear any precomputed path/state (we model crash before routing)
    victim.route_path.clear();
    victim.carried_order_indices.clear();

    // Identify Orphaned Orders (Assigned but not yet permanently delivered)
    vector<int> orphans;
    for (int o_idx : victim.assigned_order_indices) {
        if (!orders[o_idx].delivered) {
            orphans.push_back(o_idx);
            orders[o_idx].picked_up = false;
            orders[o_idx].delivered_by_driver = -1;
        }
    }

    // Clear victim's responsibility
    victim.assigned_order_indices.clear();

    // Re-Assign Orphans to Nearest Active Driver
    for (int o_idx : orphans) {
        int p_node = orders[o_idx].pickup_node;
        int u_idx = G.idToIdx.at(p_node);

        double best_dist = INF_P3;
        int best_driver = -1;

        for (int i = 0; i < static_cast<int>(drivers.size()); ++i) {
            if (i == crashed_driver_idx) continue;
            if (!drivers[i].active) continue;

            // Use first assigned order's pickup as "zone" proxy; fall back to depot.
            int driver_loc_node = depot_id;
            if (!drivers[i].assigned_order_indices.empty()) {
                driver_loc_node = orders[drivers[i].assigned_order_indices[0]].pickup_node;
            }

            int v_idx = G.idToIdx.at(driver_loc_node);
            double d = get_dist_meters(G, u_idx, v_idx);

            if (d < best_dist) {
                best_dist = d;
                best_driver = i;
            }
        }

        if (best_driver != -1) {
            drivers[best_driver].assigned_order_indices.push_back(o_idx);
        }
    }
    // Note: routes will be recomputed for active drivers after this.
}

