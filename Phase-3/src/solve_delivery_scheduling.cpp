#include "../inc/graph.hpp"
#include <cmath>
#include <algorithm>
#include <iostream>
#include <numeric>
#include <set>
#include <vector>
#include <functional>

using namespace std;

// ---------------- Constants ----------------
const double INF_P3 = numeric_limits<double>::max();
// Heuristic Speed: ~60 km/h
const double ESTIMATED_SPEED_MPS = 17;
const double DEG_TO_METERS_P3 = 111000.0;
// ----------------------------------------------------------------------
// Phase 3 Main Handler
// ----------------------------------------------------------------------
json Graph::solve_delivery_scheduling(const json& query) {
    if (!query.contains("fleet") || !query.contains("orders"))
        return {{"error", "Missing fleet/orders"}};

    int num_drivers = query["fleet"].value("num_delievery_guys", 1);
    int depot_id = query["fleet"].value("depot_node", 0);

    if (!idToIdx.count(depot_id))
        return {{"error", "Invalid depot"}};

    // 1. Parse Orders & Generate Research Attributes
    vector<Order> orders;
    orders.reserve(query["orders"].size());

    for (const auto& o : query["orders"]) {
        Order ord;
        ord.id = o.value("order_id", 0);
        ord.pickup_node = o.value("pickup", 0);
        ord.dropoff_node = o.value("dropoff", 0);

        // Deterministic Simulation Data
        // Cooking Time: 0-15 mins
        ord.ready_time = (ord.id % 15) * 60.0;
        // Cancellation: 5% chance (Every 20th order)
        ord.is_cancelled = (ord.id % 20 == 0);
        // Priority: 10% chance (Every 10th order)
        ord.is_high_priority = (ord.id % 10 == 0);

        orders.push_back(ord);
    }

    // 2. Initial Clustering
    vector<vector<int>> driver_assignments(num_drivers);
    cluster_orders(num_drivers, orders, driver_assignments, nodes, idToIdx);

    // 3. Setup Drivers (no routing yet)
    vector<Driver> drivers(num_drivers);
    for (int i = 0; i < num_drivers; ++i) {
        drivers[i].id = i;
        drivers[i].current_node = depot_id;
        drivers[i].current_time = 0.0;
        drivers[i].route_path.clear();
        drivers[i].assigned_order_indices = driver_assignments[i];
        drivers[i].carried_order_indices.clear();
        drivers[i].active = true;
    }

    // 4. RESEARCH FEATURE: Simulate Driver Accident at t=0
    if (num_drivers > 1) {
        handle_driver_accident(0, drivers, orders, *this, depot_id);
    }

    // 5. Route all active drivers with final assignments
    for (int i = 0; i < num_drivers; ++i) {
        if (drivers[i].active) {
            solve_single_driver_route(drivers[i], orders, *this, depot_id);
        }
    }

    // 6. Format Output
    vector<json> assignments_json;
    double total_completion_time = 0.0;

    // Build per-driver delivered list from orders[ ].delivered_by_driver
    vector<vector<int>> delivered_per_driver(num_drivers);
    for (const auto& o : orders) {
        if (o.delivered && o.delivered_by_driver >= 0 &&
            o.delivered_by_driver < num_drivers) {
            delivered_per_driver[o.delivered_by_driver].push_back(o.id);
            total_completion_time += o.completion_time;
        }
    }

    for (int i = 0; i < num_drivers; ++i) {
        if (!drivers[i].route_path.empty() || !delivered_per_driver[i].empty()) {
            assignments_json.push_back({
                {"driver_id", i},
                {"route", drivers[i].route_path},
                {"order_ids", delivered_per_driver[i]}
            });
        }
    }

    return {
        {"assignments", assignments_json},
        {"metrics", {{"total_delivery_time_s", total_completion_time}}}
    };
}