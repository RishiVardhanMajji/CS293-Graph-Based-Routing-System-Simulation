# CS293-TeamProject
A C++ simulation of real-world routing systems inspired by Google Maps, using graph algorithms for dynamic routing, shortest paths, k-nearest neighbors, and delivery optimization through heuristic and TSP-based approaches.

---

### [Problem Statement](https://docs.google.com/document/d/1jrclHYfsNtxLuRbA8Knlm7ittoNU9Es6ldcBd0soaqQ/edit?usp=sharing)



# 🗺️ Graph-Based Routing System Simulation

A modular, multi-phase simulation of a real-world routing system inspired by navigation and delivery platforms like **Google Maps**, **Ola**, and **Zomato**.
This project applies **Data Structures and Algorithms (DSA)** principles to efficiently model, query, and optimize large-scale graphs — covering shortest paths, k-nearest neighbors, heuristic routing, and delivery scheduling.

---

## 🚀 Project Overview

Modern route planning systems rely on graph algorithms to handle dynamic updates, compute optimal routes, and manage delivery logistics efficiently.
This project is structured into **three progressive phases**, each introducing more complexity and open-ended algorithmic exploration:

| Phase | Focus                             | Key Objectives                                                                        |
| :---- | :-------------------------------- | :------------------------------------------------------------------------------------ |
| **1** | Dynamic Graph Queries             | Implement shortest path and KNN queries with time-dependent edges and update handling |
| **2** | Heuristic & Approximate Routing   | Develop K-shortest paths and speed–accuracy tradeoff algorithms                       |
| **3** | Delivery Scheduling (TSP Variant) | Optimize multi-order delivery assignments for minimal total or maximum delivery time  |

---

## 🧠 Core Features

* **Dynamic Graph Support:** Edge addition, deletion, and modification
* **Shortest Path Computation:** Based on distance or time (traffic-aware)
* **K-Nearest Neighbors (KNN):** Using Euclidean or shortest-path metrics
* **Heuristic Pathfinding:** Penalizing overlap and deviation for varied routes
* **Approximate Algorithms:** Batch query handling with time budgets
* **Delivery Optimization:** Multi-order scheduling inspired by the Travelling Salesman Problem (TSP)
* **JSON-based Input/Output:** For clean API-style interaction
* **Makefile Build System:** Phase-wise modular compilation targets

---

## 🧩 Directory Structure

```
ProjectRoot/
│
├── Phase-1/
│   ├── *.cpp
│   ├── *.hpp
│
├── Phase-2/
│   ├── *.cpp
│   ├── *.hpp
│
├── Phase-3/
│   ├── *.cpp
│   ├── *.hpp
│
├── Makefile
├── SampleDriver.cpp
└── Report.pdf
```

---

## ⚙️ Build Instructions

1. **Clone the repository:**

   ```bash
   git clone https://github.com/<your-username>/Graph-Based-Routing-System-Simulation.git
   cd Graph-Based-Routing-System-Simulation
   ```

2. **Build executables for each phase:**

   ```bash
   make phase1
   make phase2
   make phase3
   ```

3. **Run the system:**
   Each phase takes two arguments — a graph JSON and a query JSON:

   ```bash
   ./phase1 <graph.json> <queries.json> <output.json>
   ./phase2 <graph.json> <queries.json> <output.json>
   ./phase3 <graph.json> <queries.json> <output.json>
   ```

---

## 📄 Input/Output Format

* **Graph JSON**: Contains nodes, edges, and optional speed profiles
* **Queries JSON**: Describes events such as path requests or updates
* **Output JSON**: Contains processed results (paths, distances, or metrics)

Refer to the project documentation for detailed schema and examples.

---

## 🧪 Testing & Benchmarking

* Use Python scripts to **generate custom test cases** and large-scale graphs.
* Evaluate your system on:

  * Correctness (phase 1 & 2)
  * Efficiency and scalability (phase 3)
  * Trade-offs between accuracy and runtime

---

## 🧰 Technologies Used

* **C++17** (Core Implementation)
* **JSON Parsing** (nlohmann/json or custom parser)
* **Python** (Test case generation)
* **Make** (Build automation)

---

## 🧾 Evaluation Focus

* Algorithmic correctness & performance
* Modularity and clean code structure
* Scalability across large graph inputs
* Well-documented report & benchmarks

---

## 📚 Future Improvements

* Real-time traffic simulation
* GPU-based pathfinding acceleration
* Integration with OpenStreetMap datasets
* Visualization of routes and delivery paths

---

## 👨‍💻 Author

**Harsha Vardhan Y**
Indian Institute of Technology, Bombay
📧 *[yharshavardhan37@gmail.com]* 

**Rishi Vardhan Majji**
Indian Institute of Technology, Bombay
📧 *[rishivardhan.majji@gmail.com]*

**Vivek S**
Indian Institute of Technology, Bombay
📧 *[__@gmail.com]*

