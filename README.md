# Drone Routing Engine (C++17)

![Build Status](https://github.com/Aaditya0815/drone-routing-engine/actions/workflows/build.yml/badge.svg)
![Language](https://img.shields.io/badge/C%2B%2B-17-00599C?logo=c%2B%2B&logoColor=white)

A C++17 multi-agent delivery drone routing and scheduling engine developed for the **Goldman Sachs India Engineering Hackathon 2026** (*Multi-Agent Drone Routing in a Temporal Urban Grid*).

The engine routes delivery drones across a continuous **2D planar grid** while strictly avoiding time-windowed **No-Fly Zones (NFZs)** (circular and axis-aligned rectangular geometries), respecting payload capacity limits, and dynamically scheduling mid-route battery recharging.

---

## Core Algorithmic Components

- **Closed-Form NFZ Segment Intersection (`getSegmentNFZIntersection`):**
  - *Circular NFZs:* Analytic quadratic ray-circle intersection computing exact entry/exit parameters `[tEnter, tExit]`.
  - *Rectangular NFZs:* **Liang-Barsky slab clipping** across X/Y axes without grid discretization error.
- **Temporal Departure Scheduling (`waitUntilSafe`):** Inverts spatial intersection intervals into blocked departure windows `[T_start - tExit * d, T_end - tEnter * d]`, merges overlapping constraints, and advances departure time to the earliest conflict-free slot.
- **Deadline-Prioritized Spatial Bundling:** Orders deliveries by `deadline * 1000.0 + distance` and attempts multi-stop bundles with progressive fallback when payload, battery, or NFZ windows reject larger batches.
- **Energy & Mid-Route Recharging (`simulateTrip`):** Models payload-dependent energy burn `d * (1.0 + payload)` against `BATTERY_CAPACITY = 500.0` and dynamically routes drones to reachable charging stations (`CHARGE_RATE = 2.0`) before returning to the warehouse.

---

## Build & Run

### Prerequisites
- C++17 compiler (`g++` / `clang++`) and `jsoncpp` (`libjsoncpp-dev` on Ubuntu/Debian).

### Compile (Linux / WSL)
```bash
sudo apt-get install -y libjsoncpp-dev
g++ drone_routing_engine.cpp -o drone_engine -std=c++17 -O2 -Wall -I/usr/include/jsoncpp -ljsoncpp
```

### Execute
Reads JSON problem specification from `stdin` and writes the routed schedule JSON to `stdout`:
```bash
./drone_engine < input.json > output.json
```
