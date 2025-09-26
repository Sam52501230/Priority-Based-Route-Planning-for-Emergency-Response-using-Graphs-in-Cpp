# 🚨 Priority-Based Route Planning for Emergency Response using Graphs in C++

[![C++](https://img.shields.io/badge/C++-11-blue.svg)](https://en.cppreference.com/w/cpp/11)
[![Algorithm](https://img.shields.io/badge/Algorithm-A*-green.svg)](https://en.wikipedia.org/wiki/A*_search_algorithm)

A sophisticated C++ implementation of a priority-based route planning system for emergency response vehicles using the **A* algorithm** and **graph theory**.

## 📊 Resume-Aligned Project

This implementation demonstrates:
- **Real-time emergency vehicle routing** using A* algorithm
- **Dynamic traffic scenarios** with weighted graphs  
- **Scalable C++ solutions** for varying network sizes
- **Modular design** showcasing analytical thinking

## 🚀 Features

### **Core Algorithm**
- **A* Pathfinding** with optimality guarantees
- **Haversine distance** heuristic for geographical accuracy
- **Priority-based weighting** for emergency facilities
- **Dynamic congestion simulation**

### **Technical Implementation**
- **Adjacency list** graph representation
- **Real-time weight updates** without recomputation
- **File I/O operations** using fopen/fclose
- **Memory-efficient** smart pointers

## 💻 Quick Start

### **Compilation**
```bash
g++ -std=c++11 -o emergency_routing emergency_routing.cpp
./emergency_routing