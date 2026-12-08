# DSA-II Case Study 94: Maximum Sum Path with Obstacles

**Topic:** Grid Dynamic Programming and State Modeling  
**Implementation:** One singular standalone C++ file ([`maximum_sum_path.cpp`](maximum_sum_path.cpp), C++11/14/17 compatible, standard library only)

---

## Project Overview

This academic case study investigates and compares **Exhaustive Enumeration (Brute Force)** and **Bottom-Up Dynamic Programming (DP)** for solving **Maximum Sum Path with Obstacles** in a single, compact, beginner-friendly C++ source file ([`maximum_sum_path.cpp`](maximum_sum_path.cpp)).

---

## Problem Statement Summary

A robot starts at `(0, 0)` in an `R × C` rectangular grid and must reach `(R - 1, C - 1)`:

- Each cell holds a finite numerical reward (positive, zero, or negative).
- Blocked coordinates (`blocked_cells`) cannot be entered.
- Allowed moves: strictly **Right** `(r, c + 1)` or **Down** `(r + 1, c)`.
- Both `(0, 0)` and `(R - 1, C - 1)` count toward the total reward if unblocked.
- Tie-breaking prefers **Right before Down** at divergence (matching **Above over Left** on DP merges).

---

## Algorithms Implemented (Inside `maximum_sum_path.cpp`)

1. **Exhaustive Enumeration (`solve_exhaustive` + `explore_paths`):**  
   Recursive DFS backtracking exploring all valid Right/Down paths without memoization.  
   - Worst-case Time: $\mathcal{O}\!\left(\binom{R + C - 2}{R - 1}\cdot(R + C)\right) \approx \Theta(4^N / \sqrt{N})$  
   - Auxiliary Space: $\mathcal{O}(R + C)$ recursion call stack
2. **Bottom-Up Dynamic Programming (`solve_dp` + `reconstruct_path`):**  
   Row-major tabulation over full `R × C` `dp` table initialized with `UNREACHABLE = -std::numeric_limits<double>::infinity()` alongside `R × C` `parent` table and `O(1)` boolean obstacle grid.  
   - Time: $\mathcal{O}(R \times C)$  
   - Auxiliary Space: $\mathcal{O}(R \times C)$ (`16 bytes/cell` payload)

---

## Project Structure

```text
.
├── maximum_sum_path.cpp               # Single standalone C++ code file (algorithms, validation, demo, tests, benchmarks)
├── docs/
│   ├── ALGORITHM_DESIGN.pdf           # Specs, pseudocode, recurrence, correctness proof, complexity
│   ├── BENCHMARK_REPORT.pdf           # Academic empirical report with C++ measurements & graphs
│   ├── CASE_STUDY_PRESENTATION.pdf    # Simplified 4-slide presentation
│   └── FINAL_CASE_STUDY_REPORT.pdf    # Consolidated 4-page final case study report
├── README.md
└── DSA-II Case Study.pdf
```

---

## How to Compile and Run

Compiles cleanly with any standard C++ compiler (`clang++` or `g++`) with zero extra dependencies or flags required:

```bash
clang++ -O2 -Wall -Wextra maximum_sum_path.cpp -o maximum_sum_path
```

### Run Commands

- **Run curated demonstration cases + full self-test suite (27 deterministic + 60 random cross-checks):**
  ```bash
  ./maximum_sum_path
  ```
- **Run only demonstrations / only unit tests:**
  ```bash
  ./maximum_sum_path --demo
  ./maximum_sum_path --test
  ```
- **Run all 3 benchmark suites and write CSVs into `results/`:**
  ```bash
  ./maximum_sum_path --benchmark
  ```
- **Run everything (demo + unit tests + benchmarks):**
  ```bash
  ./maximum_sum_path --all
  ```

---

## Key Measured C++ Results (`results/`)

- **Small Grids (`15 × 15`, 0% obstacles):** Exhaustive Enumeration explored `40,116,600` paths (`230,001,839` recursive calls) in **`565.63 ms`**, while DP evaluated `225` states in **`0.0019 ms`** (**`293,833.2×` speedup**).
- **Large Grids (`1000 × 1000`, `1,000,000` cells, 15% obstacles):** DP solved the full grid in **`6.714 ms`** (`6.71 ns/cell`, `15,625.00 KB` table memory).
- **Obstacle Density (`12 × 12`, `0%`–`50%`):** Increasing obstacles collapsed Exhaustive paths from `705,432` (`9.279 ms`) down to `6` at `40%` (`0.0012 ms`), matching DP (`0.0014 ms`).

---

## Documentation & Presentation (`docs/`)

- [Algorithm Design Document](docs/ALGORITHM_DESIGN.pdf)
- [Benchmark and Analytical Report](docs/BENCHMARK_REPORT.pdf)
- [Four-Slide Case Study Presentation](docs/CASE_STUDY_PRESENTATION.pdf)
- [Final Case Study Report](docs/FINAL_CASE_STUDY_REPORT.pdf)
