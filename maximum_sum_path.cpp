/*
 * DSA-II Case Study No. 94: Maximum Sum Path with Obstacles
 * Single-file C++ implementation
 *
 * Compile: clang++ -O2 -Wall -Wextra maximum_sum_path.cpp -o maximum_sum_path
 * Run:     ./maximum_sum_path [--demo | --test | --benchmark | --all]
 */

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <random>
#include <stdexcept>
#include <string>
#include <sys/stat.h>
#include <vector>

// Safe sentinel for unreachable/blocked DP states (never collides with negative
// sums).
const double UNREACHABLE = -std::numeric_limits<double>::infinity();

struct Coord {
  int row;
  int col;
};

struct Result {
  bool reachable;
  double max_reward;
  std::vector<Coord> path;
  std::vector<std::vector<double>> dp_table;
  long long valid_paths;
  long long operations; // recursive calls (Exhaustive) or states evaluated (DP)
};

bool same_path(const std::vector<Coord> &a, const std::vector<Coord> &b) {
  if (a.size() != b.size())
    return false;
  for (int i = 0; i < (int)a.size(); ++i) {
    if (a[i].row != b[i].row || a[i].col != b[i].col)
      return false;
  }
  return true;
}

// ----------------------------------------------------------------------------
// 1. Validation, Obstacle Grid Builder, Path Verification, and Printing
// ----------------------------------------------------------------------------

// Validates rectangular finite grid and bounds, returning a 2D blocked lookup
// table.
std::vector<std::vector<bool>>
validate_and_build_obstacles(const std::vector<std::vector<double>> &grid,
                             const std::vector<Coord> &blocked_cells) {
  if (grid.empty() || grid[0].empty()) {
    throw std::invalid_argument("Grid must be non-empty.");
  }
  int rows = (int)grid.size();
  int cols = (int)grid[0].size();

  for (int r = 0; r < rows; ++r) {
    if ((int)grid[r].size() != cols) {
      throw std::invalid_argument("Grid rows must all have the same length.");
    }
    for (int c = 0; c < cols; ++c) {
      if (!std::isfinite(grid[r][c])) {
        throw std::invalid_argument("Grid rewards must be finite numbers.");
      }
    }
  }

  std::vector<std::vector<bool>> blocked(rows, std::vector<bool>(cols, false));
  for (int i = 0; i < (int)blocked_cells.size(); ++i) {
    int r = blocked_cells[i].row;
    int c = blocked_cells[i].col;
    if (r < 0 || r >= rows || c < 0 || c >= cols) {
      throw std::invalid_argument("Blocked coordinate is outside grid bounds.");
    }
    blocked[r][c] = true;
  }
  return blocked;
}

double compute_path_reward(const std::vector<std::vector<double>> &grid,
                           const std::vector<Coord> &path) {
  double total = 0.0;
  for (int i = 0; i < (int)path.size(); ++i) {
    total += grid[path[i].row][path[i].col];
  }
  return total;
}

bool verify_path(const std::vector<std::vector<double>> &grid,
                 const std::vector<Coord> &path,
                 const std::vector<Coord> &blocked_cells,
                 std::string &message) {
  std::vector<std::vector<bool>> blocked =
      validate_and_build_obstacles(grid, blocked_cells);
  int rows = (int)grid.size();
  int cols = (int)grid[0].size();

  if (path.empty()) {
    message = "Path is empty.";
    return false;
  }
  if (path[0].row != 0 || path[0].col != 0) {
    message = "Must start at (0, 0).";
    return false;
  }
  if (path.back().row != rows - 1 || path.back().col != cols - 1) {
    message = "Must end at bottom-right.";
    return false;
  }
  if ((int)path.size() != rows + cols - 1) {
    message = "Invalid path length.";
    return false;
  }

  for (int i = 0; i < (int)path.size(); ++i) {
    int r = path[i].row, c = path[i].col;
    if (r < 0 || r >= rows || c < 0 || c >= cols) {
      message = "Out of bounds.";
      return false;
    }
    if (blocked[r][c]) {
      message = "Enters blocked cell.";
      return false;
    }
    if (i > 0) {
      int dr = r - path[i - 1].row;
      int dc = c - path[i - 1].col;
      if (!((dr == 0 && dc == 1) || (dr == 1 && dc == 0))) {
        message = "Only Right or Down moves allowed.";
        return false;
      }
    }
  }
  message = "Valid path.";
  return true;
}

void print_path(const std::vector<Coord> &path) {
  if (path.empty()) {
    std::cout << "[]";
    return;
  }
  std::cout << "[";
  for (int i = 0; i < (int)path.size(); ++i) {
    if (i > 0)
      std::cout << " -> ";
    std::cout << "(" << path[i].row << ", " << path[i].col << ")";
  }
  std::cout << "]";
}

void print_table(const std::vector<std::vector<double>> &table,
                 const std::vector<std::vector<bool>> &blocked,
                 bool is_dp_table) {
  for (int r = 0; r < (int)table.size(); ++r) {
    std::cout << "  ";
    for (int c = 0; c < (int)table[0].size(); ++c) {
      if (blocked[r][c]) {
        std::cout << std::setw(6) << "X";
      } else if (is_dp_table && table[r][c] == UNREACHABLE) {
        std::cout << std::setw(6) << "--";
      } else {
        std::cout << std::setw(6) << table[r][c];
      }
    }
    std::cout << "\n";
  }
}

void generate_random_grid(int rows, int cols, int min_r, int max_r,
                          double obstacle_prob, unsigned int seed,
                          bool keep_endpoints_open,
                          std::vector<std::vector<double>> &grid,
                          std::vector<Coord> &blocked_cells) {
  std::mt19937 rng(seed);
  std::uniform_int_distribution<int> reward_dist(min_r, max_r);
  std::uniform_real_distribution<double> prob_dist(0.0, 1.0);

  grid.assign(rows, std::vector<double>(cols, 0.0));
  blocked_cells.clear();

  for (int r = 0; r < rows; ++r) {
    for (int c = 0; c < cols; ++c) {
      grid[r][c] = reward_dist(rng);
      if (keep_endpoints_open &&
          ((r == 0 && c == 0) || (r == rows - 1 && c == cols - 1))) {
        continue;
      }
      if (prob_dist(rng) < obstacle_prob) {
        blocked_cells.push_back({r, c});
      }
    }
  }
}

// ----------------------------------------------------------------------------
// 2. Approach A: Exhaustive Enumeration (Recursive Backtracking)
// ----------------------------------------------------------------------------

void explore_paths(int r, int c, int rows, int cols,
                   const std::vector<std::vector<double>> &grid,
                   const std::vector<std::vector<bool>> &blocked,
                   double current_sum, std::vector<Coord> &current_path,
                   Result &res) {
  res.operations++;

  if (r >= rows || c >= cols)
    return; // Base case 1: out of bounds
  if (blocked[r][c])
    return; // Base case 2: blocked cell (checked before goal)

  double new_sum = current_sum + grid[r][c];
  current_path.push_back({r, c});

  if (r == rows - 1 && c == cols - 1) { // Base case 3: reached destination
    res.valid_paths++;
    // Update only on strict '>' so Right-before-Down wins any ties
    // consistently.
    if (!res.reachable || new_sum > res.max_reward) {
      res.reachable = true;
      res.max_reward = new_sum;
      res.path = current_path;
    }
  } else {
    explore_paths(r, c + 1, rows, cols, grid, blocked, new_sum, current_path,
                  res); // Right
    explore_paths(r + 1, c, rows, cols, grid, blocked, new_sum, current_path,
                  res); // Down
  }

  current_path.pop_back(); // Backtrack
}

Result solve_exhaustive(const std::vector<std::vector<double>> &grid,
                        const std::vector<Coord> &blocked_cells) {
  std::vector<std::vector<bool>> blocked =
      validate_and_build_obstacles(grid, blocked_cells);
  int rows = (int)grid.size(), cols = (int)grid[0].size();

  Result res = {false, UNREACHABLE, {}, {}, 0, 0};
  std::vector<Coord> current_path;
  explore_paths(0, 0, rows, cols, grid, blocked, 0.0, current_path, res);
  return res;
}

// ----------------------------------------------------------------------------
// 3. Approach B: Bottom-Up Dynamic Programming & Path Reconstruction
// ----------------------------------------------------------------------------

std::vector<Coord>
reconstruct_path(const std::vector<std::vector<Coord>> &parent, int rows,
                 int cols) {
  std::vector<Coord> path;
  Coord cur = {rows - 1, cols - 1};
  while (cur.row != -1 && cur.col != -1) {
    path.push_back(cur);
    cur = parent[cur.row][cur.col];
  }
  std::reverse(path.begin(), path.end());
  return path;
}

Result solve_dp(const std::vector<std::vector<double>> &grid,
                const std::vector<Coord> &blocked_cells) {
  std::vector<std::vector<bool>> blocked =
      validate_and_build_obstacles(grid, blocked_cells);
  int rows = (int)grid.size(), cols = (int)grid[0].size();

  std::vector<std::vector<double>> dp(rows,
                                      std::vector<double>(cols, UNREACHABLE));
  std::vector<std::vector<Coord>> parent(rows,
                                         std::vector<Coord>(cols, {-1, -1}));
  long long states = 0;

  // Handle starting cell (0, 0) separately.
  states++;
  if (!blocked[0][0]) {
    dp[0][0] = grid[0][0];
  }

  // Fill remaining cells row by row so above (i-1, j) and left (i, j-1) are
  // ready.
  for (int i = 0; i < rows; ++i) {
    for (int j = 0; j < cols; ++j) {
      if (i == 0 && j == 0)
        continue;
      states++;
      if (blocked[i][j])
        continue;

      double from_top = (i > 0) ? dp[i - 1][j] : UNREACHABLE;
      double from_left = (j > 0) ? dp[i][j - 1] : UNREACHABLE;
      if (from_top == UNREACHABLE && from_left == UNREACHABLE)
        continue;

      // Prefer from_top (>=) on ties so DP picks the same path as Right-first
      // DFS.
      if (from_top != UNREACHABLE &&
          (from_left == UNREACHABLE || from_top >= from_left)) {
        dp[i][j] = grid[i][j] + from_top;
        parent[i][j] = {i - 1, j};
      } else {
        dp[i][j] = grid[i][j] + from_left;
        parent[i][j] = {i, j - 1};
      }
    }
  }

  Result res = {false, UNREACHABLE, {}, dp, 0, states};
  if (dp[rows - 1][cols - 1] != UNREACHABLE) {
    res.reachable = true;
    res.max_reward = dp[rows - 1][cols - 1];
    res.path = reconstruct_path(parent, rows, cols);
  }
  return res;
}

// ----------------------------------------------------------------------------
// 4. Demonstration Cases
// ----------------------------------------------------------------------------

void run_demo_case(const std::string &title,
                   const std::vector<std::vector<double>> &grid,
                   const std::vector<Coord> &blocked_cells) {
  std::vector<std::vector<bool>> blocked =
      validate_and_build_obstacles(grid, blocked_cells);
  Result exh = solve_exhaustive(grid, blocked_cells);
  Result dp = solve_dp(grid, blocked_cells);

  std::cout << "============================================================\n";
  std::cout << "CASE: " << title << "\n";
  std::cout << "Grid (X = blocked):\n";
  print_table(grid, blocked, false);
  std::cout << "Blocked: ";
  print_path(blocked_cells);
  std::cout << "\n";

  std::cout << "Exhaustive -> Reachable: " << (exh.reachable ? "Yes" : "No")
            << " | Max: ";
  if (exh.reachable)
    std::cout << exh.max_reward;
  else
    std::cout << "Unreachable";
  std::cout << " | Calls: " << exh.operations << " | Paths: " << exh.valid_paths
            << "\n   Path: ";
  print_path(exh.path);
  std::cout << "\n";

  std::cout << "DP         -> Reachable: " << (dp.reachable ? "Yes" : "No")
            << " | Max: ";
  if (dp.reachable)
    std::cout << dp.max_reward;
  else
    std::cout << "Unreachable";
  std::cout << " | States: " << dp.operations << "\n   Path: ";
  print_path(dp.path);
  std::cout << "\n";
  std::cout << "DP Table (-- = unreachable):\n";
  print_table(dp.dp_table, blocked, true);

  if (dp.reachable) {
    std::string msg;
    verify_path(grid, dp.path, blocked_cells, msg);
    std::cout << "Verification: " << msg
              << " | Recomputed Sum = " << compute_path_reward(grid, dp.path)
              << "\n";
  }
  bool agree =
      (exh.reachable == dp.reachable) && same_path(exh.path, dp.path) &&
      (!dp.reachable || std::abs(exh.max_reward - dp.max_reward) < 1e-9);
  std::cout << "Both Agree: " << (agree ? "true" : "false") << "\n\n";
}

void run_all_demos() {
  std::cout << "\nDSA-II CASE STUDY 94: MAXIMUM SUM PATH WITH OBSTACLES\n\n";
  run_demo_case("3x3 Tie-Breaking Demo", {{5, 3, 2}, {1, -5, 4}, {2, 6, 8}},
                {{1, 1}});
  run_demo_case("3x3 All-Negative Grid",
                {{-3, -1, -4}, {-2, -9, -1}, {-5, -2, -1}}, {{1, 1}});
  run_demo_case("3x4 Mixed & Unreachable Cells",
                {{2, 4, -1, 3}, {1, 5, 2, -2}, {3, -4, 6, 5}},
                {{0, 2}, {1, 1}});
  run_demo_case("3x3 Unreachable Destination",
                {{4, 2, 1}, {3, 5, 7}, {6, 8, 9}}, {{1, 2}, {2, 1}});
}

// ----------------------------------------------------------------------------
// 5. Automated Self-Test Suite (15 Scenarios + 60 Random Cross-Checks)
// ----------------------------------------------------------------------------

void require(bool cond, const std::string &msg) {
  if (!cond)
    throw std::runtime_error("TEST FAILED: " + msg);
}

void check_case(const std::string &name,
                const std::vector<std::vector<double>> &grid,
                const std::vector<Coord> &blocked, bool exp_reach,
                double exp_sum) {
  Result exh = solve_exhaustive(grid, blocked);
  Result dp = solve_dp(grid, blocked);
  require(exh.reachable == exp_reach && dp.reachable == exp_reach,
          name + " reachability");
  require(same_path(exh.path, dp.path), name + " tie-break path");
  for (int i = 0; i < (int)blocked.size(); ++i) {
    require(dp.dp_table[blocked[i].row][blocked[i].col] == UNREACHABLE,
            name + " blocked cell");
  }
  if (exp_reach) {
    require(std::abs(exh.max_reward - exp_sum) < 1e-9, name + " exh reward");
    require(std::abs(dp.max_reward - exp_sum) < 1e-9, name + " dp reward");
    std::string msg;
    require(verify_path(grid, dp.path, blocked, msg),
            name + " path invalid: " + msg);
    require(std::abs(compute_path_reward(grid, dp.path) - dp.max_reward) < 1e-9,
            name + " recomputed");
  } else {
    require(exh.path.empty() && dp.path.empty(), name + " empty path");
  }
}

void check_invalid(const std::string &name,
                   const std::vector<std::vector<double>> &g,
                   const std::vector<Coord> &b) {
  bool threw = false;
  try {
    solve_dp(g, b);
  } catch (const std::invalid_argument &) {
    threw = true;
  }
  require(threw, name + " solve_dp did not reject invalid input");
  threw = false;
  try {
    solve_exhaustive(g, b);
  } catch (const std::invalid_argument &) {
    threw = true;
  }
  require(threw, name + " solve_exhaustive did not reject invalid input");
}

void run_unit_tests() {
  check_case("1_normal", {{1, 3, 1}, {1, 5, 1}, {4, 2, 1}}, {}, true, 12.0);
  check_case("2a_1x1_pos", {{42}}, {}, true, 42.0);
  check_case("2b_1x1_neg", {{-7}}, {}, true, -7.0);
  check_case("2c_1x1_blk", {{42}}, {{0, 0}}, false, UNREACHABLE);
  check_case("3a_1row_open", {{3, -1, 4, 2, 5}}, {}, true, 13.0);
  check_case("3b_1row_blk", {{3, -1, 4, 2, 5}}, {{0, 2}}, false, UNREACHABLE);
  check_case("4a_1col_open", {{2}, {5}, {-3}, {6}}, {}, true, 10.0);
  check_case("4b_1col_blk", {{2}, {5}, {-3}, {6}}, {{1, 0}}, false,
             UNREACHABLE);
  check_case("5_start_blk", {{10, 20}, {5, 6}}, {{0, 0}}, false, UNREACHABLE);
  check_case("6_end_blk", {{10, 20}, {5, 6}}, {{1, 1}}, false, UNREACHABLE);
  check_case("7a_isolated", {{4, 2, 1}, {3, 5, 7}, {6, 8, 9}}, {{1, 2}, {2, 1}},
             false, UNREACHABLE);
  check_case("7b_wall", {{1, 2, 3}, {4, 5, 6}, {7, 8, 9}},
             {{1, 0}, {1, 1}, {1, 2}}, false, UNREACHABLE);
  check_case("8_mixed_neg", {{5, -10, 4}, {2, 3, -1}, {-6, 4, 7}}, {{0, 2}},
             true, 21.0);
  check_case("9_zeros", {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}}, {{1, 1}}, true, 0.0);
  check_case("10a_all_neg", {{-3, -1, -4}, {-2, -9, -1}, {-5, -2, -1}},
             {{1, 1}}, true, -10.0);
  check_case("10b_huge_neg", {{-1e9, -1e9}, {-5e9, -1e9}}, {}, true, -3e9);
  check_case("11_boundary_obs", {{1, 100, 100}, {2, 5, 1}, {100, 3, 4}},
             {{0, 1}, {2, 0}}, true, 15.0);
  check_case("12_single_path", {{2, 9, 9}, {3, 9, 9}, {4, 5, 6}},
             {{0, 1}, {1, 1}, {1, 2}}, true, 20.0);
  check_case("13_tie", {{5, 3, 2}, {1, -5, 4}, {2, 6, 8}}, {{1, 1}}, true,
             22.0);
  check_case("14a_wide", {{2, 4, -1, 3, 1}, {1, 5, 2, -2, 6}}, {{0, 2}}, true,
             17.0);
  check_case("14b_tall_float",
             {{1.5, -0.5}, {2.0, 3.5}, {-1.0, 2.5}, {0.5, 1.0}}, {}, true,
             10.5);

  double nan_v = std::numeric_limits<double>::quiet_NaN();
  check_invalid("15a_empty", {}, {});
  check_invalid("15b_empty_row", {{}}, {});
  check_invalid("15c_ragged", {{1, 2}, {3}}, {});
  check_invalid("15d_nan", {{1, nan_v}, {3, 4}}, {});
  check_invalid("15e_oob", {{1, 2}, {3, 4}}, {{0, 2}});
  check_invalid("15f_neg_idx", {{1, 2}, {3, 4}}, {{-1, 0}});

  // 60 random cross-validation grids
  Coord dims[10] = {{1, 1}, {1, 4}, {4, 1}, {2, 3}, {3, 2},
                    {3, 3}, {4, 4}, {4, 5}, {5, 4}, {5, 5}};
  double probs[3] = {0.0, 0.2, 0.4};
  unsigned int seed = 1000;
  for (int d = 0; d < 10; ++d) {
    for (int p = 0; p < 3; ++p) {
      for (int open_end = 0; open_end < 2; ++open_end) {
        std::vector<std::vector<double>> rg;
        std::vector<Coord> rb;
        generate_random_grid(dims[d].row, dims[d].col, -10, 10, probs[p],
                             seed++, open_end == 1, rg, rb);
        Result exh = solve_exhaustive(rg, rb);
        Result dp = solve_dp(rg, rb);
        require(exh.reachable == dp.reachable && same_path(exh.path, dp.path),
                "random mismatch");
        if (dp.reachable) {
          require(std::abs(exh.max_reward - dp.max_reward) < 1e-9,
                  "random reward");
          std::string msg;
          require(verify_path(rg, dp.path, rb, msg), "random verify");
        }
      }
    }
  }
  std::cout << "All unit tests passed (27 deterministic + 60 random "
               "cross-validation grids)!\n\n";
}

// ----------------------------------------------------------------------------
// 6. Benchmark Suite & CSV Export
// ----------------------------------------------------------------------------

double measure_avg_ms(bool use_dp, const std::vector<std::vector<double>> &grid,
                      const std::vector<Coord> &blocked, int reps,
                      Result &out_res) {
  out_res = use_dp ? solve_dp(grid, blocked)
                   : solve_exhaustive(grid, blocked); // warm-up
  double total_ms = 0.0;
  for (int i = 0; i < reps; ++i) {
    auto t0 = std::chrono::steady_clock::now();
    Result r =
        use_dp ? solve_dp(grid, blocked) : solve_exhaustive(grid, blocked);
    auto t1 = std::chrono::steady_clock::now();
    volatile double sink =
        r.max_reward; // prevents -O2 from skipping loop iterations
    (void)sink;
    total_ms += std::chrono::duration<double, std::milli>(t1 - t0).count();
  }
  return total_ms / reps;
}

unsigned int make_reachable_grid(int rows, int cols, double prob,
                                 unsigned int base_seed,
                                 std::vector<std::vector<double>> &grid,
                                 std::vector<Coord> &blocked) {
  unsigned int seed = base_seed;
  while (true) {
    generate_random_grid(rows, cols, -20, 20, prob, seed, true, grid, blocked);
    if (solve_dp(grid, blocked).reachable)
      return seed;
    seed += 1000;
  }
}

void run_benchmarks() {
  mkdir("results", 0755);
  const int reps = 5;

  // Experiment 1: Small Grids (2x2 to 15x15)
  std::ofstream f1("results/small_grid_comparison.csv");
  require(f1.is_open(), "Could not open results/small_grid_comparison.csv "
                        "(ensure results/ exists).");
  f1 << "grid_size,rows,cols,total_cells,blocked_count,obstacle_prob,seed,"
        "repetitions,"
     << "max_reward,exhaustive_avg_ms,exhaustive_valid_paths,exhaustive_"
        "recursive_calls,"
     << "dp_avg_ms,dp_states_evaluated,dp_aux_kb,speedup_obstacles,"
     << "exhaustive_open_avg_ms,exhaustive_open_valid_paths,exhaustive_open_"
        "recursive_calls,"
     << "dp_open_avg_ms,speedup_open\n";

  std::cout << std::fixed;
  std::cout << "EXPERIMENT 1: SMALL GRIDS (2x2 to 15x15)\n";
  for (int n = 2; n <= 15; ++n) {
    std::vector<std::vector<double>> g_obs, g_open;
    std::vector<Coord> b_obs, no_b;
    unsigned int used_seed =
        make_reachable_grid(n, n, 0.15, 100U + n, g_obs, b_obs);
    generate_random_grid(n, n, -20, 20, 0.0, 100U + n, true, g_open, no_b);

    Result exh_o, dp_o, exh_open, dp_open;
    double ms_exh_o = measure_avg_ms(false, g_obs, b_obs, reps, exh_o);
    double ms_dp_o = measure_avg_ms(true, g_obs, b_obs, reps, dp_o);
    double ms_exh_open = measure_avg_ms(false, g_open, no_b, reps, exh_open);
    double ms_dp_open = measure_avg_ms(true, g_open, no_b, reps, dp_open);

    double aux_kb = (double)(n * n * (sizeof(double) + sizeof(Coord))) / 1024.0;
    double sp_o = ms_exh_o / ms_dp_o, sp_open = ms_exh_open / ms_dp_open;

    f1 << n << "x" << n << "," << n << "," << n << "," << n * n << ","
       << b_obs.size() << ",0.15," << used_seed << "," << reps << ","
       << dp_o.max_reward << "," << std::fixed << std::setprecision(6)
       << ms_exh_o << "," << exh_o.valid_paths << "," << exh_o.operations << ","
       << ms_dp_o << "," << dp_o.operations << "," << std::setprecision(3)
       << aux_kb << "," << std::setprecision(2) << sp_o << ","
       << std::setprecision(6) << ms_exh_open << "," << exh_open.valid_paths
       << "," << exh_open.operations << "," << ms_dp_open << ","
       << std::setprecision(2) << sp_open << "\n";

    std::cout << "  " << std::setw(2) << n << "x" << n
              << " | 15% obs: Exh=" << std::setw(8) << std::setprecision(4)
              << ms_exh_o << " ms, DP=" << ms_dp_o
              << " ms | 0% obs: Exh=" << std::setw(8) << ms_exh_open
              << " ms, DP=" << ms_dp_open << " ms (" << std::setprecision(1)
              << sp_open << "x)\n";
  }

  // Experiment 2: Large-Grid DP Scalability (10x10 to 1000x1000)
  int large_sizes[9] = {10, 50, 100, 200, 300, 400, 500, 750, 1000};
  std::ofstream f2("results/dp_scalability.csv");
  f2 << "grid_size,rows,cols,total_cells,blocked_count,obstacle_prob,seed,"
        "repetitions,"
     << "reachable,max_reward,dp_avg_ms,dp_states_evaluated,dp_aux_kb,ns_per_"
        "cell\n";

  std::cout << "\nEXPERIMENT 2: DP SCALABILITY (10x10 to 1000x1000)\n";
  for (int i = 0; i < 9; ++i) {
    int n = large_sizes[i];
    std::vector<std::vector<double>> g;
    std::vector<Coord> b;
    unsigned int used_seed = make_reachable_grid(n, n, 0.15, 2000U + n, g, b);
    Result dp;
    double ms = measure_avg_ms(true, g, b, reps, dp);
    long long cells = (long long)n * n;
    double aux_kb = (double)(cells * (sizeof(double) + sizeof(Coord))) / 1024.0;
    double ns_cell = (ms * 1e6) / (double)cells;

    f2 << n << "x" << n << "," << n << "," << n << "," << cells << ","
       << b.size() << ",0.15," << used_seed << "," << reps << ",True,"
       << dp.max_reward << "," << std::fixed << std::setprecision(4) << ms
       << "," << dp.operations << "," << std::setprecision(2) << aux_kb << ","
       << ns_cell << "\n";

    std::cout << "  " << std::setw(4) << n << "x" << std::left << std::setw(4)
              << n << std::right << " | DP Avg: " << std::setw(7)
              << std::setprecision(4) << ms << " ms | Mem: " << std::setw(8)
              << std::setprecision(1) << aux_kb
              << " KB | Time/Cell: " << std::setprecision(2) << ns_cell
              << " ns\n";
  }

  // Experiment 3: Obstacle Density Impact on 12x12 Grids
  double probs[6] = {0.0, 0.1, 0.2, 0.3, 0.4, 0.5};
  std::ofstream f3("results/obstacle_density_study.csv");
  f3 << "grid_size,obstacle_prob,blocked_count,seed,repetitions,max_reward,"
     << "exhaustive_avg_ms,exhaustive_valid_paths,exhaustive_recursive_calls,"
     << "dp_avg_ms,dp_states_evaluated\n";

  std::cout << "\nEXPERIMENT 3: OBSTACLE DENSITY ON 12x12\n";
  for (int i = 0; i < 6; ++i) {
    std::vector<std::vector<double>> g;
    std::vector<Coord> b;
    unsigned int used_seed =
        make_reachable_grid(12, 12, probs[i], 5000U + i, g, b);
    Result exh, dp;
    double ms_exh = measure_avg_ms(false, g, b, reps, exh);
    double ms_dp = measure_avg_ms(true, g, b, reps, dp);

    f3 << "12x12," << std::fixed << std::setprecision(1) << probs[i] << ","
       << b.size() << "," << used_seed << "," << reps << "," << dp.max_reward
       << "," << std::setprecision(6) << ms_exh << "," << exh.valid_paths << ","
       << exh.operations << "," << ms_dp << "," << dp.operations << "\n";

    std::cout << "  Density " << std::setw(2) << (int)(probs[i] * 100)
              << "% (blk=" << std::setw(2) << b.size()
              << ") | Paths: " << std::setw(7) << exh.valid_paths
              << " | Exh: " << std::setw(8) << std::setprecision(4) << ms_exh
              << " ms | DP: " << ms_dp << " ms\n";
  }
  std::cout << "\nSaved benchmark CSVs to results/\n";
}

int main(int argc, char *argv[]) {
  std::string mode = (argc > 1) ? argv[1] : "";
  if (mode == "--demo") {
    run_all_demos();
  } else if (mode == "--test") {
    run_unit_tests();
  } else if (mode == "--benchmark") {
    run_benchmarks();
  } else if (mode == "--all") {
    run_all_demos();
    run_unit_tests();
    run_benchmarks();
  } else if (mode.empty()) {
    run_all_demos();
    run_unit_tests();
  } else {
    std::cerr << "Usage: " << argv[0]
              << " [--demo | --test | --benchmark | --all]\n";
    return 1;
  }
  return 0;
}