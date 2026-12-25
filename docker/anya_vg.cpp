// anya_vg: exact any-angle (Anya-equivalent) Euclidean shortest-path distances
// on a 2D grid, used as an independent ground truth for the VBM replication.
//
// Model (same as Anya): blocked cells are closed unit squares, the agent is a
// point (zero radius), it may touch/slide along obstacle boundaries but may not
// enter a blocked cell's interior nor squeeze between two blocked cells that
// only share a corner (the same rule as upstream a0ac857: touching a single
// obstacle corner is allowed, passing a grid vertex whose two side cells are
// blocked is not). Shortest paths in this model bend only at convex obstacle
// corners (grid vertices with exactly one blocked cell around them), so
// Dijkstra on the visibility graph {start, goals, convex corners} is exact.
//
// No squeezing is enforced in two places:
//  - a vertex where two blocked cells touch diagonally is never a graph
//    vertex: from either free side it only offers a 90 degree opening, so a
//    path could bend there only to pass to the other free side;
//  - lineOfSight() rejects any segment that passes through such a vertex,
//    whether it crosses it at an angle or slides along a grid line.
//
// Input (stdin):  W H
//                 H lines of W chars, '1' free, '0' blocked (row 0 first)
//                 N
//                 sx sy            (start cell: column, row; path starts at the cell centre)
//                 N lines gx gy    (goal cells)
// Output: one line per goal: "gx gy distance" (distance between cell centres,
//         in cell units, -1 if unreachable), then "PATH k x0 y0 x1 y1 ..." with
//         the vertices of the optimal path in cell units (corners are integers).
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <iostream>
#include <limits>
#include <queue>
#include <string>
#include <vector>

static int W, H;
static std::vector<uint8_t> freeCell;  // 1 = free

static inline bool blocked(long cx, long cy) {
  if (cx < 0 || cy < 0 || cx >= W || cy >= H) return true;
  return !freeCell[cy * W + cx];
}

// Coordinates are doubled so that corners are even and cell centres odd.
// Cell (cx,cy) occupies [2cx, 2cx+2] x [2cy, 2cy+2].
static inline long startCell(long p, int s) {
  if (p % 2 != 0) return (p - 1) / 2;    // odd -> inside cell
  return s > 0 ? p / 2 : p / 2 - 1;      // on a grid line -> cell in direction
}

static bool lineOfSight(long px, long py, long qx, long qy) {
  long dx = qx - px, dy = qy - py;
  if (dx == 0 && dy == 0) return true;
  if (dy == 0 || dx == 0) {
    // axis-aligned; swap roles so that we walk along x
    bool alongX = (dy == 0);
    long a0 = alongX ? px : py, a1 = alongX ? qx : qy, b = alongX ? py : px;
    int s = a1 > a0 ? 1 : -1;
    long c = startCell(a0, s);
    long A = s > 0 ? 2 * (c + 1) : 2 * c;  // next line crossed
    while (true) {
      bool blk;
      if (b % 2 != 0) {
        long r = (b - 1) / 2;
        blk = alongX ? blocked(c, r) : blocked(r, c);
      } else {  // sliding on a grid line: blocked only if both sides blocked
        long r1 = b / 2, r0 = b / 2 - 1;
        blk = alongX ? (blocked(c, r0) && blocked(c, r1))
                     : (blocked(r0, c) && blocked(r1, c));
      }
      if (blk) return false;
      if (std::labs(A - a0) >= std::labs(a1 - a0)) return true;
      if (b % 2 == 0) {
        // Sliding along a grid line through the vertex between cells c and
        // c+s: the free side may not switch, i.e. the two cells touching
        // only at that vertex may not both be blocked (no squeezing).
        long r1 = b / 2, r0 = b / 2 - 1;
        bool squeeze =
            alongX ? (blocked(c, r0) && blocked(c + s, r1)) || (blocked(c, r1) && blocked(c + s, r0))
                   : (blocked(r0, c) && blocked(r1, c + s)) || (blocked(r1, c) && blocked(r0, c + s));
        if (squeeze) return false;
      }
      c += s;
      A += 2 * s;
    }
  }
  int sx = dx > 0 ? 1 : -1, sy = dy > 0 ? 1 : -1;
  long cx = startCell(px, sx), cy = startCell(py, sy);
  long X = sx > 0 ? 2 * (cx + 1) : 2 * cx;
  long Y = sy > 0 ? 2 * (cy + 1) : 2 * cy;
  long adx = std::labs(dx), ady = std::labs(dy);
  while (true) {
    if (blocked(cx, cy)) return false;
    long nx = std::labs(X - px), ny = std::labs(Y - py);
    // parameter tX = nx/adx, tY = ny/ady
    bool xEnd = nx >= adx, yEnd = ny >= ady;
    if (xEnd && yEnd) return true;  // no further line crossing before Q
    __int128 lx = (__int128)nx * ady, ly = (__int128)ny * adx;
    if (lx < ly) {
      cx += sx; X += 2 * sx;
    } else if (ly < lx) {
      cy += sy; Y += 2 * sy;
    } else {  // passes exactly through a lattice point
      // Single-corner contact is allowed; two blocked side cells close the
      // passage (cells (cx,cy) and (cx+sx,cy+sy) are checked as entered).
      if (blocked(cx + sx, cy) && blocked(cx, cy + sy)) return false;
      cx += sx; cy += sy; X += 2 * sx; Y += 2 * sy;
    }
  }
}

int main() {
  std::ios::sync_with_stdio(false);
  std::cin >> W >> H;
  freeCell.assign((size_t)W * H, 0);
  for (int y = 0; y < H; ++y) {
    std::string row;
    std::cin >> row;
    for (int x = 0; x < W; ++x) freeCell[y * W + x] = row[x] == '1';
  }
  int n, sx, sy;
  std::cin >> n >> sx >> sy;
  std::vector<std::pair<int, int>> goals(n);
  for (auto &g : goals) std::cin >> g.first >> g.second;

  std::vector<long> vx, vy;  // doubled coordinates
  vx.push_back(2 * sx + 1); vy.push_back(2 * sy + 1);
  for (auto &g : goals) { vx.push_back(2 * g.first + 1); vy.push_back(2 * g.second + 1); }
  const size_t nTerm = vx.size();
  for (int y = 0; y <= H; ++y)
    for (int x = 0; x <= W; ++x) {
      int s = blocked(x - 1, y - 1) + blocked(x, y - 1) + blocked(x - 1, y) + blocked(x, y);
      // Convex corners only. Diagonally touching pairs (s == 2) are not
      // vertices: bending there would squeeze between the two blocked cells.
      if (s == 1) { vx.push_back(2 * x); vy.push_back(2 * y); }
    }
  const size_t V = vx.size();
  std::fprintf(stderr, "anya_vg: %dx%d grid, %zu vertices (%zu convex corners)\n", W, H, V, V - nTerm);

  std::vector<double> dist(V, std::numeric_limits<double>::infinity());
  std::vector<int> parent(V, -1);
  std::vector<uint8_t> done(V, 0);
  using QE = std::pair<double, int>;
  std::priority_queue<QE, std::vector<QE>, std::greater<QE>> pq;
  dist[0] = 0; pq.push({0, 0});
  size_t goalsLeft = n, losChecks = 0;
  while (!pq.empty() && goalsLeft) {
    auto [d, u] = pq.top(); pq.pop();
    if (done[u]) continue;
    done[u] = 1;
    if (u >= 1 && (size_t)u < nTerm) --goalsLeft;
    for (size_t v = 1; v < V; ++v) {
      if (done[v]) continue;
      double w = 0.5 * std::hypot((double)(vx[v] - vx[u]), (double)(vy[v] - vy[u]));
      if (d + w >= dist[v]) continue;
      ++losChecks;
      if (!lineOfSight(vx[u], vy[u], vx[v], vy[v])) continue;
      dist[v] = d + w; parent[v] = u;
      pq.push({dist[v], (int)v});
    }
  }
  std::fprintf(stderr, "anya_vg: %zu line-of-sight checks\n", losChecks);
  for (int i = 0; i < n; ++i) {
    int v = i + 1;
    double d = std::isinf(dist[v]) ? -1.0 : dist[v];
    std::printf("%d %d %.6f\n", goals[i].first, goals[i].second, d);
    std::vector<int> chain;
    for (int u = v; u != -1 && d >= 0; u = parent[u]) chain.push_back(u);
    std::printf("PATH %zu", chain.size());
    for (auto it = chain.rbegin(); it != chain.rend(); ++it)
      std::printf(" %.1f %.1f", vx[*it] / 2.0, vy[*it] / 2.0);
    std::printf("\n");
  }
  return 0;
}
