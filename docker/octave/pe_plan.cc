// C++ version of RRTStarClass.do_plan (perception-and-energy-aware RRT*), for
// GNU Octave. The random samples and the model tables come from Octave, so the
// result can be compared node by node with the authors' do_plan
// (check_equivalence.m does this).
//
// [tree, goal_id] = pe_plan (tree, u, fp, p, T_E, T_d, T_t, T_pv, T_fim)
//   tree   1 x 8 initial tree of initRRT
//   u      2 x iterations uniform samples in [0, 1)
//   fp     points x 2 feature points
//   p      parameter struct made by RRTStarOct.m
#include <octave/oct.h>
#include <octave/ov-struct.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <vector>

namespace
{
const double kNaN = std::numeric_limits<double>::quiet_NaN ();
const double kInf = std::numeric_limits<double>::infinity ();

struct Node
{
  double x, y, v, cost;
  int parent;            // -1 for the root, otherwise 0-based
  double E, PQ, t;
};

struct Curve
{
  int n = 0;
  double x[3], y[3];
};

struct Cost
{
  double cost = 0, E = 0, PQ = 0, t = 0;
  bool bad = false;
};

int sgn (double a) { return (a > 0) - (a < 0); }

// Smallest absolute eigenvalue of a symmetric 3 x 3 matrix (Jacobi rotations).
double min_abs_eig (const double *m)
{
  double a[3][3] = {{m[0], m[1], m[2]}, {m[1], m[3], m[4]}, {m[2], m[4], m[5]}};
  for (int sweep = 0; sweep < 30; sweep++)
    {
      bool done = true;
      for (int p = 0; p < 2; p++)
        for (int q = p + 1; q < 3; q++)
          {
            if (std::fabs (a[p][q]) <= 1e-17 * std::sqrt (std::fabs (a[p][p] * a[q][q])))
              continue;
            done = false;
            const double th = (a[q][q] - a[p][p]) / (2 * a[p][q]);
            const double t = (th >= 0 ? 1.0 : -1.0) / (std::fabs (th) + std::sqrt (th * th + 1));
            const double c = 1 / std::sqrt (t * t + 1);
            const double s = t * c;
            const int r = 3 - p - q;
            const double apq = a[p][q];
            a[p][p] -= t * apq;
            a[q][q] += t * apq;
            a[p][q] = a[q][p] = 0;
            const double arp = a[r][p];
            const double arq = a[r][q];
            a[r][p] = a[p][r] = c * arp - s * arq;
            a[r][q] = a[q][r] = s * arp + c * arq;
          }
      if (done)
        break;
    }
  return std::min ({std::fabs (a[0][0]), std::fabs (a[1][1]), std::fabs (a[2][2])});
}

class Planner
{
public:
  std::vector<Node> tree;
  Matrix fp, T_E, T_d, T_t;
  RowVector T_pv;
  NDArray T_fim;
  double map_x, map_y, xg, yg, mid_x, mid_y, dist_2g, edge, goal_diff, near_bias;
  double a_E, a_P, P_max, v_step, r_lo, r_hi, rad_min, d_theta, d_rad;
  int goal_bias, theta_num, step_num, k_min;

  int plan (const Matrix& u)
  {
    int goal_id = -1;
    double cost_opt = kInf;
    for (octave_idx_type i = 0; i < u.columns (); i++)
      {
        double xs = mid_x - dist_2g + 2 * dist_2g * u(0,i);
        double ys = mid_y - dist_2g + 2 * dist_2g * u(1,i);
        if ((i + 1) % goal_bias == 0)
          {
            xs = xg;
            ys = yg;
          }
        double xn, yn;
        if (! steer (xs, ys, xn, yn))
          continue;
        const std::vector<int> nears = near_nodes (xn, yn);
        Node best {};
        best.cost = kInf;
        for (int id : nears)
          {
            const Node s = opt_vel (smooth (id, xn, yn), tree[id], id);
            if (s.cost < best.cost)
              best = s;
          }
        if (! (best.cost < cost_opt))
          continue;
        tree.push_back (best);
        const int id_new = static_cast<int> (tree.size ()) - 1;
        if (in_goal (best.x, best.y))
          {
            goal_id = id_new;
            cost_opt = best.cost;
          }
        for (int id : nears)
          rewire (id_new, id);
        for (std::size_t j = 0; j < tree.size (); j++)
          if (tree[j].cost < cost_opt && in_goal (tree[j].x, tree[j].y))
            {
              goal_id = static_cast<int> (j);
              cost_opt = tree[j].cost;
            }
      }
    return goal_id;
  }

private:
  bool in_goal (double x, double y) const
  {
    return std::sqrt ((x - xg) * (x - xg) + (y - yg) * (y - yg)) < goal_diff;
  }

  bool steer (double xs, double ys, double& xn, double& yn) const
  {
    double best = 1234567;
    std::size_t k = 0;
    for (std::size_t j = 0; j < tree.size (); j++)
      {
        const double d = std::hypot (tree[j].x - xs, tree[j].y - ys);
        if (best > d)
          {
            best = d;
            k = j;
          }
      }
    xn = tree[k].x + edge * (xs - tree[k].x) / best;
    yn = tree[k].y + edge * (ys - tree[k].y) / best;
    if (xn < 0 || xn > map_x || yn < 0 || yn > map_y)
      return false;
    const bool same_x = std::any_of (tree.begin (), tree.end (), [&] (const Node& n) { return n.x == xn; });
    const bool same_y = std::any_of (tree.begin (), tree.end (), [&] (const Node& n) { return n.y == yn; });
    return ! (same_x && same_y);
  }

  std::vector<int> near_nodes (double x, double y) const
  {
    // length () of the n x 8 tree matrix is max (n, 8) in the original
    const double n = std::max<double> (tree.size (), 8);
    const double th = near_bias * std::sqrt (std::log (n) / n);
    std::vector<int> ids;
    for (std::size_t j = 0; j < tree.size (); j++)
      if (th > std::sqrt ((tree[j].x - x) * (tree[j].x - x) + (tree[j].y - y) * (tree[j].y - y)))
        ids.push_back (static_cast<int> (j));
    return ids;
  }

  // Value of the last piece of pchip (t, z) at local coordinate s; n = 2 or 3.
  static double pchip_last (int n, const double *t, const double *z, double s)
  {
    if (n == 2)
      return z[0] + s * (z[1] - z[0]) / (t[1] - t[0]);
    const double h1 = t[1] - t[0], h2 = t[2] - t[1];
    const double d1 = (z[1] - z[0]) / h1, d2 = (z[2] - z[1]) / h2;
    double m1 = 0;
    if (sgn (d1) * sgn (d2) > 0)
      {
        const double hs = h1 + h2;
        const double w1 = (h1 + hs) / (3 * hs), w2 = (h2 + hs) / (3 * hs);
        const double dmax = std::max (std::fabs (d1), std::fabs (d2));
        const double dmin = std::min (std::fabs (d1), std::fabs (d2));
        m1 = dmin / (w1 * (d1 / dmax) + w2 * (d2 / dmax));
      }
    double m2 = ((2 * h2 + h1) * d2 - h2 * d1) / (h1 + h2);
    if (sgn (m2) != sgn (d2))
      m2 = 0;
    else if (sgn (d1) != sgn (d2) && std::fabs (m2) > std::fabs (3 * d2))
      m2 = 3 * d2;
    const double c = (3 * d2 - 2 * m1 - m2) / h2;
    const double g = (m1 + m2 - 2 * d2) / (h2 * h2);
    return z[1] + s * (m1 + s * (c + s * g));
  }

  Curve smooth (int id, double xn, double yn) const
  {
    double x[3], y[3], t[3];
    int n = 0;
    const int par = tree[id].parent;
    if (par != -1)
      {
        x[n] = tree[par].x;
        y[n++] = tree[par].y;
      }
    x[n] = tree[id].x;
    y[n++] = tree[id].y;
    x[n] = xn;
    y[n++] = yn;
    t[0] = 0;
    for (int i = 1; i < n; i++)
      t[i] = t[i-1] + std::sqrt ((x[i] - x[i-1]) * (x[i] - x[i-1]) + (y[i] - y[i-1]) * (y[i] - y[i-1]));
    Curve c;
    for (int i = 1; i < step_num; i++)
      {
        const double s = i * (t[n-1] - t[n-2]) / (step_num - 1);
        c.x[c.n] = pchip_last (n, t, x, s);
        c.y[c.n] = pchip_last (n, t, y, s);
        c.n++;
        if (in_goal (c.x[c.n-1], c.y[c.n-1]))
          break;
      }
    return c;
  }

  static double length (const Curve& c, double x, double y)
  {
    double d = 0;
    for (int i = 0; i < c.n; i++)
      {
        d += std::sqrt ((c.x[i] - x) * (c.x[i] - x) + (c.y[i] - y) * (c.y[i] - y));
        x = c.x[i];
        y = c.y[i];
      }
    return d;
  }

  // Ids of the CGG grids that contain a feature point, seen from (x, y).
  std::vector<int> grids (double x, double y) const
  {
    std::vector<char> on (T_fim.dim3 (), 0);
    for (octave_idx_type i = 0; i < fp.rows (); i++)
      {
        const double px = fp(i,0) - x, py = fp(i,1) - y;
        const double r = std::sqrt (px * px + py * py);
        if (r > r_hi || r < r_lo)
          continue;
        double ang = std::atan2 (py, px);
        if (ang < 0)
          ang += 2.0 * M_PI;
        int th = static_cast<int> (std::round (ang / d_theta));
        if (th >= theta_num)
          th -= theta_num;
        on[static_cast<int> (std::round ((r - rad_min) / d_rad)) * theta_num + th] = 1;
      }
    std::vector<int> ids;
    for (std::size_t k = 0; k < on.size (); k++)
      if (on[k])
        ids.push_back (static_cast<int> (k));
    return ids;
  }

  double fim (const std::vector<int>& ids, int kv) const
  {
    double m[6] = {0, 0, 0, 0, 0, 0};
    for (int g : ids)
      for (int e = 0; e < 6; e++)
        m[e] += T_fim(e,kv,g);
    return ids.empty () ? 0.0 : min_abs_eig (m);
  }

  int vel_id (double v) const { return static_cast<int> (std::round (v / v_step)); }

  Cost cost_of (const std::vector<std::vector<int>>& ids, int kc, int k, double dist, bool goal) const
  {
    Cost c;
    c.E = T_E(kc,k);
    c.t = T_t(kc,k);
    if (! goal)
      {
        const double rest = dist - T_d(kc,k);
        if (rest < 0)
          {
            c.bad = true;
            return c;
          }
        c.E += rest * T_pv(k);
        c.t += rest / (k * v_step);
      }
    c.E /= 1000.0;
    double C_E = c.E / c.t / P_max;
    if (C_E > 1)
      C_E = 1;
    C_E *= c.t;                       // stays NaN for t = 0, as in the original
    for (const auto& g : ids)
      c.PQ += fim (g, k);
    c.PQ /= static_cast<double> (ids.size ());
    c.cost = a_E * C_E + a_P * (c.t * (c.PQ < 1 ? 1.0 : 1.0 / c.PQ));
    return c;
  }

  std::vector<std::vector<int>> curve_grids (const Curve& s) const
  {
    std::vector<std::vector<int>> ids;
    for (int i = 0; i < s.n; i++)
      ids.push_back (grids (s.x[i], s.y[i]));
    return ids;
  }

  Node opt_vel (const Curve& s, const Node& from, int id) const
  {
    const double dist = length (s, from.x, from.y);
    const bool goal = in_goal (s.x[s.n-1], s.y[s.n-1]);
    const int kc = vel_id (from.v);
    const auto ids = curve_grids (s);
    Node out {s.x[s.n-1], s.y[s.n-1], goal ? 0.0 : k_min * v_step, kInf, id, 0, 0, 0};
    if (goal)
      {
        const Cost c = cost_of (ids, kc, 0, dist, true);
        out.cost = c.cost + from.cost;
        out.E = c.E;
        out.PQ = c.PQ;
        out.t = c.t;
        return out;
      }
    for (int k = k_min; k < T_pv.numel (); k++)
      {
        const Cost c = cost_of (ids, kc, k, dist, false);
        if (! c.bad && c.cost + from.cost <= out.cost)
          {
            out.cost = c.cost + from.cost;
            out.v = k * v_step;
            out.E = c.E;
            out.PQ = c.PQ;
            out.t = c.t;
          }
      }
    return out;
  }

  void rewire (int id_new, int id)
  {
    const Curve s = smooth (id_new, tree[id].x, tree[id].y);
    const double dist = length (s, tree[id_new].x, tree[id_new].y);
    const bool goal = in_goal (s.x[s.n-1], s.y[s.n-1]);
    const Cost c = cost_of (curve_grids (s), vel_id (tree[id_new].v), vel_id (tree[id].v), dist, goal);
    const double cost = c.cost + tree[id_new].cost;
    if (c.bad || ! (cost < tree[id].cost))
      return;
    const double prev = tree[id].cost;
    tree[id].cost = cost;
    tree[id].parent = id_new;
    tree[id].E = c.E;
    tree[id].PQ = c.PQ;
    tree[id].t = c.t;
    update_children (id, prev);
  }

  void update_children (int id, double prev)
  {
    for (std::size_t j = 0; j < tree.size (); j++)
      if (tree[j].parent == id)
        {
          const double old = tree[j].cost;
          tree[j].cost = tree[id].cost + (old - prev);
          update_children (static_cast<int> (j), old);
        }
  }
};
}

DEFUN_DLD (pe_plan, args, , "[tree, goal_id] = pe_plan (tree, u, fp, p, T_E, T_d, T_t, T_pv, T_fim)")
{
  if (args.length () != 9)
    print_usage ();
  const Matrix t0 = args(0).matrix_value ();
  const octave_scalar_map p = args(3).scalar_map_value ();
  auto num = [&p] (const char *name) { return p.getfield (name).double_value (); };
  Planner pl;
  pl.fp = args(2).matrix_value ();
  pl.T_E = args(4).matrix_value ();
  pl.T_d = args(5).matrix_value ();
  pl.T_t = args(6).matrix_value ();
  pl.T_pv = args(7).row_vector_value ();
  pl.T_fim = args(8).array_value ();
  pl.map_x = num ("map_x");
  pl.map_y = num ("map_y");
  pl.xg = num ("xg");
  pl.yg = num ("yg");
  pl.mid_x = num ("mid_x");
  pl.mid_y = num ("mid_y");
  pl.dist_2g = num ("dist_2g");
  pl.edge = num ("edge");
  pl.goal_diff = num ("goal_diff");
  pl.near_bias = num ("near_bias");
  pl.a_E = num ("a_E");
  pl.a_P = num ("a_P");
  pl.P_max = num ("P_max");
  pl.v_step = num ("v_step");
  pl.r_lo = num ("r_lo");
  pl.r_hi = num ("r_hi");
  pl.rad_min = num ("rad_min");
  pl.d_theta = num ("d_theta");
  pl.d_rad = num ("d_rad");
  pl.goal_bias = static_cast<int> (num ("goal_bias"));
  pl.theta_num = static_cast<int> (num ("theta_num"));
  pl.step_num = static_cast<int> (num ("step_num"));
  pl.k_min = static_cast<int> (num ("k_min"));
  if (pl.step_num != 4)
    error ("pe_plan: step_num must be 4");
  pl.tree.push_back ({t0(0,0), t0(0,1), t0(0,2), t0(0,3), -1, t0(0,5), t0(0,6), t0(0,7)});
  const int goal = pl.plan (args(1).matrix_value ());
  Matrix out (pl.tree.size (), 8);
  for (std::size_t j = 0; j < pl.tree.size (); j++)
    {
      const Node& n = pl.tree[j];
      const std::array<double, 8> row {n.x, n.y, n.v, n.cost, n.parent < 0 ? -1.0 : n.parent + 1.0, n.E, n.PQ, n.t};
      for (int k = 0; k < 8; k++)
        out(j,k) = row[k];
    }
  return ovl (out, goal < 0 ? -1.0 : goal + 1.0);
}
