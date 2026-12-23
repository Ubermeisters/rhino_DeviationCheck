using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Threading;
using System.Threading.Tasks;

namespace DeviationCheck
{
  /// <summary>Plain triangle arrays. Every array is owned by this object; no Rhino types.</summary>
  public sealed class TriSoup
  {
    public float[] V;      // xyz per vertex
    public float[] N;      // unit normal per vertex, same length as V
    public int[] T;        // three vertex indices per triangle
    public int[] Part;     // source object index per triangle
    public int PartCount;
    /// <summary>Per part: +1 normals known to face outward, -1 known to face inward, 0 unknown (open).</summary>
    public int[] Facing;
    public int VertexCount => V.Length / 3;
    public int TriCount => T.Length / 3;

    /// <summary>Split long edges so that vertex colours and vertex statistics describe large flat triangles too.</summary>
    public TriSoup Refine(double maxEdge, int maxTris, CancellationToken ct)
    {
      double m2 = maxEdge * maxEdge; bool longEdge = false;
      Parallel.For(0, T.Length, (h, state) =>
      {
        int a = 3 * T[h], b = 3 * T[h % 3 == 2 ? h - 2 : h + 1]; double dx = V[a] - V[b], dy = V[a + 1] - V[b + 1], dz = V[a + 2] - V[b + 2];
        if (dx * dx + dy * dy + dz * dz > m2) { longEdge = true; state.Stop(); }
      });
      if (!longEdge) return this;
      var v = new List<float>(V); var n = new List<float>(N); var t = T; var part = Part;
      for (int round = 0; round < 14; round++)
      {
        ct.ThrowIfCancellationRequested();
        int tc = t.Length / 3; if (tc >= maxTris) break;
        var mid = new Dictionary<long, int>();
        int Mid(int a, int b)
        {
          double dx = v[3 * a] - v[3 * b], dy = v[3 * a + 1] - v[3 * b + 1], dz = v[3 * a + 2] - v[3 * b + 2];
          if (dx * dx + dy * dy + dz * dz <= m2) return -1;
          long key = a < b ? ((long)a << 32) | (uint)b : ((long)b << 32) | (uint)a;
          if (mid.TryGetValue(key, out int id)) return id;
          id = v.Count / 3;
          for (int k = 0; k < 3; k++) v.Add((v[3 * a + k] + v[3 * b + k]) * 0.5f);
          double x = n[3 * a] + n[3 * b], y = n[3 * a + 1] + n[3 * b + 1], z = n[3 * a + 2] + n[3 * b + 2];
          double l = Math.Sqrt(x * x + y * y + z * z); if (l < 1e-12) l = 1;
          n.Add((float)(x / l)); n.Add((float)(y / l)); n.Add((float)(z / l));
          mid[key] = id; return id;
        }
        var nt = new List<int>(t.Length + 1024); var np = new List<int>(tc + 256);
        void Add(int a, int b, int c, int p) { nt.Add(a); nt.Add(b); nt.Add(c); np.Add(p); }
        for (int i = 0; i < tc; i++)
        {
          int a = t[3 * i], b = t[3 * i + 1], c = t[3 * i + 2], p = part[i];
          int ab = Mid(a, b), bc = Mid(b, c), ca = Mid(c, a);
          int k = (ab >= 0 ? 1 : 0) + (bc >= 0 ? 1 : 0) + (ca >= 0 ? 1 : 0);
          if (k == 0) { Add(a, b, c, p); continue; }
          if (k == 3) { Add(a, ab, ca, p); Add(ab, b, bc, p); Add(ca, bc, c, p); Add(ab, bc, ca, p); continue; }
          // rotate so the cases read the same way
          if (k == 1)
          {
            if (bc >= 0) { (a, b, c, ab) = (b, c, a, bc); } else if (ca >= 0) { (a, b, c, ab) = (c, a, b, ca); }
            Add(a, ab, c, p); Add(ab, b, c, p); continue;
          }
          // two long edges: rotate so that ca is the short one
          if (ab < 0) { (a, b, c, ab, bc) = (b, c, a, bc, ca); } else if (bc < 0) { (a, b, c, ab, bc) = (c, a, b, ca, ab); }
          Add(ab, b, bc, p); Add(a, ab, bc, p); Add(a, bc, c, p);
        }
        bool changed = mid.Count > 0;
        t = nt.ToArray(); part = np.ToArray();
        if (!changed) break;
      }
      return new TriSoup { V = v.ToArray(), N = n.ToArray(), T = t, Part = part, PartCount = PartCount, Facing = Facing };
    }

    /// <summary>One third of the area of the surrounding triangles, per vertex.</summary>
    public double[] VertexAreas()
    {
      var a = new double[VertexCount];
      for (int i = 0; i < T.Length; i += 3)
      {
        int p = 3 * T[i], q = 3 * T[i + 1], r = 3 * T[i + 2];
        double ux = V[q] - V[p], uy = V[q + 1] - V[p + 1], uz = V[q + 2] - V[p + 2], vx = V[r] - V[p], vy = V[r + 1] - V[p + 1], vz = V[r + 2] - V[p + 2];
        double x = uy * vz - uz * vy, y = uz * vx - ux * vz, z = ux * vy - uy * vx, s = Math.Sqrt(x * x + y * y + z * z) / 6;
        a[T[i]] += s; a[T[i + 1]] += s; a[T[i + 2]] += s;
      }
      return a;
    }
  }

  public struct Hit
  {
    public double Dist2, X, Y, Z;
    public int Tri;
    public int Feature;   // 0 face, 1..3 edge starting at corner 0..2, 4..6 corner 0..2
  }

  /// <summary>Welded triangle mesh with a bounding-volume tree. Read-only once built, so queries are safe in parallel.</summary>
  public sealed class Target
  {
    readonly float[] P; readonly int[] T; readonly int[] _part;
    readonly int[] _twin;        // per half-edge: triangle on the other side, or -1
    readonly bool[] _openEdge;   // per half-edge: on a real border of the mesh (tiny cracks ignored)
    readonly bool[] _openVert;
    readonly float[] _vn;        // angle-weighted vertex normals
    readonly double _weld;
    // tree
    struct Node { public float x0, y0, z0, x1, y1, z1; public int first, count; } // count>0 leaf; otherwise children are first, first+1
    Node[] _nodes; int _nodeCount; int[] _order;
    public int TriCount => T.Length / 3;
    public int BorderEdges { get; private set; }

    public Target(TriSoup s, double diag, CancellationToken ct)
    {
      _weld = Math.Max(1e-5, diag * 2e-6);
      Weld(s, _weld, out P, out T, out _part, ct);
      int tc = T.Length / 3;
      _twin = BuildTwins(P.Length / 3, T);
      ct.ThrowIfCancellationRequested();
      _openEdge = new bool[T.Length]; _openVert = new bool[P.Length / 3];
      MarkBorders();
      _vn = VertexNormals();
      ct.ThrowIfCancellationRequested();
      BuildTree(ct);
    }

    public int PartOf(int tri) => _part[tri];

    // ---------- welding: exact first, then a small tolerance for vertices left on open edges ----------
    static void Weld(TriSoup s, double eps, out float[] P, out int[] T, out int[] part, CancellationToken ct)
    {
      int n = s.VertexCount; var map = new int[n];
      var dict = new Dictionary<(float, float, float), int>(n); var pts = new List<float>(n * 3);
      for (int i = 0; i < n; i++)
      {
        var k = (s.V[3 * i] + 0f, s.V[3 * i + 1] + 0f, s.V[3 * i + 2] + 0f);
        if (!dict.TryGetValue(k, out int id)) { id = pts.Count / 3; dict[k] = id; pts.Add(k.Item1); pts.Add(k.Item2); pts.Add(k.Item3); }
        map[i] = id;
      }
      ct.ThrowIfCancellationRequested();
      P = pts.ToArray(); T = Remap(s.T, s.Part, map, out part);
      var twin = BuildTwins(P.Length / 3, T);
      var open = new HashSet<int>();
      for (int h = 0; h < T.Length; h++) if (twin[h] < 0) { open.Add(T[h]); open.Add(T[Next(h)]); }
      if (open.Count == 0) return;
      var cell = new Dictionary<(long, long, long), List<int>>(); double inv = 1 / (eps * 2); bool any = false;
      var m2 = new int[P.Length / 3]; for (int i = 0; i < m2.Length; i++) m2[i] = i;
      foreach (int i in open)
      {
        double x = P[3 * i], y = P[3 * i + 1], z = P[3 * i + 2];
        long cx = (long)Math.Floor(x * inv), cy = (long)Math.Floor(y * inv), cz = (long)Math.Floor(z * inv); int found = -1;
        for (long a = cx - 1; a <= cx + 1 && found < 0; a++) for (long b = cy - 1; b <= cy + 1 && found < 0; b++) for (long c = cz - 1; c <= cz + 1 && found < 0; c++)
              if (cell.TryGetValue((a, b, c), out var l)) foreach (int j in l)
                {
                  double dx = P[3 * j] - x, dy = P[3 * j + 1] - y, dz = P[3 * j + 2] - z;
                  if (dx * dx + dy * dy + dz * dz <= eps * eps) { found = j; break; }
                }
        if (found >= 0) { m2[i] = found; any = true; }
        else { if (!cell.TryGetValue((cx, cy, cz), out var l)) cell[(cx, cy, cz)] = l = new List<int>(2); l.Add(i); }
      }
      if (any) T = Remap(T, part, m2, out part);
    }

    static int[] Remap(int[] t, int[] part, int[] map, out int[] outPart)
    {
      var r = new List<int>(t.Length); var p = new List<int>(t.Length / 3);
      for (int i = 0; i < t.Length; i += 3)
      {
        int a = map[t[i]], b = map[t[i + 1]], c = map[t[i + 2]];
        if (a == b || b == c || c == a) continue;
        r.Add(a); r.Add(b); r.Add(c); p.Add(part[i / 3]);
      }
      outPart = p.ToArray(); return r.ToArray();
    }

    static int Next(int h) => h % 3 == 2 ? h - 2 : h + 1;

    static int[] BuildTwins(int vc, int[] t)
    {
      var start = new int[vc + 1];
      for (int h = 0; h < t.Length; h++) start[Math.Min(t[h], t[Next(h)]) + 1]++;
      for (int i = 0; i < vc; i++) start[i + 1] += start[i];
      var fill = new int[vc]; var he = new int[t.Length];
      for (int h = 0; h < t.Length; h++) { int m = Math.Min(t[h], t[Next(h)]); he[start[m] + fill[m]++] = h; }
      var twin = new int[t.Length]; Array.Fill(twin, -1);
      Parallel.For(0, vc, v =>
      {
        for (int i = start[v]; i < start[v + 1]; i++)
        {
          int h = he[i]; if (twin[h] >= 0) continue; int mx = Math.Max(t[h], t[Next(h)]);
          for (int j = start[v]; j < start[v + 1]; j++)
          {
            if (i == j) continue; int g = he[j];
            if (Math.Max(t[g], t[Next(g)]) == mx) { twin[h] = g / 3; if (twin[g] < 0) twin[g] = h / 3; break; }
          }
        }
      });
      return twin;
    }

    void MarkBorders()
    {
      var id = new Dictionary<int, int>(); var parent = new List<int>(); var len = new List<double>();
      int Id(int v) { if (!id.TryGetValue(v, out int i)) { id[v] = i = parent.Count; parent.Add(i); len.Add(0); } return i; }
      int Root(int i) { while (parent[i] != i) i = parent[i] = parent[parent[i]]; return i; }
      double Len(int h) { int a = 3 * T[h], b = 3 * T[Next(h)]; double x = P[a] - P[b], y = P[a + 1] - P[b + 1], z = P[a + 2] - P[b + 2]; return Math.Sqrt(x * x + y * y + z * z); }
      double sum = 0; int step = Math.Max(1, T.Length / 100000), cnt = 0;
      for (int h = 0; h < T.Length; h += step) { sum += Len(h); cnt++; }
      double tiny = cnt == 0 ? 0 : 6 * sum / cnt;   // border loops shorter than about six average edges are cracks, not gaps
      for (int h = 0; h < T.Length; h++) if (_twin[h] < 0)
        { int a = Root(Id(T[h])), b = Root(Id(T[Next(h)])); double l = Len(h); if (a != b) { parent[b] = a; len[a] += len[b]; } len[a] += l; }
      // A closed coarse mesh (a cube) has no border at all, so the "tiny" rule can only hide genuine small holes.
      for (int h = 0; h < T.Length; h++) if (_twin[h] < 0 && len[Root(Id(T[h]))] > tiny)
        { _openEdge[h] = true; _openVert[T[h]] = _openVert[T[Next(h)]] = true; BorderEdges++; }
    }

    void FaceNormal(int tri, out double x, out double y, out double z)
    {
      int a = 3 * T[3 * tri], b = 3 * T[3 * tri + 1], c = 3 * T[3 * tri + 2];
      double ux = (double)P[b] - P[a], uy = (double)P[b + 1] - P[a + 1], uz = (double)P[b + 2] - P[a + 2], vx = (double)P[c] - P[a], vy = (double)P[c + 1] - P[a + 1], vz = (double)P[c + 2] - P[a + 2];
      x = uy * vz - uz * vy; y = uz * vx - ux * vz; z = ux * vy - uy * vx;
      double l = Math.Sqrt(x * x + y * y + z * z); if (l > 1e-30) { x /= l; y /= l; z /= l; } else x = y = z = 0;
    }

    float[] VertexNormals()
    {
      var n = new double[P.Length];
      for (int t = 0; t < TriCount; t++)
      {
        FaceNormal(t, out double nx, out double ny, out double nz);
        for (int k = 0; k < 3; k++)
        {
          int a = 3 * T[3 * t + k], b = 3 * T[3 * t + (k + 1) % 3], c = 3 * T[3 * t + (k + 2) % 3];
          double ux = P[b] - P[a], uy = P[b + 1] - P[a + 1], uz = P[b + 2] - P[a + 2], vx = P[c] - P[a], vy = P[c + 1] - P[a + 1], vz = P[c + 2] - P[a + 2];
          double l = Math.Sqrt((ux * ux + uy * uy + uz * uz) * (vx * vx + vy * vy + vz * vz)); if (l < 1e-30) continue;
          double w = Math.Acos(Math.Clamp((ux * vx + uy * vy + uz * vz) / l, -1, 1));
          n[a] += w * nx; n[a + 1] += w * ny; n[a + 2] += w * nz;
        }
      }
      var f = new float[n.Length]; for (int i = 0; i < f.Length; i++) f[i] = (float)n[i]; return f;
    }

    // ---------- tree ----------
    void BuildTree(CancellationToken ct)
    {
      int n = TriCount; _order = new int[n]; var c = new float[n * 3];
      Parallel.For(0, n, i => { _order[i] = i; for (int k = 0; k < 3; k++) c[3 * i + k] = (P[3 * T[3 * i] + k] + P[3 * T[3 * i + 1] + k] + P[3 * T[3 * i + 2] + k]) / 3f; });
      _nodes = new Node[Math.Max(1, 2 * n)]; _nodeCount = 1;
      if (n == 0) return;
      void Split(int node, int lo, int hi, int depth)
      {
        if (depth < 12) ct.ThrowIfCancellationRequested();
        var b = new Node { x0 = float.MaxValue, y0 = float.MaxValue, z0 = float.MaxValue, x1 = float.MinValue, y1 = float.MinValue, z1 = float.MinValue };
        float cx0 = float.MaxValue, cy0 = float.MaxValue, cz0 = float.MaxValue, cx1 = float.MinValue, cy1 = float.MinValue, cz1 = float.MinValue;
        for (int i = lo; i < hi; i++)
        {
          int t = _order[i];
          for (int k = 0; k < 3; k++)
          {
            int v = 3 * T[3 * t + k]; float x = P[v], y = P[v + 1], z = P[v + 2];
            if (x < b.x0) b.x0 = x; if (x > b.x1) b.x1 = x; if (y < b.y0) b.y0 = y; if (y > b.y1) b.y1 = y; if (z < b.z0) b.z0 = z; if (z > b.z1) b.z1 = z;
          }
          float px = c[3 * t], py = c[3 * t + 1], pz = c[3 * t + 2];
          if (px < cx0) cx0 = px; if (px > cx1) cx1 = px; if (py < cy0) cy0 = py; if (py > cy1) cy1 = py; if (pz < cz0) cz0 = pz; if (pz > cz1) cz1 = pz;
        }
        if (hi - lo <= 4) { b.first = lo; b.count = hi - lo; _nodes[node] = b; return; }
        float ex = cx1 - cx0, ey = cy1 - cy0, ez = cz1 - cz0; int ax = ex >= ey && ex >= ez ? 0 : ey >= ez ? 1 : 2;
        int mid = (lo + hi) / 2; Select(lo, hi - 1, mid, ax);
        int child = Interlocked.Add(ref _nodeCount, 2) - 2; b.first = child; b.count = 0; _nodes[node] = b;
        if (hi - lo > 20000) Parallel.Invoke(() => Split(child, lo, mid, depth + 1), () => Split(child + 1, mid, hi, depth + 1));
        else { Split(child, lo, mid, depth + 1); Split(child + 1, mid, hi, depth + 1); }
      }
      void Select(int l, int r, int k, int ax)
      {
        while (r > l)
        {
          float p = c[3 * _order[(l + r) >> 1] + ax]; int i = l, j = r;
          while (i <= j)
          {
            while (c[3 * _order[i] + ax] < p) i++; while (c[3 * _order[j] + ax] > p) j--;
            if (i <= j) { (_order[i], _order[j]) = (_order[j], _order[i]); i++; j--; }
          }
          if (k <= j) r = j; else if (k >= i) l = i; else return;
        }
      }
      Split(0, 0, n, 0);
    }

    static double BoxDist2(in Node b, double x, double y, double z)
    {
      double dx = x < b.x0 ? b.x0 - x : x > b.x1 ? x - b.x1 : 0, dy = y < b.y0 ? b.y0 - y : y > b.y1 ? y - b.y1 : 0, dz = z < b.z0 ? b.z0 - z : z > b.z1 ? z - b.z1 : 0;
      return dx * dx + dy * dy + dz * dz;
    }

    /// <summary>Closest point on one triangle, with the feature (face, edge or corner) it lies on.</summary>
    void TriClosest(int tri, double px, double py, double pz, ref Hit best)
    {
      int ia = 3 * T[3 * tri], ib = 3 * T[3 * tri + 1], ic = 3 * T[3 * tri + 2];
      double ax = P[ia], ay = P[ia + 1], az = P[ia + 2];
      double abx = P[ib] - ax, aby = P[ib + 1] - ay, abz = P[ib + 2] - az, acx = P[ic] - ax, acy = P[ic + 1] - ay, acz = P[ic + 2] - az;
      double apx = px - ax, apy = py - ay, apz = pz - az;
      double d1 = abx * apx + aby * apy + abz * apz, d2 = acx * apx + acy * apy + acz * apz; double v, w; int f;
      if (d1 <= 0 && d2 <= 0) { v = 0; w = 0; f = 4; }
      else
      {
        double bpx = apx - abx, bpy = apy - aby, bpz = apz - abz, d3 = abx * bpx + aby * bpy + abz * bpz, d4 = acx * bpx + acy * bpy + acz * bpz;
        if (d3 >= 0 && d4 <= d3) { v = 1; w = 0; f = 5; }
        else
        {
          double vc = d1 * d4 - d3 * d2;
          if (vc <= 0 && d1 >= 0 && d3 <= 0) { v = d1 / (d1 - d3); w = 0; f = 1; }
          else
          {
            double cpx = apx - acx, cpy = apy - acy, cpz = apz - acz, d5 = abx * cpx + aby * cpy + abz * cpz, d6 = acx * cpx + acy * cpy + acz * cpz;
            if (d6 >= 0 && d5 <= d6) { v = 0; w = 1; f = 6; }
            else
            {
              double vb = d5 * d2 - d1 * d6;
              if (vb <= 0 && d2 >= 0 && d6 <= 0) { v = 0; w = d2 / (d2 - d6); f = 3; }
              else
              {
                double va = d3 * d6 - d5 * d4;
                if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0) { w = (d4 - d3) / ((d4 - d3) + (d5 - d6)); v = 1 - w; f = 2; }
                else { double s = 1 / (va + vb + vc); v = vb * s; w = vc * s; f = 0; }
              }
            }
          }
        }
      }
      double qx = ax + abx * v + acx * w, qy = ay + aby * v + acy * w, qz = az + abz * v + acz * w;
      double ex = px - qx, ey = py - qy, ez = pz - qz, e = ex * ex + ey * ey + ez * ez;
      if (e < best.Dist2) { best.Dist2 = e; best.X = qx; best.Y = qy; best.Z = qz; best.Tri = tri; best.Feature = f; }
    }

    /// <summary>Squared distance to one triangle. Used by the tests to check the tree.</summary>
    public double OneTriangle(int tri, double x, double y, double z) { var h = new Hit { Dist2 = double.MaxValue }; TriClosest(tri, x, y, z, ref h); return h.Dist2; }

    public Hit Closest(double x, double y, double z, int hint = -1)
    {
      var best = new Hit { Dist2 = double.MaxValue, Tri = -1 };
      if (TriCount == 0) return best;
      if (hint >= 0) TriClosest(hint, x, y, z, ref best);
      Span<int> stack = stackalloc int[128]; Span<double> sd = stackalloc double[128]; int sp = 0;
      stack[sp] = 0; sd[sp++] = BoxDist2(_nodes[0], x, y, z);
      while (sp > 0)
      {
        double d = sd[--sp]; if (d >= best.Dist2) continue;
        ref readonly Node nd = ref _nodes[stack[sp]];
        if (nd.count > 0) { for (int i = nd.first; i < nd.first + nd.count; i++) TriClosest(_order[i], x, y, z, ref best); continue; }
        double a = BoxDist2(_nodes[nd.first], x, y, z), b = BoxDist2(_nodes[nd.first + 1], x, y, z);
        if (a <= b)
        { if (b < best.Dist2) { stack[sp] = nd.first + 1; sd[sp++] = b; } if (a < best.Dist2) { stack[sp] = nd.first; sd[sp++] = a; } }
        else
        { if (a < best.Dist2) { stack[sp] = nd.first; sd[sp++] = a; } if (b < best.Dist2) { stack[sp] = nd.first + 1; sd[sp++] = b; } }
      }
      return best;
    }

    /// <summary>True when the closest point lies on a real border of this mesh, meaning there is no data beyond it.</summary>
    public bool OnBorder(in Hit h)
    {
      if (h.Feature == 0) return false;
      if (h.Feature <= 3) return _openEdge[3 * h.Tri + h.Feature - 1];
      return _openVert[T[3 * h.Tri + h.Feature - 4]];
    }

    /// <summary>Normal that gives the right side even when the closest point is on an edge or corner.</summary>
    public void SideNormal(in Hit h, double px, double py, double pz, out double x, out double y, out double z)
    {
      FaceNormal(h.Tri, out x, out y, out z);
      if (h.Feature == 0) return;
      if (h.Feature <= 3)
      {
        int he = 3 * h.Tri + h.Feature - 1, o = _twin[he];
        if (o >= 0) { FaceNormal(o, out double a, out double b, out double c); x += a; y += b; z += c; return; }
      }
      else
      {
        int v = T[3 * h.Tri + h.Feature - 4]; bool border = false;
        if (_twin[3 * h.Tri + h.Feature - 4] < 0 || _openVert[v]) border = true;
        if (!border) { x = _vn[3 * v]; y = _vn[3 * v + 1]; z = _vn[3 * v + 2]; return; }
      }
      // Unmatched edge (faces of a model that do not share vertices): combine every distinct face meeting here.
      double r = Math.Sqrt(h.Dist2) + 2 * _weld, r2 = r * r; double sx = 0, sy = 0, sz = 0;
      var seen = new List<(double, double, double)>(4); var stack = new Stack<int>(); stack.Push(0);
      while (stack.Count > 0)
      {
        var nd = _nodes[stack.Pop()]; if (BoxDist2(nd, px, py, pz) > r2) continue;
        if (nd.count == 0) { stack.Push(nd.first); stack.Push(nd.first + 1); continue; }
        for (int i = nd.first; i < nd.first + nd.count; i++)
        {
          var t = new Hit { Dist2 = double.MaxValue }; TriClosest(_order[i], px, py, pz, ref t); if (t.Dist2 > r2) continue;
          double qx = t.X - h.X, qy = t.Y - h.Y, qz = t.Z - h.Z; if (qx * qx + qy * qy + qz * qz > 16 * _weld * _weld) continue;
          FaceNormal(_order[i], out double a, out double b, out double c); bool dup = false;
          foreach (var s in seen) if (s.Item1 * a + s.Item2 * b + s.Item3 * c > 0.999) { dup = true; break; }
          if (!dup) { seen.Add((a, b, c)); sx += a; sy += b; sz += c; }
        }
      }
      if (sx * sx + sy * sy + sz * sz > 1e-12) { x = sx; y = sy; z = sz; }
    }

    public void TriNormal(int tri, out double x, out double y, out double z) => FaceNormal(tri, out x, out y, out z);
  }

  public enum Side { ColorReference, ColorTest }

  public sealed class Stats
  {
    public int Points, Unverified, OutOfRange;
    public double InPct, AbovePct, BelowPct, UnverifiedPct, OutOfRangePct;   // by surface area
    public double Median, P95, Rms, Min, Max, MaxUnverified;
    public int MinAt = -1, MaxAt = -1;
    public int WorstAt => MaxAt < 0 ? MinAt : MinAt < 0 ? MaxAt : Math.Abs(Min) > Math.Abs(Max) ? MinAt : MaxAt;
  }

  /// <summary>Distances for one coloured object. Positive: the reference lies outside the test item (test is missing material).</summary>
  public sealed class Comparison
  {
    public Side Side; public TriSoup Source; public Target Target;
    public float[] D; public bool[] Border; public double[] Area; public int[] PartFlip;
    double _toPositive;   // converts "source point is outside target" into the shared sign

    public static Comparison Run(TriSoup source, Target target, int[] targetFacing, Side side, Action<double> progress, CancellationToken ct)
    {
      var c = new Comparison { Side = side, Source = source, Target = target, _toPositive = side == Side.ColorReference ? 1 : -1 };
      int n = source.VertexCount; c.D = new float[n]; c.Border = new bool[n]; c.Area = source.VertexAreas();
      var part = new int[n]; int parts = targetFacing.Length; var vote = new double[parts]; object gate = new object(); int done = 0;
      Parallel.ForEach(Partitioner.Create(0, Math.Max(1, n), 4096), new ParallelOptions { CancellationToken = ct, MaxDegreeOfParallelism = Math.Max(1, Environment.ProcessorCount - 2) }, range =>
      {
        var local = new double[parts]; int hint = -1;
        for (int i = range.Item1; i < Math.Min(range.Item2, n); i++)
        {
          double x = source.V[3 * i], y = source.V[3 * i + 1], z = source.V[3 * i + 2];
          var h = target.Closest(x, y, z, hint); if (h.Tri < 0) continue; hint = h.Tri;
          target.SideNormal(h, x, y, z, out double nx, out double ny, out double nz);
          double s = (x - h.X) * nx + (y - h.Y) * ny + (z - h.Z) * nz, d = Math.Sqrt(h.Dist2);
          c.D[i] = (float)(s < 0 ? -d : d); c.Border[i] = target.OnBorder(h); part[i] = target.PartOf(h.Tri);
          // Every point votes on which way the target faces; points past its border hardly count.
          target.TriNormal(h.Tri, out nx, out ny, out nz);
          local[part[i]] += (c.Border[i] ? 0.01 : 1) * c.Area[i] / (1 + d) * (nx * source.N[3 * i] + ny * source.N[3 * i + 1] + nz * source.N[3 * i + 2]);
        }
        lock (gate) for (int k = 0; k < parts; k++) vote[k] += local[k];
        progress?.Invoke((double)Interlocked.Add(ref done, range.Item2 - range.Item1) / Math.Max(1, n));
      });
      // Open pieces have no inside, so face them the same way as the object being coloured.
      c.PartFlip = new int[parts];
      for (int k = 0; k < parts; k++) c.PartFlip[k] = targetFacing[k] != 0 ? targetFacing[k] : vote[k] < 0 ? -1 : 1;
      for (int i = 0; i < n; i++) c.D[i] = (float)(c.D[i] * c.PartFlip[part[i]] * c._toPositive);
      if (side == Side.ColorReference) Array.Clear(c.Border, 0, n);   // every coloured point is real reference data
      return c;
    }

    /// <summary>Exact distance at any point, using the same sign rule. Returns closest point too.</summary>
    public double At(double x, double y, double z, out Hit h, out bool border)
    {
      h = Target.Closest(x, y, z); Target.SideNormal(h, x, y, z, out double nx, out double ny, out double nz);
      double s = (x - h.X) * nx + (y - h.Y) * ny + (z - h.Z) * nz, d = Math.Sqrt(h.Dist2);
      border = Side == Side.ColorTest && Target.OnBorder(h);
      return (s < 0 ? -d : d) * PartFlip[Target.PartOf(h.Tri)] * _toPositive;
    }

    /// <summary>A point beyond the border of the reference is unverified, unless it is within tolerance anyway.</summary>
    public bool IsUnverified(int i, double tol) => Border[i] && Math.Abs(D[i]) > tol;

    public Stats GetStats(ColorScale k, double sign, bool nearbyOnly)
    {
      var s = new Stats { Min = double.MaxValue, Max = double.MinValue }; int n = D.Length; double tol = k.Tol;
      double aIn = 0, aUp = 0, aDn = 0, aGray = 0, aFar = 0, sq = 0; var abs = new float[n]; var w = new double[n]; int m = 0;
      for (int i = 0; i < n; i++)
      {
        double d = D[i] * sign, a = Area[i], ad = Math.Abs(d); if (a <= 0) continue;
        if (IsUnverified(i, tol)) { s.Unverified++; aGray += a; if (ad > s.MaxUnverified) s.MaxUnverified = ad; continue; }
        if (!k.InRange(d)) { s.OutOfRange++; aFar += a; if (nearbyOnly) continue; }
        s.Points++; if (ad <= tol) aIn += a; else if (d > 0) aUp += a; else aDn += a;
        sq += a * d * d; abs[m] = (float)ad; w[m++] = a;
        if (d < s.Min) { s.Min = d; s.MinAt = i; } if (d > s.Max) { s.Max = d; s.MaxAt = i; }
      }
      double used = aIn + aUp + aDn, all = used + aGray + (nearbyOnly ? aFar : 0);
      if (used > 0)
      {
        s.InPct = 100 * aIn / used; s.AbovePct = 100 * aUp / used; s.BelowPct = 100 * aDn / used; s.Rms = Math.Sqrt(sq / used);
        Array.Resize(ref abs, m); Array.Resize(ref w, m); Array.Sort(abs, w); double run = 0; bool half = false;
        for (int i = 0; i < m; i++) { run += w[i]; if (!half && run >= used * 0.5) { s.Median = abs[i]; half = true; } if (run >= used * 0.95) { s.P95 = abs[i]; break; } }
      }
      else { s.Min = s.Max = 0; }
      if (all > 0) { s.UnverifiedPct = 100 * aGray / all; s.OutOfRangePct = 100 * aFar / all; }
      return s;
    }
  }

  /// <summary>One colour of the display: plain triangle arrays ready to become a mesh.</summary>
  public sealed class Band { public (int r, int g, int b) Color; public float[] V, N; public int[] T; }

  /// <summary>Cuts the coloured surface into bands along exact lines of equal deviation, so each band can be drawn as a normal lit material.</summary>
  public static class Bands
  {
    const int Steps = 14;   // blend steps on each side
    public static List<Band> Build(Comparison c, ColorScale k, double sign, CancellationToken ct)
    {
      var s = c.Source; int n = s.VertexCount, tc = s.TriCount; var edge = new double[2 * Steps + 2];
      for (int i = 0; i <= Steps; i++) { edge[i] = k.Lower + (-k.Tol - k.Lower) * i / Steps; edge[Steps + 1 + i] = k.Tol + (k.Upper - k.Tol) * i / Steps; }
      int gray = edge.Length + 1, count = gray + 1;
      int Of(double d) { int lo = 0, hi = edge.Length; while (lo < hi) { int m = (lo + hi) / 2; if (edge[m] < d) lo = m + 1; else hi = m; } return lo; }
      var vb = new byte[n]; Parallel.For(0, n, i => vb[i] = (byte)(c.IsUnverified(i, k.Tol) ? gray : Of(c.D[i] * sign)));
      ct.ThrowIfCancellationRequested();
      var faces = new List<int>[count]; var xv = new List<float>[count]; var xn = new List<float>[count]; for (int i = 0; i < count; i++) { faces[i] = new List<int>(); xv[i] = new List<float>(); xn[i] = new List<float>(); }
      var poly = new List<double[]>(8); var next = new List<double[]>(8);
      for (int t = 0; t < tc; t++)
      {
        int a = s.T[3 * t], b = s.T[3 * t + 1], q = s.T[3 * t + 2]; int x = vb[a], y = vb[b], z = vb[q];
        if (x == y && y == z) { faces[x].Add(t); continue; }
        if (x == gray || y == gray || z == gray) { faces[gray].Add(t); continue; }
        double[] P(int i) => new double[] { s.V[3 * i], s.V[3 * i + 1], s.V[3 * i + 2], s.N[3 * i], s.N[3 * i + 1], s.N[3 * i + 2], c.D[i] * sign };
        var pa = P(a); var pb = P(b); var pq = P(q);
        for (int w = Math.Min(x, Math.Min(y, z)); w <= Math.Max(x, Math.Max(y, z)); w++)
        {
          poly.Clear(); poly.Add(pa); poly.Add(pb); poly.Add(pq);
          if (w > 0) { Clip(poly, next, edge[w - 1], 1); (poly, next) = (next, poly); }
          if (w < edge.Length) { Clip(poly, next, edge[w], -1); (poly, next) = (next, poly); }
          for (int i = 2; i < poly.Count; i++) foreach (var p in new[] { poly[0], poly[i - 1], poly[i] }) for (int j = 0; j < 3; j++) { xv[w].Add((float)p[j]); xn[w].Add((float)p[j + 3]); }
        }
      }
      ct.ThrowIfCancellationRequested();
      var result = new Band[count];
      Parallel.For(0, count, new ParallelOptions { MaxDegreeOfParallelism = 8, CancellationToken = ct }, w =>
      {
        var f = faces[w]; int extra = xv[w].Count / 3; if (f.Count == 0 && extra == 0) return;
        var used = new Dictionary<int, int>(); int[] big = null; if (f.Count > 50000) { big = new int[n]; Array.Fill(big, -1); }
        var ids = new List<int>(); var tri = new int[3 * f.Count + extra]; int o = 0;
        foreach (int t in f) for (int j = 0; j < 3; j++)
          {
            int v = s.T[3 * t + j], id; if (big != null) { id = big[v]; if (id < 0) { big[v] = id = ids.Count; ids.Add(v); } } else if (!used.TryGetValue(v, out id)) { used[v] = id = ids.Count; ids.Add(v); }
            tri[o++] = id;
          }
        var bv = new float[3 * (ids.Count + extra)]; var bn = new float[bv.Length];
        for (int i = 0; i < ids.Count; i++) for (int j = 0; j < 3; j++) { bv[3 * i + j] = s.V[3 * ids[i] + j]; bn[3 * i + j] = s.N[3 * ids[i] + j]; }
        xv[w].CopyTo(bv, 3 * ids.Count); xn[w].CopyTo(bn, 3 * ids.Count); for (int i = 0; i < extra; i++) tri[o++] = ids.Count + i;
        double reach = k.Upper - k.Lower, mid = w == 0 ? k.Lower - reach : w == edge.Length ? k.Upper + reach : w < edge.Length ? (edge[w - 1] + edge[w]) / 2 : 0;
        result[w] = new Band { V = bv, N = bn, T = tri, Color = w == gray ? k.Unverified : k.For(mid) };
      });
      var list = new List<Band>(); foreach (var b in result) if (b != null) list.Add(b); return list;
    }
    static void Clip(List<double[]> p, List<double[]> r, double at, int side)
    {
      r.Clear();
      for (int i = 0; i < p.Count; i++)
      {
        var a = p[i]; var b = p[(i + 1) % p.Count]; double x = (a[6] - at) * side, y = (b[6] - at) * side; if (x >= 0) r.Add(a);
        if ((x > 0 && y < 0) || (x < 0 && y > 0)) { double t = x / (x - y); var m = new double[7]; for (int j = 0; j < 6; j++) m[j] = a[j] + (b[j] - a[j]) * t; m[6] = at; r.Add(m); }
      }
    }
  }

  /// <summary>Three chosen colours: middle inside the tolerance band, blending to top and lower at the two limits.</summary>
  public sealed class ColorScale
  {
    public double Tol = 0.25, Upper = 1.25, Lower = -1.25; public bool DarkBeyond = true;
    public (int r, int g, int b) Top = (240, 85, 95), Middle = (85, 200, 100), Bottom = (80, 130, 245), BeyondTop = (115, 25, 50), BeyondBottom = (28, 32, 115), Unverified = (255, 0, 170);
    public ColorScale Clone() => (ColorScale)MemberwiseClone();
    public bool InRange(double d) => d <= Upper && d >= Lower;

    public (int r, int g, int b) For(double d)
    {
      if (Math.Abs(d) <= Tol) return Middle;
      if (DarkBeyond && !InRange(d)) return d > 0 ? BeyondTop : BeyondBottom;
      return d > 0 ? Blend(Middle, Top, (d - Tol) / Math.Max(1e-12, Upper - Tol)) : Blend(Middle, Bottom, (-d - Tol) / Math.Max(1e-12, -Lower - Tol));
    }

    // Blend around the colour wheel, so green to red passes through yellow and orange instead of brown.
    static (int, int, int) Blend((int r, int g, int b) p, (int r, int g, int b) q, double t)
    {
      t = Math.Clamp(t, 0, 1); var a = Hsv(p); var b = Hsv(q);
      if (a.s < 0.08) a.h = b.h; if (b.s < 0.08) b.h = a.h;
      double dh = b.h - a.h; if (dh > 180) dh -= 360; if (dh < -180) dh += 360;
      double h = (a.h + dh * t + 360) % 360, s = a.s + (b.s - a.s) * t, v = a.v + (b.v - a.v) * t;
      // keep the middle of the blend bright, which makes the steps easier to read
      v = Math.Min(1, v + 0.16 * Math.Sin(Math.PI * t) * Math.Min(a.s, b.s));
      double c = v * s, x = c * (1 - Math.Abs(h / 60 % 2 - 1)), m = v - c;
      var (r, g, u) = h < 60 ? (c, x, 0.0) : h < 120 ? (x, c, 0.0) : h < 180 ? (0.0, c, x) : h < 240 ? (0.0, x, c) : h < 300 ? (x, 0.0, c) : (c, 0.0, x);
      return ((int)Math.Round(255 * (r + m)), (int)Math.Round(255 * (g + m)), (int)Math.Round(255 * (u + m)));
    }
    static (double h, double s, double v) Hsv((int r, int g, int b) c)
    {
      double r = c.r / 255.0, g = c.g / 255.0, b = c.b / 255.0, mx = Math.Max(r, Math.Max(g, b)), mn = Math.Min(r, Math.Min(g, b)), d = mx - mn, h = 0;
      if (d > 1e-9) h = mx == r ? 60 * ((g - b) / d % 6) : mx == g ? 60 * ((b - r) / d + 2) : 60 * ((r - g) / d + 4);
      return ((h + 360) % 360, mx <= 0 ? 0 : d / mx, mx);
    }
  }
}
