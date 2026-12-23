using System;
using System.Collections.Generic;
using System.Drawing;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using Rhino;
using Rhino.Display;
using Rhino.DocObjects;
using Rhino.Geometry;

namespace DeviationCheck
{
  /// <summary>Turns Rhino objects into triangle arrays. Works on copies only.</summary>
  public static class Triangulate
  {
    public static TriSoup From(IList<GeometryBase> items, double maxError, double maxEdge, out double meshError, CancellationToken ct)
    {
      var v = new List<float>(); var n = new List<float>(); var t = new List<int>(); var p = new List<int>(); var facing = new int[items.Count]; meshError = 0;
      for (int k = 0; k < items.Count; k++)
      {
        ct.ThrowIfCancellationRequested();
        using var m = ToMesh(items[k], maxError, maxEdge, out double err, ct); meshError = Math.Max(meshError, err);
        if (m == null || m.Faces.Count == 0) continue;
        bool solid = items[k] switch { Brep b => b.IsSolid, Extrusion e => e.IsSolid, SubD s => s.IsSolid, Mesh q => q.IsClosed, _ => false };
        if (m.Normals.Count != m.Vertices.Count) m.Normals.ComputeNormals();
        var mv = m.Vertices.ToFloatArray(); int b0 = v.Count / 3; v.AddRange(mv);
        var mn = new float[mv.Length]; for (int i = 0; i < m.Normals.Count; i++) { var q = m.Normals[i]; mn[3 * i] = q.X; mn[3 * i + 1] = q.Y; mn[3 * i + 2] = q.Z; }
        n.AddRange(mn);
        var f = m.Faces.ToIntArray(true); for (int i = 0; i < f.Length; i++) t.Add(f[i] + b0); for (int i = 0; i < f.Length / 3; i++) p.Add(k);
        facing[k] = Facing(mv, f, solid);
      }
      return new TriSoup { V = v.ToArray(), N = n.ToArray(), T = t.ToArray(), Part = p.ToArray(), PartCount = items.Count, Facing = facing };
    }

    // Enclosed volume tells which way the triangles face. Nearly closed scans count too; flat or shallow pieces stay unknown.
    static int Facing(float[] v, int[] f, bool solid)
    {
      if (v.Length == 0) return 0;
      double x0 = double.MaxValue, y0 = x0, z0 = x0, x1 = double.MinValue, y1 = x1, z1 = x1;
      for (int i = 0; i < v.Length; i += 3) { x0 = Math.Min(x0, v[i]); x1 = Math.Max(x1, v[i]); y0 = Math.Min(y0, v[i + 1]); y1 = Math.Max(y1, v[i + 1]); z0 = Math.Min(z0, v[i + 2]); z1 = Math.Max(z1, v[i + 2]); }
      double cx = (x0 + x1) / 2, cy = (y0 + y1) / 2, cz = (z0 + z1) / 2, vol = 0, nx = 0, ny = 0, nz = 0, area = 0;
      for (int i = 0; i < f.Length; i += 3)
      {
        int a = 3 * f[i], b = 3 * f[i + 1], c = 3 * f[i + 2];
        double ax = v[a] - cx, ay = v[a + 1] - cy, az = v[a + 2] - cz, bx = v[b] - cx, by = v[b + 1] - cy, bz = v[b + 2] - cz, qx = v[c] - cx, qy = v[c + 1] - cy, qz = v[c + 2] - cz;
        vol += (ax * (by * qz - bz * qy) + ay * (bz * qx - bx * qz) + az * (bx * qy - by * qx)) / 6;
        double ux = bx - ax, uy = by - ay, uz = bz - az, wx = qx - ax, wy = qy - ay, wz = qz - az, mx = uy * wz - uz * wy, my = uz * wx - ux * wz, mz = ux * wy - uy * wx;
        nx += mx; ny += my; nz += mz; area += Math.Sqrt(mx * mx + my * my + mz * mz);
      }
      // For a closed surface the area vectors cancel out. A small remainder means "nearly closed".
      double open = area > 0 ? Math.Sqrt(nx * nx + ny * ny + nz * nz) / area : 1, box = (x1 - x0) * (y1 - y0) * (z1 - z0);
      if (solid || (open < 0.03 && Math.Abs(vol) > 0.03 * box)) return vol < 0 ? -1 : 1;
      return 0;
    }

    static Mesh ToMesh(GeometryBase g, double maxError, double maxEdge, out double err, CancellationToken ct)
    {
      err = 0;
      switch (g)
      {
        case Mesh m: return m.DuplicateMesh();
        case SubD s:
          int density = 4; while (density > 1 && s.Faces.Count * Math.Pow(4, density) > 3e6) density--;
          return Mesh.CreateFromSubD(s, density);
        case Extrusion e: g = e.ToBrep(); break;
        case Surface sf: g = sf.ToBrep(); break;
      }
      if (g is not Brep b) return null;
      Mesh best = null; double tol = maxError;
      for (int attempt = 0; attempt < 3; attempt++)
      {
        ct.ThrowIfCancellationRequested();
        var mp = new MeshingParameters { Tolerance = tol, MinimumTolerance = 0, RelativeTolerance = 0, MaximumEdgeLength = maxEdge, MinimumEdgeLength = 0.0001, JaggedSeams = false, RefineGrid = true, SimplePlanes = false, GridAspectRatio = 0, RefineAngleInDegrees = 15 };
        var parts = Mesh.CreateFromBrep(b, mp); if (parts == null || parts.Length == 0) break;
        var m = new Mesh(); m.Append(parts); foreach (var q in parts) q?.Dispose();   // all at once: one by one is very slow
        best?.Dispose(); best = m; err = MeshError(b, m, ct);
        if (err <= maxError * 1.5 || m.Faces.Count > 2_000_000) break;
        tol /= 3;
      }
      return best;
    }

    // Rhino gives no guaranteed meshing error, so measure it at a spread of triangle centres.
    static double MeshError(Brep b, Mesh m, CancellationToken ct)
    {
      int n = m.Faces.Count, take = Math.Min(n, 1500); double worst = 0; object gate = new object(); if (n == 0) return 0;
      Parallel.For(0, take, new ParallelOptions { CancellationToken = ct }, i =>
      { var c = m.Faces.GetFaceCenter((int)((long)i * n / take)); double d = b.ClosestPoint(c).DistanceTo(c); lock (gate) if (d > worst) worst = d; });
      return worst;
    }
  }

  public sealed class Marker { public Point3d At, Foot; public string Text; public Color Color; }

  /// <summary>Everything the plug-in knows about one document. Objects in the document are never modified.</summary>
  public sealed class Session : IDisposable
  {
    static readonly Dictionary<uint, Session> All = new();
    public static Session For(RhinoDoc doc)
    { if (doc == null) return null; lock (All) { if (!All.TryGetValue(doc.RuntimeSerialNumber, out var s)) All[doc.RuntimeSerialNumber] = s = new Session(doc.RuntimeSerialNumber); return s; } }
    public static Session Existing(uint serial) { lock (All) return All.TryGetValue(serial, out var s) ? s : null; }
    public static void Close(uint serial) { lock (All) if (All.Remove(serial, out var s)) s.Dispose(); }

    public readonly uint Serial; public RhinoDoc Doc => RhinoDoc.FromRuntimeSerialNumber(Serial);
    public List<Guid> RefIds = new(), TestIds = new();
    public ColorScale Scale; public double Tolerance => Scale.Tol; public Side Side = Side.ColorReference;
    public bool NearbyOnly, FlipSign, HideOriginals = true, ShowMinMax, Stale;
    public readonly List<Marker> Labels = new();
    /// <summary>Results for the coloured object, and for each direction.</summary>
    public Stats Stats, ModelStats, ScanStats; public double MeshError; public string Timing = ""; public bool Busy;
    public event Action Changed;
    /// <summary>Coloured pieces and their lit materials. Null when nothing is shown.</summary>
    public (Mesh Mesh, DisplayMaterial Material)[] Parts { get; private set; }
    public BoundingBox PartsBox { get; private set; }
    public string Detail = "";
    public Comparison Current => _views.TryGetValue(Side, out var c) ? c : null;
    public bool Showing => _conduit.Enabled && Parts != null;

    readonly Dictionary<Side, Comparison> _views = new(); TriSoup _ref, _test; Target _refTarget, _testTarget; double _preparedTol;
    readonly Conduit _conduit; HashSet<Guid> _used = new();

    Session(uint serial)
    {
      Serial = serial; _conduit = new Conduit(this);
      Scale = Prefs.Load(RhinoMath.UnitScale(UnitSystem.Millimeters, Doc.ModelUnitSystem));
    }

    public void Raise() => Changed?.Invoke();
    public string Units => Doc?.GetUnitSystemName(true, false, true, true) ?? "";

    public void SetReference(IEnumerable<Guid> ids) { RefIds = ids.Distinct().ToList(); TestIds = TestIds.Except(RefIds).ToList(); Reset(); }
    public void SetTest(IEnumerable<Guid> ids) { TestIds = ids.Distinct().ToList(); RefIds = RefIds.Except(TestIds).ToList(); Reset(); }

    public static bool Usable(RhinoObject o) => o?.Geometry is Mesh or Brep or Extrusion or SubD or Surface;

    /// <summary>Visible meshes become the reference; visible surfaces, solids and SubDs become the test item.</summary>
    public string UseVisible()
    {
      var r = new List<Guid>(); var t = new List<Guid>();
      foreach (var o in Doc.Objects) if (o.Visible && o.IsDeleted == false && Doc.Layers[o.Attributes.LayerIndex].IsVisible && Usable(o)) (o.Geometry is Mesh ? r : t).Add(o.Id);
      if (r.Count == 0 || t.Count == 0) return "Needs at least one visible mesh and one visible surface, solid or SubD. Use the Pick buttons instead.";
      SetReference(r); SetTest(t); return null;
    }

    /// <summary>Forget all results. Picked objects are kept.</summary>
    public void Reset()
    { _views.Clear(); _ref = _test = null; _refTarget = _testTarget = null; Labels.Clear(); Stats = ModelStats = ScanStats = null; Stale = false; Hide(); Raise(); }

    /// <summary>Leave or return to the colour view. Results are kept, so returning is instant.</summary>
    public void SetVisible(bool on) { if (Parts == null) return; _conduit.Enabled = on; Doc?.Views.Redraw(); Raise(); }

    /// <summary>A setting changed while the colours were hidden, so the old picture and numbers no longer apply.</summary>
    public void DropHidden() { if (Parts != null && !Showing) { Labels.Clear(); Stats = ModelStats = ScanStats = null; Hide(); } Raise(); }

    public void Hide() { _conduit.Enabled = false; Parts = null; _used = new(); Doc?.Views.Redraw(); }

    public void NoteObjectChanged(Guid id) { if (_views.Count > 0 && !Stale && (RefIds.Contains(id) || TestIds.Contains(id))) { Stale = true; Raise(); } }

    List<GeometryBase> Copy(List<Guid> ids)
    { var l = new List<GeometryBase>(); foreach (var id in ids) { var o = Doc.Objects.FindId(id); if (Usable(o)) l.Add(o.Geometry.Duplicate()); } return l; }

    /// <summary>Measures the current view. Call from the main thread; heavy work runs in the background.</summary>
    public async Task Compute(Action<string, double> progress, CancellationToken ct)
    {
      if (Busy) return;
      if (Stale) { Reset(); }
      if (RefIds.Count == 0 || TestIds.Count == 0) throw new InvalidOperationException("Pick a reference and a test item first.");
      Busy = true;
      try
      {
        var side = Side; double tol = Tolerance; var scale = Scale.Clone(); var clock = System.Diagnostics.Stopwatch.StartNew();
        // A much tighter tolerance needs a finer mesh of the CAD model.
        if (_ref != null && tol < _preparedTol * 0.5) { _views.Clear(); _ref = _test = null; _refTarget = _testTarget = null; }
        List<GeometryBase> gr = null, gt = null; if (_ref == null) { gr = Copy(RefIds); gt = Copy(TestIds); if (gr.Count == 0 || gt.Count == 0) throw new InvalidOperationException("The picked objects no longer exist. Pick them again."); }
        await Task.Run(() =>
        {
          if (gr != null)
          {
            progress?.Invoke("Preparing meshes", 0); var box = BoundingBox.Empty; foreach (var g in gr.Concat(gt)) box.Union(g.GetBoundingBox(false));
            double diag = box.Diagonal.Length, edge = diag / 350, err = tol / 10;
            double t0 = clock.Elapsed.TotalSeconds; var r = Triangulate.From(gr, err, edge, out double e1, ct); double t1 = clock.Elapsed.TotalSeconds; var t = Triangulate.From(gt, err, edge, out double e2, ct);
            if (r.TriCount == 0 || t.TriCount == 0) throw new InvalidOperationException("One of the picked objects could not be turned into a mesh.");
            double t2 = clock.Elapsed.TotalSeconds; r = r.Refine(edge * 1.5, 6_000_000, ct); t = t.Refine(edge * 1.5, 6_000_000, ct);
            MeshError = Math.Max(e1, e2); Detail = $"copy {t0:0.0}, reference {t1 - t0:0.0}, test {t2 - t1:0.0}, refine {clock.Elapsed.TotalSeconds - t2:0.0}"; _diag = diag; _ref = r; _test = t; _preparedTol = tol;
            foreach (var g in gr.Concat(gt)) g.Dispose();
          }
          double tPrep = clock.Elapsed.TotalSeconds;
          // Always measure both ways: the model alone cannot show what is missing from it.
          int step = 0;
          foreach (var one in new[] { Side.ColorTest, Side.ColorReference })
          {
            double from = 0.05 + 0.43 * step++; if (_views.ContainsKey(one)) continue;
            string what = one == Side.ColorTest ? "Checking the model" : "Checking the scan"; progress?.Invoke(what, from);
            Target target; TriSoup src, tgt;
            if (one == Side.ColorReference) { target = _testTarget ??= new Target(_test, _diag, ct); src = _ref; tgt = _test; }
            else { target = _refTarget ??= new Target(_ref, _diag, ct); src = _test; tgt = _ref; }
            double last = 0;
            _views[one] = Comparison.Run(src, target, tgt.Facing, one, f => { if (f - last > 0.02) { last = f; progress?.Invoke(what, from + 0.1 + 0.33 * f); } }, ct);
          }
          var c = _views[side];
          double tMeasure = clock.Elapsed.TotalSeconds;
          progress?.Invoke("Colouring", 0.92);
          var parts = BuildDisplay(c, scale, ct); var model = _views[Side.ColorTest].GetStats(scale, Sign, NearbyOnly); var scan = _views[Side.ColorReference].GetStats(scale, Sign, NearbyOnly); ct.ThrowIfCancellationRequested();
          Parts = parts; ModelStats = model; ScanStats = scan; Stats = side == Side.ColorTest ? model : scan;
          Timing = $"{clock.Elapsed.TotalSeconds:0.0} s (prepare {tPrep:0.0}, measure {tMeasure - tPrep:0.0}, colour {clock.Elapsed.TotalSeconds - tMeasure:0.0})";
        }, ct);
        Labels.Clear(); _used = new HashSet<Guid>(RefIds.Concat(TestIds)); if (ShowMinMax) AddMinMax();
        _conduit.Enabled = true; Doc.Views.Redraw();
      }
      finally { Busy = false; Raise(); }
    }
    double _diag;

    /// <summary>New tolerance or option: recolour from stored distances without measuring again.</summary>
    public void Recolor()
    {
      var c = Current; if (c == null || Busy) return;
      Parts = BuildDisplay(c, Scale, CancellationToken.None); ModelStats = _views[Side.ColorTest].GetStats(Scale, Sign, NearbyOnly); ScanStats = _views[Side.ColorReference].GetStats(Scale, Sign, NearbyOnly); Stats = Side == Side.ColorTest ? ModelStats : ScanStats; Labels.Clear(); if (ShowMinMax) AddMinMax(); Doc.Views.Redraw(); Raise();
    }

    double Sign => FlipSign ? -1 : 1;

    (Mesh, DisplayMaterial)[] BuildDisplay(Comparison c, ColorScale scale, CancellationToken ct)
    {
      var bands = Bands.Build(c, scale, Sign, ct); var r = new (Mesh, DisplayMaterial)[bands.Count]; var box = BoundingBox.Empty;
      Parallel.For(0, r.Length, new ParallelOptions { MaxDegreeOfParallelism = 8 }, w =>
      {
        var b = bands[w]; int n = b.V.Length / 3; var pts = new Point3f[n]; var nor = new Vector3f[n]; var faces = new MeshFace[b.T.Length / 3];
        for (int i = 0; i < n; i++) { pts[i] = new Point3f(b.V[3 * i], b.V[3 * i + 1], b.V[3 * i + 2]); nor[i] = new Vector3f(b.N[3 * i], b.N[3 * i + 1], b.N[3 * i + 2]); }
        for (int i = 0; i < faces.Length; i++) faces[i] = new MeshFace(b.T[3 * i], b.T[3 * i + 1], b.T[3 * i + 2]);
        var m = new Mesh(); m.Vertices.AddVertices(pts); m.Faces.AddFaces(faces); m.Normals.SetNormals(nor);
        var col = Color.FromArgb(b.Color.r, b.Color.g, b.Color.b); r[w] = (m, new DisplayMaterial { Diffuse = col, BackDiffuse = col, Specular = Color.FromArgb(45, 45, 45), Shine = 0.25, IsTwoSided = true });
      });
      foreach (var p in r) box.Union(p.Item1.GetBoundingBox(false)); PartsBox = box; return r;
    }

    /// <summary>Distance along the ray to the coloured surface, or -1.</summary>
    public double Hit(Ray3d ray)
    { double best = -1; foreach (var p in Parts) { double t = Rhino.Geometry.Intersect.Intersection.MeshRay(p.Mesh, ray); if (t >= 0 && (best < 0 || t < best)) best = t; } return best; }

    public string Format(double d) => d.ToString("+0.0000;-0.0000;0.0000");
    Point3d VertexAt(int i) { var v = Current.Source.V; return new Point3d(v[3 * i], v[3 * i + 1], v[3 * i + 2]); }

    public Marker AddLabel(Point3d p, string prefix = "")
    {
      var c = Current; if (c == null) return null; double d = c.At(p.X, p.Y, p.Z, out var h, out bool border) * Sign; bool gray = border && Math.Abs(d) > Tolerance;
      var k = gray ? Scale.Unverified : Scale.For(d);
      var l = new Marker { At = p, Foot = new Point3d(h.X, h.Y, h.Z), Text = prefix + Format(d) + (gray ? " (no reference data)" : ""), Color = Color.FromArgb(k.r, k.g, k.b) };
      Labels.Add(l); return l;
    }
    void AddMinMax() { if (Stats == null) return; if (Stats.MaxAt >= 0) AddLabel(VertexAt(Stats.MaxAt), "Max "); if (Stats.MinAt >= 0) AddLabel(VertexAt(Stats.MinAt), "Min "); }

    /// <summary>Direction to look from: the one closest to the surface normal that is not blocked by the rest of the part.</summary>
    Vector3d ClearView(Point3d p, Vector3d normal)
    {
      var tilted = normal + new Vector3d(0.25, -0.3, 0.2); tilted.Unitize(); var tries = new List<Vector3d> { tilted }; const int count = 150;
      for (int i = 0; i < count; i++) { double z = 1 - 2 * (i + 0.5) / count, r = Math.Sqrt(1 - z * z), a = i * 2.399963; tries.Add(new Vector3d(r * Math.Cos(a), r * Math.Sin(a), z)); }
      double far = 1.5 * _diag; var clear = new bool[tries.Count];
      Parallel.For(0, tries.Count, i => { double t = Hit(new Ray3d(p + tries[i] * far, -tries[i])); clear[i] = t < 0 || t >= far - _diag * 0.002; });
      int best = -1; for (int i = 0; i < tries.Count; i++) if (clear[i] && (best < 0 || tries[i] * tilted > tries[best] * tilted)) best = i;
      return best < 0 ? tilted : tries[best];
    }

    public bool GoToWorst()
    {
      if (!Showing || Current == null || Stats == null || Stats.WorstAt < 0) return false;
      var p = VertexAt(Stats.WorstAt); AddLabel(p, "Worst "); double r = _diag / 14; var view = Doc.Views.ActiveView; if (view == null) return false;
      var vp = view.ActiveViewport; int at = Stats.WorstAt;
      if (vp.IsPerspectiveProjection)
      {
        // Look at the spot from outside, a little off-axis, so it is not hidden behind the part.
        var src = Current.Source; var n = new Vector3d(src.N[3 * at], src.N[3 * at + 1], src.N[3 * at + 2]); if (src.Facing.All(f => f < 0)) n = -n;
        if (n.Unitize()) { var d = ClearView(p, n); vp.SetCameraLocations(p, p + d * _diag); }
      }
      vp.ZoomBoundingBox(new BoundingBox(p - new Vector3d(r, r, r), p + new Vector3d(r, r, r))); Doc.Views.Redraw(); return true;
    }

    public bool Culls(Guid id) => HideOriginals && Parts != null && _used.Contains(id);
    public void Dispose() { _conduit.Enabled = false; Parts = null; _views.Clear(); }
  }

  /// <summary>Remembers tolerance, limits and colours between sessions. Lengths are stored in millimetres.</summary>
  static class Prefs
  {
    static PersistentSettings P => DeviationCheckPlugIn.Instance.Settings;
    static (int, int, int) C(string key, (int r, int g, int b) d) { var c = P.GetColor(key, Color.FromArgb(d.r, d.g, d.b)); return (c.R, c.G, c.B); }
    public static ColorScale Load(double fromMm)
    {
      var s = new ColorScale(); s.Tol = P.GetDouble("Tol", 0.25) * fromMm; s.Upper = P.GetDouble("Upper", 1.25) * fromMm; s.Lower = P.GetDouble("Lower", -1.25) * fromMm;
      s.Top = C("Top", s.Top); s.Middle = C("Middle", s.Middle); s.Bottom = C("Bottom", s.Bottom); s.BeyondTop = C("BeyondTop", s.BeyondTop); s.BeyondBottom = C("BeyondBottom", s.BeyondBottom); s.Unverified = C("NoData", s.Unverified); s.DarkBeyond = P.GetBool("DarkBeyond", true); return s;
    }
    public static void Save(ColorScale s, double fromMm)
    {
      P.SetDouble("Tol", s.Tol / fromMm); P.SetDouble("Upper", s.Upper / fromMm); P.SetDouble("Lower", s.Lower / fromMm); P.SetBool("DarkBeyond", s.DarkBeyond);
      void K(string key, (int r, int g, int b) c) => P.SetColor(key, Color.FromArgb(c.r, c.g, c.b)); K("Top", s.Top); K("Middle", s.Middle); K("Bottom", s.Bottom); K("BeyondTop", s.BeyondTop); K("BeyondBottom", s.BeyondBottom); K("NoData", s.Unverified);
    }
  }

  sealed class Conduit : DisplayConduit
  {
    readonly Session _s;
    public Conduit(Session s) { _s = s; }
    bool Mine(RhinoDoc d) => d != null && d.RuntimeSerialNumber == _s.Serial;
    protected override void ObjectCulling(CullObjectEventArgs e) { if (e.RhinoObject != null && Mine(e.RhinoObject.Document) && _s.Culls(e.RhinoObject.Id)) e.CullObject = true; }
    protected override void CalculateBoundingBox(CalculateBoundingBoxEventArgs e) { if (_s.Parts != null && Mine(e.RhinoDoc)) e.IncludeBoundingBox(_s.PartsBox); }
    protected override void PostDrawObjects(DrawEventArgs e)
    {
      var parts = _s.Parts; if (parts == null || !Mine(e.RhinoDoc)) return;
      foreach (var p in parts) e.Display.DrawMeshShaded(p.Mesh, p.Material);
    }
    protected override void DrawForeground(DrawEventArgs e)
    {
      if (!Mine(e.RhinoDoc)) return;
      foreach (var l in _s.Labels.ToArray())
      { e.Display.DrawLine(l.At, l.Foot, Color.White, 2); e.Display.DrawPoint(l.At, PointStyle.RoundSimple, 4, l.Color); e.Display.DrawDot(l.At, l.Text, Color.FromArgb(50, 50, 50), Color.White); }
    }
  }
}
