using System;
using System.Collections.Generic;
using System.Linq;
using System.Runtime.InteropServices;
using System.Threading;
using Eto.Drawing;
using Eto.Forms;
using Rhino;
using Rhino.Commands;
using Rhino.DocObjects;
using Rhino.Geometry;
using Rhino.Input;
using Rhino.Input.Custom;
using Rhino.PlugIns;
using Rhino.UI;
using Command = Rhino.Commands.Command;

[assembly: System.Reflection.AssemblyTitle("Deviation Check")]
[assembly: Guid("b1f5a0c4-6a3d-4d52-9c1e-7f0a2f6e9d31")]
[assembly: PlugInDescription(DescriptionType.Organization, "Local build")]

namespace DeviationCheck
{
  public class DeviationCheckPlugIn : PlugIn
  {
    public static DeviationCheckPlugIn Instance { get; private set; }
    public DeviationCheckPlugIn() { Instance = this; }

    protected override LoadReturnCode OnLoad(ref string errorMessage)
    {
      Panels.RegisterPanel(this, typeof(DeviationPanel), "Deviation", GetType().Assembly, "DeviationCheck.icon.ico", PanelType.PerDoc);
      RhinoDoc.CloseDocument += (s, e) => Session.Close(e.DocumentSerialNumber);
      RhinoDoc.DeleteRhinoObject += (s, e) => { var d = e.TheObject?.Document; if (d != null) Session.Existing(d.RuntimeSerialNumber)?.NoteObjectChanged(e.ObjectId); };
      RhinoDoc.ReplaceRhinoObject += (s, e) => { if (e.Document != null) Session.Existing(e.Document.RuntimeSerialNumber)?.NoteObjectChanged(e.ObjectId); };
      return LoadReturnCode.Success;
    }
  }

  public class DeviationCheckCommand : Command
  {
    public override string EnglishName => "DeviationCheck";
    protected override Result RunCommand(RhinoDoc doc, RunMode mode) { Panels.OpenPanel(typeof(DeviationPanel).GUID); return Result.Success; }
  }

  public class DeviationSetReferenceCommand : Command
  {
    public override string EnglishName => "DeviationSetReference";
    protected override Result RunCommand(RhinoDoc doc, RunMode mode) => Pick.Objects("Select the reference (usually the scan), then press Enter", out var ids) == Result.Success ? Done(doc, ids) : Result.Cancel;
    static Result Done(RhinoDoc doc, List<Guid> ids) { Session.For(doc).SetReference(ids); return Result.Success; }
  }

  public class DeviationSetTestCommand : Command
  {
    public override string EnglishName => "DeviationSetTest";
    protected override Result RunCommand(RhinoDoc doc, RunMode mode) => Pick.Objects("Select the test item (usually the CAD model), then press Enter", out var ids) == Result.Success ? Done(doc, ids) : Result.Cancel;
    static Result Done(RhinoDoc doc, List<Guid> ids) { Session.For(doc).SetTest(ids); return Result.Success; }
  }

  static class Pick
  {
    public static Result Objects(string prompt, out List<Guid> ids)
    {
      ids = new List<Guid>(); var go = new GetObject(); go.SetCommandPrompt(prompt); go.GeometryFilter = ObjectType.Mesh | ObjectType.Brep | ObjectType.Surface | ObjectType.Extrusion | ObjectType.SubD;
      go.SubObjectSelect = false; go.EnablePreSelect(true, true); go.GetMultiple(1, 0); if (go.CommandResult() != Result.Success) return go.CommandResult();
      ids.AddRange(go.Objects().Select(o => o.ObjectId)); return ids.Count > 0 ? Result.Success : Result.Cancel;
    }
  }

  public class DeviationLabelCommand : Command
  {
    public override string EnglishName => "DeviationLabel";
    protected override Result RunCommand(RhinoDoc doc, RunMode mode)
    {
      var s = Session.For(doc); if (!s.Showing) { RhinoApp.WriteLine("Run a comparison first."); return Result.Nothing; }
      while (true)
      {
        var gp = new GetPoint(); gp.SetCommandPrompt("Click the coloured surface to read its deviation. Press Enter when done"); gp.AcceptNothing(true); gp.PermitObjectSnap(false); gp.DynamicDrawColor = System.Drawing.Color.Transparent;
        if (gp.Get() != GetResult.Point) return Result.Success;
        var w = gp.Point2d(); var line = gp.View().ActiveViewport.ClientToWorld(new System.Drawing.Point(w.X, w.Y)); var dir = line.Direction;
        // ClientToWorld runs either way depending on the view, so start from the end nearest the camera.
        var cam = gp.View().ActiveViewport.CameraDirection; var from = line.From; if (dir * cam < 0) { dir = -dir; from = line.To; }
        double t = s.Hit(new Ray3d(from, dir));
        if (t < 0) { RhinoApp.WriteLine("That click missed the coloured surface."); continue; }
        var l = s.AddLabel(from + dir * t); RhinoApp.WriteLine("Deviation {0} {1}", l.Text, s.Units); doc.Views.Redraw();
      }
    }
  }

  public class DeviationClearCommand : Command
  {
    public override string EnglishName => "DeviationClear";
    protected override Result RunCommand(RhinoDoc doc, RunMode mode) { Session.For(doc).Reset(); return Result.Success; }
  }

  /// <summary>Rhino's own text colours, so drawn text stays readable in light and dark themes.</summary>
  static class Ink
  {
    static Color Of(Rhino.ApplicationSettings.PaintColor c) { var k = Rhino.ApplicationSettings.AppearanceSettings.GetPaintColor(c); return Color.FromArgb(k.R, k.G, k.B); }
    public static Color Text => Of(Rhino.ApplicationSettings.PaintColor.TextEnabled);
    public static Color Dim => Of(Rhino.ApplicationSettings.PaintColor.TextDisabled);
  }

  /// <summary>Vertical colour bar. The middle band sits between the two tolerance marks.</summary>
  sealed class ColorBar : Drawable
  {
    public Func<ColorScale> Scale;
    public ColorBar() { Size = new Size(84, 186); Paint += OnPaint; }
    void OnPaint(object sender, PaintEventArgs e)
    {
      var s = Scale?.Invoke(); if (s == null) return; var g = e.Graphics; const int w = 26; float top = 8, h = Height - 16;
      // Fixed layout: 10% beyond, 30% blend, 20% middle, 30% blend, 10% beyond, so labels never collide.
      double At(double f) => f < 0.1 ? s.Upper * 1.0001 + 1e-9 : f < 0.4 ? s.Upper + (s.Tol - s.Upper) * (f - 0.1) / 0.3 : f < 0.6 ? 0 : f < 0.9 ? -s.Tol + (s.Lower + s.Tol) * (f - 0.6) / 0.3 : s.Lower * 1.0001 - 1e-9;
      for (int y = 0; y < (int)h; y++) { var c = s.For(At(y / h)); g.FillRectangle(Color.FromArgb(c.r, c.g, c.b), 0, top + y, w, 1.6f); }
      g.DrawRectangle(Color.FromArgb(120, 120, 120), 0, top, w, h);
      void Mark(double f, double v) { float y = top + (float)f * h; g.DrawLine(Ink.Text, w, y, w + 5, y); g.DrawText(SystemFonts.Default(), Ink.Text, w + 8, y - 8, v.ToString("+0.###;-0.###;0")); }
      Mark(0.1, s.Upper); Mark(0.4, s.Tol); Mark(0.6, -s.Tol); Mark(0.9, s.Lower);
    }
  }

  /// <summary>Both results at a glance, each with a bar showing below, within and above tolerance. The coloured one is marked.</summary>
  sealed class Headline : Drawable
  {
    public Func<(Stats Model, Stats Scan, ColorScale Scale, bool ModelShown)> Data;
    public Headline() { Size = new Size(230, 108); Paint += OnPaint; }
    void OnPaint(object sender, PaintEventArgs e)
    {
      var d = Data(); var g = e.Graphics; if (d.Model == null || d.Scan == null) { g.DrawText(SystemFonts.Default(), Ink.Dim, 0, 40, "Results appear here after Compare."); return; }
      Row(g, 0, d.Model, "Model accurate", d.ModelShown, d.Scale); Row(g, 54, d.Scan, "Scan covered by model", !d.ModelShown, d.Scale);
    }
    void Row(Graphics g, float y, Stats r, string text, bool shown, ColorScale k)
    {
      g.DrawText(SystemFonts.Bold(16), Ink.Text, 0, y, r.InPct.ToString("0.0") + "%"); g.DrawText(shown ? SystemFonts.Bold() : SystemFonts.Default(), shown ? Ink.Text : Ink.Dim, 86, y + 8, text);
      float x = 0, w = Width - 2; void Bar(double pct, (int r, int g, int b) c) { float q = (float)(w * pct / 100); g.FillRectangle(Color.FromArgb(c.r, c.g, c.b), x, y + 32, q, 10); x += q; }
      Bar(r.BelowPct, k.Bottom); Bar(r.InPct, k.Middle); Bar(r.AbovePct, k.Top); g.DrawRectangle(Color.FromArgb(120, 120, 120), 0, y + 32, w, 10);
    }
  }

  [Guid("6c0b7f3e-91d4-4c0b-8d7a-2f4e5b8a1c60")]
  public class DeviationPanel : Panel, IPanel
  {
    readonly uint _serial; CancellationTokenSource _cts; bool _loading;
    readonly Label _refText = Text(), _testText = Text(), _status = new Label { Wrap = WrapMode.Word };
    static readonly string[] Rows = { "Median", "95% within", "RMS", "Highest", "Lowest", "Above tolerance", "Below tolerance", "Past color range", "No reference data", "Points", "Meshing error" };
    readonly Label[] _vals = Rows.Select(_ => new Label { Text = "\u2013", TextAlignment = TextAlignment.Right }).ToArray(); readonly Label _detail = new Label { Font = SystemFonts.Bold() }; readonly Label _rangeName = new Label { Text = "Past color range" };
    readonly TextBox _tol = Box(), _up = Box(), _lo = Box(); readonly DropDown _side = new DropDown();
    readonly ColorPicker _cTop = new ColorPicker { Width = 44 }, _cMid = new ColorPicker { Width = 44 }, _cLow = new ColorPicker { Width = 44 }, _cFarTop = new ColorPicker { Width = 44 }, _cFarLow = new ColorPicker { Width = 44 }, _cNone = new ColorPicker { Width = 44 };
    readonly CheckBox _dark = new CheckBox { Text = "Use separate colors past the limits", ToolTip = "On: anything past the top or lower limit gets its own color. Off: it keeps the top or lower color." };
    readonly CheckBox _near = new CheckBox { Text = "Single shape: leave out far points", ToolTip = "Use this when the test item is one shape of a larger part. Points past the color limits are left out of the percentages and counted separately." };
    readonly CheckBox _minmax = new CheckBox { Text = "Label highest and lowest" }, _orig = new CheckBox { Text = "Show original objects" }, _flip = new CheckBox { Text = "Swap + and \u2212", ToolTip = "Use this if an open surface or scan faces the wrong way." };
    readonly Button _compare = new Button { Text = "Compare" }, _cancel = new Button { Text = "Cancel", Enabled = false }, _exit = new Button { Text = "Exit color view", Enabled = false }; readonly ProgressBar _bar = new ProgressBar { MaxValue = 100, Height = 6, Visible = false }; readonly ColorBar _legend = new ColorBar(); readonly Headline _head = new Headline();

    static Label Text() => new Label { VerticalAlignment = VerticalAlignment.Center, Wrap = WrapMode.None }; static TextBox Box() => new TextBox { Width = 58 };
    Session S => Session.For(RhinoDoc.FromRuntimeSerialNumber(_serial));
    static Control V(string t) => new Label { Text = t, VerticalAlignment = VerticalAlignment.Center };

    public DeviationPanel(uint documentSerialNumber)
    {
      _serial = documentSerialNumber; var s = S; _legend.Scale = () => S?.Scale; _head.Data = () => (S?.ModelStats, S?.ScanStats, S?.Scale, S?.Side == Side.ColorTest);
      _side.Items.Add("Color the scan"); _side.Items.Add("Color the model"); _side.ToolTip = "Color the model to see where it is off. Color the scan to see what the model is missing.";
      Button B(string text, Action a, string tip = null) { var b = new Button { Text = text, ToolTip = tip }; b.Click += (o, e) => Guard(a); return b; }
      void Run(string cmd) => RhinoApp.RunScript(_serial, cmd, false);
      _compare.Click += (o, e) => Compute(); _cancel.Click += (o, e) => _cts?.Cancel(); _exit.Click += (o, e) => Guard(() => S.SetVisible(!S.Showing));
      foreach (var t in new[] { _tol, _up, _lo }) t.KeyDown += (o, e) => { if (e.Key == Keys.Enter) { e.Handled = true; Guard(Apply); } };
      foreach (var c in new[] { _cTop, _cMid, _cLow, _cFarTop, _cFarLow, _cNone }) c.ValueChanged += (o, e) => { if (!_loading) Guard(Apply); };
      _dark.CheckedChanged += (o, e) => { if (!_loading) Guard(Apply); };
      _side.SelectedIndexChanged += (o, e) => { if (_loading) return; S.Side = _side.SelectedIndex == 0 ? Side.ColorReference : Side.ColorTest; if (S.Showing) Compute(); else S.DropHidden(); };
      _near.CheckedChanged += (o, e) => Set(() => S.NearbyOnly = _near.Checked == true); _minmax.CheckedChanged += (o, e) => Set(() => S.ShowMinMax = _minmax.Checked == true); _flip.CheckedChanged += (o, e) => Set(() => S.FlipSign = _flip.Checked == true);
      _orig.CheckedChanged += (o, e) => { if (_loading) return; S.HideOriginals = _orig.Checked != true; S.Doc.Views.Redraw(); };

      GroupBox G(string title, Control c) => new GroupBox { Text = title, Padding = 8, Content = c };
      TableLayout T(params TableRow[] rows) { var t = new TableLayout { Spacing = new Size(6, 6) }; foreach (var r in rows) t.Rows.Add(r); return t; }
      TableRow R(params Control[] c) { var r = new TableRow(); foreach (var x in c) r.Cells.Add(new TableCell(x)); r.Cells.Add(new TableCell(null, true)); return r; }
      TableLayout H(params Control[] c) => T(R(c));

      var pick = T(R(V("Reference"), B("Pick", () => Run("_DeviationSetReference")), _refText), R(V("Test item"), B("Pick", () => Run("_DeviationSetTest")), _testText));
      var objects = T(new TableRow(pick), new TableRow(H(B("Use visible objects", () => { var m = S.UseVisible(); if (m != null) Say(m); }, "Visible meshes become the reference. Visible surfaces, solids and SubDs become the test item."))));
      var grid = T(R(V("Tolerance \u00b1"), _tol), R(V("Past top"), null, _cFarTop), R(V("Top"), _up, _cTop), R(V("Middle"), V("in tolerance"), _cMid), R(V("Lower"), _lo, _cLow), R(V("Past lower"), null, _cFarLow), R(V("No reference data"), null, _cNone)); grid.Rows.Add(new TableRow { ScaleHeight = true });
      var ranges = T(new TableRow(H(_legend, grid)), new TableRow(_dark),
        new TableRow(H(B("Apply", Apply), B("Limits = 5\u00d7", () => { if (Num(_tol, out double t) && t > 0) { _up.Text = F(5 * t); _lo.Text = F(-5 * t); Apply(); } }, "Set both limits to 5 times the tolerance"), B("Reset", () => { var d = new ColorScale(); d.Tol = S.Scale.Tol; d.Upper = 5 * d.Tol; d.Lower = -d.Upper; S.Scale = d; Changed(); }, "Default colours, with limits at 5 times the tolerance"))));
      var stats = new TableLayout { Spacing = new Size(10, 3) };
      for (int i = 0; i < Rows.Length; i++) stats.Rows.Add(new TableRow(new TableCell(i == 7 ? _rangeName : new Label { Text = Rows[i] }), new TableCell(_vals[i]), new TableCell(null, true)));

      var l = new TableLayout { Padding = 8, Spacing = new Size(6, 8) };
      foreach (var c in new Control[] {
        G("Objects", objects),
        G("Color ranges", ranges),
        T(new TableRow(new TableCell(V("View")), new TableCell(_side, true))),
        H(_compare, _cancel, _exit), _bar, _status,
        G("Results", T(new TableRow(_head), new TableRow(_detail), new TableRow(stats), new TableRow(H(B("Label a point", () => Run("_DeviationLabel")), B("Worst point", () => { if (!S.GoToWorst()) Say("Press Compare or Show colors first."); }, "Zoom to the largest deviation"))), new TableRow(H(B("Clear labels", () => { S.Labels.Clear(); S.Doc.Views.Redraw(); }), B("Clear results", () => S.Reset()))))),
        G("Options", T(new TableRow(_near), new TableRow(_minmax), new TableRow(_orig), new TableRow(_flip))) }) l.Rows.Add(new TableRow(c));
      l.Rows.Add(new TableRow { ScaleHeight = true });
      Content = new Scrollable { Content = l, Border = BorderType.None, ExpandContentWidth = true, ExpandContentHeight = true };
      s.Changed += Refresh; Refresh();
    }

    void Guard(Action a) { try { a(); } catch (Exception ex) { Say(ex.Message); } }
    void Set(Action a) { if (_loading) return; a(); Guard(S.Recolor); }
    void Say(string t) => _status.Text = t;
    static string F(double d) => d.ToString("0.######");
    static bool Num(TextBox b, out double v) => double.TryParse(b.Text, out v);
    static (int, int, int) C(ColorPicker p) => (p.Value.Rb, p.Value.Gb, p.Value.Bb);
    static Color C((int r, int g, int b) c) => Color.FromArgb(c.r, c.g, c.b);

    bool Read()
    {
      if (!Num(_tol, out double t) || !(t > 0)) { Say("Tolerance must be greater than zero."); return false; }
      if (!Num(_up, out double u) || !Num(_lo, out double lo)) { Say("The top and lower limits must be numbers."); return false; }
      lo = -Math.Abs(lo); if (t != S.Scale.Tol && u == S.Scale.Upper && lo == S.Scale.Lower && Math.Abs(u - 5 * S.Scale.Tol) < 1e-9 * u && Math.Abs(lo + u) < 1e-9 * u) { u = 5 * t; lo = -u; } // limits still at 5 times: keep them there
      if (u <= t || lo >= -t) { Say("The limits must be further out than the tolerance."); return false; }
      S.Scale = new ColorScale { Tol = t, Upper = u, Lower = lo, DarkBeyond = _dark.Checked == true, Top = C(_cTop), Middle = C(_cMid), Bottom = C(_cLow), BeyondTop = C(_cFarTop), BeyondBottom = C(_cFarLow), Unverified = C(_cNone) }; return true;
    }
    void Apply() { if (!S.Busy && Read()) Changed(); }
    void Changed() { Prefs.Save(S.Scale, RhinoMath.UnitScale(UnitSystem.Millimeters, S.Doc.ModelUnitSystem)); if (S.Showing) Compute(false); else S.DropHidden(); }

    async void Compute(bool read = true)
    {
      var s = S; if (s == null || s.Busy || (read && !Read())) return;
      _cts = new CancellationTokenSource(); _compare.Enabled = false; _cancel.Enabled = true; _bar.Visible = true;
      try
      {
        await s.Compute((m, f) => Application.Instance.AsyncInvoke(() => { if (s.Busy) { Say(m + "..."); _bar.Value = (int)(100 * f); } }), _cts.Token);
        Say("Done in " + s.Timing + ".");
      }
      catch (OperationCanceledException) { Say("Cancelled."); }
      catch (AggregateException ex) when (ex.Flatten().InnerExceptions.All(x => x is OperationCanceledException)) { Say("Cancelled."); }
      catch (Exception ex) { Say("Could not compare: " + ex.Message); RhinoApp.WriteLine("DeviationCheck: " + ex); }
      finally { _compare.Enabled = true; _cancel.Enabled = false; _bar.Value = 0; _bar.Visible = false; }
    }

    string Describe(List<Guid> ids)
    {
      if (ids.Count == 0) return "none picked"; if (ids.Count > 1) return ids.Count + " objects";
      var o = S.Doc.Objects.FindId(ids[0]); return o == null ? "deleted" : string.IsNullOrEmpty(o.Name) ? o.ShortDescription(false) : o.Name;
    }

    void Refresh()
    {
      var s = S; if (s == null) return; _loading = true;
      try
      {
        _exit.Enabled = s.Parts != null && !s.Busy; _exit.Text = s.Parts != null && !s.Showing ? "Show colors" : "Exit color view";
        _exit.ToolTip = s.Showing ? "Hide the colors and labels and show your normal objects again" : "Bring the colors back without measuring again";
        var k = s.Scale; _refText.Text = Describe(s.RefIds); _testText.Text = Describe(s.TestIds); _tol.Text = F(k.Tol); _up.Text = F(k.Upper); _lo.Text = F(k.Lower); _side.SelectedIndex = s.Side == Side.ColorReference ? 0 : 1;
        _cTop.Value = C(k.Top); _cMid.Value = C(k.Middle); _cLow.Value = C(k.Bottom); _cFarTop.Value = C(k.BeyondTop); _cFarLow.Value = C(k.BeyondBottom); _cNone.Value = C(k.Unverified); _cFarTop.Enabled = _cFarLow.Enabled = k.DarkBeyond; _dark.Checked = k.DarkBeyond;
        _near.Checked = s.NearbyOnly; _minmax.Checked = s.ShowMinMax; _orig.Checked = !s.HideOriginals; _flip.Checked = s.FlipSign;
        _detail.Text = s.Side == Side.ColorTest ? "Details for the model" : "Details for the scan";
        var r = s.Stats; string u = " " + s.Units; _rangeName.Text = s.NearbyOnly ? "Far points left out" : "Past color range";
        var v = r == null ? null : new[] { r.Median.ToString("0.0000") + u, r.P95.ToString("0.0000") + u, r.Rms.ToString("0.0000") + u, s.Format(r.Max) + u, s.Format(r.Min) + u, r.AbovePct.ToString("0.0") + "%", r.BelowPct.ToString("0.0") + "%", r.OutOfRangePct.ToString("0.0") + "%",
          s.Side == Side.ColorReference ? "not applicable" : r.UnverifiedPct.ToString("0.0") + "%" + (r.Unverified > 0 ? $" (up to {r.MaxUnverified:0.00}{u})" : ""), r.Points.ToString("N0"), s.MeshError > 0 ? "about " + s.MeshError.ToString("0.0000") + u : "none" };
        for (int i = 0; i < _vals.Length; i++) _vals[i].Text = v == null ? "\u2013" : v[i];
        if (s.Stale) Say("An object has changed. Press Compare to update.");
      }
      finally { _loading = false; _legend.Invalidate(); _head.Invalidate(); }
    }

    public void PanelShown(uint documentSerialNumber, ShowPanelReason reason) => Refresh();
    public void PanelHidden(uint documentSerialNumber, ShowPanelReason reason) { }
    public void PanelClosing(uint documentSerialNumber, bool onCloseDocument) { _cts?.Cancel(); var s = Session.Existing(_serial); if (s != null) { s.Changed -= Refresh; if (!onCloseDocument) s.Hide(); } }
  }
}
