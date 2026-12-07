using TrueStep.Math;

namespace TrueStep.Nav;

/// <summary>
/// Deterministic any-angle pathfinder built on <see cref="ClearanceGrid"/>.
/// Combines precomputed per-radius connected-component reachability (<see cref="Joined"/>),
/// optional macro-region corridor heuristics (<see cref="IRegionGraph"/>), Lazy Theta* weighted A*
/// with deterministic cell-index tie-breaking, hopeless-search early exit (<c>Hope</c>), exact
/// distance-field raymarching, and <c>Taut</c> boundary-hugging string pulling.
/// </summary>
public sealed partial class ClearanceNavigator
{
    const double Diag = 1.4142135623730951;
    static readonly int[] Dx = { 1, -1, 0, 0, 1, 1, -1, -1 };
    static readonly int[] Dz = { 0, 0, 1, -1, 1, -1, 1, -1 };
    static readonly double[] NearestInReaches = { 6.0, 15.0, 30.0, 60.0 };
    static readonly double[] NearestInRegionReaches = { 4.0, 10.0, 30.0 };

    /// <summary>Underlying clearance field.</summary>
    public ClearanceGrid Grid { get; }

    /// <summary>Optional macro region graph for corridor guidance.</summary>
    public IRegionGraph? RegionGraph { get; }

    /// <summary>Optional diagnostics recorder (leave null in production for zero overhead).</summary>
    public NavRecorder? Recorder { get; set; }

    /// <summary>Configuration shortcuts from <see cref="Grid"/>.</summary>
    public NavConfig Config => Grid.Config;

    /// <summary>Cell budget charged to the last <see cref="FindPath"/> call (invariant under hopeless-search early exit).</summary>
    public int Opened => _opened;

    /// <summary>True if the last <see cref="FindPath"/> stopped short because the goal was sealed off.</summary>
    public bool LastPathShort { get; private set; }

    /// <summary>Diagnostic reason if the last <see cref="FindPath"/> returned empty or stopped short.</summary>
    public string LastWhy { get; private set; } = "";

    /// <summary>Running telemetry count of searches executed.</summary>
    public long SearchesRun { get; private set; }

    /// <summary>Running telemetry count of cells actually expanded.</summary>
    public long CellsWorked { get; private set; }

    int _opened;
    int _worked;

    readonly int[][] _areas;

    // Reusable A* / flood scratch buffers (generation-stamped, zero per-search allocations).
    float[]? _g;
    int[]? _came;
    int[]? _gen;
    byte[]? _closed;
    int _curGen;

    // Optional macro corridor state
    bool[]? _allowed;
    int[]? _chainPos;
    readonly List<Vec2D> _portal = new();
    readonly List<Vec2D> _portalA = new();
    readonly List<Vec2D> _portalB = new();
    readonly List<double> _rest = new();
    bool _corridor;

    // Deterministic binary min-heap (ties broken by cell index)
    int[] _heapItems = new int[256];
    double[] _heapKeys = new double[256];
    int _heapCount;

    readonly List<int> _cells = new();

    /// <summary>Creates a navigator over <paramref name="grid"/> with an optional <paramref name="regionGraph"/>.</summary>
    public ClearanceNavigator(ClearanceGrid grid, IRegionGraph? regionGraph = null)
    {
        Grid = grid ?? throw new ArgumentNullException(nameof(grid));
        RegionGraph = regionGraph;
        _areas = new int[Config.AreaBodyRadii.Length][];
    }

    /// <summary>Precomputes connected-component reachability areas and allocates scratch buffers up front (e.g. during loading).</summary>
    public void Prepare()
    {
        for (int cls = 0; cls < Config.AreaBodyRadii.Length; cls++)
        {
            Area(0, cls);
        }
        Fresh();
    }

    /// <summary>
    /// Returns whether a body of <paramref name="radius"/> can walk from <paramref name="a"/> to within
    /// <paramref name="slack"/> metres of <paramref name="b"/> on the static land alone (O(1) via precomputed areas).
    /// </summary>
    public bool Joined(Vec2D a, Vec2D b, double radius, double slack = 0.0)
    {
        int cls = ClassOf(radius);
        int ca = Grid.CellAt(a);
        if (ca < 0)
        {
            return false;
        }
        int la = Area(ca, cls);
        if (la < 0)
        {
            int nearA = Nearest(a, ClearanceGrid.AnyTeam, Config.AreaBodyRadii[cls], 2.0);
            la = Area(nearA, cls);
        }
        if (la < 0)
        {
            return false;
        }

        double reach = slack + Grid.Cell;
        int ix0 = DetMath.Max(0, DetMath.ToInt32Trunc(DetMath.Floor((b.X - reach - Grid.X0) / Grid.Cell)));
        int ix1 = DetMath.Min(Grid.Nx - 1, DetMath.ToInt32Trunc(DetMath.Floor((b.X + reach - Grid.X0) / Grid.Cell)));
        int iz0 = DetMath.Max(0, DetMath.ToInt32Trunc(DetMath.Floor((b.Y - reach - Grid.Z0) / Grid.Cell)));
        int iz1 = DetMath.Min(Grid.Nz - 1, DetMath.ToInt32Trunc(DetMath.Floor((b.Y + reach - Grid.Z0) / Grid.Cell)));
        for (int iz = iz0; iz <= iz1; iz++)
        {
            double pz = Grid.Z0 + (iz + 0.5) * Grid.Cell;
            int row = iz * Grid.Nx;
            for (int ix = ix0; ix <= ix1; ix++)
            {
                int c = row + ix;
                if (Area(c, cls) == la && new Vec2D(Grid.X0 + (ix + 0.5) * Grid.Cell, pz).DistanceTo(b) <= reach)
                {
                    return true;
                }
            }
        }
        return false;
    }

    /// <summary>
    /// Exact continuous line-of-sight check: returns <see langword="true"/> if a body of <paramref name="radius"/>
    /// (plus <paramref name="margin"/>) can move straight from <paramref name="a"/> to <paramref name="b"/> without
    /// clipping any obstacle or impassable land.
    /// </summary>
    public bool Straight(
        Vec2D a,
        Vec2D b,
        double radius,
        IReadOnlyList<DynamicObstacle>? obstacles = null,
        long team = ClearanceGrid.AnyTeam,
        bool heavy = false,
        double margin = 0.0)
    {
        Grid.PrepareQuery(obstacles, team, Recorder);
        int ca = Grid.CellAt(a);
        int cb = Grid.CellAt(b);
        bool wet = (ca >= 0 && Grid._water[ca] == (byte)TerrainTag.BridgedWater) ||
                   (cb >= 0 && Grid._water[cb] == (byte)TerrainTag.BridgedWater);
        return Clear(a, b, team, radius + margin, heavy, wet, maxCostPerMetre: 0.0, exact: true);
    }

    /// <summary>
    /// Plans a smooth, obstacle-hugging any-angle path from <paramref name="from"/> to <paramref name="to"/>
    /// for a circular body of <paramref name="radius"/>. Returns an empty list if no path exists.
    /// </summary>
    public List<Vec2D> FindPath(
        Vec2D from,
        Vec2D to,
        double radius,
        IReadOnlyList<DynamicObstacle>? obstacles = null,
        long team = ClearanceGrid.AnyTeam,
        bool heavy = false,
        bool[]? closedRegions = null)
    {
        var output = new List<Vec2D>();
        LastWhy = "";
        LastPathShort = false;
        _opened = 0;
        _worked = 0;

        int regFrom = Grid.Source.RegionAt(from);
        int regTo = Grid.Source.RegionAt(to);
        if (regFrom < 0 || regTo < 0)
        {
            LastWhy = "off the map";
            return output;
        }

        Grid.PrepareQuery(obstacles, team, Recorder);
        int start = Nearest(from, team, radius, 3.0);
        int goal = Nearest(to, team, radius, 6.0);
        if (start < 0 || goal < 0)
        {
            LastWhy = start < 0 ? "no room for body near start" : "no room for body near goal";
            return output;
        }

        bool reached = true;
        int cls = ClassOf(radius);
        int home = Area(start, cls);
        if (home != Area(goal, cls))
        {
            goal = NearestIn(to, home, cls, team, radius);
            reached = false;
            LastPathShort = true;
            LastWhy = "goal sealed off from start area; routing as near as reachable";
            if (goal < 0)
            {
                LastWhy = "goal sealed off and nothing in start area within 60 m";
                return output;
            }
        }

        List<int>? chain = null;
        bool barrierCut = false;
        bool toBarrier = false;
        if (RegionGraph is not null)
        {
            chain = RegionGraph.FindRegionChain(regFrom, Grid._region[goal], team, heavy, closedRegions);
            if (chain.Count == 0)
            {
                LastWhy = $"no region chain from {regFrom} to {Grid._region[goal]}";
                return output;
            }

            if (Grid._barriersActive && Grid.Barriers is not null)
            {
                for (int k = 0; k + 1 < chain.Count; k++)
                {
                    if (Grid.Barriers.BarrierBlocksEdge(chain[k], chain[k + 1], team))
                    {
                        var (_, _, mid) = RegionGraph.GetPortal(chain[k], chain[k + 1]);
                        int near = NearestInRegion(mid, chain[k], home, cls, team, radius);
                        chain = chain.GetRange(0, k + 1);
                        barrierCut = true;
                        if (near >= 0)
                        {
                            goal = near;
                            toBarrier = true;
                            LastWhy = "blocked by team barrier; routing to near side";
                        }
                        break;
                    }
                }
            }
        }

        // Fast land-only cache when no team barriers, dynamic obstacles, or closed regions apply
        bool cacheable = !Grid._barriersActive && !Grid._withBuilt && closedRegions is null && !NoHope;
        double wade = Grid.Source.WadeSpeedMultiplier;
        WayKey wayKey = cacheable ? MakeWayKey(from, to, radius, heavy) : default;
        if (cacheable && _keptWays.TryGetValue(wayKey, out var kept) &&
            kept.Start == start && kept.Goal == goal && kept.Wade == wade && SameChain(kept.Chain, chain))
        {
            KeptWays++;
            _opened = kept.Opened;
            _worked = 0;
            return new List<Vec2D>(kept.Way);
        }

        bool wet = Grid._water[start] == (byte)TerrainTag.BridgedWater || Grid._water[goal] == (byte)TerrainTag.BridgedWater;
        int end;
        CellKey cellKey = cacheable && Recorder is null ? new CellKey(start, goal, BitConverter.DoubleToInt64Bits(radius), heavy) : default;
        if (cacheable && Recorder is null && _keptCells.TryGetValue(cellKey, out var kc) &&
            kc.Wade == wade && SameChain(kc.Chain, chain))
        {
            end = kc.End;
            _opened = kc.Opened;
            _worked = 0;
            if (end < 0)
            {
                LastWhy = "cached search found no path";
                return output;
            }
            _cells.Clear();
            _cells.AddRange(kc.Cells);
        }
        else
        {
            bool[]? allowed = null;
            if (chain is not null && RegionGraph is not null)
            {
                BuildCorridor(chain, goal, closedRegions);
                _corridor = true;
                allowed = _allowed;
            }
            else if (closedRegions is not null)
            {
                allowed = BuildOpenRegionsMask(closedRegions);
                _corridor = false;
            }
            else
            {
                _corridor = false;
            }

            end = Search(start, goal, team, radius, heavy, wet, double.PositiveInfinity, allowed, anyAngle: true, hope: HopeWay);
            Counted();
            _corridor = false;

            Recorder?.Searches.Add(new NavSearchRecord(
                Recorder.Tick, from, to, team, radius, _worked,
                reached && end == goal && !toBarrier, barrierCut, !reached, LastWhy, Recorder.Caller));

            if (end < 0)
            {
                if (cacheable && Recorder is null)
                {
                    if (_keptCells.Count >= Config.MaxCachedPaths)
                    {
                        _keptCells.Clear();
                    }
                    _keptCells[cellKey] = new KeptCells
                    {
                        End = -1,
                        Opened = _opened,
                        Wade = wade,
                        Chain = chain?.ToArray() ?? Array.Empty<int>(),
                        Cells = Array.Empty<int>(),
                    };
                }
                LastWhy = "grid search found no path";
                return output;
            }

            _cells.Clear();
            for (int c = end; c >= 0; c = _came![c])
            {
                _cells.Add(c);
            }
            _cells.Reverse();

            if (cacheable && Recorder is null)
            {
                if (_keptCells.Count >= Config.MaxCachedPaths)
                {
                    _keptCells.Clear();
                }
                _keptCells[cellKey] = new KeptCells
                {
                    End = end,
                    Opened = _opened,
                    Wade = wade,
                    Chain = chain?.ToArray() ?? Array.Empty<int>(),
                    Cells = _cells.ToArray(),
                };
            }
        }

        Vec2D lastPt = reached && end == goal && !toBarrier ? to : Grid.Center(end);
        output.Add(from);
        for (int i = 1; i < _cells.Count - 1; i++)
        {
            output.Add(Grid.Center(_cells[i]));
        }
        output.Add(lastPt);

        double dearest = 0.0;
        for (int i = 0; i < _cells.Count; i++)
        {
            int c = _cells[i];
            dearest = DetMath.Max(dearest, Grid.StepCostPerMetre(c, heavy, wet || c == goal));
        }

        output = Taut(output, team, radius + Config.CellSlack, heavy, wet, dearest, exact: false, Config.TautRounds);
        output = Taut(output, team, radius, heavy, wet, dearest, exact: true, rounds: 1);

        if (cacheable)
        {
            if (_keptWays.Count >= Config.MaxCachedPaths)
            {
                _keptWays.Clear();
            }
            _keptWays[wayKey] = new KeptWay
            {
                Start = start,
                Goal = goal,
                Opened = _opened,
                Wade = wade,
                Chain = chain?.ToArray() ?? Array.Empty<int>(),
                Way = output.ToArray(),
            };
        }

        return output;
    }

    /// <summary>
    /// Computes the true walk distance for a body of <paramref name="radius"/> from <paramref name="a"/> to within
    /// <paramref name="slack"/> metres of <paramref name="b"/> (bounded by <paramref name="maxDistance"/>; returns
    /// <see cref="double.PositiveInfinity"/> if unreachable or farther than <paramref name="maxDistance"/>).
    /// </summary>
    public double PathLength(
        Vec2D a,
        Vec2D b,
        double maxDistance,
        double radius,
        double slack = 0.0,
        IReadOnlyList<DynamicObstacle>? obstacles = null,
        long team = ClearanceGrid.AnyTeam,
        bool heavy = false)
    {
        double straightDist = a.DistanceTo(b);
        if (straightDist - slack > maxDistance)
        {
            return double.PositiveInfinity;
        }
        if (Straight(a, b, DetMath.Min(radius, 0.3), obstacles, team, heavy))
        {
            return DetMath.Max(0.0, straightDist - slack);
        }
        if (!Joined(a, b, radius, slack))
        {
            return double.PositiveInfinity;
        }

        int start = Nearest(a, team, radius, 2.0);
        int goal = Grid.CellAt(b);
        if (start < 0 || goal < 0)
        {
            return double.PositiveInfinity;
        }

        double wade = Grid.Source.WadeSpeedMultiplier;
        int hope = !Grid._barriersActive && !Grid._withBuilt && wade > 0.0 && double.IsFinite(wade) ? HopeWalk : HopeNone;
        int end = Search(start, goal, team, radius, heavy, wet: false, maxDistance + slack + Grid.Cell, allowed: null, anyAngle: false, hope: hope);
        Counted();
        return end == goal ? DetMath.Max(0.0, (double)_g![goal] - slack) : double.PositiveInfinity;
    }

    /// <summary>
    /// Runs a bounded Dijkstra flood outward from <paramref name="from"/> up to <paramref name="maxDistance"/> metres.
    /// Query individual destinations afterwards with <see cref="ReachedDistance"/>.
    /// </summary>
    public bool Flood(
        Vec2D from,
        double maxDistance,
        double radius,
        IReadOnlyList<DynamicObstacle>? obstacles = null,
        long team = ClearanceGrid.AnyTeam,
        bool heavy = false)
    {
        Grid.PrepareQuery(obstacles, team, Recorder);
        int start = Nearest(from, team, radius, 2.0);
        if (start < 0)
        {
            Fresh();
            return false;
        }
        Search(start, -1, team, radius, heavy, wet: false, maxDistance, allowed: null, anyAngle: false, hope: HopeNone);
        Counted();
        return true;
    }

    /// <summary>After <see cref="Flood"/>, returns the walk distance to within <paramref name="slack"/> metres of <paramref name="point"/>.</summary>
    public double ReachedDistance(Vec2D point, double slack = 0.0)
    {
        double best = double.PositiveInfinity;
        double reach = slack + Grid.Cell;
        int ix0 = DetMath.Max(0, DetMath.ToInt32Trunc(DetMath.Floor((point.X - reach - Grid.X0) / Grid.Cell)));
        int ix1 = DetMath.Min(Grid.Nx - 1, DetMath.ToInt32Trunc(DetMath.Floor((point.X + reach - Grid.X0) / Grid.Cell)));
        int iz0 = DetMath.Max(0, DetMath.ToInt32Trunc(DetMath.Floor((point.Y - reach - Grid.Z0) / Grid.Cell)));
        int iz1 = DetMath.Min(Grid.Nz - 1, DetMath.ToInt32Trunc(DetMath.Floor((point.Y + reach - Grid.Z0) / Grid.Cell)));
        for (int iz = iz0; iz <= iz1; iz++)
        {
            double pz = Grid.Z0 + (iz + 0.5) * Grid.Cell;
            int row = iz * Grid.Nx;
            for (int ix = ix0; ix <= ix1; ix++)
            {
                double g = G(row + ix);
                if (double.IsPositiveInfinity(g))
                {
                    continue;
                }
                double rest = DetMath.Max(0.0, new Vec2D(Grid.X0 + (ix + 0.5) * Grid.Cell, pz).DistanceTo(point) - slack);
                best = DetMath.Min(best, g + rest);
            }
        }
        return best;
    }

    /// <summary>Euclidean polyline length of <paramref name="waypoints"/>.</summary>
    public static double PolylineLength(IReadOnlyList<Vec2D> waypoints)
    {
        double total = 0.0;
        for (int i = 1; i < waypoints.Count; i++)
        {
            total += waypoints[i - 1].DistanceTo(waypoints[i]);
        }
        return total;
    }

    void Counted()
    {
        SearchesRun++;
        CellsWorked += _worked;
    }

    // --- Connected-component reachability areas -------------------------------------------------------------

    int ClassOf(double radius)
    {
        double[] radii = Config.AreaBodyRadii;
        int k = 0;
        while (k + 1 < radii.Length && radii[k + 1] <= radius + 1e-9)
        {
            k++;
        }
        return k;
    }

    int Area(int cell, int cls)
    {
        int[]? lab = _areas[cls];
        if (lab is null)
        {
            lab = _areas[cls] = new int[Grid.CellCount];
            Array.Fill(lab, -1);
            double need = Config.AreaBodyRadii[cls];
            var queue = new Queue<int>();
            int next = 0;
            int nx = Grid.Nx;
            int nz = Grid.Nz;
            bool Fits(int q) => Grid._land[q] >= need && Grid._region[q] >= 0;

            for (int c0 = 0; c0 < lab.Length; c0++)
            {
                if (lab[c0] >= 0 || !Fits(c0))
                {
                    continue;
                }
                lab[c0] = next;
                queue.Enqueue(c0);
                while (queue.Count > 0)
                {
                    int cur = queue.Dequeue();
                    int cx = cur % nx;
                    int cz = cur / nx;
                    for (int k = 0; k < 8; k++)
                    {
                        int x = cx + Dx[k];
                        int z = cz + Dz[k];
                        if (x < 0 || z < 0 || x >= nx || z >= nz)
                        {
                            continue;
                        }
                        int nb = z * nx + x;
                        if (lab[nb] >= 0 || !Fits(nb) || (k >= 4 && (!Fits(z * nx + cx) || !Fits(cz * nx + x))))
                        {
                            continue;
                        }
                        lab[nb] = next;
                        queue.Enqueue(nb);
                    }
                }
                next++;
            }
        }
        return cell >= 0 ? lab[cell] : -1;
    }

    int Nearest(Vec2D p, long team, double radius, double reach)
    {
        int c0 = Grid.CellAt(p);
        if (c0 >= 0 && Grid.Room(c0, team) >= radius)
        {
            return c0;
        }
        int best = -1;
        double bestD = double.PositiveInfinity;
        int ix0 = DetMath.Max(0, DetMath.ToInt32Trunc(DetMath.Floor((p.X - reach - Grid.X0) / Grid.Cell)));
        int ix1 = DetMath.Min(Grid.Nx - 1, DetMath.ToInt32Trunc(DetMath.Floor((p.X + reach - Grid.X0) / Grid.Cell)));
        int iz0 = DetMath.Max(0, DetMath.ToInt32Trunc(DetMath.Floor((p.Y - reach - Grid.Z0) / Grid.Cell)));
        int iz1 = DetMath.Min(Grid.Nz - 1, DetMath.ToInt32Trunc(DetMath.Floor((p.Y + reach - Grid.Z0) / Grid.Cell)));
        for (int iz = iz0; iz <= iz1; iz++)
        {
            double pz = Grid.Z0 + (iz + 0.5) * Grid.Cell;
            int row = iz * Grid.Nx;
            for (int ix = ix0; ix <= ix1; ix++)
            {
                int c = row + ix;
                if (Grid.Room(c, team) < radius)
                {
                    continue;
                }
                double d = new Vec2D(Grid.X0 + (ix + 0.5) * Grid.Cell, pz).DistanceSquaredTo(p);
                if (d < bestD || (d == bestD && c < best))
                {
                    bestD = d;
                    best = c;
                }
            }
        }
        return best;
    }

    int NearestIn(Vec2D to, int area, int cls, long team, double radius)
    {
        for (int ri = 0; ri < NearestInReaches.Length; ri++)
        {
            double reach = NearestInReaches[ri];
            int best = -1;
            double bestD = double.PositiveInfinity;
            int ix0 = DetMath.Max(0, DetMath.ToInt32Trunc(DetMath.Floor((to.X - reach - Grid.X0) / Grid.Cell)));
            int ix1 = DetMath.Min(Grid.Nx - 1, DetMath.ToInt32Trunc(DetMath.Floor((to.X + reach - Grid.X0) / Grid.Cell)));
            int iz0 = DetMath.Max(0, DetMath.ToInt32Trunc(DetMath.Floor((to.Y - reach - Grid.Z0) / Grid.Cell)));
            int iz1 = DetMath.Min(Grid.Nz - 1, DetMath.ToInt32Trunc(DetMath.Floor((to.Y + reach - Grid.Z0) / Grid.Cell)));
            for (int iz = iz0; iz <= iz1; iz++)
            {
                double pz = Grid.Z0 + (iz + 0.5) * Grid.Cell;
                int row = iz * Grid.Nx;
                for (int ix = ix0; ix <= ix1; ix++)
                {
                    int c = row + ix;
                    if (Area(c, cls) != area || Grid.Room(c, team) < radius)
                    {
                        continue;
                    }
                    double d = new Vec2D(Grid.X0 + (ix + 0.5) * Grid.Cell, pz).DistanceSquaredTo(to);
                    if (d < bestD || (d == bestD && c < best))
                    {
                        bestD = d;
                        best = c;
                    }
                }
            }
            if (best >= 0)
            {
                return best;
            }
        }
        return -1;
    }

    int NearestInRegion(Vec2D to, int region, int area, int cls, long team, double radius)
    {
        for (int ri = 0; ri < NearestInRegionReaches.Length; ri++)
        {
            double reach = NearestInRegionReaches[ri];
            int best = -1;
            double bestD = double.PositiveInfinity;
            int ix0 = DetMath.Max(0, DetMath.ToInt32Trunc(DetMath.Floor((to.X - reach - Grid.X0) / Grid.Cell)));
            int ix1 = DetMath.Min(Grid.Nx - 1, DetMath.ToInt32Trunc(DetMath.Floor((to.X + reach - Grid.X0) / Grid.Cell)));
            int iz0 = DetMath.Max(0, DetMath.ToInt32Trunc(DetMath.Floor((to.Y - reach - Grid.Z0) / Grid.Cell)));
            int iz1 = DetMath.Min(Grid.Nz - 1, DetMath.ToInt32Trunc(DetMath.Floor((to.Y + reach - Grid.Z0) / Grid.Cell)));
            for (int iz = iz0; iz <= iz1; iz++)
            {
                double pz = Grid.Z0 + (iz + 0.5) * Grid.Cell;
                int row = iz * Grid.Nx;
                for (int ix = ix0; ix <= ix1; ix++)
                {
                    int c = row + ix;
                    if (Grid._region[c] != region || Area(c, cls) != area || Grid.Room(c, team) < radius)
                    {
                        continue;
                    }
                    double d = new Vec2D(Grid.X0 + (ix + 0.5) * Grid.Cell, pz).DistanceSquaredTo(to);
                    if (d < bestD || (d == bestD && c < best))
                    {
                        bestD = d;
                        best = c;
                    }
                }
            }
            if (best >= 0)
            {
                return best;
            }
        }
        return -1;
    }

    // --- Line-of-sight & distance-field raymarch ------------------------------------------------------------

    bool Clear(Vec2D a, Vec2D b, long team, double need, bool heavy, bool wet, double maxCostPerMetre, bool exact)
    {
        double cell = Grid.Cell;
        double x0 = (a.X - Grid.X0) / cell;
        double z0 = (a.Y - Grid.Z0) / cell;
        double x1 = (b.X - Grid.X0) / cell;
        double z1 = (b.Y - Grid.Z0) / cell;
        int ix = DetMath.ToInt32Trunc(DetMath.Floor(x0));
        int iz = DetMath.ToInt32Trunc(DetMath.Floor(z0));
        int ex = DetMath.ToInt32Trunc(DetMath.Floor(x1));
        int ez = DetMath.ToInt32Trunc(DetMath.Floor(z1));

        double dx = x1 - x0;
        double dz = z1 - z0;
        int sx = dx > 0.0 ? 1 : -1;
        int sz = dz > 0.0 ? 1 : -1;
        double adx = DetMath.Abs(dx);
        double adz = DetMath.Abs(dz);
        double tx = adx > 1e-12 ? (sx > 0 ? ix + 1 - x0 : x0 - ix) / adx : double.PositiveInfinity;
        double tz = adz > 1e-12 ? (sz > 0 ? iz + 1 - z0 : z0 - iz) / adz : double.PositiveInfinity;
        double ddx = adx > 1e-12 ? 1.0 / adx : double.PositiveInfinity;
        double ddz = adz > 1e-12 ? 1.0 / adz : double.PositiveInfinity;

        int ca = Grid.CellAt(a);
        int cb = Grid.CellAt(b);
        int left = DetMath.Abs(ex - ix) + DetMath.Abs(ez - iz) + 1;
        double cellSlack = Config.CellSlack;
        double cellFuzz = Config.CellFuzz;
        double exactStep = Config.ExactStep;
        double t0 = 0.0;

        for (int step = 0; step <= left; step++)
        {
            if (ix < 0 || iz < 0 || ix >= Grid.Nx || iz >= Grid.Nz)
            {
                return false;
            }
            int c = iz * Grid.Nx + ix;
            bool last = ix == ex && iz == ez;
            double t1 = last ? 1.0 : DetMath.Min(1.0, DetMath.Min(tx, tz));
            double room = Grid.Room(c, team);

            if (c == ca || c == cb)
            {
                if (room < 0.0 && Grid._land[c] < 0f)
                {
                    return false;
                }
            }
            else if (!exact)
            {
                if (room < need + cellSlack)
                {
                    return false;
                }
            }
            else if (!(room >= 0.0 && (room - cellFuzz >= need || Grid.RoomLo(c, team) >= need)))
            {
                if (room < 0.0 ? need >= cellFuzz : room + cellFuzz < need)
                {
                    return false;
                }
                if (Grid.PieceRoom(a, b, t0, t1, team, need + exactStep) < need)
                {
                    return false;
                }
            }

            double k = Grid.StepCostPerMetre(c, heavy, wet);
            if (k <= 0.0 || (maxCostPerMetre > 0.0 && k > maxCostPerMetre + 1e-9))
            {
                return false;
            }
            if (last)
            {
                break;
            }
            if (tx < tz)
            {
                tx += ddx;
                ix += sx;
            }
            else
            {
                tz += ddz;
                iz += sz;
            }
            t0 = t1;
        }
        return true;
    }

    double LegRoom(Vec2D a, Vec2D b, long team, bool heavy, bool wet, double maxCostPerMetre, double cap, bool exact)
    {
        double cell = Grid.Cell;
        double x0 = (a.X - Grid.X0) / cell;
        double z0 = (a.Y - Grid.Z0) / cell;
        double x1 = (b.X - Grid.X0) / cell;
        double z1 = (b.Y - Grid.Z0) / cell;
        int ix = DetMath.ToInt32Trunc(DetMath.Floor(x0));
        int iz = DetMath.ToInt32Trunc(DetMath.Floor(z0));
        int ex = DetMath.ToInt32Trunc(DetMath.Floor(x1));
        int ez = DetMath.ToInt32Trunc(DetMath.Floor(z1));

        double dx = x1 - x0;
        double dz = z1 - z0;
        int sx = dx > 0.0 ? 1 : -1;
        int sz = dz > 0.0 ? 1 : -1;
        double adx = DetMath.Abs(dx);
        double adz = DetMath.Abs(dz);
        double tx = adx > 1e-12 ? (sx > 0 ? ix + 1 - x0 : x0 - ix) / adx : double.PositiveInfinity;
        double tz = adz > 1e-12 ? (sz > 0 ? iz + 1 - z0 : z0 - iz) / adz : double.PositiveInfinity;
        double ddx = adx > 1e-12 ? 1.0 / adx : double.PositiveInfinity;
        double ddz = adz > 1e-12 ? 1.0 / adz : double.PositiveInfinity;

        int ca = Grid.CellAt(a);
        int cb = Grid.CellAt(b);
        int left = DetMath.Abs(ex - ix) + DetMath.Abs(ez - iz) + 1;
        double cellFuzz = Config.CellFuzz;
        double least = cap;
        double t0 = 0.0;

        for (int step = 0; step <= left; step++)
        {
            if (ix < 0 || iz < 0 || ix >= Grid.Nx || iz >= Grid.Nz)
            {
                return double.NegativeInfinity;
            }
            int c = iz * Grid.Nx + ix;
            bool last = ix == ex && iz == ez;
            double t1 = last ? 1.0 : DetMath.Min(1.0, DetMath.Min(tx, tz));
            double room = Grid.Room(c, team);

            if (c == ca || c == cb)
            {
                if (room < 0.0 && Grid._land[c] < 0f)
                {
                    return double.NegativeInfinity;
                }
            }
            else if (!exact)
            {
                if (room < 0.0)
                {
                    return double.NegativeInfinity;
                }
                least = DetMath.Min(least, room);
            }
            else if (!(room >= 0.0 && (room - cellFuzz >= least || Grid.RoomLo(c, team) >= least)))
            {
                double r = Grid.PieceRoom(a, b, t0, t1, team, least);
                if (r < 0.0)
                {
                    return double.NegativeInfinity;
                }
                least = r;
            }

            double k = Grid.StepCostPerMetre(c, heavy, wet);
            if (k <= 0.0 || (maxCostPerMetre > 0.0 && k > maxCostPerMetre + 1e-9))
            {
                return double.NegativeInfinity;
            }
            if (last)
            {
                break;
            }
            if (tx < tz)
            {
                tx += ddx;
                ix += sx;
            }
            else
            {
                tz += ddz;
                iz += sz;
            }
            t0 = t1;
        }
        return least;
    }

    // --- Lazy Theta* A* / Dijkstra search -------------------------------------------------------------------

    void Fresh()
    {
        if (_g is null)
        {
            int n = Grid.CellCount;
            _g = new float[n];
            _came = new int[n];
            _gen = new int[n];
            _closed = new byte[n];
        }
        _curGen++;
        if (_curGen == int.MaxValue)
        {
            Array.Clear(_gen!, 0, _gen!.Length);
            _curGen = 1;
        }
        _heapCount = 0;
    }

    double G(int c) => _gen![c] == _curGen ? _g![c] : double.PositiveInfinity;

    void Touch(int c, double g, int from)
    {
        if (_gen![c] != _curGen)
        {
            _gen[c] = _curGen;
            _closed![c] = 0;
        }
        _g![c] = (float)g;
        _came![c] = from;
    }

    bool Closed(int c) => _gen![c] == _curGen && _closed![c] != 0;

    void Push(int c, double key)
    {
        int i = _heapCount++;
        if (i == _heapItems.Length)
        {
            int cap = _heapItems.Length * 2;
            Array.Resize(ref _heapItems, cap);
            Array.Resize(ref _heapKeys, cap);
        }
        int[] items = _heapItems;
        double[] keys = _heapKeys;
        while (i > 0)
        {
            int p = (i - 1) >> 1;
            double pk = keys[p];
            if (pk < key || (pk == key && items[p] < c))
            {
                break;
            }
            items[i] = items[p];
            keys[i] = pk;
            i = p;
        }
        items[i] = c;
        keys[i] = key;
    }

    int Pop()
    {
        int[] items = _heapItems;
        double[] keys = _heapKeys;
        int top = items[0];
        int n = --_heapCount;
        if (n == 0)
        {
            return top;
        }
        int item = items[n];
        double key = keys[n];
        int i = 0;
        while (true)
        {
            int l = (i << 1) + 1;
            if (l >= n)
            {
                break;
            }
            int m = l;
            double mk = keys[l];
            int r = l + 1;
            if (r < n)
            {
                double rk = keys[r];
                if (rk < mk || (rk == mk && items[r] < items[l]))
                {
                    m = r;
                    mk = rk;
                }
            }
            if (key < mk || (key == mk && item < items[m]))
            {
                break;
            }
            items[i] = items[m];
            keys[i] = mk;
            i = m;
        }
        items[i] = item;
        keys[i] = key;
        return top;
    }

    int Search(int start, int goal, long team, double radius, bool heavy, bool wet, double maxDist, bool[]? allowed, bool anyAngle, int hope)
    {
        _opened = 0;
        _worked = 0;
        if (NoHope)
        {
            hope = HopeNone;
        }
        Fresh();

        int nx = Grid.Nx;
        int nz = Grid.Nz;
        double cell = Grid.Cell;
        double weight = Config.HeuristicWeight;
        double margin = Config.Margin;
        double tightThreshold = radius + Config.CellSlack + margin;
        double tightCost = Config.TightCost;
        double anyReachSq = Config.AnyAngleReach * Config.AnyAngleReach;
        int maxOpened = Config.MaxOpenedCells;

        Vec2D gp = goal >= 0 ? Grid.Center(goal) : Vec2D.Zero;
        Touch(start, 0.0, -1);
        Push(start, goal >= 0 ? Heuristic(start, gp) * weight : 0.0);

        int best = start;
        double bestH = goal >= 0 ? Grid.Center(start).DistanceTo(gp) : 0.0;
        int opened = 0;
        bool stopping = false;
        double stopNear = 0.0;
        int stopCells = 0;
        int lookAt = Config.HopeAfter;

        while (_heapCount > 0)
        {
            int cur = Pop();
            if (Closed(cur))
            {
                continue;
            }
            _closed![cur] = 1;
            int cx = cur % nx;
            int cz = cur / nx;

            if (anyAngle && _came![cur] >= 0 && !Sees(_came[cur], cur, team, radius + margin, heavy, wet))
            {
                double bestG = double.PositiveInfinity;
                int bestN = -1;
                for (int k = 0; k < 8; k++)
                {
                    int x = cx + Dx[k];
                    int z = cz + Dz[k];
                    if (x < 0 || z < 0 || x >= nx || z >= nz)
                    {
                        continue;
                    }
                    int nb = z * nx + x;
                    if (!Closed(nb) || nb == cur)
                    {
                        continue;
                    }
                    double gn = (double)_g![nb] +
                        (k >= 4 ? Diag : 1.0) * cell * Grid.StepCostPerMetre(cur, heavy, wet || cur == goal) *
                        (Grid.Room(cur, team) < tightThreshold ? tightCost : 1.0);
                    if (gn < bestG || (gn == bestG && nb < bestN))
                    {
                        bestG = gn;
                        bestN = nb;
                    }
                }
                if (bestN >= 0)
                {
                    _g![cur] = (float)bestG;
                    _came[cur] = bestN;
                }
            }

            if (stopping && bestH == stopNear && Closed(best))
            {
                _worked = opened + 1;
                _opened = stopCells;
                return best;
            }

            if (Recorder is not null)
            {
                Recorder.OpenedPerCell[cur]++;
            }
            _opened = opened + 1;
            _worked = _opened;

            if (cur == goal)
            {
                return goal;
            }
            if (++opened > maxOpened)
            {
                break;
            }

            if (hope != HopeNone && opened == lookAt)
            {
                if (hope == HopeWalk)
                {
                    if (!LandJoins(start, goal, radius, heavy))
                    {
                        HopelessWalks++;
                        return -1;
                    }
                    hope = HopeNone;
                }
                else
                {
                    if (lookAt == Config.HopeAfter)
                    {
                        LookBegin(goal, team, radius, heavy, wet, allowed);
                    }
                    int look = LookOn(start, opened);
                    if (look == 1)
                    {
                        if (Closure(start, out int cells, out double nearest) && cells <= maxOpened)
                        {
                            HopelessWays++;
                            stopping = true;
                            stopNear = nearest;
                            stopCells = cells;
                        }
                        hope = HopeNone;
                    }
                    else if (look == 0)
                    {
                        hope = HopeNone;
                    }
                    else
                    {
                        lookAt *= Config.HopeLookGrowth;
                    }
                }
            }

            Vec2D curP = new(Grid.X0 + (cx + 0.5) * cell, Grid.Z0 + (cz + 0.5) * cell);
            int from = anyAngle && _came![cur] >= 0 && Grid.Center(_came[cur]).DistanceSquaredTo(curP) < anyReachSq ? _came[cur] : cur;
            double g0 = _g![from];
            Vec2D fromP = from == cur ? curP : Grid.Center(from);
            double fromCost = from == cur ? 0.0 : Grid.StepCostPerMetre(from, heavy, wet);

            for (int k = 0; k < 8; k++)
            {
                int x = cx + Dx[k];
                int z = cz + Dz[k];
                if (x < 0 || z < 0 || x >= nx || z >= nz)
                {
                    continue;
                }
                int c = z * nx + x;
                if (Closed(c))
                {
                    continue;
                }
                int ri = Grid._region[c];
                if (ri < 0 || (allowed is not null && !allowed[ri]))
                {
                    continue;
                }
                double room = Grid.Room(c, team);
                if (room < radius && !(c == goal && Grid._land[c] >= 0f))
                {
                    continue;
                }
                if (k >= 4 && (!Open(z * nx + cx, team, radius, allowed, isGoal: false) || !Open(cz * nx + x, team, radius, allowed, isGoal: false)))
                {
                    continue;
                }
                double stepCost = Grid.StepCostPerMetre(c, heavy, wet || c == goal);
                if (stepCost <= 0.0)
                {
                    continue;
                }
                if (room < tightThreshold)
                {
                    stepCost *= tightCost;
                }

                Vec2D cp = new(Grid.X0 + (x + 0.5) * cell, Grid.Z0 + (z + 0.5) * cell);
                double g = from == cur
                    ? g0 + (k >= 4 ? Diag : 1.0) * cell * stepCost
                    : g0 + fromP.DistanceTo(cp) * DetMath.Max(stepCost, fromCost);
                if (g > maxDist || g >= G(c))
                {
                    continue;
                }

                Touch(c, g, from);
                double h;
                if (goal >= 0)
                {
                    if (_corridor && _chainPos![ri] is int ck && ck >= 0)
                    {
                        h = DetMath.Sqrt(Vec2D.SegmentPointDistanceSquared(_portalA[ck], _portalB[ck], cp)) + _rest[ck];
                        if (cp.DistanceSquaredTo(gp) <= bestH * bestH + 1e-6)
                        {
                            double near = cp.DistanceTo(gp);
                            if (near < bestH)
                            {
                                bestH = near;
                                best = c;
                            }
                        }
                    }
                    else
                    {
                        h = cp.DistanceTo(gp);
                        if (h < bestH)
                        {
                            bestH = h;
                            best = c;
                        }
                    }
                }
                else
                {
                    h = 0.0;
                }
                Push(c, g + h * weight);
            }
        }
        return goal >= 0 ? best : -1;
    }

    bool Sees(int a, int b, long team, double need, bool heavy, bool wet) =>
        Clear(Grid.Center(a), Grid.Center(b), team, need, heavy, wet,
            DetMath.Max(Grid.StepCostPerMetre(a, heavy, wet), Grid.StepCostPerMetre(b, heavy, wet)), exact: false);

    double Heuristic(int c, Vec2D gp)
    {
        if (_corridor)
        {
            int k = _chainPos![Grid._region[c]];
            if (k >= 0)
            {
                return DetMath.Sqrt(Vec2D.SegmentPointDistanceSquared(_portalA[k], _portalB[k], Grid.Center(c))) + _rest[k];
            }
        }
        return Grid.Center(c).DistanceTo(gp);
    }

    bool Open(int c, long team, double radius, bool[]? allowed, bool isGoal)
    {
        int i = Grid._region[c];
        if (i < 0 || (allowed is not null && !allowed[i]))
        {
            return false;
        }
        return Grid.Room(c, team) >= radius || (isGoal && Grid._land[c] >= 0f);
    }

    bool[] BuildOpenRegionsMask(bool[] closedRegions)
    {
        int count = Grid.Source.RegionCount;
        if (_allowed is null || _allowed.Length != count)
        {
            _allowed = new bool[count];
        }
        for (int i = 0; i < count; i++)
        {
            _allowed[i] = i >= closedRegions.Length || !closedRegions[i];
        }
        return _allowed;
    }

    void BuildCorridor(List<int> chain, int goal, bool[]? closedRegions)
    {
        int count = Grid.Source.RegionCount;
        if (_allowed is null || _allowed.Length != count)
        {
            _allowed = new bool[count];
            _chainPos = new int[count];
        }
        Array.Clear(_allowed, 0, _allowed.Length);
        Array.Fill(_chainPos!, -1);
        _portal.Clear();
        _portalA.Clear();
        _portalB.Clear();
        _rest.Clear();

        for (int k = 0; k < chain.Count; k++)
        {
            _chainPos![chain[k]] = k;
            _allowed[chain[k]] = true;
            if (k + 1 < chain.Count)
            {
                var (pa, pb, mid) = RegionGraph!.GetPortal(chain[k], chain[k + 1]);
                _portal.Add(mid);
                _portalA.Add(pa);
                _portalB.Add(pb);
            }
            else
            {
                Vec2D gp = Grid.Center(goal);
                _portal.Add(gp);
                _portalA.Add(gp);
                _portalB.Add(gp);
            }
            _rest.Add(0.0);
        }

        for (int k = 0; k < chain.Count; k++)
        {
            foreach (int nb in RegionGraph!.GetNeighbors(chain[k]))
            {
                if (closedRegions is not null && nb < closedRegions.Length && closedRegions[nb] && _chainPos![nb] < 0)
                {
                    continue;
                }
                _allowed[nb] = true;
                if (_chainPos![nb] < 0)
                {
                    _chainPos[nb] = k;
                }
            }
        }

        for (int k = chain.Count - 2; k >= 0; k--)
        {
            _rest[k] = _rest[k + 1] + _portal[k].DistanceTo(_portal[k + 1]);
        }
    }

    List<Vec2D> Taut(List<Vec2D> pts, long team, double need, bool heavy, bool wet, double cost, bool exact, int rounds)
    {
        double margin = Config.Margin;
        int steps = exact ? System.Math.Max(1, Config.TautSteps / 2) : Config.TautSteps;

        double LegR(Vec2D a, Vec2D b) => LegRoom(a, b, team, heavy, wet, cost, need + margin, exact);
        double PointRoom(Vec2D m) => exact ? Grid.ExactRoom(m, team) : Grid.CellAt(m) is int c && c >= 0 ? Grid.Room(c, team) : -1.0;

        for (int round = 0; round < rounds && pts.Count > 2; round++)
        {
            bool moved = false;
            for (int i = 1; i < pts.Count - 1; i++)
            {
                Vec2D a = pts[i - 1];
                Vec2D p = pts[i];
                Vec2D b = pts[i + 1];

                double want = DetMath.Clamp(DetMath.Min(LegR(a, p), LegR(p, b)), need, need + margin);
                double stand = DetMath.Clamp(PointRoom(p), need, want);
                if (LegR(a, b) >= want)
                {
                    pts.RemoveAt(i);
                    i--;
                    moved = true;
                    continue;
                }

                Vec2D ab = b - a;
                double t = ab.LengthSquared() > 1e-9 ? DetMath.Clamp((p - a).Dot(ab) / ab.LengthSquared(), 0.0, 1.0) : 0.0;
                Vec2D q = a + ab * t;
                double lo = 0.0;
                double hi = 1.0;
                for (int k = 0; k < steps; k++)
                {
                    double mid = (lo + hi) * 0.5;
                    Vec2D x = p.Lerp(q, mid);
                    if (PointRoom(x) >= stand && LegR(a, x) >= want && LegR(x, b) >= want)
                    {
                        lo = mid;
                    }
                    else
                    {
                        hi = mid;
                    }
                }
                if (lo > 0.0)
                {
                    pts[i] = p.Lerp(q, lo);
                    moved = true;
                }
            }
            if (!moved)
            {
                break;
            }
        }
        return pts;
    }
}
