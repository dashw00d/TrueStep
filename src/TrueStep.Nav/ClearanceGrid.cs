using TrueStep.Math;

namespace TrueStep.Nav;

/// <summary>
/// Deterministic 2D clearance-field grid (default 0.5 m cells) storing static land clearance (<see cref="Land"/>),
/// dynamic obstacle clearance (<see cref="Built"/>), macro region IDs (<see cref="Region"/>), and terrain tags
/// (<see cref="Water"/>). Enables arbitrary agent-radius passability (<c>Room(cell, team) &gt;= radius</c>) from a
/// single shared grid, fast order-independent dynamic building stamping, lazy sub-cell lower bounds, and exact
/// distance-field raymarching.
/// </summary>
public sealed class ClearanceGrid
{
    /// <summary>Sentinel team ID meaning ignore team-filtered barriers (query static land + dynamic obstacles only).</summary>
    public const long AnyTeam = -1;

    const double BucketSize = 8.0;
    const int SubCellSide = 3;

    /// <summary>Underlying terrain clearance source.</summary>
    public IClearanceSource Source { get; }

    /// <summary>Optional team-filtered barrier source (walls/gates).</summary>
    public ITeamBarrierSource? Barriers { get; }

    /// <summary>Grid and search configuration.</summary>
    public NavConfig Config { get; }

    /// <summary>World X coordinate of cell (0, 0)'s lower edge.</summary>
    public double X0 { get; }

    /// <summary>World Z coordinate of cell (0, 0)'s lower edge.</summary>
    public double Z0 { get; }

    /// <summary>Cell width/height in metres.</summary>
    public double Cell => Config.CellSize;

    /// <summary>Number of cells along X.</summary>
    public int Nx { get; }

    /// <summary>Number of cells along Z.</summary>
    public int Nz { get; }

    /// <summary>Total cell count (<c>Nx * Nz</c>).</summary>
    public int CellCount => Nx * Nz;

    /// <summary>Static land clearance at each cell center (-1f off walkable land, capped at <see cref="NavConfig.RoomCap"/>).</summary>
    public ReadOnlySpan<float> Land => _land;

    /// <summary>Dynamic obstacle clearance at each cell center (<see cref="NavConfig.RoomCap"/> when none are nearby).</summary>
    public ReadOnlySpan<float> Built => _built;

    /// <summary>Macro region index for each cell (-1 if outside the map).</summary>
    public ReadOnlySpan<short> Region => _region;

    /// <summary>Terrain tag byte (<see cref="TerrainTag"/>) for each cell.</summary>
    public ReadOnlySpan<byte> Water => _water;

    internal readonly float[] _land;
    internal readonly float[] _built;
    internal readonly short[] _region;
    internal readonly byte[] _water;
    internal readonly double[] _costPerMetreLight;
    internal readonly double[] _costPerMetreHeavy;

    readonly Dictionary<long, (Vec2D At, double R)> _stamped = new();
    readonly Dictionary<long, List<(Vec2D At, double R)>> _staticNear = new();
    readonly Dictionary<long, List<(Vec2D At, double R)>> _builtNear = new();
    bool _builtStale;
    long _stampHash;
    int _stampCount;

    float[]? _landLo;
    bool[] _regionHasBarrier = Array.Empty<bool>();
    int _barrierRegionVersion = -1;
    readonly Dictionary<long, double[]> _barrierRoomByTeam = new();
    int _barrierRoomVersion = -1;
    double[]? _curBarrierRoom;
    long _curBarrierTeam = long.MinValue;

    internal bool _barriersActive;
    internal bool _withBuilt;

    /// <summary>Builds a clearance grid from <paramref name="source"/> with optional <paramref name="barriers"/> and <paramref name="config"/>.</summary>
    public ClearanceGrid(IClearanceSource source, ITeamBarrierSource? barriers = null, NavConfig? config = null)
    {
        Source = source ?? throw new ArgumentNullException(nameof(source));
        Barriers = barriers;
        Config = config ?? new NavConfig();

        X0 = DetMath.Floor(source.OriginX);
        Z0 = DetMath.Floor(source.OriginZ);
        Nx = System.Math.Max(1, (int)DetMath.Ceiling((source.OriginX + source.Width - X0) / Cell));
        Nz = System.Math.Max(1, (int)DetMath.Ceiling((source.OriginZ + source.Height - Z0) / Cell));
        int n = Nx * Nz;

        _land = new float[n];
        _built = new float[n];
        _region = new short[n];
        _water = new byte[n];

        double cap = Config.RoomCap;
        for (int c = 0; c < n; c++)
        {
            Vec2D p = Center(c);
            int reg = source.RegionAt(p);
            _region[c] = (short)reg;
            _built[c] = (float)cap;
            if (reg < 0 || !source.IsRegionPassable(reg))
            {
                _land[c] = -1f;
                continue;
            }
            _land[c] = (float)source.SampleLandClearance(p, cap);
            _water[c] = (byte)source.SampleTerrainTag(p);
        }

        int regCount = System.Math.Max(1, source.RegionCount);
        _costPerMetreLight = new double[regCount];
        _costPerMetreHeavy = new double[regCount];
        for (int r = 0; r < regCount; r++)
        {
            double pl = source.RegionPace(r, heavy: false);
            double ph = source.RegionPace(r, heavy: true);
            _costPerMetreLight[r] = pl > 0.0 ? 1.0 / pl : 0.0;
            _costPerMetreHeavy[r] = ph > 0.0 ? 1.0 / ph : 0.0;
        }

        foreach (var (at, radius) in source.StaticObstacles)
        {
            StampStaticCircle(_land, at, radius);
            AddToBuckets(_staticNear, at, radius);
        }
    }

    /// <summary>World-space center of cell <paramref name="cell"/>.</summary>
    public Vec2D Center(int cell) => new(X0 + (cell % Nx + 0.5) * Cell, Z0 + (cell / Nx + 0.5) * Cell);

    /// <summary>Cell index containing <paramref name="point"/>, or -1 if out of bounds.</summary>
    public int CellAt(Vec2D point)
    {
        int ix = DetMath.ToInt32Trunc(DetMath.Floor((point.X - X0) / Cell));
        int iz = DetMath.ToInt32Trunc(DetMath.Floor((point.Y - Z0) / Cell));
        return ix < 0 || iz < 0 || ix >= Nx || iz >= Nz ? -1 : iz * Nx + ix;
    }

    /// <summary>Terrain tag at <paramref name="point"/>.</summary>
    public TerrainTag TerrainTagAt(Vec2D point) => CellAt(point) is int c && c >= 0 ? (TerrainTag)_water[c] : TerrainTag.Normal;

    /// <summary>
    /// Clears all stamped dynamic obstacle footprints lazily (for snapshot restore or rollback so stale obstacles
    /// never leak across restored matches). The <see cref="Built"/> array is reset on the next <see cref="SyncObstacles"/>.
    /// </summary>
    public void ForgetDynamicObstacles()
    {
        _stamped.Clear();
        _builtNear.Clear();
        _stampHash = 0;
        _stampCount = 0;
        _withBuilt = false;
        _builtStale = true;
    }

    /// <summary>
    /// Prepares dynamic obstacle footprints and team-filtered barrier caches for subsequent queries.
    /// Cheap O(N) early exit when the obstacle set is unchanged.
    /// </summary>
    public void PrepareQuery(IReadOnlyList<DynamicObstacle>? obstacles, long team = AnyTeam, NavRecorder? recorder = null)
    {
        _barriersActive = team != AnyTeam && Barriers is not null && !Barriers.IsEmpty;
        if (_barriersActive && Barriers is not null)
        {
            int ver = Barriers.BarrierVersion;
            if (_barrierRegionVersion != ver || _regionHasBarrier.Length != Source.RegionCount)
            {
                if (_regionHasBarrier.Length != Source.RegionCount)
                {
                    _regionHasBarrier = new bool[Source.RegionCount];
                }
                for (int r = 0; r < _regionHasBarrier.Length; r++)
                {
                    _regionHasBarrier[r] = Barriers.HasBarrierInRegion(r);
                }
                _barrierRegionVersion = ver;
            }
            if (_barrierRoomVersion != ver)
            {
                foreach (double[] cached in _barrierRoomByTeam.Values)
                {
                    Array.Fill(cached, double.NaN);
                }
                _barrierRoomVersion = ver;
            }
            if (_curBarrierTeam != team || _curBarrierRoom is null)
            {
                if (!_barrierRoomByTeam.TryGetValue(team, out _curBarrierRoom))
                {
                    _curBarrierRoom = new double[CellCount];
                    Array.Fill(_curBarrierRoom, double.NaN);
                    _barrierRoomByTeam[team] = _curBarrierRoom;
                }
                _curBarrierTeam = team;
            }
        }

        _withBuilt = obstacles is not null && obstacles.Count > 0;
        if (_withBuilt && obstacles is not null)
        {
            SyncObstacles(obstacles, recorder);
        }
    }

    /// <summary>
    /// Synchronizes dynamic obstacles into <see cref="Built"/> using order-independent local recomputation over
    /// dirty obstacle footprints only. Safe across snapshot restore and lockstep peers.
    /// </summary>
    public void SyncObstacles(IReadOnlyList<DynamicObstacle> obstacles, NavRecorder? recorder = null)
    {
        if (_builtStale)
        {
            Array.Fill(_built, (float)Config.RoomCap);
            _builtStale = false;
        }

        // Order-independent fast fingerprint (sorted-independent XOR + sum of quantized id/pos/r).
        long hash = 0;
        int count = obstacles.Count;
        for (int i = 0; i < count; i++)
        {
            DynamicObstacle o = obstacles[i];
            long entry = unchecked(
                o.Id * (long)0x9E3779B97F4A7C15UL ^
                BitConverter.DoubleToInt64Bits(o.Position.X) * 31L ^
                BitConverter.DoubleToInt64Bits(o.Position.Y) * 131L ^
                BitConverter.DoubleToInt64Bits(o.Radius) * 1009L);
            hash = unchecked(hash + entry);
        }

        if (hash == _stampHash && count == _stampCount)
        {
            return;
        }
        _stampHash = hash;
        _stampCount = count;

        var now = new Dictionary<long, (Vec2D At, double R)>(count);
        for (int i = 0; i < count; i++)
        {
            DynamicObstacle o = obstacles[i];
            now[o.Id] = (o.Position, o.Radius);
        }

        var dirty = new List<(Vec2D At, double R)>();
        foreach (long id in _stamped.Keys.OrderBy(k => k).ToList())
        {
            if (!now.TryGetValue(id, out var cur) || cur != _stamped[id])
            {
                dirty.Add(_stamped[id]);
                _stamped.Remove(id);
            }
        }
        foreach (long id in now.Keys.OrderBy(k => k))
        {
            if (!_stamped.ContainsKey(id))
            {
                _stamped[id] = now[id];
                dirty.Add(now[id]);
            }
        }

        _builtNear.Clear();
        foreach (long id in _stamped.Keys.OrderBy(k => k))
        {
            var (at, r) = _stamped[id];
            AddToBuckets(_builtNear, at, r);
        }

        double cap = Config.RoomCap;
        var allStanding = _stamped.OrderBy(kv => kv.Key).Select(kv => kv.Value).ToList();
        foreach (var (at, r) in dirty)
        {
            recorder?.Stamps.Add((recorder.Tick, at, r));
            double reach = r + cap;
            double maxPairDist = (reach + Cell) * 1.4143 + cap;
            var near = new List<(Vec2D At, double R)>();
            for (int i = 0; i < allStanding.Count; i++)
            {
                var o = allStanding[i];
                if (o.At.DistanceTo(at) < maxPairDist + o.R)
                {
                    near.Add(o);
                }
            }

            ForCells(at, reach, c =>
            {
                double room = cap;
                Vec2D p = Center(c);
                for (int i = 0; i < near.Count; i++)
                {
                    var (oa, orr) = near[i];
                    double d = p.DistanceTo(oa) - orr;
                    if (d < room)
                    {
                        room = d;
                    }
                }
                _built[c] = (float)room;
            });
        }
    }

    /// <summary>
    /// Clearance at cell <paramref name="cell"/>'s center for a walker of <paramref name="team"/>,
    /// combining static land, active team barriers, and synced dynamic obstacles (-1 off walkable land).
    /// </summary>
    public double Room(int cell, long team = AnyTeam)
    {
        double r = _land[cell];
        if (r < 0.0)
        {
            return -1.0;
        }
        if (_barriersActive && team != AnyTeam)
        {
            int reg = _region[cell];
            if (reg >= 0 && reg < _regionHasBarrier.Length && _regionHasBarrier[reg])
            {
                double br = BarrierRoom(cell, team);
                if (br < r)
                {
                    r = br;
                }
            }
        }
        if (_withBuilt && _built[cell] < r)
        {
            r = _built[cell];
        }
        return r;
    }

    /// <summary>Exact continuous clearance at <paramref name="point"/> for static land + static obstacles only.</summary>
    public double LandRoomExact(Vec2D point)
    {
        double room = Source.SampleLandClearance(point, Config.RoomCap);
        return room < 0.0 ? -1.0 : MinNearCircleRoom(_staticNear, point, room);
    }

    /// <summary>Exact continuous clearance at <paramref name="point"/> including static land, active barriers, and dynamic obstacles.</summary>
    public double ExactRoom(Vec2D point, long team = AnyTeam)
    {
        double room = Source.SampleLandClearance(point, Config.RoomCap);
        if (room < 0.0)
        {
            return -1.0;
        }
        if (_barriersActive && team != AnyTeam && Barriers is not null)
        {
            double br = Barriers.SampleBarrierClearance(point, team, Config.RoomCap);
            if (br < 0.0)
            {
                return -1.0;
            }
            if (br < room)
            {
                room = br;
            }
        }
        room = MinNearCircleRoom(_staticNear, point, room);
        if (_withBuilt)
        {
            room = MinNearCircleRoom(_builtNear, point, room);
        }
        return room;
    }

    /// <summary>True if a body of <paramref name="radius"/> stands cleanly in the cell at <paramref name="point"/>.</summary>
    public bool Stands(Vec2D point, double radius, IReadOnlyList<DynamicObstacle>? obstacles = null, long team = AnyTeam)
    {
        PrepareQuery(obstacles, team);
        int c = CellAt(point);
        return c >= 0 && Room(c, team) >= radius;
    }

    /// <summary>Movement cost per metre inside <paramref name="cell"/> (0 if impassable for this walker).</summary>
    public double StepCostPerMetre(int cell, bool heavy, bool allowBridgedWater)
    {
        byte w = _water[cell];
        if (w == (byte)TerrainTag.BridgedWater && !allowBridgedWater)
        {
            return 0.0;
        }
        int reg = _region[cell];
        if (reg < 0 || reg >= _costPerMetreLight.Length)
        {
            return 0.0;
        }
        double per = heavy ? _costPerMetreHeavy[reg] : _costPerMetreLight[reg];
        if (w == (byte)TerrainTag.Wadeable)
        {
            double wade = Source.WadeSpeedMultiplier;
            return wade > 0.0 ? per / wade : 0.0;
        }
        return per;
    }

    /// <summary>
    /// Lazy conservative lower bound on static land clearance anywhere inside <paramref name="cell"/>
    /// (sampled on a 3x3 sub-grid on first request and cached for the lifetime of the grid).
    /// </summary>
    internal double LandLo(int cell)
    {
        if (_landLo is null)
        {
            _landLo = new float[CellCount];
            Array.Fill(_landLo, float.NaN);
        }
        float known = _landLo[cell];
        if (!float.IsNaN(known))
        {
            return known;
        }

        double lo = Config.RoomCap;
        if (_land[cell] < 0f)
        {
            lo = -1.0;
        }
        else
        {
            Vec2D mid = Center(cell);
            double part = Cell / SubCellSide;
            for (int i = 0; i < SubCellSide && lo >= 0.0; i++)
            {
                for (int j = 0; j < SubCellSide && lo >= 0.0; j++)
                {
                    Vec2D p = mid + new Vec2D((i - (SubCellSide - 1) * 0.5) * part, (j - (SubCellSide - 1) * 0.5) * part);
                    double r = LandRoomExact(p);
                    lo = r < 0.0 ? -1.0 : DetMath.Min(lo, r);
                }
            }
            lo = lo < 0.0 ? -1.0 : lo - part * 0.7072 * Config.RoomRate;
        }
        _landLo[cell] = (float)lo;
        return lo;
    }

    /// <summary>Conservative lower bound on clearance anywhere inside <paramref name="cell"/> including barriers and buildings.</summary>
    internal double RoomLo(int cell, long team)
    {
        double lo = LandLo(cell);
        if (lo < 0.0)
        {
            return lo;
        }
        if (_barriersActive && team != AnyTeam)
        {
            int reg = _region[cell];
            if (reg >= 0 && reg < _regionHasBarrier.Length && _regionHasBarrier[reg])
            {
                lo = DetMath.Min(lo, BarrierRoom(cell, team) - Config.CellFuzz);
            }
        }
        if (_withBuilt)
        {
            lo = DetMath.Min(lo, _built[cell] - Config.CellSlack);
        }
        return lo;
    }

    /// <summary>Sphere-traced exact minimum clearance along segment <paramref name="a"/>-<paramref name="b"/> for <c>t in [t0, t1]</c>.</summary>
    internal double PieceRoom(Vec2D a, Vec2D b, double t0, double t1, long team, double least)
    {
        double len = a.DistanceTo(b);
        double at = t0 * len;
        double to = t1 * len;
        if (!double.IsFinite(len) || !double.IsFinite(at) || !double.IsFinite(to))
        {
            return -1.0;
        }
        double stepMin = Config.ExactStep;
        double rate = Config.RoomRate;
        int guard = 0;
        while (true)
        {
            double r = ExactRoom(len > 1e-9 ? a.Lerp(b, at / len) : a, team);
            if (r < 0.0 || !double.IsFinite(r))
            {
                return -1.0;
            }
            least = DetMath.Min(least, r - stepMin * 0.5);
            if (at >= to - 1e-9 || ++guard > 100_000)
            {
                return least;
            }
            at = DetMath.Min(to, at + DetMath.Max(stepMin, (r - least) / rate));
        }
    }

    /// <summary>Computes a deterministic 64-bit hash of the static land and current dynamic obstacle clearance fields.</summary>
    public ulong ComputeHash()
    {
        var h = new StateHasher();
        h.Add(Nx);
        h.Add(Nz);
        h.Add(X0);
        h.Add(Z0);
        for (int c = 0; c < _land.Length; c++)
        {
            h.Add(_land[c]);
            h.Add(_built[c]);
            h.Add(_region[c]);
            h.Add(_water[c]);
        }
        return h.Value;
    }

    double BarrierRoom(int cell, long team)
    {
        double[] room;
        if (team == _curBarrierTeam && Barriers is not null && _barrierRoomVersion == Barriers.BarrierVersion && _curBarrierRoom is not null)
        {
            room = _curBarrierRoom;
        }
        else
        {
            if (!_barrierRoomByTeam.TryGetValue(team, out room!))
            {
                room = new double[CellCount];
                Array.Fill(room, double.NaN);
                _barrierRoomByTeam[team] = room;
            }
            _curBarrierRoom = room;
            _curBarrierTeam = team;
        }

        double v = room[cell];
        if (double.IsNaN(v))
        {
            v = room[cell] = Barriers!.SampleBarrierClearance(Center(cell), team, Config.RoomCap);
        }
        return v;
    }

    void StampStaticCircle(float[] field, Vec2D at, double radius)
    {
        double reach = radius + Config.RoomCap;
        ForCells(at, reach, c =>
        {
            if (field[c] < 0f)
            {
                return;
            }
            double d = Center(c).DistanceTo(at) - radius;
            if (d < field[c])
            {
                field[c] = (float)d;
            }
        });
    }

    void ForCells(Vec2D at, double reach, Action<int> visit)
    {
        int ix0 = DetMath.Max(0, DetMath.ToInt32Trunc(DetMath.Floor((at.X - reach - X0) / Cell)));
        int ix1 = DetMath.Min(Nx - 1, DetMath.ToInt32Trunc(DetMath.Floor((at.X + reach - X0) / Cell)));
        int iz0 = DetMath.Max(0, DetMath.ToInt32Trunc(DetMath.Floor((at.Y - reach - Z0) / Cell)));
        int iz1 = DetMath.Min(Nz - 1, DetMath.ToInt32Trunc(DetMath.Floor((at.Y + reach - Z0) / Cell)));
        for (int iz = iz0; iz <= iz1; iz++)
        {
            int row = iz * Nx;
            for (int ix = ix0; ix <= ix1; ix++)
            {
                visit(row + ix);
            }
        }
    }

    static long BucketOf(double x, double z) =>
        (long)DetMath.Floor(x / BucketSize) * 1_000_003L + (long)DetMath.Floor(z / BucketSize);

    void AddToBuckets(Dictionary<long, List<(Vec2D At, double R)>> near, Vec2D at, double radius)
    {
        double reach = radius + Config.RoomCap;
        long bx0 = (long)DetMath.Floor((at.X - reach) / BucketSize);
        long bx1 = (long)DetMath.Floor((at.X + reach) / BucketSize);
        long bz0 = (long)DetMath.Floor((at.Y - reach) / BucketSize);
        long bz1 = (long)DetMath.Floor((at.Y + reach) / BucketSize);
        for (long bx = bx0; bx <= bx1; bx++)
        {
            for (long bz = bz0; bz <= bz1; bz++)
            {
                long key = bx * 1_000_003L + bz;
                if (!near.TryGetValue(key, out var list))
                {
                    list = new List<(Vec2D At, double R)>();
                    near[key] = list;
                }
                list.Add((at, radius));
            }
        }
    }

    static double MinNearCircleRoom(Dictionary<long, List<(Vec2D At, double R)>> near, Vec2D p, double room)
    {
        if (near.TryGetValue(BucketOf(p.X, p.Y), out var list))
        {
            for (int i = 0; i < list.Count; i++)
            {
                var (at, r) = list[i];
                double d = p.DistanceTo(at) - r;
                if (d < room)
                {
                    room = d;
                }
            }
        }
        return room;
    }
}
