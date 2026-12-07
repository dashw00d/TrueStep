using TrueStep.Math;

namespace TrueStep.Nav;

/// <summary>
/// Hopeless-search early exit and land-only path caching for <see cref="ClearanceNavigator"/>:
/// when a goal is sealed off by dynamic buildings or cliffs, detects unreachability via a cheap reverse BFS
/// and returns the exact bit-identical nearest reachable cell and cell-budget charge as running the full flood.
/// </summary>
public sealed partial class ClearanceNavigator
{
    const int HopeNone = 0;
    const int HopeWalk = 1;
    const int HopeWay = 2;

    const byte OkSide = 1;
    const byte OkStep = 2;
    const int NotOpen = -1;
    const int BigPart = -2;

    /// <summary>Telemetry count of static-land <see cref="PathLength"/> queries aborted early as unreachable.</summary>
    public long HopelessWalks { get; private set; }

    /// <summary>Telemetry count of <see cref="FindPath"/> searches proved unreachable and ended early.</summary>
    public long HopelessWays { get; private set; }

    /// <summary>Telemetry count of land-only paths served directly from the cache.</summary>
    public long KeptWays { get; private set; }

    /// <summary>
    /// Diagnostic / test toggle: disables hopeless-search early exit and path caching so unit tests can assert
    /// bit-identical equivalence between <c>NoHope = true</c> and <c>NoHope = false</c>.
    /// </summary>
    public bool NoHope { get; set; }

    long _qTeam;
    double _qRadius;
    bool _qHeavy;
    bool _qWet;
    bool _qGoalIn;
    bool[]? _qAllowed;
    int _qGoal;

    int[]? _okAt;
    byte[]? _ok;
    int _okGen;
    int[]? _rvMark;
    int[]? _rvQueue;
    int[]? _clMark;
    int[]? _clQueue;
    int _rvGen;
    int _clGen;
    int _rvHead;
    int _rvTail;

    sealed class LandParts
    {
        public double Radius;
        public bool Heavy;
        public int[] Label = Array.Empty<int>();
        public int Next = 1;
    }

    readonly List<LandParts> _parts = new();
    readonly List<int> _partCells = new();
    readonly Queue<int> _partQueue = new();

    readonly record struct WayKey(long FromX, long FromY, long ToX, long ToY, long Radius, bool Heavy);
    sealed class KeptWay
    {
        public int Start;
        public int Goal;
        public int Opened;
        public double Wade;
        public int[] Chain = Array.Empty<int>();
        public Vec2D[] Way = Array.Empty<Vec2D>();
    }

    readonly record struct CellKey(int Start, int Goal, long Radius, bool Heavy);
    sealed class KeptCells
    {
        public int End;
        public int Opened;
        public double Wade;
        public int[] Chain = Array.Empty<int>();
        public int[] Cells = Array.Empty<int>();
    }

    readonly Dictionary<WayKey, KeptWay> _keptWays = new();
    readonly Dictionary<CellKey, KeptCells> _keptCells = new();

    static int NextGen(ref int gen, int[] marks)
    {
        if (++gen == int.MaxValue)
        {
            Array.Clear(marks, 0, marks.Length);
            gen = 1;
        }
        return gen;
    }

    byte Ok(int c)
    {
        if (_okAt![c] == _okGen)
        {
            return _ok![c];
        }
        byte s = 0;
        int ri = Grid._region[c];
        if (ri >= 0 && (_qAllowed is null || _qAllowed[ri]) && Grid.Room(c, _qTeam) >= _qRadius)
        {
            s = Grid.StepCostPerMetre(c, _qHeavy, _qWet) > 0.0 ? (byte)(OkSide | OkStep) : OkSide;
        }
        _ok![c] = s;
        _okAt[c] = _okGen;
        return s;
    }

    bool OkCorner(int ax, int az, int bx, int bz) =>
        (Ok(bz * Grid.Nx + ax) & OkSide) != 0 && (Ok(az * Grid.Nx + bx) & OkSide) != 0;

    void LookBegin(int goal, long team, double radius, bool heavy, bool wet, bool[]? allowed)
    {
        int n = Grid.CellCount;
        if (_okAt is null)
        {
            _okAt = new int[n];
            _ok = new byte[n];
            _rvMark = new int[n];
            _rvQueue = new int[n];
            _clMark = new int[n];
            _clQueue = new int[n];
        }
        NextGen(ref _okGen, _okAt);
        (_qTeam, _qRadius, _qHeavy, _qWet, _qAllowed, _qGoal) = (team, radius, heavy, wet, allowed, goal);
        int gi = Grid._region[goal];
        _qGoalIn = gi >= 0 && (allowed is null || allowed[gi]) &&
                   (Grid.Room(goal, team) >= radius || Grid._land[goal] >= 0f) &&
                   Grid.StepCostPerMetre(goal, heavy, allowBridgedWater: true) > 0.0;
        _rvMark![goal] = NextGen(ref _rvGen, _rvMark);
        _rvQueue![0] = goal;
        _rvHead = 0;
        _rvTail = 1;
    }

    /// <returns>1 if unreachable, 0 if reachable, -1 if inconclusive within <paramref name="most"/> cells.</returns>
    int LookOn(int start, int most)
    {
        if (!_qGoalIn)
        {
            return 1;
        }
        int nx = Grid.Nx;
        int nz = Grid.Nz;
        while (_rvHead < _rvTail)
        {
            if (_rvTail > most)
            {
                return -1;
            }
            int cur = _rvQueue![_rvHead++];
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
                int w = z * nx + x;
                if (_rvMark![w] == _rvGen || (k >= 4 && !OkCorner(x, z, cx, cz)))
                {
                    continue;
                }
                if (w == start || _gen![w] == _curGen)
                {
                    return 0;
                }
                if ((Ok(w) & OkStep) == 0)
                {
                    continue;
                }
                _rvMark[w] = _rvGen;
                _rvQueue[_rvTail++] = w;
            }
        }
        return 1;
    }

    bool Closure(int start, out int count, out double nearest)
    {
        int goal = _qGoal;
        int gen = NextGen(ref _clGen, _clMark!);
        Vec2D gp = Grid.Center(goal);
        nearest = Grid.Center(start).DistanceTo(gp);
        _clMark![start] = gen;
        _clQueue![0] = start;
        int head = 0;
        int tail = 1;
        int nx = Grid.Nx;
        int nz = Grid.Nz;

        while (head < tail)
        {
            int cur = _clQueue[head++];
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
                int c = z * nx + x;
                if (_clMark[c] == gen || (k >= 4 && !OkCorner(cx, cz, x, z)))
                {
                    continue;
                }
                if (c == goal)
                {
                    if (_qGoalIn)
                    {
                        count = tail;
                        return false;
                    }
                    continue;
                }
                if ((Ok(c) & OkStep) == 0)
                {
                    continue;
                }
                _clMark[c] = gen;
                _clQueue[tail++] = c;
                double near = Grid.Center(c).DistanceTo(gp);
                if (near < nearest)
                {
                    nearest = near;
                }
            }
        }
        count = tail;
        return true;
    }

    LandParts PartsFor(double radius, bool heavy)
    {
        for (int i = 0; i < _parts.Count; i++)
        {
            LandParts p = _parts[i];
            if (p.Radius == radius && p.Heavy == heavy)
            {
                return p;
            }
        }
        var created = new LandParts { Radius = radius, Heavy = heavy, Label = new int[Grid.CellCount] };
        _parts.Add(created);
        return created;
    }

    double LandOnly(int c) => Grid._land[c] < 0f ? -1.0 : Grid._land[c];

    bool LandStep(int c, double radius, bool heavy) =>
        Grid._region[c] >= 0 && LandOnly(c) >= radius && Grid.StepCostPerMetre(c, heavy, allowBridgedWater: false) > 0.0;

    bool LandSide(int c, double radius) => Grid._region[c] >= 0 && LandOnly(c) >= radius;

    bool LandCorner(int ax, int az, int bx, int bz, double radius) =>
        LandSide(bz * Grid.Nx + ax, radius) && LandSide(az * Grid.Nx + bx, radius);

    int PartOf(LandParts parts, int c)
    {
        int lab = parts.Label[c];
        if (lab != 0)
        {
            return lab;
        }
        _partCells.Clear();
        _partQueue.Clear();
        parts.Label[c] = int.MinValue;
        _partCells.Add(c);
        _partQueue.Enqueue(c);
        bool big = false;
        int nx = Grid.Nx;
        int nz = Grid.Nz;
        int partMost = Config.LandPartMaxCells;

        while (_partQueue.Count > 0 && !big)
        {
            int cur = _partQueue.Dequeue();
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
                int q = z * nx + x;
                int ql = parts.Label[q];
                if (ql == int.MinValue || ql == NotOpen)
                {
                    continue;
                }
                if (!LandStep(q, parts.Radius, parts.Heavy))
                {
                    if (ql == 0)
                    {
                        parts.Label[q] = NotOpen;
                    }
                    continue;
                }
                if (k >= 4 && !LandCorner(cx, cz, x, z, parts.Radius))
                {
                    continue;
                }
                if (ql == BigPart || ql > 0 || _partCells.Count >= partMost)
                {
                    big = true;
                    break;
                }
                parts.Label[q] = int.MinValue;
                _partCells.Add(q);
                _partQueue.Enqueue(q);
            }
        }
        int id = big ? BigPart : parts.Next++;
        for (int i = 0; i < _partCells.Count; i++)
        {
            parts.Label[_partCells[i]] = id;
        }
        return id;
    }

    bool LandJoins(int start, int goal, double radius, bool heavy)
    {
        if (start == goal)
        {
            return true;
        }
        if (Grid._region[goal] < 0 || !(LandOnly(goal) >= radius || Grid._land[goal] >= 0f) ||
            Grid.StepCostPerMetre(goal, heavy, allowBridgedWater: true) <= 0.0)
        {
            return false;
        }

        LandParts parts = PartsFor(radius, heavy);
        int nx = Grid.Nx;
        int nz = Grid.Nz;
        int gx = goal % nx;
        int gz = goal / nx;
        int sx = start % nx;
        int sz = start / nx;

        Span<int> into = stackalloc int[8];
        int nInto = 0;
        bool intoBig = false;
        for (int k = 0; k < 8; k++)
        {
            int x = gx + Dx[k];
            int z = gz + Dz[k];
            if (x < 0 || z < 0 || x >= nx || z >= nz)
            {
                continue;
            }
            int w = z * nx + x;
            if (k >= 4 && !LandCorner(x, z, gx, gz, radius))
            {
                continue;
            }
            if (w == start)
            {
                return true;
            }
            if (!LandStep(w, radius, heavy))
            {
                continue;
            }
            int id = PartOf(parts, w);
            intoBig |= id == BigPart;
            if (id != BigPart)
            {
                into[nInto++] = id;
            }
        }
        if (nInto == 0 && !intoBig)
        {
            return false;
        }

        bool fromBig = false;
        bool fromAny = false;
        for (int k = 0; k < 8; k++)
        {
            int x = sx + Dx[k];
            int z = sz + Dz[k];
            if (x < 0 || z < 0 || x >= nx || z >= nz)
            {
                continue;
            }
            int v = z * nx + x;
            if (v == goal || !LandStep(v, radius, heavy) || (k >= 4 && !LandCorner(sx, sz, x, z, radius)))
            {
                continue;
            }
            fromAny = true;
            int id = intoBig ? PartOf(parts, v) : parts.Label[v];
            fromBig |= id == BigPart;
            for (int i = 0; i < nInto; i++)
            {
                if (into[i] == id)
                {
                    return true;
                }
            }
        }
        if (!fromAny)
        {
            return false;
        }
        return intoBig && fromBig;
    }

    static WayKey MakeWayKey(Vec2D from, Vec2D to, double radius, bool heavy) => new(
        BitConverter.DoubleToInt64Bits(from.X),
        BitConverter.DoubleToInt64Bits(from.Y),
        BitConverter.DoubleToInt64Bits(to.X),
        BitConverter.DoubleToInt64Bits(to.Y),
        BitConverter.DoubleToInt64Bits(radius),
        heavy);

    static bool SameChain(int[] kept, List<int>? chain)
    {
        int len = chain?.Count ?? 0;
        if (kept.Length != len)
        {
            return false;
        }
        for (int i = 0; i < len; i++)
        {
            if (kept[i] != chain![i])
            {
                return false;
            }
        }
        return true;
    }
}
