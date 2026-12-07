using TrueStep.Math;

namespace TrueStep.Nav;

/// <summary>
/// Deterministic multi-target Dijkstra flow field built directly on top of <see cref="ClearanceGrid"/>.
/// Designed for co-op action / horde games where 1,000 to 50,000+ enemies steer toward 1-4 heroes simultaneously
/// around cliffs, ramps, boulders, and dynamic buildings in O(1) per enemy per tick with zero per-tick allocations.
/// </summary>
public sealed class ClearanceFlowField
{
    const double Diag = 1.4142135623730951;
    static readonly int[] Dx = { 1, -1, 0, 0, 1, 1, -1, -1 };
    static readonly int[] Dz = { 0, 0, 1, -1, 1, -1, 1, -1 };

    /// <summary>Underlying clearance grid.</summary>
    public ClearanceGrid Grid { get; }

    /// <summary>Agent body radius this flow field was computed for.</summary>
    public double Radius { get; private set; }

    /// <summary>Number of cells reached during the last <see cref="Rebuild(IReadOnlyList{Vec2D}, double, IReadOnlyList{DynamicObstacle}?, long, bool, double)"/>.</summary>
    public int ReachedCells { get; private set; }

    readonly float[] _cost;
    readonly float[] _dirX;
    readonly float[] _dirZ;
    readonly int[] _gen;
    readonly byte[] _closed;
    int _curGen;

    int[] _heapItems = new int[512];
    double[] _heapKeys = new double[512];
    int _heapCount;

    /// <summary>Allocates a reusable flow field matching <paramref name="grid"/>'s cell dimensions.</summary>
    public ClearanceFlowField(ClearanceGrid grid)
    {
        Grid = grid ?? throw new ArgumentNullException(nameof(grid));
        int n = grid.CellCount;
        _cost = new float[n];
        _dirX = new float[n];
        _dirZ = new float[n];
        _gen = new int[n];
        _closed = new byte[n];
    }

    /// <summary>
    /// Rebuilds the multi-target flow field toward all <paramref name="targets"/> (e.g. 1-4 co-op heroes)
    /// for bodies of <paramref name="radius"/>. Deterministic cell-index tie-breaking guarantees bit-identical
    /// steering directions across platforms.
    /// </summary>
    public void Rebuild(
        IReadOnlyList<Vec2D> targets,
        double radius,
        IReadOnlyList<DynamicObstacle>? obstacles = null,
        long team = ClearanceGrid.AnyTeam,
        bool heavy = false,
        double maxDistance = double.PositiveInfinity)
    {
        Radius = radius;
        Grid.PrepareQuery(obstacles, team);

        if (++_curGen == int.MaxValue)
        {
            Array.Clear(_gen, 0, _gen.Length);
            _curGen = 1;
        }
        _heapCount = 0;
        ReachedCells = 0;

        int nx = Grid.Nx;
        int nz = Grid.Nz;
        double cell = Grid.Cell;
        double tightThreshold = radius + Grid.Config.CellSlack + Grid.Config.Margin;
        double tightCost = Grid.Config.TightCost;

        // Seed all valid target cells (or their nearest passable cell within 3 m if a hero hugs a cliff/pillar).
        for (int i = 0; i < targets.Count; i++)
        {
            int seed = FindSeedCell(targets[i], team, radius);
            if (seed < 0)
            {
                continue;
            }
            if (_gen[seed] != _curGen || 0.0 < _cost[seed])
            {
                _gen[seed] = _curGen;
                _closed[seed] = 0;
                _cost[seed] = 0f;
                Push(seed, 0.0);
            }
        }

        // Multi-source Dijkstra integration
        while (_heapCount > 0)
        {
            int cur = Pop();
            if (_closed[cur] != 0)
            {
                continue;
            }
            _closed[cur] = 1;
            ReachedCells++;

            double curCost = _cost[cur];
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
                if (_gen[nb] == _curGen && _closed[nb] != 0)
                {
                    continue;
                }
                if (Grid._region[nb] < 0)
                {
                    continue;
                }
                double room = Grid.Room(nb, team);
                if (room < radius)
                {
                    continue;
                }
                if (k >= 4)
                {
                    int sideA = z * nx + cx;
                    int sideB = cz * nx + x;
                    if (Grid._region[sideA] < 0 || Grid._region[sideB] < 0 ||
                        Grid.Room(sideA, team) < radius || Grid.Room(sideB, team) < radius)
                    {
                        continue; // prevent diagonal corner cutting around cliffs or buildings
                    }
                }

                double per = Grid.StepCostPerMetre(nb, heavy, allowBridgedWater: false);
                if (per <= 0.0)
                {
                    continue;
                }
                if (room < tightThreshold)
                {
                    per *= tightCost;
                }
                double nextCost = curCost + (k >= 4 ? Diag : 1.0) * cell * per;
                if (nextCost > maxDistance)
                {
                    continue;
                }

                if (_gen[nb] != _curGen || nextCost < _cost[nb])
                {
                    _gen[nb] = _curGen;
                    _closed[nb] = 0;
                    _cost[nb] = (float)nextCost;
                    Push(nb, nextCost);
                }
            }
        }

        // Compute normalized downhill steering vectors for every reached cell (gradient where open, best neighbor near walls).
        int gen = _curGen;
        for (int c = 0; c < Grid.CellCount; c++)
        {
            if (_gen[c] != gen)
            {
                _dirX[c] = 0f;
                _dirZ[c] = 0f;
                continue;
            }
            float myCost = _cost[c];
            if (myCost == 0f)
            {
                _dirX[c] = 0f;
                _dirZ[c] = 0f;
                continue;
            }

            int cx = c % nx;
            int cz = c / nx;
            bool leftOk = cx > 0 && _gen[c - 1] == gen;
            bool rightOk = cx + 1 < nx && _gen[c + 1] == gen;
            bool downOk = cz > 0 && _gen[c - nx] == gen;
            bool upOk = cz + 1 < nz && _gen[c + nx] == gen;

            double vx;
            double vz;
            if (leftOk && rightOk && downOk && upOk)
            {
                vx = _cost[c - 1] - _cost[c + 1];
                vz = _cost[c - nx] - _cost[c + nx];
                double lenSq = vx * vx + vz * vz;
                if (lenSq > 1e-10)
                {
                    double inv = 1.0 / DetMath.Sqrt(lenSq);
                    _dirX[c] = (float)(vx * inv);
                    _dirZ[c] = (float)(vz * inv);
                    continue;
                }
            }

            // Fallback near obstacle boundaries or saddles: steer directly to the lowest-cost reachable neighbor (corner-safe).
            int bestK = -1;
            float bestC = myCost;
            for (int k = 0; k < 8; k++)
            {
                int x = cx + Dx[k];
                int z = cz + Dz[k];
                if (x < 0 || z < 0 || x >= nx || z >= nz)
                {
                    continue;
                }
                int nb = z * nx + x;
                if (_gen[nb] != gen)
                {
                    continue;
                }
                if (k >= 4 && (_gen[z * nx + cx] != gen || _gen[cz * nx + x] != gen))
                {
                    continue;
                }
                float nc = _cost[nb];
                if (nc < bestC)
                {
                    bestC = nc;
                    bestK = k;
                }
            }

            if (bestK >= 0)
            {
                vx = Dx[bestK];
                vz = Dz[bestK];
                double inv = bestK >= 4 ? 1.0 / Diag : 1.0;
                _dirX[c] = (float)(vx * inv);
                _dirZ[c] = (float)(vz * inv);
            }
            else
            {
                _dirX[c] = 0f;
                _dirZ[c] = 0f;
            }
        }
    }

    /// <summary>Returns the remaining integrated flow cost from <paramref name="position"/>, or <see cref="double.PositiveInfinity"/> if unreachable.</summary>
    public double SampleCost(Vec2D position)
    {
        int c = Grid.CellAt(position);
        return c >= 0 && _gen[c] == _curGen ? _cost[c] : double.PositiveInfinity;
    }

    /// <summary>
    /// O(1) steering direction lookup at <paramref name="position"/>. Returns a unit <see cref="Vec2D"/> pointing
    /// downhill toward the nearest reachable target; recovers gracefully if <paramref name="position"/> was nudged
    /// slightly into a tight/blocked cell by steering toward the nearest reached neighbor cell.
    /// </summary>
    public Vec2D SampleDirection(Vec2D position)
    {
        int c = Grid.CellAt(position);
        if (c < 0)
        {
            return Vec2D.Zero;
        }
        if (_gen[c] == _curGen)
        {
            return new Vec2D(_dirX[c], _dirZ[c]);
        }

        // Recovery if crowded unit got pushed 1 cell into a tight boundary: steer toward nearest reached neighbor.
        int cx = c % Grid.Nx;
        int cz = c / Grid.Nx;
        int bestNb = -1;
        float bestCost = float.PositiveInfinity;
        for (int k = 0; k < 8; k++)
        {
            int x = cx + Dx[k];
            int z = cz + Dz[k];
            if (x < 0 || z < 0 || x >= Grid.Nx || z >= Grid.Nz)
            {
                continue;
            }
            int nb = z * Grid.Nx + x;
            if (_gen[nb] == _curGen && _cost[nb] < bestCost)
            {
                bestCost = _cost[nb];
                bestNb = nb;
            }
        }
        if (bestNb >= 0)
        {
            return (Grid.Center(bestNb) - position).Normalized();
        }
        return Vec2D.Zero;
    }

    /// <summary>Computes a deterministic 64-bit hash of the current integrated flow field.</summary>
    public ulong ComputeHash()
    {
        var h = new StateHasher();
        h.Add(ReachedCells);
        int gen = _curGen;
        for (int c = 0; c < Grid.CellCount; c++)
        {
            if (_gen[c] == gen)
            {
                h.Add(c);
                h.Add(_cost[c]);
                h.Add(_dirX[c]);
                h.Add(_dirZ[c]);
            }
        }
        return h.Value;
    }

    int FindSeedCell(Vec2D target, long team, double radius)
    {
        int c0 = Grid.CellAt(target);
        if (c0 >= 0 && Grid._region[c0] >= 0 && Grid.Room(c0, team) >= radius)
        {
            return c0;
        }
        const double reach = 3.0;
        int best = -1;
        double bestD = double.PositiveInfinity;
        int ix0 = DetMath.Max(0, DetMath.ToInt32Trunc(DetMath.Floor((target.X - reach - Grid.X0) / Grid.Cell)));
        int ix1 = DetMath.Min(Grid.Nx - 1, DetMath.ToInt32Trunc(DetMath.Floor((target.X + reach - Grid.X0) / Grid.Cell)));
        int iz0 = DetMath.Max(0, DetMath.ToInt32Trunc(DetMath.Floor((target.Y - reach - Grid.Z0) / Grid.Cell)));
        int iz1 = DetMath.Min(Grid.Nz - 1, DetMath.ToInt32Trunc(DetMath.Floor((target.Y + reach - Grid.Z0) / Grid.Cell)));
        for (int iz = iz0; iz <= iz1; iz++)
        {
            double pz = Grid.Z0 + (iz + 0.5) * Grid.Cell;
            int row = iz * Grid.Nx;
            for (int ix = ix0; ix <= ix1; ix++)
            {
                int c = row + ix;
                if (Grid._region[c] < 0 || Grid.Room(c, team) < radius)
                {
                    continue;
                }
                double d = new Vec2D(Grid.X0 + (ix + 0.5) * Grid.Cell, pz).DistanceSquaredTo(target);
                if (d < bestD || (d == bestD && c < best))
                {
                    bestD = d;
                    best = c;
                }
            }
        }
        return best;
    }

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
}
