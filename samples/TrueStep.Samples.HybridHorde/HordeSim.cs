using TrueStep.Lockstep;
using TrueStep.Lockstep.Hybrid;
using TrueStep.Math;
using TrueStep.Nav;

namespace TrueStep.Samples.HybridHorde;

/// <summary>Per-tick local hero movement input.</summary>
public readonly record struct HeroInput(float MoveX, float MoveZ, bool Dash);

/// <summary>Compact authoritative state of one co-op hero (22 bytes on the wire).</summary>
public readonly record struct HeroState(int Id, Vec2F Position, Vec2F Velocity, float DashCooldown, short Hp);

/// <summary>Authoritative world event injected by the host into the deterministic horde tick.</summary>
public enum HordeEventKind : byte
{
    SpawnWave = 1,
    HeroHitAoe = 2,
    PlaceBarricade = 3,
    RemoveBarricade = 4,
}

/// <summary>Compact authoritative world event (17 bytes on the wire).</summary>
public readonly record struct HordeWorldEvent(HordeEventKind Kind, int ParamId, float X, float Z, float Value);

/// <summary>
/// Shared deterministic hero movement model run identically by local client prediction
/// (<see cref="PredictedActorBuffer{TInput, TState}"/>) and the host's authoritative hero step.
/// </summary>
public sealed class HeroModel : IPredictedActorModel<HeroInput, HeroState>
{
    public const double HeroRadius = 0.55;
    public const double MoveSpeed = 8.5;
    public const double DashSpeed = 20.0;
    public const float DashCooldownSeconds = 1.5f;

    readonly ClearanceGrid _grid;

    public HeroModel(ClearanceGrid grid) => _grid = grid;

    public HeroState Step(HeroState state, HeroInput input, double dt)
    {
        float cd = DetMath.Max(0f, state.DashCooldown - (float)dt);
        Vec2F dir = new Vec2F(input.MoveX, input.MoveZ).Normalized();
        double speed = MoveSpeed;
        if (input.Dash && cd <= 0f && dir.LengthSquared() > 0f)
        {
            speed = DashSpeed;
            cd = DashCooldownSeconds;
        }

        Vec2F vel = dir * (float)speed;
        Vec2F nextPos = state.Position + vel * (float)dt;
        Vec2D candidate = nextPos.ToDouble();

        // Keep hero strictly inside clearance-valid ground (axis-sliding fallback against cliffs/boulders).
        if (!CanStand(candidate))
        {
            Vec2D slideX = new(candidate.X, state.Position.Y);
            Vec2D slideZ = new(state.Position.X, candidate.Y);
            if (CanStand(slideX))
            {
                nextPos = slideX.ToFloat();
            }
            else if (CanStand(slideZ))
            {
                nextPos = slideZ.ToFloat();
            }
            else
            {
                nextPos = state.Position;
                vel = Vec2F.Zero;
            }
        }

        return new HeroState(state.Id, nextPos, vel, cd, state.Hp);
    }

    bool CanStand(Vec2D p)
    {
        int c = _grid.CellAt(p);
        return c >= 0 && _grid.Room(c) >= HeroRadius;
    }
}

/// <summary>Compact binary codec for <see cref="HybridTickFrame{THeroState, TWorldEvent}"/> in the horde demo.</summary>
public sealed class HordeFrameCodec : IHybridFrameCodec<HeroState, HordeWorldEvent>
{
    public void WriteHero(BinaryWriter w, HeroState h)
    {
        w.Write((byte)h.Id);
        w.Write(BitConverter.SingleToInt32Bits(h.Position.X));
        w.Write(BitConverter.SingleToInt32Bits(h.Position.Y));
        w.Write(BitConverter.SingleToInt32Bits(h.Velocity.X));
        w.Write(BitConverter.SingleToInt32Bits(h.Velocity.Y));
        w.Write(BitConverter.SingleToInt32Bits(h.DashCooldown));
        w.Write(h.Hp);
    }

    public HeroState ReadHero(BinaryReader r)
    {
        int id = r.ReadByte();
        float px = BitConverter.Int32BitsToSingle(r.ReadInt32());
        float pz = BitConverter.Int32BitsToSingle(r.ReadInt32());
        float vx = BitConverter.Int32BitsToSingle(r.ReadInt32());
        float vz = BitConverter.Int32BitsToSingle(r.ReadInt32());
        float cd = BitConverter.Int32BitsToSingle(r.ReadInt32());
        short hp = r.ReadInt16();
        return new HeroState(id, new Vec2F(px, pz), new Vec2F(vx, vz), cd, hp);
    }

    public void WriteEvent(BinaryWriter w, HordeWorldEvent e)
    {
        w.Write((byte)e.Kind);
        w.Write(e.ParamId);
        w.Write(BitConverter.SingleToInt32Bits(e.X));
        w.Write(BitConverter.SingleToInt32Bits(e.Z));
        w.Write(BitConverter.SingleToInt32Bits(e.Value));
    }

    public HordeWorldEvent ReadEvent(BinaryReader r)
    {
        var kind = (HordeEventKind)r.ReadByte();
        int paramId = r.ReadInt32();
        float x = BitConverter.Int32BitsToSingle(r.ReadInt32());
        float z = BitConverter.Int32BitsToSingle(r.ReadInt32());
        float val = BitConverter.Int32BitsToSingle(r.ReadInt32());
        return new HordeWorldEvent(kind, paramId, x, z, val);
    }
}

/// <summary>
/// Deterministic co-op horde world driven by compact host frames (hero states + spawns + hits + barricades).
/// Uses packed Structure-of-Arrays enemy storage and a <see cref="ClearanceFlowField"/> so 1,000 to 50,000+
/// enemies path around cliffs, ramps, boulders, and player barricades deterministically with zero per-enemy network traffic.
/// </summary>
public sealed class HordeWorldSim : IHybridWorldSim<HeroState, HordeWorldEvent>
{
    public const double TickRateHz = 20.0;
    public const double TickDt = 1.0 / TickRateHz;
    public const double EnemyRadius = 0.35;
    public const float EnemySpeed = 4.2f;

    public long Tick { get; private set; }
    public int AliveEnemies { get; private set; }
    public int TotalKills { get; private set; }
    public ClearanceGrid Grid { get; }
    public ClearanceFlowField Flow { get; }

    readonly DetRng _rng;
    readonly List<HeroState> _heroes = new();
    readonly List<DynamicObstacle> _barricades = new();
    readonly List<Vec2D> _heroTargetScratch = new();

    float[] _ex;
    float[] _ez;
    float[] _ehp;
    byte[] _ealive;
    int _enemyCount;
    bool _flowDirty = true;

    public HordeWorldSim(ulong seed, int initialCapacity = 4096)
    {
        _rng = new DetRng(seed);
        Grid = new ClearanceGrid(BuildArenaSource());
        Flow = new ClearanceFlowField(Grid);
        int cap = DetMath.Max(64, initialCapacity);
        _ex = new float[cap];
        _ez = new float[cap];
        _ehp = new float[cap];
        _ealive = new byte[cap];
    }

    public static ProceduralClearanceSource BuildArenaSource() =>
        new ProceduralClearanceSource(0, 0, 80, 80)
            .AddCliffWithRamp(new Vec2D(0, 28), new Vec2D(80, 28), rampT: 0.28, rampWidth: 6.0, halfThickness: 1.0)
            .AddCliffWithRamp(new Vec2D(0, 54), new Vec2D(80, 54), rampT: 0.72, rampWidth: 6.0, halfThickness: 1.0)
            .AddCircle(new Vec2D(20, 14), 2.5)
            .AddCircle(new Vec2D(58, 41), 3.0)
            .AddCircle(new Vec2D(36, 41), 2.5)
            .AddStream(new Vec2D(0, 68), new Vec2D(80, 68), halfWidth: 2.0, bridged: true)
            .AddBridgeDeck(new Vec2D(36, 65), new Vec2D(44, 71));

    /// <summary>Spawns <paramref name="count"/> enemies deterministically around <paramref name="origin"/>.</summary>
    public void SpawnEnemies(int count, Vec2D origin, double spreadRadius)
    {
        EnsureCapacity(_enemyCount + count);
        for (int i = 0; i < count; i++)
        {
            double angle = _rng.Range(0.0, DetMath.Tau);
            double dist = DetMath.Sqrt(_rng.NextDouble()) * spreadRadius;
            var (s, c) = DetMath.SinCos(angle);
            double x = DetMath.Clamp(origin.X + c * dist, 3.0, 77.0);
            double z = DetMath.Clamp(origin.Y + s * dist, 3.0, 77.0);
            int idx = _enemyCount++;
            _ex[idx] = (float)x;
            _ez[idx] = (float)z;
            _ehp[idx] = 30f;
            _ealive[idx] = 1;
            AliveEnemies++;
        }
    }

    /// <summary>Test/demo helper to intentionally inject a 1-enemy state perturbation for desync verification.</summary>
    public void PerturbEnemyHpForTest(int enemyIndex, float delta)
    {
        if (enemyIndex >= 0 && enemyIndex < _enemyCount)
        {
            _ehp[enemyIndex] += delta;
        }
    }

    public void ApplyHostFrame(HybridTickFrame<HeroState, HordeWorldEvent> frame)
    {
        _heroes.Clear();
        for (int i = 0; i < frame.Heroes.Count; i++)
        {
            _heroes.Add(frame.Heroes[i]);
        }

        for (int i = 0; i < frame.Events.Count; i++)
        {
            HordeWorldEvent e = frame.Events[i];
            switch (e.Kind)
            {
                case HordeEventKind.SpawnWave:
                    SpawnEnemies(e.ParamId, new Vec2D(e.X, e.Z), e.Value);
                    break;

                case HordeEventKind.HeroHitAoe:
                    ApplyAoeHit(e.X, e.Z, e.Value, damage: 35f);
                    break;

                case HordeEventKind.PlaceBarricade:
                    _barricades.Add(new DynamicObstacle(e.ParamId, new Vec2D(e.X, e.Z), e.Value));
                    _flowDirty = true;
                    break;

                case HordeEventKind.RemoveBarricade:
                    _barricades.RemoveAll(b => b.Id == e.ParamId);
                    _flowDirty = true;
                    break;
            }
        }
    }

    public void Step()
    {
        Tick++;

        // Rebuild multi-target flow field every 5 ticks (4 Hz) or immediately on barricade change.
        if (_heroes.Count > 0 && (_flowDirty || Tick % 5 == 1))
        {
            _heroTargetScratch.Clear();
            for (int i = 0; i < _heroes.Count; i++)
            {
                _heroTargetScratch.Add(_heroes[i].Position.ToDouble());
            }
            Flow.Rebuild(_heroTargetScratch, EnemyRadius, _barricades);
            _flowDirty = false;
        }

        // Advance all alive enemies along the clearance flow field in O(1) per enemy.
        float stepDist = EnemySpeed * (float)TickDt;
        int n = _enemyCount;
        float[] ex = _ex;
        float[] ez = _ez;
        byte[] alive = _ealive;
        ClearanceFlowField flow = Flow;

        for (int i = 0; i < n; i++)
        {
            if (alive[i] == 0)
            {
                continue;
            }
            Vec2D dir = flow.SampleDirection(new Vec2D(ex[i], ez[i]));
            float nx = DetMath.Clamp(ex[i] + (float)dir.X * stepDist, 1.5f, 78.5f);
            float nz = DetMath.Clamp(ez[i] + (float)dir.Y * stepDist, 1.5f, 78.5f);
            ex[i] = nx;
            ez[i] = nz;
        }
    }

    public ulong ComputeStateHash()
    {
        var h = new StateHasher();
        h.Add(Tick);
        _rng.HashInto(ref h);
        h.Add(AliveEnemies);
        h.Add(TotalKills);
        h.Add(_barricades.Count);
        for (int i = 0; i < _barricades.Count; i++)
        {
            DynamicObstacle b = _barricades[i];
            h.Add(b.Id);
            h.Add(b.Position);
            h.Add(b.Radius);
        }
        h.Add(_heroes.Count);
        for (int i = 0; i < _heroes.Count; i++)
        {
            HeroState hero = _heroes[i];
            h.Add(hero.Id);
            h.Add(hero.Position);
            h.Add(hero.Hp);
        }
        h.Add(_enemyCount);
        for (int i = 0; i < _enemyCount; i++)
        {
            h.Add(_ealive[i]);
            if (_ealive[i] != 0)
            {
                h.Add(_ex[i]);
                h.Add(_ez[i]);
                h.Add(_ehp[i]);
            }
        }
        return h.Value;
    }

    public byte[] CaptureSnapshot()
    {
        var (s0, s1, s2, s3) = _rng.Capture();
        using var ms = new MemoryStream(1024 + _enemyCount * 13);
        using (var w = new BinaryWriter(ms))
        {
            w.Write(Tick);
            w.Write(s0); w.Write(s1); w.Write(s2); w.Write(s3);
            w.Write(AliveEnemies);
            w.Write(TotalKills);

            w.Write(_heroes.Count);
            for (int i = 0; i < _heroes.Count; i++)
            {
                HeroState h = _heroes[i];
                w.Write(h.Id);
                w.Write(BitConverter.SingleToInt32Bits(h.Position.X));
                w.Write(BitConverter.SingleToInt32Bits(h.Position.Y));
                w.Write(BitConverter.SingleToInt32Bits(h.Velocity.X));
                w.Write(BitConverter.SingleToInt32Bits(h.Velocity.Y));
                w.Write(BitConverter.SingleToInt32Bits(h.DashCooldown));
                w.Write(h.Hp);
            }

            w.Write(_barricades.Count);
            for (int i = 0; i < _barricades.Count; i++)
            {
                DynamicObstacle b = _barricades[i];
                w.Write(b.Id);
                w.Write(BitConverter.DoubleToInt64Bits(b.Position.X));
                w.Write(BitConverter.DoubleToInt64Bits(b.Position.Y));
                w.Write(BitConverter.DoubleToInt64Bits(b.Radius));
            }

            w.Write(_enemyCount);
            for (int i = 0; i < _enemyCount; i++)
            {
                w.Write(_ealive[i]);
                w.Write(BitConverter.SingleToInt32Bits(_ex[i]));
                w.Write(BitConverter.SingleToInt32Bits(_ez[i]));
                w.Write(BitConverter.SingleToInt32Bits(_ehp[i]));
            }
        }
        return ms.ToArray();
    }

    public void RestoreSnapshot(byte[] snapshot)
    {
        using var ms = new MemoryStream(snapshot, writable: false);
        using var r = new BinaryReader(ms);
        Tick = r.ReadInt64();
        _rng.Restore(r.ReadUInt64(), r.ReadUInt64(), r.ReadUInt64(), r.ReadUInt64());
        AliveEnemies = r.ReadInt32();
        TotalKills = r.ReadInt32();

        int hCount = r.ReadInt32();
        _heroes.Clear();
        for (int i = 0; i < hCount; i++)
        {
            int id = r.ReadInt32();
            float px = BitConverter.Int32BitsToSingle(r.ReadInt32());
            float pz = BitConverter.Int32BitsToSingle(r.ReadInt32());
            float vx = BitConverter.Int32BitsToSingle(r.ReadInt32());
            float vz = BitConverter.Int32BitsToSingle(r.ReadInt32());
            float cd = BitConverter.Int32BitsToSingle(r.ReadInt32());
            short hp = r.ReadInt16();
            _heroes.Add(new HeroState(id, new Vec2F(px, pz), new Vec2F(vx, vz), cd, hp));
        }

        int bCount = r.ReadInt32();
        _barricades.Clear();
        for (int i = 0; i < bCount; i++)
        {
            long id = r.ReadInt64();
            double x = BitConverter.Int64BitsToDouble(r.ReadInt64());
            double z = BitConverter.Int64BitsToDouble(r.ReadInt64());
            double rad = BitConverter.Int64BitsToDouble(r.ReadInt64());
            _barricades.Add(new DynamicObstacle(id, new Vec2D(x, z), rad));
        }

        int eCount = r.ReadInt32();
        EnsureCapacity(eCount);
        _enemyCount = eCount;
        for (int i = 0; i < eCount; i++)
        {
            _ealive[i] = r.ReadByte();
            _ex[i] = BitConverter.Int32BitsToSingle(r.ReadInt32());
            _ez[i] = BitConverter.Int32BitsToSingle(r.ReadInt32());
            _ehp[i] = BitConverter.Int32BitsToSingle(r.ReadInt32());
        }

        Grid.ForgetDynamicObstacles();
        if (_barricades.Count > 0)
        {
            Grid.SyncObstacles(_barricades);
        }
        // Rebuild flow field immediately to match live state when restoring between flow-rebuild ticks.
        if (_heroes.Count > 0)
        {
            _heroTargetScratch.Clear();
            for (int i = 0; i < _heroes.Count; i++)
            {
                _heroTargetScratch.Add(_heroes[i].Position.ToDouble());
            }
            Flow.Rebuild(_heroTargetScratch, EnemyRadius, _barricades);
            _flowDirty = false;
        }
    }

    void ApplyAoeHit(float cx, float cz, float radius, float damage)
    {
        float rSq = radius * radius;
        for (int i = 0; i < _enemyCount; i++)
        {
            if (_ealive[i] == 0)
            {
                continue;
            }
            float dx = _ex[i] - cx;
            float dz = _ez[i] - cz;
            if (dx * dx + dz * dz <= rSq)
            {
                _ehp[i] -= damage;
                if (_ehp[i] <= 0f)
                {
                    _ealive[i] = 0;
                    AliveEnemies--;
                    TotalKills++;
                }
            }
        }
    }

    void EnsureCapacity(int required)
    {
        if (required <= _ex.Length)
        {
            return;
        }
        int cap = _ex.Length;
        while (cap < required)
        {
            cap *= 2;
        }
        Array.Resize(ref _ex, cap);
        Array.Resize(ref _ez, cap);
        Array.Resize(ref _ehp, cap);
        Array.Resize(ref _ealive, cap);
    }
}
