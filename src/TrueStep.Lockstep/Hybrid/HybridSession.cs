using TrueStep.Math;

namespace TrueStep.Lockstep.Hybrid;

/// <summary>
/// Deterministic horde/world simulation driven by compact authoritative <see cref="HybridTickFrame{THeroState, TWorldEvent}"/>
/// frames (authoritative hero positions + spawns + hits). Every peer runs this simulation locally so enemy positions,
/// pathing, projectiles, and deaths never cross the wire.
/// </summary>
public interface IHybridWorldSim<THeroState, TWorldEvent>
{
    /// <summary>Current simulation tick.</summary>
    long Tick { get; }

    /// <summary>Applies the host's authoritative hero states and world events for the upcoming tick.</summary>
    void ApplyHostFrame(HybridTickFrame<THeroState, TWorldEvent> frame);

    /// <summary>Steps the deterministic horde/world simulation forward by one tick.</summary>
    void Step();

    /// <summary>Computes a deterministic 64-bit state hash across all world/horde entities and RNG state.</summary>
    ulong ComputeStateHash();

    /// <summary>Captures a complete binary snapshot for checkpoints and mid-run rejoin.</summary>
    byte[] CaptureSnapshot();

    /// <summary>Restores the simulation to a snapshot previously produced by <see cref="CaptureSnapshot"/>.</summary>
    void RestoreSnapshot(byte[] snapshot);
}

/// <summary>Snapshot packet sent by a <see cref="HybridHost{THeroState, TWorldEvent}"/> to a mid-run rejoining client.</summary>
/// <param name="Tick">Simulation tick of the snapshot.</param>
/// <param name="StateHash">Authoritative state hash at <paramref name="Tick"/>.</param>
/// <param name="Snapshot">Binary snapshot payload.</param>
public sealed record HybridResumePacket(long Tick, ulong StateHash, byte[] Snapshot);

/// <summary>Wire bandwidth telemetry recorded by <see cref="HybridHost{THeroState, TWorldEvent}"/> or <see cref="HybridClient{THeroState, TWorldEvent}"/>.</summary>
public sealed class HybridBandwidthStats
{
    /// <summary>Total wire frame bytes encoded or decoded.</summary>
    public long TotalBytes { get; private set; }

    /// <summary>Total tick frames encoded or decoded.</summary>
    public long TotalFrames { get; private set; }

    /// <summary>Largest single tick frame observed (in bytes).</summary>
    public int PeakFrameBytes { get; private set; }

    /// <summary>Mean wire bytes per tick frame.</summary>
    public double AverageBytesPerFrame => TotalFrames == 0 ? 0.0 : (double)TotalBytes / TotalFrames;

    /// <summary>Average wire throughput in bytes/second at <paramref name="tickRateHz"/>.</summary>
    public double BytesPerSecond(double tickRateHz) => AverageBytesPerFrame * tickRateHz;

    /// <summary>Average wire throughput in KiB/second at <paramref name="tickRateHz"/>.</summary>
    public double KilobytesPerSecond(double tickRateHz) => BytesPerSecond(tickRateHz) / 1024.0;

    internal void Record(int bytes)
    {
        TotalBytes += bytes;
        TotalFrames++;
        if (bytes > PeakFrameBytes)
        {
            PeakFrameBytes = bytes;
        }
    }

    /// <summary>Resets all accumulated counters.</summary>
    public void Reset()
    {
        TotalBytes = 0;
        TotalFrames = 0;
        PeakFrameBytes = 0;
    }
}

/// <summary>Result of replaying a <see cref="HybridClient{THeroState, TWorldEvent}"/> checkpoint after a desync.</summary>
public sealed record HybridDesyncReport(
    long DesyncTick,
    ulong HostHash,
    ulong ClientLiveHash,
    ulong? ClientReplayedHash,
    long CheckpointTick,
    bool LocalReplayMatchedLive,
    string Summary);

/// <summary>
/// Host-side coordinator for hybrid action/horde lockstep: collects authoritative hero states and world events,
/// steps the deterministic world simulation, emits compact serialized <see cref="HybridTickFrame{THeroState, TWorldEvent}"/>
/// packets, stamps rolling state hashes, and captures mid-run rejoin packets.
/// </summary>
public sealed class HybridHost<THeroState, TWorldEvent>
{
    readonly IHybridWorldSim<THeroState, TWorldEvent> _sim;
    readonly IHybridFrameCodec<THeroState, TWorldEvent> _codec;
    readonly List<TWorldEvent> _pendingEvents = new();

    /// <summary>Number of ticks between authoritative hash stamps in emitted frames.</summary>
    public long HashEvery { get; }

    /// <summary>Wire bandwidth statistics for all emitted frames.</summary>
    public HybridBandwidthStats Bandwidth { get; } = new();

    /// <summary>Creates a hybrid host driving <paramref name="sim"/>.</summary>
    public HybridHost(
        IHybridWorldSim<THeroState, TWorldEvent> sim,
        IHybridFrameCodec<THeroState, TWorldEvent> codec,
        long hashEvery = 30)
    {
        _sim = sim ?? throw new ArgumentNullException(nameof(sim));
        _codec = codec ?? throw new ArgumentNullException(nameof(codec));
        if (hashEvery <= 0) throw new ArgumentOutOfRangeException(nameof(hashEvery));
        HashEvery = hashEvery;
    }

    /// <summary>Queues an authoritative world event (spawn, hit, obstacle build/destroy, pickup) for the next tick frame.</summary>
    public void QueueEvent(TWorldEvent worldEvent) => _pendingEvents.Add(worldEvent);

    /// <summary>
    /// Advances the host's deterministic world simulation by one tick with <paramref name="authoritativeHeroes"/>
    /// and all queued events, returning both the frame object and its compact serialized wire bytes.
    /// </summary>
    public (HybridTickFrame<THeroState, TWorldEvent> Frame, byte[] WireBytes) StepAndEmit(IReadOnlyList<THeroState> authoritativeHeroes)
    {
        long nextTick = _sim.Tick + 1;
        TWorldEvent[] events = _pendingEvents.Count == 0 ? Array.Empty<TWorldEvent>() : _pendingEvents.ToArray();
        _pendingEvents.Clear();

        var inputFrame = new HybridTickFrame<THeroState, TWorldEvent>(nextTick, authoritativeHeroes, events, hostStateHash: null);
        _sim.ApplyHostFrame(inputFrame);
        _sim.Step();

        ulong? hash = _sim.Tick % HashEvery == 0 ? _sim.ComputeStateHash() : null;
        var emitted = new HybridTickFrame<THeroState, TWorldEvent>(_sim.Tick, authoritativeHeroes, events, hash);
        byte[] wire = HybridFrameSerializer.Encode(emitted, _codec);
        Bandwidth.Record(wire.Length);
        return (emitted, wire);
    }

    /// <summary>Captures a complete snapshot packet so a mid-run rejoining client can sync immediately.</summary>
    public HybridResumePacket CaptureResumePacket() =>
        new(_sim.Tick, _sim.ComputeStateHash(), _sim.CaptureSnapshot());
}

/// <summary>
/// Client-side coordinator for hybrid action/horde lockstep: decodes compact authoritative frames from the host,
/// steps its local deterministic horde simulation, verifies rolling host hashes, maintains periodic checkpoints
/// for desync forensics, and supports mid-run snapshot <see cref="Resume"/>.
/// </summary>
public sealed class HybridClient<THeroState, TWorldEvent>
{
    readonly IHybridWorldSim<THeroState, TWorldEvent> _sim;
    readonly IHybridFrameCodec<THeroState, TWorldEvent> _codec;
    readonly List<(long Tick, byte[] Snapshot)> _checkpoints = new();
    readonly SortedDictionary<long, byte[]> _frameHistory = new();
    readonly SortedDictionary<long, ulong> _liveHashes = new();

    /// <summary>Number of ticks between rolling local checkpoints (for desync self-check).</summary>
    public long CheckpointEvery { get; }

    /// <summary>Maximum number of rolling checkpoints retained.</summary>
    public int MaxCheckpoints { get; }

    /// <summary>First tick where client state hash disagreed with the host's stamped hash, or -1 if synchronized.</summary>
    public long DesyncTick { get; private set; } = -1;

    /// <summary>Host hash reported at <see cref="DesyncTick"/>.</summary>
    public ulong DesyncHostHash { get; private set; }

    /// <summary>Local hash computed at <see cref="DesyncTick"/>.</summary>
    public ulong DesyncClientHash { get; private set; }

    /// <summary>Wire bandwidth statistics for all received frames.</summary>
    public HybridBandwidthStats Bandwidth { get; } = new();

    /// <summary>Raised once when a host hash check fails: <c>(tick, hostHash, localHash)</c>.</summary>
    public event Action<long, ulong, ulong>? DesyncDetected;

    /// <summary>Creates a hybrid client driving <paramref name="sim"/>.</summary>
    public HybridClient(
        IHybridWorldSim<THeroState, TWorldEvent> sim,
        IHybridFrameCodec<THeroState, TWorldEvent> codec,
        long checkpointEvery = 1200,
        int maxCheckpoints = 2)
    {
        _sim = sim ?? throw new ArgumentNullException(nameof(sim));
        _codec = codec ?? throw new ArgumentNullException(nameof(codec));
        if (checkpointEvery <= 0) throw new ArgumentOutOfRangeException(nameof(checkpointEvery));
        if (maxCheckpoints < 1) throw new ArgumentOutOfRangeException(nameof(maxCheckpoints));
        CheckpointEvery = checkpointEvery;
        MaxCheckpoints = maxCheckpoints;
        RecordCheckpoint(_sim.Tick, _sim.CaptureSnapshot());
    }

    /// <summary>
    /// Decodes a serialized wire frame from the host, applies it to the local deterministic world simulation,
    /// steps one tick, verifies any stamped host hash, and returns the decoded frame (so the caller can
    /// also reconcile its local <see cref="PredictedActorBuffer{TInput, TState}"/>).
    /// </summary>
    public HybridTickFrame<THeroState, TWorldEvent> ApplyWireFrame(byte[] wireBytes)
    {
        Bandwidth.Record(wireBytes.Length);
        var frame = HybridFrameSerializer.Decode(wireBytes, _codec);

        _frameHistory[frame.Tick] = wireBytes;
        _sim.ApplyHostFrame(frame);
        _sim.Step();

        if (frame.HostStateHash.HasValue)
        {
            ulong localHash = _sim.ComputeStateHash();
            _liveHashes[_sim.Tick] = localHash;
            if (localHash != frame.HostStateHash.Value && DesyncTick < 0)
            {
                DesyncTick = _sim.Tick;
                DesyncHostHash = frame.HostStateHash.Value;
                DesyncClientHash = localHash;
                DesyncDetected?.Invoke(DesyncTick, DesyncHostHash, DesyncClientHash);
            }
        }

        if (_sim.Tick % CheckpointEvery == 0 && (_checkpoints.Count == 0 || _checkpoints[^1].Tick != _sim.Tick))
        {
            RecordCheckpoint(_sim.Tick, _sim.CaptureSnapshot());
        }

        return frame;
    }

    /// <summary>Restores the client mid-run from a host <see cref="HybridResumePacket"/>.</summary>
    public void Resume(HybridResumePacket packet)
    {
        _sim.RestoreSnapshot(packet.Snapshot);
        _checkpoints.Clear();
        _frameHistory.Clear();
        _liveHashes.Clear();
        DesyncTick = -1;
        DesyncHostHash = 0;
        DesyncClientHash = 0;
        RecordCheckpoint(packet.Tick, packet.Snapshot);
        ulong restoredHash = _sim.ComputeStateHash();
        _liveHashes[packet.Tick] = restoredHash;
        if (restoredHash != packet.StateHash)
        {
            DesyncTick = packet.Tick;
            DesyncHostHash = packet.StateHash;
            DesyncClientHash = restoredHash;
            DesyncDetected?.Invoke(DesyncTick, DesyncHostHash, DesyncClientHash);
        }
    }

    /// <summary>
    /// Re-simulates from the newest checkpoint before <see cref="DesyncTick"/> using recorded host frames
    /// to verify whether this client reproduces its own live hash deterministically.
    /// </summary>
    public HybridDesyncReport CreateSelfCheckReport(Func<IHybridWorldSim<THeroState, TWorldEvent>> simFactory)
    {
        if (DesyncTick < 0)
        {
            return new HybridDesyncReport(-1, 0, 0, null, -1, true, "No desync detected.");
        }

        int cpIdx = _checkpoints.FindLastIndex(c => c.Tick < DesyncTick);
        if (cpIdx < 0)
        {
            cpIdx = _checkpoints.FindLastIndex(c => c.Tick == DesyncTick);
        }
        if (cpIdx < 0)
        {
            return new HybridDesyncReport(DesyncTick, DesyncHostHash, DesyncClientHash, null, -1, false, "No checkpoint available.");
        }

        var (fromTick, snap) = _checkpoints[cpIdx];
        IHybridWorldSim<THeroState, TWorldEvent> replay = simFactory();
        try
        {
            replay.RestoreSnapshot(snap);
            for (long t = fromTick + 1; t <= DesyncTick; t++)
            {
                if (!_frameHistory.TryGetValue(t, out byte[]? wire))
                {
                    return new HybridDesyncReport(DesyncTick, DesyncHostHash, DesyncClientHash, null, fromTick, false, $"Missing frame history for tick {t}.");
                }
                replay.ApplyHostFrame(HybridFrameSerializer.Decode(wire, _codec));
                replay.Step();
            }
            ulong replayedHash = replay.ComputeStateHash();
            bool selfOk = replayedHash == DesyncClientHash;
            string summary = selfOk
                ? $"Client reproduced live hash 0x{DesyncClientHash:X16} from checkpoint {fromTick}, differing from host 0x{DesyncHostHash:X16}."
                : $"Client failed local determinism self-check from checkpoint {fromTick}: live=0x{DesyncClientHash:X16}, replayed=0x{replayedHash:X16}.";
            return new HybridDesyncReport(DesyncTick, DesyncHostHash, DesyncClientHash, replayedHash, fromTick, selfOk, summary);
        }
        finally
        {
            if (replay is IDisposable d)
            {
                d.Dispose();
            }
        }
    }

    void RecordCheckpoint(long tick, byte[] snapshot)
    {
        _checkpoints.RemoveAll(c => c.Tick >= tick);
        _checkpoints.Add((tick, snapshot));
        if (_checkpoints.Count > MaxCheckpoints)
        {
            _checkpoints.RemoveRange(0, _checkpoints.Count - MaxCheckpoints);
        }
        long oldest = _checkpoints[0].Tick;
        foreach (long t in _frameHistory.Keys.Where(t => t <= oldest).ToList())
        {
            _frameHistory.Remove(t);
        }
        foreach (long t in _liveHashes.Keys.Where(t => t < oldest).ToList())
        {
            _liveHashes.Remove(t);
        }
    }
}
