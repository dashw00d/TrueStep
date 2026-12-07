using TrueStep.Math;

namespace TrueStep.Lockstep;

/// <summary>
/// Full state bundle sent by a host to a rejoining (or late-joining) peer so it can pick up a live
/// lockstep match cleanly at <see cref="Tick"/>.
/// </summary>
/// <typeparam name="TCommand">Command payload type.</typeparam>
public sealed class LockstepResumeState<TCommand>
{
    /// <summary>Simulation tick captured in <see cref="Snapshot"/>.</summary>
    public long Tick { get; init; }

    /// <summary>Configured command input delay in ticks.</summary>
    public long Delay { get; init; }

    /// <summary>Active human peers at <see cref="Tick"/>.</summary>
    public IReadOnlyList<long> ActivePeers { get; init; } = Array.Empty<long>();

    /// <summary>In-flight command batches already buffered for ticks after <see cref="Tick"/>.</summary>
    public IReadOnlyDictionary<long, Dictionary<long, List<TCommand>>> BufferedBatches { get; init; } =
        new Dictionary<long, Dictionary<long, List<TCommand>>>();

    /// <summary>Peers already dropped and the tick from which they stopped sending.</summary>
    public IReadOnlyDictionary<long, long> DroppedAt { get; init; } = new Dictionary<long, long>();

    /// <summary>Scheduled future drops (tick -> peer IDs).</summary>
    public IReadOnlyDictionary<long, List<long>> ScheduledDrops { get; init; } = new Dictionary<long, List<long>>();

    /// <summary>Scheduled future rejoins (tick -> peer IDs).</summary>
    public IReadOnlyDictionary<long, List<long>> ScheduledRejoins { get; init; } = new Dictionary<long, List<long>>();

    /// <summary>Binary simulation snapshot at <see cref="Tick"/>.</summary>
    public byte[] Snapshot { get; init; } = Array.Empty<byte>();
}

/// <summary>
/// Engine-agnostic deterministic lockstep coordinator: every active peer submits one command batch per tick
/// scheduled <see cref="Delay"/> ticks ahead; a simulation tick advances only once every active peer's batch
/// for that tick has arrived. Supports spectators, rolling state-hash verification, mid-match drop-to-AI and
/// rejoin scheduling (<see cref="ScheduleDrop"/> / <see cref="ScheduleRejoin"/>), snapshot <see cref="Resume"/>,
/// and integrated <see cref="DesyncRecorder{TCommand}"/> forensics.
/// </summary>
/// <typeparam name="TCommand">User command payload type.</typeparam>
public sealed class LockstepSession<TCommand>
{
    readonly ICommandCodec<TCommand>? _codec;
    readonly List<long> _activePeers = new();
    readonly Dictionary<long, Dictionary<long, List<TCommand>>> _batches = new();
    readonly List<TCommand> _outgoing = new();
    readonly Dictionary<long, List<long>> _drops = new();
    readonly Dictionary<long, List<long>> _rejoins = new();
    readonly Dictionary<long, long> _lastSeen = new();
    readonly Dictionary<long, long> _droppedAt = new();
    readonly SortedDictionary<long, Dictionary<long, ulong>> _hashes = new();

    /// <summary>Optional transport used to broadcast command batches, hashes, and drop/rejoin notices.</summary>
    public ILockstepTransport<TCommand>? Transport { get; set; }

    /// <summary>Local peer ID (<c>&lt; 0</c> indicates a passive spectator that never sends batches).</summary>
    public long LocalPeerId { get; private set; }

    /// <summary>Scheduled command lead time in ticks (e.g. 3 ticks = 150 ms at 20 Hz).</summary>
    public long Delay { get; private set; } = 3;

    /// <summary>Highest tick for which this peer has already dispatched its command batch.</summary>
    public long SentUpTo { get; private set; }

    /// <summary>First tick where two peers' state hashes disagreed, or -1 if synchronized.</summary>
    public long DesyncTick { get; private set; } = -1;

    /// <summary>Whether this session has already raised <see cref="DesyncDetected"/> after stepping to <see cref="DesyncTick"/>.</summary>
    public bool DesyncNotified { get; private set; }

    /// <summary>Currently active peers required to supply batches each tick.</summary>
    public IReadOnlyList<long> ActivePeers => _activePeers;

    /// <summary>Rolling desync forensics recorder tracking inputs, hashes, and checkpoints.</summary>
    public DesyncRecorder<TCommand> Recorder { get; }

    /// <summary>Maximum number of recent hash ticks retained for comparison (default: 24).</summary>
    public int MaxRetainedHashTicks { get; set; } = 24;

    /// <summary>
    /// Raised once when this session has stepped to or past <see cref="DesyncTick"/> (passes the desync tick
    /// and the conflicting peer->hash map observed at that tick).
    /// </summary>
    public event Action<long, IReadOnlyDictionary<long, ulong>>? DesyncDetected;

    /// <summary>Creates a lockstep session wired to an optional transport and command codec.</summary>
    public LockstepSession(
        ILockstepTransport<TCommand>? transport = null,
        ICommandCodec<TCommand>? codec = null,
        long hashEvery = DesyncRecorder<TCommand>.DefaultHashEvery,
        long checkpointEvery = DesyncRecorder<TCommand>.DefaultCheckpointEvery)
    {
        Transport = transport;
        _codec = codec;
        Recorder = new DesyncRecorder<TCommand>(hashEvery, checkpointEvery);
    }

    /// <summary>Initializes a new match from tick 0 with empty lead-in batches for ticks <c>1..delay</c>.</summary>
    public void Begin(IEnumerable<long> activePeers, long localPeerId, long delay = 3)
    {
        if (delay < 0) throw new ArgumentOutOfRangeException(nameof(delay));
        ClearState();
        _activePeers.AddRange(activePeers.Distinct().OrderBy(id => id));
        LocalPeerId = localPeerId;
        Delay = delay;

        for (long t = 1; t <= Delay; t++)
        {
            var map = new Dictionary<long, List<TCommand>>();
            foreach (long peer in _activePeers)
            {
                map[peer] = new List<TCommand>();
            }
            _batches[t] = map;
        }

        SentUpTo = Delay;
        foreach (long peer in _activePeers)
        {
            _lastSeen[peer] = Delay;
        }
    }

    /// <summary>Queues a local command to be sent in the next outgoing tick batch.</summary>
    public void Submit(TCommand command) => _outgoing.Add(command);

    /// <summary>
    /// Sends this peer's command batch for <c>nextTick + Delay</c> exactly once before attempting to step
    /// <paramref name="nextTick"/>. Spectators (<see cref="LocalPeerId"/> &lt; 0) never transmit.
    /// </summary>
    public void PreStep(long nextTick)
    {
        long targetTick = nextTick + Delay;
        if (LocalPeerId < 0)
        {
            SentUpTo = DetMath.Max(SentUpTo, targetTick);
            return;
        }

        while (SentUpTo < targetTick)
        {
            SentUpTo++;
            List<TCommand> cmds;
            if (SentUpTo == targetTick)
            {
                cmds = new List<TCommand>(_outgoing);
                _outgoing.Clear();
            }
            else
            {
                cmds = new List<TCommand>();
            }
            ReceiveCommands(SentUpTo, LocalPeerId, cmds);
            Transport?.SendCommands(SentUpTo, LocalPeerId, cmds);
        }
    }

    /// <summary>Stores an incoming command batch for <paramref name="peerId"/> at <paramref name="tick"/>.</summary>
    public void ReceiveCommands(long tick, long peerId, IReadOnlyList<TCommand> commands)
    {
        if (!_batches.TryGetValue(tick, out var map))
        {
            map = new Dictionary<long, List<TCommand>>();
            _batches[tick] = map;
        }
        var copy = new List<TCommand>(commands.Count);
        for (int i = 0; i < commands.Count; i++)
        {
            copy.Add(_codec is not null ? _codec.Clone(commands[i]) : commands[i]);
        }
        map[peerId] = copy;
        _lastSeen[peerId] = _lastSeen.TryGetValue(peerId, out long prev) ? DetMath.Max(prev, tick) : tick;
    }

    /// <summary>Returns <see langword="true"/> when every active (non-dropped) peer's batch for <paramref name="tick"/> has arrived.</summary>
    public bool Ready(long tick)
    {
        _batches.TryGetValue(tick, out var map);
        for (int i = 0; i < _activePeers.Count; i++)
        {
            long peer = _activePeers[i];
            if ((map is null || !map.ContainsKey(peer)) && !(_droppedAt.TryGetValue(peer, out long dropTick) && tick >= dropTick))
            {
                return false;
            }
        }
        return true;
    }

    /// <summary>Returns the sorted list of peer IDs blocking tick <paramref name="tick"/> (for a "waiting for..." indicator).</summary>
    public List<long> WaitingOn(long tick)
    {
        var waiting = new List<long>();
        _batches.TryGetValue(tick, out var map);
        for (int i = 0; i < _activePeers.Count; i++)
        {
            long peer = _activePeers[i];
            if ((map is null || !map.ContainsKey(peer)) && !(_droppedAt.TryGetValue(peer, out long dropTick) && tick >= dropTick))
            {
                waiting.Add(peer);
            }
        }
        return waiting;
    }

    /// <summary>
    /// Feeds tick <paramref name="tick"/>'s scheduled drops, rejoins, and command batches into <paramref name="sim"/>
    /// in deterministic peer order through <see cref="Recorder"/>, then prunes consumed buffers for <paramref name="tick"/>.
    /// </summary>
    public void Apply(ILockstepSim<TCommand> sim, long tick)
    {
        List<long> drops = _drops.TryGetValue(tick, out var d) ? d : new List<long>();
        List<long> rejoins = _rejoins.TryGetValue(tick, out var r) ? r : new List<long>();

        for (int i = 0; i < drops.Count; i++)
        {
            _activePeers.Remove(drops[i]);
        }
        for (int i = 0; i < rejoins.Count; i++)
        {
            long peer = rejoins[i];
            if (!_activePeers.Contains(peer))
            {
                _activePeers.Add(peer);
                _activePeers.Sort();
            }
            _droppedAt.Remove(peer);
        }

        Dictionary<long, List<TCommand>> batch = _batches.TryGetValue(tick, out var b) ? b : new Dictionary<long, List<TCommand>>();
        TickRecord<TCommand> record = Recorder.Record(tick, drops, rejoins, batch, _codec);
        DesyncRecorder<TCommand>.Feed(sim, record, _codec);

        _batches.Remove(tick);
        _drops.Remove(tick);
        _rejoins.Remove(tick);
    }

    /// <summary>
    /// Convenience method: runs <see cref="PreStep"/>, checks <see cref="Ready"/>, and if ready executes
    /// <see cref="Apply"/>, <see cref="ILockstepSim{TCommand}.Step"/>, and <see cref="AfterStep"/>.
    /// Returns <see langword="true"/> if the simulation stepped forward one tick.
    /// </summary>
    public bool TryStep(ILockstepSim<TCommand> sim)
    {
        long nextTick = sim.Tick + 1;
        PreStep(nextTick);
        if (!Ready(nextTick))
        {
            return false;
        }
        Apply(sim, nextTick);
        sim.Step();
        AfterStep(sim);
        return true;
    }

    /// <summary>
    /// Updates <see cref="Recorder"/> after a simulation step, broadcasts our hash on hash ticks,
    /// and raises <see cref="DesyncDetected"/> once this peer reaches a detected <see cref="DesyncTick"/>.
    /// </summary>
    public void AfterStep(ILockstepSim<TCommand> sim)
    {
        Recorder.AfterStep(sim);
        if (sim.Tick % Recorder.HashEvery == 0)
        {
            ulong hash = Recorder.HashAt(sim.Tick) ?? sim.ComputeStateHash();
            if (LocalPeerId < 0)
            {
                ReceiveHash(sim.Tick, -1, hash);
            }
            else
            {
                ReceiveHash(sim.Tick, LocalPeerId, hash);
                Transport?.SendHash(sim.Tick, LocalPeerId, hash);
            }
        }

        if (DesyncTick >= 0 && !DesyncNotified && sim.Tick >= DesyncTick)
        {
            DesyncNotified = true;
            IReadOnlyDictionary<long, ulong> table = _hashes.TryGetValue(DesyncTick, out var map)
                ? new Dictionary<long, ulong>(map)
                : new Dictionary<long, ulong>();
            DesyncDetected?.Invoke(DesyncTick, table);
        }
    }

    /// <summary>Records a peer's state hash for <paramref name="tick"/> and detects any disagreement.</summary>
    public void ReceiveHash(long tick, long peerId, ulong hash)
    {
        if (!_hashes.TryGetValue(tick, out var map))
        {
            map = new Dictionary<long, ulong>();
            _hashes[tick] = map;
        }
        map[peerId] = hash;

        if (map.Count > 1 && DesyncTick < 0)
        {
            ulong first = map.Values.First();
            foreach (ulong value in map.Values)
            {
                if (value != first)
                {
                    DesyncTick = tick;
                    break;
                }
            }
        }

        while (_hashes.Count > MaxRetainedHashTicks)
        {
            long oldest = _hashes.Keys.First();
            if (oldest == DesyncTick)
            {
                break;
            }
            _hashes.Remove(oldest);
        }
    }

    /// <summary>
    /// Furthest tick any peer may already have stepped or queued batches for.
    /// Used by the host when scheduling mid-match drops or rejoins so every peer honours the same tick.
    /// </summary>
    public long Horizon(long currentTick)
    {
        long h = DetMath.Max(currentTick, SentUpTo);
        foreach (long seen in _lastSeen.Values)
        {
            h = DetMath.Max(h, seen);
        }
        return h;
    }

    /// <summary>
    /// Host-side: schedules a disconnected peer to hand over to AI/idle from a future safe tick,
    /// padding any missing intermediate batches with empty command lists so no peer stalls.
    /// </summary>
    public long ScheduleDrop(long peerId, long currentTick)
    {
        long dropTick = Horizon(currentTick) + Delay + 2;
        long startTick = (_lastSeen.TryGetValue(peerId, out long last) ? last : 0) + 1;
        for (long k = startTick; k < dropTick; k++)
        {
            var empty = Array.Empty<TCommand>();
            ReceiveCommands(k, peerId, empty);
            Transport?.SendCommands(k, peerId, empty);
        }
        AddDrop(peerId, dropTick);
        Transport?.SendDrop(dropTick, peerId);
        return dropTick;
    }

    /// <summary>
    /// Host-side: schedules a returning peer to resume control at a future safe tick, pre-padding its
    /// first <see cref="Delay"/> ticks after rejoin with empty batches since it cannot have sent them yet.
    /// </summary>
    public long ScheduleRejoin(long peerId, long currentTick)
    {
        long rejoinTick = Horizon(currentTick) + Delay + 2;
        for (long k = rejoinTick + 1; k <= rejoinTick + Delay; k++)
        {
            var empty = Array.Empty<TCommand>();
            ReceiveCommands(k, peerId, empty);
            Transport?.SendCommands(k, peerId, empty);
        }
        AddRejoin(peerId, rejoinTick);
        Transport?.SendRejoin(rejoinTick, peerId);
        return rejoinTick;
    }

    /// <summary>Registers a peer drop scheduled for <paramref name="tick"/>.</summary>
    public void AddDrop(long peerId, long tick)
    {
        if (_droppedAt.ContainsKey(peerId))
        {
            return;
        }
        _droppedAt[peerId] = tick;
        if (!_drops.TryGetValue(tick, out var list))
        {
            list = new List<long>();
            _drops[tick] = list;
        }
        if (!list.Contains(peerId))
        {
            list.Add(peerId);
        }
    }

    /// <summary>Registers a peer rejoin scheduled for <paramref name="tick"/>.</summary>
    public void AddRejoin(long peerId, long tick)
    {
        if (!_rejoins.TryGetValue(tick, out var list))
        {
            list = new List<long>();
            _rejoins[tick] = list;
        }
        if (!list.Contains(peerId))
        {
            list.Add(peerId);
        }
    }

    /// <summary>True if <paramref name="peerId"/> currently has a pending scheduled rejoin.</summary>
    public bool IsRejoining(long peerId) => _rejoins.Values.Any(list => list.Contains(peerId));

    /// <summary>
    /// Host-side: captures a <see cref="LockstepResumeState{TCommand}"/> at <paramref name="sim"/>'s current tick
    /// so a rejoining peer or late spectator can catch up seamlessly.
    /// </summary>
    public LockstepResumeState<TCommand> CaptureResumeState(ILockstepSim<TCommand> sim)
    {
        var batchesCopy = new Dictionary<long, Dictionary<long, List<TCommand>>>();
        foreach (var (t, map) in _batches)
        {
            if (t <= sim.Tick)
            {
                continue;
            }
            var clonedMap = new Dictionary<long, List<TCommand>>();
            foreach (var (pid, cmds) in map)
            {
                clonedMap[pid] = cmds.Select(c => _codec is not null ? _codec.Clone(c) : c).ToList();
            }
            batchesCopy[t] = clonedMap;
        }

        return new LockstepResumeState<TCommand>
        {
            Tick = sim.Tick,
            Delay = Delay,
            ActivePeers = new List<long>(_activePeers),
            BufferedBatches = batchesCopy,
            DroppedAt = new Dictionary<long, long>(_droppedAt),
            ScheduledDrops = _drops.ToDictionary(kv => kv.Key, kv => new List<long>(kv.Value)),
            ScheduledRejoins = _rejoins.ToDictionary(kv => kv.Key, kv => new List<long>(kv.Value)),
            Snapshot = sim.CaptureSnapshot(),
        };
    }

    /// <summary>
    /// Rejoining peer / late spectator: restores <paramref name="sim"/> and lockstep buffers from
    /// <paramref name="resume"/> right after <see cref="LockstepResumeState{TCommand}.Tick"/>.
    /// </summary>
    public void Resume(ILockstepSim<TCommand> sim, LockstepResumeState<TCommand> resume, long localPeerId)
    {
        ClearState();
        sim.RestoreSnapshot(resume.Snapshot);
        Recorder.Begin(resume.Tick, resume.Snapshot);

        _activePeers.AddRange(resume.ActivePeers.Distinct().OrderBy(id => id));
        LocalPeerId = localPeerId;
        Delay = resume.Delay;

        foreach (var (t, map) in resume.BufferedBatches)
        {
            var clonedMap = new Dictionary<long, List<TCommand>>();
            foreach (var (pid, cmds) in map)
            {
                clonedMap[pid] = cmds.Select(c => _codec is not null ? _codec.Clone(c) : c).ToList();
            }
            _batches[t] = clonedMap;
        }
        foreach (var (pid, dropTick) in resume.DroppedAt)
        {
            _droppedAt[pid] = dropTick;
        }
        foreach (var (t, list) in resume.ScheduledDrops)
        {
            _drops[t] = new List<long>(list);
        }
        foreach (var (t, list) in resume.ScheduledRejoins)
        {
            _rejoins[t] = new List<long>(list);
        }

        SentUpTo = resume.Tick + Delay;
        foreach (long peer in _activePeers)
        {
            _lastSeen[peer] = resume.Tick;
        }
    }

    void ClearState()
    {
        _activePeers.Clear();
        _batches.Clear();
        _outgoing.Clear();
        _drops.Clear();
        _rejoins.Clear();
        _lastSeen.Clear();
        _droppedAt.Clear();
        _hashes.Clear();
        DesyncTick = -1;
        DesyncNotified = false;
        SentUpTo = 0;
    }
}
