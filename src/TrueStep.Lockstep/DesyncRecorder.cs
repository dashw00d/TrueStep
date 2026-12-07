using System.Globalization;
using System.IO.Compression;
using System.Runtime.InteropServices;
using System.Text;
using TrueStep.Math;

namespace TrueStep.Lockstep;

/// <summary>
/// Verification result of locally re-simulating a <see cref="DesyncRecorder{TCommand}"/> checkpoint
/// up to the detected desync tick. A failure (<see cref="Ok"/> == false) proves the local machine
/// failed to repeat its own simulation (local non-determinism), whereas <see cref="Ok"/> == true
/// means the local replay matched and the divergence occurred between peers (or differing inputs).
/// </summary>
public sealed record SelfCheckResult(
    long DesyncTick,
    ulong? LiveHash,
    ulong? ReplayedHash,
    long HashesChecked,
    long FirstMismatchTick,
    bool Ok,
    string Reason);

/// <summary>
/// Self-contained forensic artifact written when a lockstep peer observes a state-hash divergence.
/// Contains the pre-desync checkpoint snapshot, every tick input from that checkpoint to the desync tick,
/// the recorded live state hashes, the re-simulated state snapshot at the desync tick, and the <see cref="SelfCheck"/> verdict.
/// </summary>
/// <typeparam name="TCommand">Command payload type.</typeparam>
public sealed class DesyncDump<TCommand>
{
    /// <summary>Binary dump format version.</summary>
    public const int FormatVersion = 1;

    /// <summary>Runtime / OS platform descriptor of the peer that wrote this dump.</summary>
    public string Platform { get; init; } = "";

    /// <summary>UTC ISO-8601 timestamp when the dump was captured (informational only).</summary>
    public string CreatedUtc { get; init; } = "";

    /// <summary>Local peer ID (-1 for spectators).</summary>
    public long LocalPeerId { get; init; }

    /// <summary>First tick where peer state hashes disagreed.</summary>
    public long DesyncTick { get; init; }

    /// <summary>Optional match metadata (e.g. seed, map name, build hash).</summary>
    public IReadOnlyDictionary<string, string> Metadata { get; init; } = new Dictionary<string, string>(StringComparer.Ordinal);

    /// <summary>Tick of the checkpoint used to re-simulate (-1 if none was available).</summary>
    public long CheckpointTick { get; init; } = -1;

    /// <summary>Raw binary checkpoint snapshot at <see cref="CheckpointTick"/>.</summary>
    public byte[] CheckpointSnapshot { get; init; } = Array.Empty<byte>();

    /// <summary>Canonical tick inputs applied strictly after <see cref="CheckpointTick"/> through <see cref="DesyncTick"/>.</summary>
    public IReadOnlyList<TickRecord<TCommand>> Inputs { get; init; } = Array.Empty<TickRecord<TCommand>>();

    /// <summary>Live state hashes recorded by this peer around the desync window.</summary>
    public IReadOnlyDictionary<long, ulong> LiveHashes { get; init; } = new SortedDictionary<long, ulong>();

    /// <summary>Raw binary snapshot of the re-simulated state at <see cref="DesyncTick"/>.</summary>
    public byte[] StateAtDesync { get; init; } = Array.Empty<byte>();

    /// <summary>Optional structured snapshot tree at <see cref="DesyncTick"/> (when sim implements <see cref="ISnapshotTreeProvider"/>).</summary>
    public object? StructuredStateAtDesync { get; init; }

    /// <summary>Result of locally replaying from <see cref="CheckpointTick"/> to <see cref="DesyncTick"/>.</summary>
    public SelfCheckResult SelfCheck { get; init; } = new(-1, null, null, 0, -1, false, "uninitialized");

    /// <summary>Writes this dump as a Brotli-compressed <c>.tsdump</c> file.</summary>
    [AllowNonDeterministic("Writes diagnostic desync dump file to disk.")]
    public void WriteToFile(string path, ICommandCodec<TCommand> codec)
    {
        string full = Path.GetFullPath(path);
        string? dir = Path.GetDirectoryName(full);
        if (!string.IsNullOrEmpty(dir))
        {
            Directory.CreateDirectory(dir);
        }
        File.WriteAllBytes(full, Encode(codec));
    }

    /// <summary>Reads a Brotli-compressed <c>.tsdump</c> file written by <see cref="WriteToFile"/>.</summary>
    [AllowNonDeterministic("Reads diagnostic desync dump file from disk.")]
    public static DesyncDump<TCommand> ReadFromFile(string path, ICommandCodec<TCommand> codec) =>
        Decode(File.ReadAllBytes(path), codec);

    /// <summary>Serializes this dump into a Brotli-compressed byte array.</summary>
    public byte[] Encode(ICommandCodec<TCommand> codec)
    {
        using var raw = new MemoryStream();
        using (var w = new BinaryWriter(raw, Encoding.UTF8, leaveOpen: true))
        {
            w.Write(FormatVersion);
            w.Write(Platform);
            w.Write(CreatedUtc);
            w.Write(LocalPeerId);
            w.Write(DesyncTick);

            w.Write(Metadata.Count);
            foreach (var kv in Metadata.OrderBy(k => k.Key, StringComparer.Ordinal))
            {
                w.Write(kv.Key);
                w.Write(kv.Value);
            }

            w.Write(CheckpointTick);
            w.Write(CheckpointSnapshot.Length);
            w.Write(CheckpointSnapshot);

            w.Write(Inputs.Count);
            foreach (var rec in Inputs)
            {
                w.Write(rec.Tick);
                w.Write(rec.Drops.Count);
                foreach (long d in rec.Drops)
                {
                    w.Write(d);
                }
                w.Write(rec.Rejoins.Count);
                foreach (long r in rec.Rejoins)
                {
                    w.Write(r);
                }
                w.Write(rec.CommandsByPeer.Count);
                foreach (var kv in rec.CommandsByPeer)
                {
                    w.Write(kv.Key);
                    w.Write(kv.Value.Count);
                    foreach (TCommand cmd in kv.Value)
                    {
                        codec.Write(w, cmd);
                    }
                }
            }

            w.Write(LiveHashes.Count);
            foreach (var kv in LiveHashes.OrderBy(k => k.Key))
            {
                w.Write(kv.Key);
                w.Write(kv.Value);
            }

            w.Write(StateAtDesync.Length);
            w.Write(StateAtDesync);

            if (StructuredStateAtDesync is not null)
            {
                byte[] treeBytes = SnapshotCodec.Encode(StructuredStateAtDesync);
                w.Write(true);
                w.Write(treeBytes.Length);
                w.Write(treeBytes);
            }
            else
            {
                w.Write(false);
            }

            w.Write(SelfCheck.DesyncTick);
            w.Write(SelfCheck.LiveHash.HasValue);
            if (SelfCheck.LiveHash.HasValue)
            {
                w.Write(SelfCheck.LiveHash.Value);
            }
            w.Write(SelfCheck.ReplayedHash.HasValue);
            if (SelfCheck.ReplayedHash.HasValue)
            {
                w.Write(SelfCheck.ReplayedHash.Value);
            }
            w.Write(SelfCheck.HashesChecked);
            w.Write(SelfCheck.FirstMismatchTick);
            w.Write(SelfCheck.Ok);
            w.Write(SelfCheck.Reason);
        }

        using var compressed = new MemoryStream();
        using (var brotli = new BrotliStream(compressed, CompressionLevel.Optimal, leaveOpen: true))
        {
            brotli.Write(raw.GetBuffer(), 0, (int)raw.Length);
        }
        return compressed.ToArray();
    }

    /// <summary>Deserializes a dump previously encoded with <see cref="Encode"/>.</summary>
    public static DesyncDump<TCommand> Decode(byte[] compressedBytes, ICommandCodec<TCommand> codec, int maxUncompressedBytes = 64 * 1024 * 1024)
    {
        using var input = new MemoryStream(compressedBytes, writable: false);
        using var brotli = new BrotliStream(input, CompressionMode.Decompress);
        using var raw = new MemoryStream();
        byte[] chunk = new byte[16384];
        int total = 0;
        int read;
        while ((read = brotli.Read(chunk, 0, chunk.Length)) > 0)
        {
            total += read;
            if (total > maxUncompressedBytes)
            {
                throw new InvalidDataException($"DesyncDump exceeds limit of {maxUncompressedBytes} bytes.");
            }
            raw.Write(chunk, 0, read);
        }

        raw.Position = 0;
        using var r = new BinaryReader(raw, Encoding.UTF8);
        int version = r.ReadInt32();
        if (version != FormatVersion)
        {
            throw new InvalidDataException($"Unsupported DesyncDump version {version} (expected {FormatVersion}).");
        }

        string platform = r.ReadString();
        string createdUtc = r.ReadString();
        long localPeerId = r.ReadInt64();
        long desyncTick = r.ReadInt64();

        int metaCount = r.ReadInt32();
        var meta = new Dictionary<string, string>(metaCount, StringComparer.Ordinal);
        for (int i = 0; i < metaCount; i++)
        {
            meta[r.ReadString()] = r.ReadString();
        }

        long checkpointTick = r.ReadInt64();
        byte[] checkpointSnap = r.ReadBytes(r.ReadInt32());

        int inputCount = r.ReadInt32();
        var inputs = new List<TickRecord<TCommand>>(inputCount);
        for (int i = 0; i < inputCount; i++)
        {
            long t = r.ReadInt64();
            int dropCount = r.ReadInt32();
            var drops = new List<long>(dropCount);
            for (int d = 0; d < dropCount; d++)
            {
                drops.Add(r.ReadInt64());
            }
            int rejoinCount = r.ReadInt32();
            var rejoins = new List<long>(rejoinCount);
            for (int j = 0; j < rejoinCount; j++)
            {
                rejoins.Add(r.ReadInt64());
            }
            int peerCount = r.ReadInt32();
            var cmds = new List<KeyValuePair<long, IReadOnlyList<TCommand>>>(peerCount);
            for (int p = 0; p < peerCount; p++)
            {
                long pid = r.ReadInt64();
                int cCount = r.ReadInt32();
                var list = new List<TCommand>(cCount);
                for (int c = 0; c < cCount; c++)
                {
                    list.Add(codec.Read(r));
                }
                cmds.Add(new KeyValuePair<long, IReadOnlyList<TCommand>>(pid, list));
            }
            inputs.Add(new TickRecord<TCommand>(t, drops, rejoins, cmds));
        }

        int hashCount = r.ReadInt32();
        var hashes = new SortedDictionary<long, ulong>();
        for (int i = 0; i < hashCount; i++)
        {
            hashes[r.ReadInt64()] = r.ReadUInt64();
        }

        byte[] stateAtDesync = r.ReadBytes(r.ReadInt32());
        object? structured = null;
        if (r.ReadBoolean())
        {
            byte[] treeBytes = r.ReadBytes(r.ReadInt32());
            structured = SnapshotCodec.Decode(treeBytes);
        }

        long scTick = r.ReadInt64();
        ulong? liveHash = r.ReadBoolean() ? r.ReadUInt64() : null;
        ulong? replayedHash = r.ReadBoolean() ? r.ReadUInt64() : null;
        long checkedCount = r.ReadInt64();
        long firstMiss = r.ReadInt64();
        bool ok = r.ReadBoolean();
        string reason = r.ReadString();

        return new DesyncDump<TCommand>
        {
            Platform = platform,
            CreatedUtc = createdUtc,
            LocalPeerId = localPeerId,
            DesyncTick = desyncTick,
            Metadata = meta,
            CheckpointTick = checkpointTick,
            CheckpointSnapshot = checkpointSnap,
            Inputs = inputs,
            LiveHashes = hashes,
            StateAtDesync = stateAtDesync,
            StructuredStateAtDesync = structured,
            SelfCheck = new SelfCheckResult(scTick, liveHash, replayedHash, checkedCount, firstMiss, ok, reason),
        };
    }

    /// <summary>
    /// Compares two peers' desync dumps side-by-side: checks whether their inputs matched, locates the
    /// first diverging hash tick, and diffs either their structured snapshot trees or raw binary snapshots.
    /// </summary>
    public static DesyncComparisonReport Compare(DesyncDump<TCommand> left, DesyncDump<TCommand> right, ICommandCodec<TCommand> codec, int maxFieldDiffs = 32)
    {
        long firstHashDiffTick = -1;
        ulong leftHash = 0;
        ulong rightHash = 0;
        foreach (long t in left.LiveHashes.Keys.Intersect(right.LiveHashes.Keys).OrderBy(k => k))
        {
            if (left.LiveHashes[t] != right.LiveHashes[t])
            {
                firstHashDiffTick = t;
                leftHash = left.LiveHashes[t];
                rightHash = right.LiveHashes[t];
                break;
            }
        }

        bool inputsIdentical = CompareInputs(left.Inputs, right.Inputs, codec, out string inputMismatch);

        IReadOnlyList<SnapshotDifference> stateDiffs =
            left.StructuredStateAtDesync is not null && right.StructuredStateAtDesync is not null
                ? SnapshotDiff.Compare(left.StructuredStateAtDesync, right.StructuredStateAtDesync, maxFieldDiffs)
                : SnapshotDiff.CompareBytes(left.StateAtDesync, right.StateAtDesync, maxFieldDiffs);

        return new DesyncComparisonReport(
            firstHashDiffTick,
            leftHash,
            rightHash,
            inputsIdentical,
            inputMismatch,
            left.SelfCheck.Ok,
            right.SelfCheck.Ok,
            stateDiffs);
    }

    static bool CompareInputs(
        IReadOnlyList<TickRecord<TCommand>> left,
        IReadOnlyList<TickRecord<TCommand>> right,
        ICommandCodec<TCommand> codec,
        out string mismatch)
    {
        if (left.Count != right.Count)
        {
            mismatch = $"Input record counts differ: left={left.Count}, right={right.Count}.";
            return false;
        }
        for (int i = 0; i < left.Count; i++)
        {
            byte[] lb = EncodeRecord(left[i], codec);
            byte[] rb = EncodeRecord(right[i], codec);
            if (!lb.AsSpan().SequenceEqual(rb))
            {
                mismatch = $"Inputs differ at tick {left[i].Tick} (right tick {right[i].Tick}).";
                return false;
            }
        }
        mismatch = "";
        return true;
    }

    static byte[] EncodeRecord(TickRecord<TCommand> rec, ICommandCodec<TCommand> codec)
    {
        using var ms = new MemoryStream();
        using (var w = new BinaryWriter(ms, Encoding.UTF8, leaveOpen: true))
        {
            w.Write(rec.Tick);
            w.Write(rec.Drops.Count);
            foreach (long d in rec.Drops) w.Write(d);
            w.Write(rec.Rejoins.Count);
            foreach (long j in rec.Rejoins) w.Write(j);
            w.Write(rec.CommandsByPeer.Count);
            foreach (var kv in rec.CommandsByPeer)
            {
                w.Write(kv.Key);
                w.Write(kv.Value.Count);
                foreach (TCommand cmd in kv.Value) codec.Write(w, cmd);
            }
        }
        return ms.ToArray();
    }
}

/// <summary>Summary report produced by comparing two peers' <see cref="DesyncDump{TCommand}"/> files.</summary>
public sealed record DesyncComparisonReport(
    long FirstHashMismatchTick,
    ulong LeftHash,
    ulong RightHash,
    bool InputsIdentical,
    string InputMismatchReason,
    bool LeftSelfCheckOk,
    bool RightSelfCheckOk,
    IReadOnlyList<SnapshotDifference> StateDifferences);

/// <summary>
/// Rolling lockstep forensics recorder: retains a bounded window of periodic checkpoints (default: newest 2,
/// every 1200 ticks / 1 minute at 20 Hz), every non-empty tick's inputs since the older checkpoint, and live
/// state hashes every <see cref="HashEvery"/> ticks. On desync, replays from the pre-desync checkpoint to
/// capture the exact state and run a local determinism <see cref="SelfCheckResult"/>.
/// </summary>
/// <typeparam name="TCommand">Command payload type.</typeparam>
public sealed class DesyncRecorder<TCommand>
{
    /// <summary>Default tick interval between state-hash checks (30 ticks = 1.5 s at 20 Hz).</summary>
    public const long DefaultHashEvery = 30;

    /// <summary>Default tick interval between checkpoints (1200 ticks = 60 s at 20 Hz).</summary>
    public const long DefaultCheckpointEvery = 1200;

    /// <summary>Number of ticks between recorded state hashes.</summary>
    public long HashEvery { get; }

    /// <summary>Number of ticks between automatic checkpoints.</summary>
    public long CheckpointEvery { get; }

    /// <summary>Maximum number of rolling checkpoints retained in memory (default: 2).</summary>
    public int MaxCheckpoints { get; }

    readonly List<(long Tick, Task<byte[]> Snapshot)> _checkpoints = new();
    readonly SortedDictionary<long, TickRecord<TCommand>> _inputs = new();
    readonly SortedDictionary<long, ulong> _hashes = new();

    /// <summary>Creates a recorder with configurable hash/checkpoint cadences.</summary>
    public DesyncRecorder(long hashEvery = DefaultHashEvery, long checkpointEvery = DefaultCheckpointEvery, int maxCheckpoints = 2)
    {
        if (hashEvery <= 0) throw new ArgumentOutOfRangeException(nameof(hashEvery));
        if (checkpointEvery <= 0) throw new ArgumentOutOfRangeException(nameof(checkpointEvery));
        if (maxCheckpoints < 1) throw new ArgumentOutOfRangeException(nameof(maxCheckpoints));
        HashEvery = hashEvery;
        CheckpointEvery = checkpointEvery;
        MaxCheckpoints = maxCheckpoints;
    }

    /// <summary>Ticks of all currently retained checkpoints, oldest first.</summary>
    public IReadOnlyList<long> CheckpointTicks => _checkpoints.Select(c => c.Tick).ToList();

    /// <summary>Returns the live hash recorded at <paramref name="tick"/>, or <see langword="null"/> if not kept.</summary>
    public ulong? HashAt(long tick) => _hashes.TryGetValue(tick, out ulong h) ? h : null;

    /// <summary>Starts a fresh recording from <paramref name="sim"/>'s current state.</summary>
    public void Begin(ILockstepSim<TCommand> sim) => Begin(sim.Tick, sim.CaptureSnapshot());

    /// <summary>Starts a fresh recording from an explicit binary snapshot at <paramref name="tick"/> (used on mid-run rejoin).</summary>
    public void Begin(long tick, byte[] snapshot)
    {
        _checkpoints.Clear();
        _inputs.Clear();
        _hashes.Clear();
        Checkpoint(tick, snapshot);
    }

    /// <summary>
    /// Canonicalizes and records tick <paramref name="tick"/>'s drops, rejoins, and per-peer command batches
    /// (in strictly ascending peer ID order, cloning commands via <paramref name="codec"/>).
    /// </summary>
    public TickRecord<TCommand> Record(
        long tick,
        IReadOnlyCollection<long> drops,
        IReadOnlyCollection<long> rejoins,
        IReadOnlyDictionary<long, List<TCommand>> batch,
        ICommandCodec<TCommand>? codec = null)
    {
        var sortedDrops = drops.OrderBy(id => id).ToArray();
        var sortedRejoins = rejoins.OrderBy(id => id).ToArray();
        var cmdsByPeer = new List<KeyValuePair<long, IReadOnlyList<TCommand>>>();

        foreach (long peerId in batch.Keys.OrderBy(id => id))
        {
            var list = batch[peerId];
            if (list.Count == 0)
            {
                continue;
            }
            var cloned = new TCommand[list.Count];
            for (int i = 0; i < list.Count; i++)
            {
                cloned[i] = codec is not null ? codec.Clone(list[i]) : list[i];
            }
            cmdsByPeer.Add(new KeyValuePair<long, IReadOnlyList<TCommand>>(peerId, cloned));
        }

        var record = new TickRecord<TCommand>(tick, sortedDrops, sortedRejoins, cmdsByPeer);
        if (!record.IsEmpty)
        {
            _inputs[tick] = record;
        }
        return record;
    }

    /// <summary>Feeds a canonical <see cref="TickRecord{TCommand}"/> into <paramref name="sim"/> in deterministic order.</summary>
    public static void Feed(ILockstepSim<TCommand> sim, TickRecord<TCommand> record, ICommandCodec<TCommand>? codec = null)
    {
        for (int i = 0; i < record.Drops.Count; i++)
        {
            sim.OnPeerDropped(record.Drops[i]);
        }
        for (int i = 0; i < record.Rejoins.Count; i++)
        {
            sim.OnPeerRejoined(record.Rejoins[i]);
        }
        for (int p = 0; p < record.CommandsByPeer.Count; p++)
        {
            var (peerId, cmds) = record.CommandsByPeer[p];
            for (int c = 0; c < cmds.Count; c++)
            {
                TCommand cmd = codec is not null ? codec.Clone(cmds[c]) : cmds[c];
                sim.ApplyCommand(peerId, cmd);
            }
        }
    }

    /// <summary>
    /// Records the live state hash on hash ticks and takes a checkpoint on checkpoint ticks
    /// (or immediately if no checkpoint has been recorded yet).
    /// </summary>
    public void AfterStep(ILockstepSim<TCommand> sim)
    {
        if (sim.Tick % HashEvery == 0)
        {
            _hashes[sim.Tick] = sim.ComputeStateHash();
        }
        if (_checkpoints.Count == 0 || (sim.Tick % CheckpointEvery == 0 && _checkpoints[^1].Tick != sim.Tick))
        {
            Checkpoint(sim);
        }
    }

    /// <summary>Captures a synchronous checkpoint from <paramref name="sim"/>.</summary>
    public void Checkpoint(ILockstepSim<TCommand> sim) => Checkpoint(sim.Tick, sim.CaptureSnapshot());

    /// <summary>Records an already-encoded checkpoint snapshot at <paramref name="tick"/>.</summary>
    public void Checkpoint(long tick, byte[] snapshot) => Checkpoint(tick, Task.FromResult(snapshot));

    /// <summary>
    /// Records an asynchronously encoded checkpoint snapshot (encoded off the simulation thread; awaited only if
    /// a desync dump is actually written). Prunes inputs and hashes older than the oldest retained checkpoint.
    /// </summary>
    public void Checkpoint(long tick, Task<byte[]> snapshotTask)
    {
        _checkpoints.RemoveAll(c => c.Tick >= tick);
        _checkpoints.Add((tick, snapshotTask));
        if (_checkpoints.Count > MaxCheckpoints)
        {
            _checkpoints.RemoveRange(0, _checkpoints.Count - MaxCheckpoints);
        }

        long oldest = _checkpoints[0].Tick;
        var pruneInputs = _inputs.Keys.Where(t => t <= oldest).ToList();
        foreach (long t in pruneInputs)
        {
            _inputs.Remove(t);
        }
        var pruneHashes = _hashes.Keys.Where(t => t < oldest).ToList();
        foreach (long t in pruneHashes)
        {
            _hashes.Remove(t);
        }
    }

    /// <summary>
    /// Builds a self-contained <see cref="DesyncDump{TCommand}"/> at <paramref name="desyncTick"/> by
    /// instantiating a clean simulation via <paramref name="simFactory"/>, restoring the newest checkpoint before
    /// <paramref name="desyncTick"/>, and replaying every recorded input up to <paramref name="desyncTick"/>.
    /// </summary>
    [AllowNonDeterministic("Captures runtime platform and UTC timestamp metadata for diagnostic desync dump.")]
    public DesyncDump<TCommand> CreateDump(
        Func<ILockstepSim<TCommand>> simFactory,
        long localPeerId,
        long desyncTick,
        IReadOnlyDictionary<string, string>? metadata = null,
        ICommandCodec<TCommand>? codec = null)
    {
        string platform = $"{RuntimeInformation.RuntimeIdentifier}, {RuntimeInformation.FrameworkDescription}";
        string nowUtc = DateTime.UtcNow.ToString("yyyy-MM-dd'T'HH:mm:ss'Z'", CultureInfo.InvariantCulture);
        var metaCopy = metadata is not null
            ? new Dictionary<string, string>(metadata, StringComparer.Ordinal)
            : new Dictionary<string, string>(StringComparer.Ordinal);
        var hashesCopy = new SortedDictionary<long, ulong>(_hashes);

        int cpIdx = _checkpoints.FindLastIndex(c => c.Tick < desyncTick);
        if (cpIdx < 0)
        {
            cpIdx = _checkpoints.FindLastIndex(c => c.Tick == desyncTick);
        }

        long newestHash = _hashes.Count > 0 ? _hashes.Keys.Last() : -1;
        long reached = DetMath.Max(newestHash, _checkpoints.Count > 0 ? _checkpoints[^1].Tick : -1);
        string? refused = desyncTick > reached
            ? $"Recorder has not reached tick {desyncTick} (newest recorded tick is {reached})."
            : cpIdx < 0
                ? $"No checkpoint at or before tick {desyncTick} (kept: {string.Join(", ", CheckpointTicks)})."
                : null;

        if (refused is not null)
        {
            return new DesyncDump<TCommand>
            {
                Platform = platform,
                CreatedUtc = nowUtc,
                LocalPeerId = localPeerId,
                DesyncTick = desyncTick,
                Metadata = metaCopy,
                LiveHashes = hashesCopy,
                SelfCheck = new SelfCheckResult(desyncTick, HashAt(desyncTick), null, 0, -1, false, refused),
            };
        }

        var (fromTick, snapTask) = _checkpoints[cpIdx];
        byte[] cpBytes = snapTask.GetAwaiter().GetResult();
        var windowInputs = _inputs.Where(kv => kv.Key > fromTick && kv.Key <= desyncTick).Select(kv => kv.Value).ToList();

        ILockstepSim<TCommand> sim = simFactory();
        try
        {
            sim.RestoreSnapshot(cpBytes);
            long checkedCount = 0;
            long firstMiss = -1;

            void CheckCurrentTick()
            {
                if (_hashes.TryGetValue(sim.Tick, out ulong live))
                {
                    checkedCount++;
                    if (firstMiss < 0 && live != sim.ComputeStateHash())
                    {
                        firstMiss = sim.Tick;
                    }
                }
            }

            if (fromTick == desyncTick)
            {
                CheckCurrentTick();
            }

            while (sim.Tick < desyncTick)
            {
                long nextTick = sim.Tick + 1;
                if (_inputs.TryGetValue(nextTick, out var rec))
                {
                    Feed(sim, rec, codec);
                }
                sim.Step();
                CheckCurrentTick();
            }

            ulong replayedHash = sim.ComputeStateHash();
            ulong? liveAt = HashAt(desyncTick);
            string why = !liveAt.HasValue
                ? $"No live hash recorded at tick {desyncTick}."
                : firstMiss >= 0 && fromTick == desyncTick
                    ? $"Desync occurred on checkpoint tick {desyncTick}, and restored state hash 0x{replayedHash:X16} != live 0x{liveAt.Value:X16}."
                    : firstMiss >= 0
                        ? $"Re-simulation from tick {fromTick} diverged locally at tick {firstMiss} (at {desyncTick}: live=0x{liveAt.Value:X16}, replayed=0x{replayedHash:X16})."
                        : "";

            byte[] stateAt = sim.CaptureSnapshot();
            object? treeAt = sim is ISnapshotTreeProvider provider ? provider.CaptureSnapshotTree() : null;

            return new DesyncDump<TCommand>
            {
                Platform = platform,
                CreatedUtc = nowUtc,
                LocalPeerId = localPeerId,
                DesyncTick = desyncTick,
                Metadata = metaCopy,
                CheckpointTick = fromTick,
                CheckpointSnapshot = cpBytes,
                Inputs = windowInputs,
                LiveHashes = hashesCopy,
                StateAtDesync = stateAt,
                StructuredStateAtDesync = treeAt,
                SelfCheck = new SelfCheckResult(desyncTick, liveAt, replayedHash, checkedCount, firstMiss, why == "", why),
            };
        }
        finally
        {
            if (sim is IDisposable disposable)
            {
                disposable.Dispose();
            }
        }
    }
}
