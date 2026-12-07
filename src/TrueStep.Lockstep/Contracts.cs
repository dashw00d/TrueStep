namespace TrueStep.Lockstep;

/// <summary>
/// Engine-agnostic deterministic simulation contract driven by <see cref="LockstepSession{TCommand}"/>
/// and <see cref="DesyncRecorder{TCommand}"/>.
/// </summary>
/// <typeparam name="TCommand">User-defined command type submitted by peers.</typeparam>
public interface ILockstepSim<in TCommand>
{
    /// <summary>Current simulation tick (starts at 0 before the first step).</summary>
    long Tick { get; }

    /// <summary>
    /// Applies a single command authoritatively attributed to <paramref name="peerId"/>.
    /// The simulation should always trust <paramref name="peerId"/> rather than any sender field inside <paramref name="command"/>.
    /// </summary>
    void ApplyCommand(long peerId, TCommand command);

    /// <summary>Called on the exact tick a disconnected peer is handed over to AI/idle control.</summary>
    void OnPeerDropped(long peerId) { }

    /// <summary>Called on the exact tick a returning peer resumes human control.</summary>
    void OnPeerRejoined(long peerId) { }

    /// <summary>Advances the simulation by one fixed deterministic tick.</summary>
    void Step();

    /// <summary>Computes a deterministic 64-bit hash of the full simulation state (including RNG state).</summary>
    ulong ComputeStateHash();

    /// <summary>Captures a complete, deterministic binary snapshot sufficient to resume bit-identically.</summary>
    byte[] CaptureSnapshot();

    /// <summary>Restores the simulation to the exact state previously returned by <see cref="CaptureSnapshot"/>.</summary>
    void RestoreSnapshot(byte[] snapshot);
}

/// <summary>
/// Optional interface a simulation can implement to also expose a structured snapshot tree
/// (decodable by <see cref="SnapshotCodec"/>) so <see cref="SnapshotDiff"/> can name exact diverging fields on a desync.
/// </summary>
public interface ISnapshotTreeProvider
{
    /// <summary>Captures the simulation state as a structured tree compatible with <see cref="SnapshotCodec"/>.</summary>
    object CaptureSnapshotTree();
}

/// <summary>
/// Binary serializer and deep-cloner for lockstep command payloads.
/// </summary>
/// <typeparam name="TCommand">Command payload type.</typeparam>
public interface ICommandCodec<TCommand>
{
    /// <summary>Writes <paramref name="command"/> deterministically to <paramref name="writer"/>.</summary>
    void Write(BinaryWriter writer, TCommand command);

    /// <summary>Reads a command previously written by <see cref="Write"/>.</summary>
    TCommand Read(BinaryReader reader);

    /// <summary>Returns an independent copy of <paramref name="command"/> so re-simulation cannot alias live mutations.</summary>
    TCommand Clone(TCommand command) => command;
}

/// <summary>
/// Transport abstraction used by <see cref="LockstepSession{TCommand}"/> to broadcast command batches,
/// rolling state hashes, and peer drop/rejoin notices.
/// </summary>
/// <typeparam name="TCommand">Command payload type.</typeparam>
public interface ILockstepTransport<TCommand>
{
    /// <summary>Sends <paramref name="peerId"/>'s command batch for <paramref name="tick"/> to all peers.</summary>
    void SendCommands(long tick, long peerId, IReadOnlyList<TCommand> commands);

    /// <summary>Sends <paramref name="peerId"/>'s state hash at <paramref name="tick"/> to all peers.</summary>
    void SendHash(long tick, long peerId, ulong stateHash);

    /// <summary>Optional hook notifying peers that <paramref name="peerId"/> drops at <paramref name="tick"/>.</summary>
    void SendDrop(long tick, long peerId) { }

    /// <summary>Optional hook notifying peers that <paramref name="peerId"/> rejoins at <paramref name="tick"/>.</summary>
    void SendRejoin(long tick, long peerId) { }
}

/// <summary>
/// Canonical record of all deterministic inputs applied at one simulation tick.
/// </summary>
/// <typeparam name="TCommand">Command payload type.</typeparam>
public sealed class TickRecord<TCommand>
{
    /// <summary>Simulation tick this record applies to (executed just before <c>Step()</c> advances to this tick).</summary>
    public long Tick { get; }

    /// <summary>Peers dropped at this tick (in sorted order).</summary>
    public IReadOnlyList<long> Drops { get; }

    /// <summary>Peers rejoined at this tick (in sorted order).</summary>
    public IReadOnlyList<long> Rejoins { get; }

    /// <summary>Commands grouped by peer ID in strictly ascending peer order.</summary>
    public IReadOnlyList<KeyValuePair<long, IReadOnlyList<TCommand>>> CommandsByPeer { get; }

    /// <summary>True if this tick contained no drops, rejoins, or commands.</summary>
    public bool IsEmpty => Drops.Count == 0 && Rejoins.Count == 0 && CommandsByPeer.Count == 0;

    /// <summary>Constructs a canonical tick record.</summary>
    public TickRecord(
        long tick,
        IReadOnlyList<long> drops,
        IReadOnlyList<long> rejoins,
        IReadOnlyList<KeyValuePair<long, IReadOnlyList<TCommand>>> commandsByPeer)
    {
        Tick = tick;
        Drops = drops;
        Rejoins = rejoins;
        CommandsByPeer = commandsByPeer;
    }
}
