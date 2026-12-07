using System.Text;

namespace TrueStep.Lockstep.Hybrid;

/// <summary>
/// Compact per-tick authoritative frame broadcast by the host into every peer's deterministic horde simulation.
/// Contains only the small set of authoritative hero states (1-4 players), world events (spawns, hits,
/// barricade placements), and an optional periodic state hash—never per-enemy positions—so wire bandwidth stays
/// flat (~2-5 KB/s) whether 1,000 or 50,000 deterministic enemies are alive.
/// </summary>
/// <typeparam name="THeroState">Compact authoritative state of one hero.</typeparam>
/// <typeparam name="TWorldEvent">Authoritative world event (spawn wave, hero hit, dynamic obstacle change, etc.).</typeparam>
public sealed class HybridTickFrame<THeroState, TWorldEvent>
{
    /// <summary>Simulation tick this frame drives.</summary>
    public long Tick { get; }

    /// <summary>Authoritative hero states for this tick (1-4 co-op players).</summary>
    public IReadOnlyList<THeroState> Heroes { get; }

    /// <summary>Authoritative world events injected into this tick (spawns, hits, builds, pickups).</summary>
    public IReadOnlyList<TWorldEvent> Events { get; }

    /// <summary>Optional authoritative world hash emitted every <c>HashEvery</c> ticks for live desync detection.</summary>
    public ulong? HostStateHash { get; }

    /// <summary>Constructs an authoritative tick frame.</summary>
    public HybridTickFrame(
        long tick,
        IReadOnlyList<THeroState> heroes,
        IReadOnlyList<TWorldEvent> events,
        ulong? hostStateHash = null)
    {
        Tick = tick;
        Heroes = heroes;
        Events = events;
        HostStateHash = hostStateHash;
    }
}

/// <summary>
/// Compact binary serializer for <see cref="HybridTickFrame{THeroState, TWorldEvent}"/> payloads.
/// </summary>
public interface IHybridFrameCodec<THeroState, TWorldEvent>
{
    /// <summary>Writes one hero state to <paramref name="writer"/>.</summary>
    void WriteHero(BinaryWriter writer, THeroState hero);

    /// <summary>Reads one hero state from <paramref name="reader"/>.</summary>
    THeroState ReadHero(BinaryReader reader);

    /// <summary>Writes one world event to <paramref name="writer"/>.</summary>
    void WriteEvent(BinaryWriter writer, TWorldEvent worldEvent);

    /// <summary>Reads one world event from <paramref name="reader"/>.</summary>
    TWorldEvent ReadEvent(BinaryReader reader);
}

/// <summary>
/// Wire framing serializer for <see cref="HybridTickFrame{THeroState, TWorldEvent}"/>.
/// </summary>
public static class HybridFrameSerializer
{
    /// <summary>Encodes <paramref name="frame"/> into a compact byte buffer (typically 40-200 bytes per tick).</summary>
    public static byte[] Encode<THeroState, TWorldEvent>(
        HybridTickFrame<THeroState, TWorldEvent> frame,
        IHybridFrameCodec<THeroState, TWorldEvent> codec)
    {
        using var ms = new MemoryStream(128);
        using (var w = new BinaryWriter(ms, Encoding.UTF8, leaveOpen: true))
        {
            w.Write(frame.Tick);
            byte flags = frame.HostStateHash.HasValue ? (byte)1 : (byte)0;
            w.Write(flags);
            if (frame.HostStateHash.HasValue)
            {
                w.Write(frame.HostStateHash.Value);
            }
            w.Write((ushort)frame.Heroes.Count);
            for (int i = 0; i < frame.Heroes.Count; i++)
            {
                codec.WriteHero(w, frame.Heroes[i]);
            }
            w.Write((ushort)frame.Events.Count);
            for (int i = 0; i < frame.Events.Count; i++)
            {
                codec.WriteEvent(w, frame.Events[i]);
            }
        }
        return ms.ToArray();
    }

    /// <summary>Decodes a <see cref="HybridTickFrame{THeroState, TWorldEvent}"/> previously written by <see cref="Encode{THeroState, TWorldEvent}"/>.</summary>
    public static HybridTickFrame<THeroState, TWorldEvent> Decode<THeroState, TWorldEvent>(
        byte[] bytes,
        IHybridFrameCodec<THeroState, TWorldEvent> codec)
    {
        using var ms = new MemoryStream(bytes, writable: false);
        using var r = new BinaryReader(ms, Encoding.UTF8);
        long tick = r.ReadInt64();
        byte flags = r.ReadByte();
        ulong? hash = (flags & 1) != 0 ? r.ReadUInt64() : null;

        int heroCount = r.ReadUInt16();
        var heroes = new THeroState[heroCount];
        for (int i = 0; i < heroCount; i++)
        {
            heroes[i] = codec.ReadHero(r);
        }

        int eventCount = r.ReadUInt16();
        var events = eventCount == 0 ? Array.Empty<TWorldEvent>() : new TWorldEvent[eventCount];
        for (int i = 0; i < eventCount; i++)
        {
            events[i] = codec.ReadEvent(r);
        }

        return new HybridTickFrame<THeroState, TWorldEvent>(tick, heroes, events, hash);
    }
}
