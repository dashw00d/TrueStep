using System.Text;

namespace TrueStep.Lockstep;

/// <summary>
/// Deterministic in-memory multi-peer network hub with configurable delivery latency (in network ticks)
/// and real serialized byte counting. Enables zero-dependency single-process tests of multi-peer lockstep,
/// drops, rejoins, and desync forensics.
/// </summary>
/// <typeparam name="TCommand">Command payload type.</typeparam>
public sealed class LoopbackNetwork<TCommand>
{
    readonly ICommandCodec<TCommand> _codec;
    readonly Dictionary<long, Endpoint> _endpoints = new();
    readonly List<ScheduledPacket> _inFlight = new();
    long _networkTick;

    /// <summary>Total bytes transmitted across all peers on this loopback network.</summary>
    public long TotalBytesSent { get; private set; }

    /// <summary>Creates a deterministic loopback network using <paramref name="codec"/> to serialize wire packets.</summary>
    public LoopbackNetwork(ICommandCodec<TCommand> codec)
    {
        _codec = codec;
    }

    /// <summary>Attaches a peer and wires its <see cref="LockstepSession{TCommand}.Transport"/> automatically.</summary>
    public LoopbackPeerTransport<TCommand> AddPeer(long peerId, LockstepSession<TCommand> session, int oneWayLatencyTicks = 1)
    {
        var transport = new LoopbackPeerTransport<TCommand>(this, peerId);
        session.Transport = transport;
        _endpoints[peerId] = new Endpoint(peerId, session, transport, oneWayLatencyTicks);
        return transport;
    }

    /// <summary>Simulates disconnecting <paramref name="peerId"/> (stops delivering packets to or from it).</summary>
    public void SetConnected(long peerId, bool connected)
    {
        if (_endpoints.TryGetValue(peerId, out var ep))
        {
            ep.Connected = connected;
        }
    }

    /// <summary>Advances the loopback clock by one step and delivers every packet whose arrival time has elapsed.</summary>
    public void Pump()
    {
        _networkTick++;
        for (int i = 0; i < _inFlight.Count;)
        {
            ScheduledPacket pkt = _inFlight[i];
            if (pkt.DeliverAt > _networkTick)
            {
                i++;
                continue;
            }
            _inFlight.RemoveAt(i);
            if (_endpoints.TryGetValue(pkt.ToPeer, out var dest) && dest.Connected)
            {
                dest.Transport.BytesReceived += pkt.Payload.Length;
                Deliver(dest.Session, pkt.Payload);
            }
        }
    }

    internal void Broadcast(long fromPeer, byte[] payload)
    {
        if (!_endpoints.TryGetValue(fromPeer, out var src) || !src.Connected)
        {
            return;
        }
        foreach (var (toPeer, dest) in _endpoints.OrderBy(kv => kv.Key))
        {
            if (toPeer == fromPeer || !dest.Connected)
            {
                continue;
            }
            src.Transport.BytesSent += payload.Length;
            TotalBytesSent += payload.Length;
            int delay = System.Math.Max(1, src.LatencyTicks + dest.LatencyTicks);
            _inFlight.Add(new ScheduledPacket(toPeer, _networkTick + delay, payload));
        }
    }

    internal byte[] EncodeCommands(long tick, long peerId, IReadOnlyList<TCommand> commands)
    {
        using var ms = new MemoryStream();
        using (var w = new BinaryWriter(ms, Encoding.UTF8, leaveOpen: true))
        {
            w.Write((byte)1);
            w.Write(tick);
            w.Write(peerId);
            w.Write(commands.Count);
            for (int i = 0; i < commands.Count; i++)
            {
                _codec.Write(w, commands[i]);
            }
        }
        return ms.ToArray();
    }

    internal static byte[] EncodeHash(long tick, long peerId, ulong stateHash)
    {
        using var ms = new MemoryStream(25);
        using (var w = new BinaryWriter(ms, Encoding.UTF8, leaveOpen: true))
        {
            w.Write((byte)2);
            w.Write(tick);
            w.Write(peerId);
            w.Write(stateHash);
        }
        return ms.ToArray();
    }

    internal static byte[] EncodeDrop(long tick, long peerId)
    {
        using var ms = new MemoryStream(17);
        using (var w = new BinaryWriter(ms, Encoding.UTF8, leaveOpen: true))
        {
            w.Write((byte)3);
            w.Write(tick);
            w.Write(peerId);
        }
        return ms.ToArray();
    }

    internal static byte[] EncodeRejoin(long tick, long peerId)
    {
        using var ms = new MemoryStream(17);
        using (var w = new BinaryWriter(ms, Encoding.UTF8, leaveOpen: true))
        {
            w.Write((byte)4);
            w.Write(tick);
            w.Write(peerId);
        }
        return ms.ToArray();
    }

    void Deliver(LockstepSession<TCommand> session, byte[] payload)
    {
        using var ms = new MemoryStream(payload, writable: false);
        using var r = new BinaryReader(ms, Encoding.UTF8);
        byte kind = r.ReadByte();
        long tick = r.ReadInt64();
        long peerId = r.ReadInt64();
        switch (kind)
        {
            case 1:
                {
                    int count = r.ReadInt32();
                    var cmds = new List<TCommand>(count);
                    for (int i = 0; i < count; i++)
                    {
                        cmds.Add(_codec.Read(r));
                    }
                    session.ReceiveCommands(tick, peerId, cmds);
                    break;
                }
            case 2:
                session.ReceiveHash(tick, peerId, r.ReadUInt64());
                break;
            case 3:
                session.AddDrop(peerId, tick);
                break;
            case 4:
                session.AddRejoin(peerId, tick);
                break;
        }
    }

    sealed class Endpoint
    {
        public long PeerId { get; }
        public LockstepSession<TCommand> Session { get; }
        public LoopbackPeerTransport<TCommand> Transport { get; }
        public int LatencyTicks { get; }
        public bool Connected { get; set; } = true;

        public Endpoint(long peerId, LockstepSession<TCommand> session, LoopbackPeerTransport<TCommand> transport, int latencyTicks)
        {
            PeerId = peerId;
            Session = session;
            Transport = transport;
            LatencyTicks = latencyTicks;
        }
    }

    readonly record struct ScheduledPacket(long ToPeer, long DeliverAt, byte[] Payload);
}

/// <summary>Per-peer transport attached to a <see cref="LoopbackNetwork{TCommand}"/>.</summary>
/// <typeparam name="TCommand">Command payload type.</typeparam>
public sealed class LoopbackPeerTransport<TCommand> : ILockstepTransport<TCommand>
{
    readonly LoopbackNetwork<TCommand> _network;
    readonly long _localPeerId;

    /// <summary>Total serialized wire bytes sent by this peer.</summary>
    public long BytesSent { get; internal set; }

    /// <summary>Total serialized wire bytes received by this peer.</summary>
    public long BytesReceived { get; internal set; }

    internal LoopbackPeerTransport(LoopbackNetwork<TCommand> network, long localPeerId)
    {
        _network = network;
        _localPeerId = localPeerId;
    }

    /// <inheritdoc />
    public void SendCommands(long tick, long peerId, IReadOnlyList<TCommand> commands) =>
        _network.Broadcast(_localPeerId, _network.EncodeCommands(tick, peerId, commands));

    /// <inheritdoc />
    public void SendHash(long tick, long peerId, ulong stateHash) =>
        _network.Broadcast(_localPeerId, LoopbackNetwork<TCommand>.EncodeHash(tick, peerId, stateHash));

    /// <inheritdoc />
    public void SendDrop(long tick, long peerId) =>
        _network.Broadcast(_localPeerId, LoopbackNetwork<TCommand>.EncodeDrop(tick, peerId));

    /// <inheritdoc />
    public void SendRejoin(long tick, long peerId) =>
        _network.Broadcast(_localPeerId, LoopbackNetwork<TCommand>.EncodeRejoin(tick, peerId));
}
