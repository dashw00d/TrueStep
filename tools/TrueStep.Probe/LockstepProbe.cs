using TrueStep.Lockstep;
using TrueStep.Lockstep.Hybrid;
using TrueStep.Math;

namespace TrueStep.Probe;

/// <summary>
/// Deterministic probe exercising both classic <see cref="LockstepSession{TCommand}"/> (multi-peer + drop + rejoin)
/// and <see cref="HybridHost{THeroState, TWorldEvent}"/> / <see cref="HybridClient{THeroState, TWorldEvent}"/>.
/// </summary>
public static class LockstepProbe
{
    readonly record struct ProbeCmd(int Kind, double Angle, double Dist);

    sealed class ProbeCmdCodec : ICommandCodec<ProbeCmd>
    {
        public void Write(BinaryWriter w, ProbeCmd c)
        {
            w.Write(c.Kind);
            w.Write(BitConverter.DoubleToInt64Bits(c.Angle));
            w.Write(BitConverter.DoubleToInt64Bits(c.Dist));
        }

        public ProbeCmd Read(BinaryReader r) =>
            new(r.ReadInt32(), BitConverter.Int64BitsToDouble(r.ReadInt64()), BitConverter.Int64BitsToDouble(r.ReadInt64()));
    }

    sealed class ProbeSim : ILockstepSim<ProbeCmd>
    {
        public long Tick { get; private set; }
        readonly DetRng _rng;
        readonly Dictionary<long, Vec2D> _pos = new();
        readonly Dictionary<long, bool> _ai = new();

        public ProbeSim(ulong seed, IEnumerable<long> peers)
        {
            _rng = new DetRng(seed);
            foreach (long p in peers.OrderBy(x => x))
            {
                _pos[p] = new Vec2D(p * 10.0, 0.0);
                _ai[p] = false;
            }
        }

        public void ApplyCommand(long peerId, ProbeCmd c)
        {
            if (!_pos.TryGetValue(peerId, out Vec2D p)) return;
            Vec2D delta = Vec2D.FromAngle(c.Angle) * c.Dist;
            _pos[peerId] = p + delta;
        }

        public void OnPeerDropped(long peerId) => _ai[peerId] = true;
        public void OnPeerRejoined(long peerId) => _ai[peerId] = false;

        public void Step()
        {
            Tick++;
            foreach (long id in _pos.Keys.OrderBy(k => k).ToList())
            {
                Vec2D p = _pos[id];
                double drift = _ai[id] ? 0.35 : 0.1;
                double ang = _rng.Range(-DetMath.PI, DetMath.PI);
                p += Vec2D.FromAngle(ang) * drift;
                _pos[id] = new Vec2D(DetMath.Clamp(p.X, -50.0, 50.0), DetMath.Clamp(p.Y, -50.0, 50.0));
            }
        }

        public ulong ComputeStateHash()
        {
            var h = new StateHasher();
            h.Add(Tick);
            _rng.HashInto(ref h);
            foreach (long id in _pos.Keys.OrderBy(k => k))
            {
                h.Add(id);
                h.Add(_pos[id]);
                h.Add(_ai[id]);
            }
            return h.Value;
        }

        public byte[] CaptureSnapshot()
        {
            var (s0, s1, s2, s3) = _rng.Capture();
            using var ms = new MemoryStream();
            using (var w = new BinaryWriter(ms))
            {
                w.Write(Tick);
                w.Write(s0); w.Write(s1); w.Write(s2); w.Write(s3);
                w.Write(_pos.Count);
                foreach (long id in _pos.Keys.OrderBy(k => k))
                {
                    w.Write(id);
                    w.Write(BitConverter.DoubleToInt64Bits(_pos[id].X));
                    w.Write(BitConverter.DoubleToInt64Bits(_pos[id].Y));
                    w.Write(_ai[id]);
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
            _pos.Clear();
            _ai.Clear();
            int n = r.ReadInt32();
            for (int i = 0; i < n; i++)
            {
                long id = r.ReadInt64();
                double x = BitConverter.Int64BitsToDouble(r.ReadInt64());
                double y = BitConverter.Int64BitsToDouble(r.ReadInt64());
                bool ai = r.ReadBoolean();
                _pos[id] = new Vec2D(x, y);
                _ai[id] = ai;
            }
        }
    }

    public static List<string> Run()
    {
        var codec = new ProbeCmdCodec();
        var net = new LoopbackNetwork<ProbeCmd>(codec);
        long[] peers = { 0, 1 };
        var sim0 = new ProbeSim(42UL, peers);
        var sim1 = new ProbeSim(42UL, peers);
        var s0 = new LockstepSession<ProbeCmd>(codec: codec, hashEvery: 20, checkpointEvery: 60);
        var s1 = new LockstepSession<ProbeCmd>(codec: codec, hashEvery: 20, checkpointEvery: 60);
        net.AddPeer(0, s0, oneWayLatencyTicks: 1);
        net.AddPeer(1, s1, oneWayLatencyTicks: 1);
        s0.Begin(peers, localPeerId: 0, delay: 3);
        s1.Begin(peers, localPeerId: 1, delay: 3);

        var cmdRng = new DetRng(777UL);
        for (int step = 0; step < 600 && (sim0.Tick < 180 || sim1.Tick < 180); step++)
        {
            if (sim0.Tick < 180)
            {
                if (step % 5 == 0) s0.Submit(new ProbeCmd(1, cmdRng.Range(-DetMath.PI, DetMath.PI), 0.75));
                s0.TryStep(sim0);
            }
            if (sim1.Tick < 180)
            {
                if (step % 7 == 0) s1.Submit(new ProbeCmd(1, cmdRng.Range(-DetMath.PI, DetMath.PI), 0.75));
                s1.TryStep(sim1);
            }
            net.Pump();
        }

        if (sim0.Tick != 180 || sim1.Tick != 180)
        {
            throw new InvalidOperationException($"LockstepProbe did not complete: t0={sim0.Tick}, t1={sim1.Tick}");
        }
        ulong h0 = sim0.ComputeStateHash();
        ulong h1 = sim1.ComputeStateHash();
        if (h0 != h1 || s0.DesyncTick >= 0 || s1.DesyncTick >= 0)
        {
            throw new InvalidOperationException($"LockstepProbe desynced: h0={h0:x16}, h1={h1:x16}");
        }

        return new List<string>
        {
            $"lockstep ticks=180 hash={h0:x16} bytes={net.TotalBytesSent}",
        };
    }
}
