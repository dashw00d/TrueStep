using TrueStep.Lockstep;
using TrueStep.Math;
using Xunit;

namespace TrueStep.Tests;

public sealed class LockstepTests
{
    readonly record struct MoveCmd(int UnitId, double Angle, double Dist);

    sealed class MoveCmdCodec : ICommandCodec<MoveCmd>
    {
        public void Write(BinaryWriter w, MoveCmd c)
        {
            w.Write(c.UnitId);
            w.Write(BitConverter.DoubleToInt64Bits(c.Angle));
            w.Write(BitConverter.DoubleToInt64Bits(c.Dist));
        }

        public MoveCmd Read(BinaryReader r) =>
            new(r.ReadInt32(), BitConverter.Int64BitsToDouble(r.ReadInt64()), BitConverter.Int64BitsToDouble(r.ReadInt64()));
    }

    sealed class UnitState
    {
        public long Owner;
        public Vec2D Pos;
        public double Hp;
    }

    sealed class TestSim : ILockstepSim<MoveCmd>, ISnapshotTreeProvider
    {
        public long Tick { get; private set; }
        readonly DetRng _rng;
        public readonly Dictionary<int, UnitState> Units = new();
        public readonly HashSet<long> AiPeers = new();

        public TestSim(ulong seed, IEnumerable<long> peers)
        {
            _rng = new DetRng(seed);
            int id = 0;
            foreach (long p in peers.OrderBy(x => x))
            {
                Units[id++] = new UnitState { Owner = p, Pos = new Vec2D(p * 10.0, 0.0), Hp = 100.0 };
            }
        }

        public void ApplyCommand(long peerId, MoveCmd cmd)
        {
            if (Units.TryGetValue(cmd.UnitId, out var u) && u.Owner == peerId)
            {
                u.Pos += Vec2D.FromAngle(cmd.Angle) * cmd.Dist;
            }
        }

        public void OnPeerDropped(long peerId) => AiPeers.Add(peerId);
        public void OnPeerRejoined(long peerId) => AiPeers.Remove(peerId);

        public void Step()
        {
            Tick++;
            foreach (int id in Units.Keys.OrderBy(k => k))
            {
                UnitState u = Units[id];
                double jitter = AiPeers.Contains(u.Owner) ? 0.5 : 0.1;
                u.Pos += Vec2D.FromAngle(_rng.Range(-DetMath.PI, DetMath.PI)) * jitter;
            }
        }

        public ulong ComputeStateHash()
        {
            var h = new StateHasher();
            h.Add(Tick);
            _rng.HashInto(ref h);
            foreach (int id in Units.Keys.OrderBy(k => k))
            {
                UnitState u = Units[id];
                h.Add(id);
                h.Add(u.Owner);
                h.Add(u.Pos);
                h.Add(u.Hp);
            }
            foreach (long ai in AiPeers.OrderBy(k => k))
            {
                h.Add(ai);
            }
            return h.Value;
        }

        public byte[] CaptureSnapshot() => SnapshotCodec.Encode(CaptureSnapshotTree());

        public object CaptureSnapshotTree()
        {
            var (s0, s1, s2, s3) = _rng.Capture();
            var unitMap = new SortedDictionary<long, object?>();
            foreach (int id in Units.Keys.OrderBy(k => k))
            {
                UnitState u = Units[id];
                unitMap[id] = new Dictionary<string, object?>(StringComparer.Ordinal)
                {
                    ["owner"] = u.Owner,
                    ["pos"] = u.Pos,
                    ["hp"] = u.Hp,
                };
            }
            return new Dictionary<string, object?>(StringComparer.Ordinal)
            {
                ["tick"] = Tick,
                ["rng"] = new List<object?> { s0, s1, s2, s3 },
                ["ai"] = AiPeers.OrderBy(k => k).Select(k => (object?)k).ToList(),
                ["units"] = unitMap,
            };
        }

        public void RestoreSnapshot(byte[] snapshot)
        {
            var root = (IDictionary<string, object?>)SnapshotCodec.Decode(snapshot)!;
            Tick = (long)root["tick"]!;
            var r = (IList<object?>)root["rng"]!;
            _rng.Restore((ulong)r[0]!, (ulong)r[1]!, (ulong)r[2]!, (ulong)r[3]!);
            AiPeers.Clear();
            foreach (object? a in (IList<object?>)root["ai"]!)
            {
                AiPeers.Add((long)a!);
            }
            Units.Clear();
            var unitMap = (IDictionary<long, object?>)root["units"]!;
            foreach (var (id, raw) in unitMap)
            {
                var d = (IDictionary<string, object?>)raw!;
                Units[(int)id] = new UnitState
                {
                    Owner = (long)d["owner"]!,
                    Pos = (Vec2D)d["pos"]!,
                    Hp = (double)d["hp"]!,
                };
            }
        }
    }

    [Fact]
    public void ThreePeersAndSpectatorStaySynchronizedOverDelayedLoopback()
    {
        var codec = new MoveCmdCodec();
        var net = new LoopbackNetwork<MoveCmd>(codec);
        long[] peers = { 0, 1, 2 };

        var sims = new[] { new TestSim(101, peers), new TestSim(101, peers), new TestSim(101, peers), new TestSim(101, peers) };
        var sessions = new[]
        {
            new LockstepSession<MoveCmd>(codec: codec, hashEvery: 15, checkpointEvery: 60),
            new LockstepSession<MoveCmd>(codec: codec, hashEvery: 15, checkpointEvery: 60),
            new LockstepSession<MoveCmd>(codec: codec, hashEvery: 15, checkpointEvery: 60),
            new LockstepSession<MoveCmd>(codec: codec, hashEvery: 15, checkpointEvery: 60), // spectator (-1)
        };

        net.AddPeer(0, sessions[0], oneWayLatencyTicks: 1);
        net.AddPeer(1, sessions[1], oneWayLatencyTicks: 2);
        net.AddPeer(2, sessions[2], oneWayLatencyTicks: 1);
        net.AddPeer(-1, sessions[3], oneWayLatencyTicks: 2);

        sessions[0].Begin(peers, 0, delay: 4);
        sessions[1].Begin(peers, 1, delay: 4);
        sessions[2].Begin(peers, 2, delay: 4);
        sessions[3].Begin(peers, -1, delay: 4);

        var cmdRng = new DetRng(555);
        for (int step = 0; step < 800 && sims.Any(s => s.Tick < 120); step++)
        {
            for (int i = 0; i < 4; i++)
            {
                if (sims[i].Tick >= 120) continue;
                if (i < 3 && step % (4 + i) == 0)
                {
                    sessions[i].Submit(new MoveCmd(i, cmdRng.Range(-DetMath.PI, DetMath.PI), 1.25));
                }
                sessions[i].TryStep(sims[i]);
            }
            net.Pump();
        }

        ulong expected = sims[0].ComputeStateHash();
        for (int i = 0; i < 4; i++)
        {
            Assert.Equal(120, sims[i].Tick);
            Assert.Equal(expected, sims[i].ComputeStateHash());
            Assert.Equal(-1, sessions[i].DesyncTick);
        }
    }

    [Fact]
    public void DropToAiAndMidRunSnapshotResumeRejoinStayBitIdentical()
    {
        var codec = new MoveCmdCodec();
        var net = new LoopbackNetwork<MoveCmd>(codec);
        long[] peers = { 0, 1 };

        var sim0 = new TestSim(777, peers);
        var sim1 = new TestSim(777, peers);
        var s0 = new LockstepSession<MoveCmd>(codec: codec, hashEvery: 10, checkpointEvery: 40);
        var s1 = new LockstepSession<MoveCmd>(codec: codec, hashEvery: 10, checkpointEvery: 40);

        net.AddPeer(0, s0, oneWayLatencyTicks: 1);
        net.AddPeer(1, s1, oneWayLatencyTicks: 1);
        s0.Begin(peers, 0, delay: 3);
        s1.Begin(peers, 1, delay: 3);

        // Run synchronized to tick 40
        for (int step = 0; step < 300 && (sim0.Tick < 40 || sim1.Tick < 40); step++)
        {
            if (sim0.Tick < 40) { if (step % 5 == 0) s0.Submit(new MoveCmd(0, 0.5, 1.0)); s0.TryStep(sim0); }
            if (sim1.Tick < 40) { if (step % 6 == 0) s1.Submit(new MoveCmd(1, -0.5, 1.0)); s1.TryStep(sim1); }
            net.Pump();
        }
        Assert.Equal(40, sim0.Tick);
        Assert.Equal(sim0.ComputeStateHash(), sim1.ComputeStateHash());

        // Peer 1 disconnects; host (peer 0) schedules drop to AI and steps ahead to tick 80
        net.SetConnected(1, false);
        long dropTick = s0.ScheduleDrop(1, sim0.Tick);
        Assert.True(dropTick > 40);

        for (int step = 0; step < 200 && sim0.Tick < 80; step++)
        {
            if (step % 4 == 0) s0.Submit(new MoveCmd(0, 1.1, 0.8));
            s0.TryStep(sim0);
            net.Pump();
        }
        Assert.Equal(80, sim0.Tick);
        Assert.Contains(1L, sim0.AiPeers);

        // Peer 1 reconnects: host schedules rejoin and sends snapshot resume bundle
        net.SetConnected(1, true);
        long rejoinTick = s0.ScheduleRejoin(1, sim0.Tick);
        Assert.True(rejoinTick > 80);
        var resume = s0.CaptureResumeState(sim0);
        s1.Resume(sim1, resume, localPeerId: 1);
        Assert.Equal(sim0.Tick, sim1.Tick);
        Assert.Equal(sim0.ComputeStateHash(), sim1.ComputeStateHash());

        // Both play on to tick 130 with peer 1 back in human control
        for (int step = 0; step < 400 && (sim0.Tick < 130 || sim1.Tick < 130); step++)
        {
            if (sim0.Tick < 130) { if (step % 5 == 0) s0.Submit(new MoveCmd(0, -0.3, 0.7)); s0.TryStep(sim0); }
            if (sim1.Tick < 130) { if (step % 5 == 0) s1.Submit(new MoveCmd(1, 0.9, 0.7)); s1.TryStep(sim1); }
            net.Pump();
        }

        Assert.Equal(130, sim0.Tick);
        Assert.Equal(130, sim1.Tick);
        Assert.DoesNotContain(1L, sim0.AiPeers);
        Assert.DoesNotContain(1L, sim1.AiPeers);
        Assert.Equal(sim0.ComputeStateHash(), sim1.ComputeStateHash());
        Assert.Equal(-1, s0.DesyncTick);
        Assert.Equal(-1, s1.DesyncTick);
    }

    [Fact]
    public void DesyncDetectionDumpSelfCheckAndSnapshotDiffPinpointDivergingField()
    {
        var codec = new MoveCmdCodec();
        var net = new LoopbackNetwork<MoveCmd>(codec);
        long[] peers = { 0, 1 };

        var sim0 = new TestSim(321, peers);
        var sim1 = new TestSim(321, peers);
        var s0 = new LockstepSession<MoveCmd>(codec: codec, hashEvery: 10, checkpointEvery: 30);
        var s1 = new LockstepSession<MoveCmd>(codec: codec, hashEvery: 10, checkpointEvery: 30);
        net.AddPeer(0, s0, oneWayLatencyTicks: 1);
        net.AddPeer(1, s1, oneWayLatencyTicks: 1);
        s0.Begin(peers, 0, delay: 2);
        s1.Begin(peers, 1, delay: 2);

        long notifiedTick = -1;
        s0.DesyncDetected += (t, _) => notifiedTick = t;

        bool injected = false;
        for (int step = 0; step < 300 && notifiedTick < 0; step++)
        {
            if (sim0.Tick == 42 && !injected)
            {
                // Corrupt unit 1's HP on peer 1 only (simulates a subtle divergence)
                sim1.Units[1].Hp = 99.5;
                injected = true;
            }
            if (sim0.Tick < 70) { if (step % 4 == 0) s0.Submit(new MoveCmd(0, 0.4, 0.5)); s0.TryStep(sim0); }
            if (sim1.Tick < 70) { if (step % 5 == 0) s1.Submit(new MoveCmd(1, -0.4, 0.5)); s1.TryStep(sim1); }
            net.Pump();
        }

        // Hash ticks are multiples of 10, so corruption at tick 42 is caught at tick 50
        Assert.Equal(50, notifiedTick);
        Assert.Equal(50, s0.DesyncTick);
        Assert.Equal(50, s1.DesyncTick);

        var dump0 = s0.Recorder.CreateDump(() => new TestSim(321, peers), localPeerId: 0, desyncTick: 50, codec: codec);
        var dump1 = s1.Recorder.CreateDump(() => new TestSim(321, peers), localPeerId: 1, desyncTick: 50, codec: codec);

        // Peer 0 was uncorrupted: its local replay matches its live hash!
        Assert.True(dump0.SelfCheck.Ok, dump0.SelfCheck.Reason);
        Assert.Equal(30, dump0.CheckpointTick);

        // Peer 1 had external memory mutation at tick 42: its self-check catches that replaying checkpoint 30 does NOT reproduce its corrupted live hash!
        Assert.False(dump1.SelfCheck.Ok);
        Assert.Equal(50, dump1.SelfCheck.FirstMismatchTick);

        // Round-trip dump0 through Brotli encoding/decoding
        byte[] encoded = dump0.Encode(codec);
        var decoded0 = DesyncDump<MoveCmd>.Decode(encoded, codec);
        Assert.Equal(dump0.DesyncTick, decoded0.DesyncTick);
        Assert.Equal(dump0.SelfCheck.LiveHash, decoded0.SelfCheck.LiveHash);
        Assert.True(decoded0.SelfCheck.Ok);

        // Structured SnapshotDiff pinpoints exact field path $.units[1].hp
        var fieldDiffs = SnapshotDiff.Compare(sim0.CaptureSnapshotTree(), sim1.CaptureSnapshotTree());
        Assert.Contains(fieldDiffs, d => d.Path == "$.units[1].hp");
    }
}
