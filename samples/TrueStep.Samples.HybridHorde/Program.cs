using System.Diagnostics;
using TrueStep.Lockstep.Hybrid;
using TrueStep.Math;

namespace TrueStep.Samples.HybridHorde;

/// <summary>
/// Runnable benchmark &amp; walkthrough demonstrating TrueStep's Hybrid Action/Horde Lockstep:
/// 4 co-op client-predicted heroes + clearance-field cliff/ramp/barricade navigation + multi-target flow field
/// + flat ~2-5 KB/s bandwidth from 1,000 up to 50,000 deterministic enemies.
/// </summary>
[AllowNonDeterministic("Benchmark driver measures wall-clock tick timing and prints console telemetry.")]
public static class Program
{
    public static int Main()
    {
        Console.WriteLine("=== TrueStep Hybrid Action/Horde Lockstep Benchmark ===");
        Console.WriteLine("4 co-op heroes (client-predicted) | 20 Hz tick | 80x80m clearance-field arena\n");

        int[] enemyScales = { 1_000, 10_000, 50_000 };
        const int ticks = 120; // 6 simulated seconds at 20 Hz

        Console.WriteLine($"{"Enemies",10} | {"Avg B/tick",10} | {"Peak B",8} | {"Wire KiB/s",10} | {"Host ms/t",10} | {"Hash Match",10}");
        Console.WriteLine(new string('-', 73));

        foreach (int enemyCount in enemyScales)
        {
            var r = RunBenchmark(enemyCount, ticks);
            Console.WriteLine(
                $"{enemyCount,10:N0} | {r.AvgBytesPerTick,10:F1} | {r.PeakFrameBytes,8} | {r.KilobytesPerSecond,10:F2} | {r.MeanHostTickMs,10:F2} | {(r.Matched ? "BIT-EXACT" : "MISMATCH"),10}");
            if (!r.Matched)
            {
                Console.Error.WriteLine($"FAIL: host and client diverged at scale {enemyCount}!");
                return 1;
            }
        }

        Console.WriteLine("\n=== Mid-Run Rejoin + Desync Self-Check Demo ===");
        RunRejoinAndDesyncDemo();
        return 0;
    }

    public sealed record BenchmarkResult(
        int EnemyCount,
        double AvgBytesPerTick,
        int PeakFrameBytes,
        double KilobytesPerSecond,
        double MeanHostTickMs,
        bool Matched,
        ulong FinalHash);

    public static BenchmarkResult RunBenchmark(int enemyCount, int ticks)
    {
        var codec = new HordeFrameCodec();
        var hostSim = new HordeWorldSim(seed: 1337UL, initialCapacity: enemyCount + 512);
        var clientSim = new HordeWorldSim(seed: 1337UL, initialCapacity: enemyCount + 512);

        var host = new HybridHost<HeroState, HordeWorldEvent>(hostSim, codec, hashEvery: 30);
        var client = new HybridClient<HeroState, HordeWorldEvent>(clientSim, codec, checkpointEvery: 60);

        var heroModel = new HeroModel(hostSim.Grid);
        var heroes = new HeroState[]
        {
            new(0, new Vec2F(14, 10), Vec2F.Zero, 0f, 100),
            new(1, new Vec2F(62, 12), Vec2F.Zero, 0f, 100),
            new(2, new Vec2F(18, 42), Vec2F.Zero, 0f, 100),
            new(3, new Vec2F(64, 62), Vec2F.Zero, 0f, 100),
        };

        // Client 0 keeps its local hero predicted ahead with zero lockstep input delay.
        var localPredictor = new PredictedActorBuffer<HeroInput, HeroState>(heroModel, heroes[0]);

        // Initial wave spawn event (reaches both host and client via tick 1 frame)
        host.QueueEvent(new HordeWorldEvent(HordeEventKind.SpawnWave, enemyCount, 40f, 40f, 34f));

        var sw = Stopwatch.StartNew();
        for (int t = 1; t <= ticks; t++)
        {
            // Advance 4 heroes with deterministic patrol inputs
            for (int h = 0; h < heroes.Length; h++)
            {
                double ang = (t * 0.08) + h * 1.57;
                var (s, c) = DetMath.SinCos(ang);
                var inp = new HeroInput((float)c, (float)s, Dash: t % 45 == h * 5);
                if (h == 0)
                {
                    localPredictor.RecordAndPredict(t, inp, HordeWorldSim.TickDt);
                }
                heroes[h] = heroModel.Step(heroes[h], inp, HordeWorldSim.TickDt);
            }

            // Periodic authoritative hero swings and barricade placement
            if (t % 10 == 0)
            {
                HeroState striker = heroes[(t / 10) % heroes.Length];
                host.QueueEvent(new HordeWorldEvent(HordeEventKind.HeroHitAoe, striker.Id, striker.Position.X, striker.Position.Y, 6.0f));
            }
            if (t == 40)
            {
                host.QueueEvent(new HordeWorldEvent(HordeEventKind.PlaceBarricade, 101, 22.5f, 28.0f, 2.2f));
            }

            var (_, wire) = host.StepAndEmit(heroes);
            var received = client.ApplyWireFrame(wire);

            // Reconcile local hero prediction against host's authoritative hero 0 state
            localPredictor.Reconcile(
                received.Tick,
                received.Heroes[0],
                HordeWorldSim.TickDt,
                (a, b) => a.Position.DistanceSquaredTo(b.Position) < 1e-6f);
        }
        sw.Stop();

        ulong hostHash = hostSim.ComputeStateHash();
        ulong clientHash = clientSim.ComputeStateHash();
        bool matched = hostHash == clientHash && client.DesyncTick < 0;

        return new BenchmarkResult(
            enemyCount,
            host.Bandwidth.AverageBytesPerFrame,
            host.Bandwidth.PeakFrameBytes,
            host.Bandwidth.KilobytesPerSecond(HordeWorldSim.TickRateHz),
            sw.Elapsed.TotalMilliseconds / ticks,
            matched,
            hostHash);
    }

    static void RunRejoinAndDesyncDemo()
    {
        var codec = new HordeFrameCodec();
        var hostSim = new HordeWorldSim(seed: 2026UL, initialCapacity: 1024);
        var host = new HybridHost<HeroState, HordeWorldEvent>(hostSim, codec, hashEvery: 20);
        var heroModel = new HeroModel(hostSim.Grid);
        var heroes = new[] { new HeroState(0, new Vec2F(15, 15), Vec2F.Zero, 0f, 100) };

        host.QueueEvent(new HordeWorldEvent(HordeEventKind.SpawnWave, 500, 40f, 40f, 25f));
        for (int t = 1; t <= 40; t++)
        {
            heroes[0] = heroModel.Step(heroes[0], new HeroInput(0.7f, 0.7f, false), HordeWorldSim.TickDt);
            host.StepAndEmit(heroes);
        }

        // Mid-run rejoin at tick 40
        var resumePacket = host.CaptureResumePacket();
        var lateClientSim = new HordeWorldSim(seed: 2026UL, initialCapacity: 1024);
        var lateClient = new HybridClient<HeroState, HordeWorldEvent>(lateClientSim, codec, checkpointEvery: 20);
        lateClient.Resume(resumePacket);
        Console.WriteLine($"Mid-run rejoin at tick {resumePacket.Tick}: snapshot={resumePacket.Snapshot.Length:N0} B, hash=0x{lateClientSim.ComputeStateHash():X16}");

        for (int t = 41; t <= 80; t++)
        {
            heroes[0] = heroModel.Step(heroes[0], new HeroInput(-0.5f, 0.8f, false), HordeWorldSim.TickDt);
            var (_, wire) = host.StepAndEmit(heroes);
            lateClient.ApplyWireFrame(wire);
        }
        Console.WriteLine($"After 40 more ticks (tick 80): host==rejoined? {hostSim.ComputeStateHash() == lateClientSim.ComputeStateHash()} (0x{hostSim.ComputeStateHash():X16})");

        // Now intentionally perturb 1 enemy HP on the client and step to next hash tick (100)
        lateClientSim.PerturbEnemyHpForTest(0, -0.001f);
        for (int t = 81; t <= 100; t++)
        {
            heroes[0] = heroModel.Step(heroes[0], new HeroInput(0.2f, -0.9f, false), HordeWorldSim.TickDt);
            var (_, wire) = host.StepAndEmit(heroes);
            lateClient.ApplyWireFrame(wire);
        }
        var report = lateClient.CreateSelfCheckReport(() => new HordeWorldSim(seed: 2026UL, initialCapacity: 1024));
        Console.WriteLine($"Desync detected at tick {report.DesyncTick}: {report.Summary}");
    }
}
