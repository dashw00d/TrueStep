using TrueStep.Lockstep.Hybrid;
using TrueStep.Math;
using TrueStep.Nav;
using TrueStep.Samples.HybridHorde;
using Xunit;

namespace TrueStep.Tests;

public sealed class HybridLockstepTests
{
    [Fact]
    public void PredictedActorReconcilesCleanlyWhenExactAndReplaysWhenCorrected()
    {
        var grid = new ClearanceGrid(HordeWorldSim.BuildArenaSource());
        var model = new HeroModel(grid);
        var start = new HeroState(0, new Vec2F(14, 10), Vec2F.Zero, 0f, 100);
        var predictor = new PredictedActorBuffer<HeroInput, HeroState>(model, start);

        // Predict 5 ticks ahead locally (simulating 100 ms RTT with zero input lag)
        HeroState auth = start;
        var inputs = new[]
        {
            new HeroInput(1f, 0f, false),
            new HeroInput(1f, 0f, false),
            new HeroInput(0f, 1f, true),
            new HeroInput(0f, 1f, false),
            new HeroInput(0f, 1f, false),
        };
        for (int i = 0; i < inputs.Length; i++)
        {
            predictor.RecordAndPredict(i + 1, inputs[i], HordeWorldSim.TickDt);
        }
        Assert.Equal(5, predictor.PendingInputCount);

        // Host confirms ticks 1 and 2 identically -> zero reconciliations/snaps!
        auth = model.Step(auth, inputs[0], HordeWorldSim.TickDt);
        Assert.False(predictor.Reconcile(1, auth, HordeWorldSim.TickDt, (a, b) => a.Position.DistanceSquaredTo(b.Position) < 1e-6f));
        auth = model.Step(auth, inputs[1], HordeWorldSim.TickDt);
        Assert.False(predictor.Reconcile(2, auth, HordeWorldSim.TickDt, (a, b) => a.Position.DistanceSquaredTo(b.Position) < 1e-6f));
        Assert.Equal(0, predictor.ReconciliationCount);
        Assert.Equal(3, predictor.PendingInputCount);

        // Host applies an authoritative knockback at tick 3 -> predictor rewinds and replays ticks 4..5
        auth = model.Step(auth, inputs[2], HordeWorldSim.TickDt);
        var knocked = auth with { Position = auth.Position + new Vec2F(-1.5f, 0.5f) };
        Assert.True(predictor.Reconcile(3, knocked, HordeWorldSim.TickDt, (a, b) => a.Position.DistanceSquaredTo(b.Position) < 1e-6f));
        Assert.Equal(1, predictor.ReconciliationCount);
        Assert.Equal(2, predictor.PendingInputCount);

        // Expected final state = knocked replayed through inputs[3] and inputs[4]
        HeroState expected = model.Step(model.Step(knocked, inputs[3], HordeWorldSim.TickDt), inputs[4], HordeWorldSim.TickDt);
        Assert.Equal(expected.Position, predictor.CurrentState.Position);
    }

    [Fact]
    public void HybridHordeBandwidthStaysFlatFrom1000To10000Enemies()
    {
        var small = Samples.HybridHorde.Program.RunBenchmark(enemyCount: 1_000, ticks: 90);
        var large = Samples.HybridHorde.Program.RunBenchmark(enemyCount: 10_000, ticks: 90);

        Assert.True(small.Matched, "1,000-enemy host/client hashes diverged");
        Assert.True(large.Matched, "10,000-enemy host/client hashes diverged");

        // Exact same wire bytes per tick regardless of 10x enemy count, well under 5 KiB/s!
        Assert.Equal(small.AvgBytesPerTick, large.AvgBytesPerTick);
        Assert.True(large.KilobytesPerSecond < 5.0, $"Expected < 5 KiB/s, measured {large.KilobytesPerSecond:F2} KiB/s");
    }

    [Fact]
    public void HybridMidRunResumeAndDesyncSelfCheckWorkEndToEnd()
    {
        var codec = new HordeFrameCodec();
        var hostSim = new HordeWorldSim(seed: 404UL, initialCapacity: 1024);
        var host = new HybridHost<HeroState, HordeWorldEvent>(hostSim, codec, hashEvery: 15);
        var heroModel = new HeroModel(hostSim.Grid);
        var heroes = new[] { new HeroState(0, new Vec2F(15, 15), Vec2F.Zero, 0f, 100) };

        host.QueueEvent(new HordeWorldEvent(HordeEventKind.SpawnWave, 300, 40f, 40f, 20f));
        for (int t = 1; t <= 30; t++)
        {
            heroes[0] = heroModel.Step(heroes[0], new HeroInput(0.5f, 0.5f, false), HordeWorldSim.TickDt);
            host.StepAndEmit(heroes);
        }

        // Mid-run rejoin at tick 30
        var resume = host.CaptureResumePacket();
        var clientSim = new HordeWorldSim(seed: 404UL, initialCapacity: 1024);
        var client = new HybridClient<HeroState, HordeWorldEvent>(clientSim, codec, checkpointEvery: 30);
        client.Resume(resume);
        Assert.Equal(-1, client.DesyncTick);
        Assert.Equal(hostSim.ComputeStateHash(), clientSim.ComputeStateHash());

        for (int t = 31; t <= 60; t++)
        {
            heroes[0] = heroModel.Step(heroes[0], new HeroInput(-0.6f, 0.4f, false), HordeWorldSim.TickDt);
            var (_, wire) = host.StepAndEmit(heroes);
            client.ApplyWireFrame(wire);
        }
        Assert.Equal(-1, client.DesyncTick);
        Assert.Equal(hostSim.ComputeStateHash(), clientSim.ComputeStateHash());

        // Inject corruption at tick 60 -> caught on tick 75
        clientSim.PerturbEnemyHpForTest(0, -1f);
        for (int t = 61; t <= 75; t++)
        {
            heroes[0] = heroModel.Step(heroes[0], new HeroInput(0.1f, -0.8f, false), HordeWorldSim.TickDt);
            var (_, wire) = host.StepAndEmit(heroes);
            client.ApplyWireFrame(wire);
        }
        Assert.Equal(75, client.DesyncTick);
        var report = client.CreateSelfCheckReport(() => new HordeWorldSim(seed: 404UL, initialCapacity: 1024));
        Assert.Equal(75, report.DesyncTick);
        Assert.Equal(60, report.CheckpointTick);
        Assert.False(report.LocalReplayMatchedLive);
    }
}
