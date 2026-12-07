using TrueStep.Math;
using TrueStep.Nav;
using Xunit;

namespace TrueStep.Tests;

public sealed class ClearanceFlowFieldTests
{
    [Fact]
    public void MultiTargetFlowFieldGuidesHordeAroundCliffAndDynamicBarricade()
    {
        var src = new ProceduralClearanceSource(0, 0, 50, 50)
            .AddCliffWithRamp(new Vec2D(0, 25), new Vec2D(50, 25), rampT: 0.5, rampWidth: 5.0, halfThickness: 1.0);

        var grid = new ClearanceGrid(src);
        var flow = new ClearanceFlowField(grid);
        var targets = new[] { new Vec2D(25, 42) };
        flow.Rebuild(targets, radius: 0.45);

        // Simulate a unit walking purely by O(1) SampleDirection from (8, 8) to (25, 42) across the ramp
        Vec2D pos = new(8, 8);
        for (int step = 0; step < 300; step++)
        {
            Vec2D dir = flow.SampleDirection(pos);
            Assert.True(dir.IsFinite());
            pos += dir * 0.35;
            if (pos.DistanceTo(targets[0]) < 1.5)
            {
                break;
            }
        }
        Assert.True(pos.DistanceTo(targets[0]) < 2.0, $"Unit stalled at {pos}, expected near {targets[0]}");

        // Now seal the center ramp with dynamic barricades -> unit at (8, 8) becomes unreachable (cost == +Inf)
        var blockers = new[]
        {
            new DynamicObstacle(1, new Vec2D(23.5, 25), 1.8),
            new DynamicObstacle(2, new Vec2D(26.5, 25), 1.8),
        };
        flow.Rebuild(targets, radius: 0.45, blockers);
        Assert.True(double.IsPositiveInfinity(flow.SampleCost(new Vec2D(8, 8))));
    }

    [Fact]
    public void FlowFieldRespectsMultipleTargetsAndIsDeterministicAcrossRebuilds()
    {
        var src = new ProceduralClearanceSource(0, 0, 40, 40)
            .AddCircle(new Vec2D(20, 20), 3.0);

        var gridA = new ClearanceGrid(src);
        var gridB = new ClearanceGrid(src);
        var flowA = new ClearanceFlowField(gridA);
        var flowB = new ClearanceFlowField(gridB);

        var targets = new[] { new Vec2D(6, 20), new Vec2D(34, 20) };
        flowA.Rebuild(targets, radius: 0.4);
        flowB.Rebuild(targets, radius: 0.4);

        Assert.Equal(flowA.ComputeHash(), flowB.ComputeHash());

        // Unit near left hero steers left (-X); unit near right hero steers right (+X)
        Assert.True(flowA.SampleDirection(new Vec2D(12, 20)).X < -0.5);
        Assert.True(flowA.SampleDirection(new Vec2D(28, 20)).X > 0.5);
    }
}
