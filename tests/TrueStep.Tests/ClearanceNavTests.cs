using TrueStep.Math;
using TrueStep.Nav;
using Xunit;

namespace TrueStep.Tests;

public sealed class ClearanceNavTests
{
    sealed class TeamGateBarrier : ITeamBarrierSource
    {
        public int BarrierVersion { get; private set; } = 1;
        public bool IsEmpty { get; set; }
        public long OwnerTeam { get; }
        readonly Vec2D _a, _b;
        readonly double _halfThick;

        public TeamGateBarrier(long ownerTeam, Vec2D a, Vec2D b, double halfThick)
        {
            OwnerTeam = ownerTeam;
            _a = a;
            _b = b;
            _halfThick = halfThick;
        }

        public void OpenForEveryone()
        {
            IsEmpty = true;
            BarrierVersion++;
        }

        public bool HasBarrierInRegion(int regionIndex) => !IsEmpty;

        public double SampleBarrierClearance(Vec2D point, long team, double cap)
        {
            if (IsEmpty || team == OwnerTeam)
            {
                return cap;
            }
            double d = DetMath.Sqrt(Vec2D.SegmentPointDistanceSquared(_a, _b, point)) - _halfThick;
            return d < 0.0 ? -1.0 : DetMath.Min(d, cap);
        }
    }

    [Fact]
    public void RadiusPassabilityRoutesLargeUnitAroundNarrowGapSmallUnitUses()
    {
        // Cliff across z = 25 with TWO ramps:
        // - narrow shortcut at x = 15 (width = 2.6 m -> half-width 1.3 m minus 0.5 m cliff half-thickness = 0.8 m room)
        // - wide ramp at x = 45 (width = 6.0 m -> plenty of room for a 1.3 m boss)
        var src = new ProceduralClearanceSource(0, 0, 60, 50)
            .AddCliffSegment(new Vec2D(0, 25), new Vec2D(13.2, 25), halfThickness: 0.5)
            .AddCliffSegment(new Vec2D(16.8, 25), new Vec2D(41.5, 25), halfThickness: 0.5)
            .AddCliffSegment(new Vec2D(48.5, 25), new Vec2D(60, 25), halfThickness: 0.5);

        var grid = new ClearanceGrid(src);
        var nav = new ClearanceNavigator(grid);
        nav.Prepare();

        Vec2D start = new(15, 10);
        Vec2D goal = new(15, 40);

        var smallPath = nav.FindPath(start, goal, radius: 0.45);
        var largePath = nav.FindPath(start, goal, radius: 1.35);

        Assert.True(smallPath.Count >= 2);
        Assert.True(largePath.Count >= 2);

        double smallLen = ClearanceNavigator.PolylineLength(smallPath);
        double largeLen = ClearanceNavigator.PolylineLength(largePath);

        // Small unit takes the direct shortcut through x=15 (~30 m); large boss must detour via x=45 (> 60 m)!
        Assert.True(smallLen < 35.0, $"Expected small unit shortcut < 35 m, got {smallLen:F2} m");
        Assert.True(largeLen > 60.0, $"Expected large unit detour > 60 m, got {largeLen:F2} m");
        Assert.True(largePath.Any(p => p.X > 40.0), "Large unit should route through the wide ramp at x=45");
    }

    [Fact]
    public void DynamicObstaclesUpdateClearanceAndForgetResyncIsBitIdentical()
    {
        var src = new ProceduralClearanceSource(0, 0, 40, 40);
        var grid = new ClearanceGrid(src);
        var nav = new ClearanceNavigator(grid);

        Vec2D a = new(5, 20);
        Vec2D b = new(35, 20);
        Assert.True(nav.Straight(a, b, radius: 0.5));

        var b1 = new DynamicObstacle(1, new Vec2D(20, 20), 2.5);
        var b2 = new DynamicObstacle(2, new Vec2D(20, 14), 2.5);
        var list = new List<DynamicObstacle> { b1, b2 };

        Assert.False(nav.Straight(a, b, radius: 0.5, obstacles: list));
        var detour = nav.FindPath(a, b, radius: 0.5, obstacles: list);
        Assert.True(detour.Count >= 3);
        Assert.True(ClearanceNavigator.PolylineLength(detour) > a.DistanceTo(b));

        // Verify order-independent Forget + re-sync yields exact same clearance grid hash
        ulong hashSequential = grid.ComputeHash();
        grid.ForgetDynamicObstacles();
        grid.SyncObstacles(new List<DynamicObstacle> { b2, b1 });
        Assert.Equal(hashSequential, grid.ComputeHash());

        // Removing obstacles restores straight-line passability
        grid.SyncObstacles(Array.Empty<DynamicObstacle>());
        Assert.True(nav.Straight(a, b, radius: 0.5, obstacles: Array.Empty<DynamicObstacle>()));
    }

    [Fact]
    public void HopeEarlyExitIsBitIdenticalToFullFloodWhileDoingFarLessWork()
    {
        // Build a large arena where the goal is completely sealed inside a ring of dynamic buildings
        var src = new ProceduralClearanceSource(0, 0, 80, 80);
        var obstacles = new List<DynamicObstacle>();
        Vec2D ringCenter = new(65, 65);
        for (int i = 0; i < 16; i++)
        {
            double ang = i * (DetMath.Tau / 16.0);
            Vec2D pos = ringCenter + Vec2D.FromAngle(ang) * 6.0;
            obstacles.Add(new DynamicObstacle(i + 1, pos, 2.0));
        }

        var gridA = new ClearanceGrid(src);
        var navWithHope = new ClearanceNavigator(gridA) { NoHope = false };

        var gridB = new ClearanceGrid(src);
        var navNoHope = new ClearanceNavigator(gridB) { NoHope = true };

        Vec2D from = new(10, 10);
        Vec2D to = ringCenter;

        var pathHope = navWithHope.FindPath(from, to, radius: 0.5, obstacles: obstacles);
        var pathFull = navNoHope.FindPath(from, to, radius: 0.5, obstacles: obstacles);

        // Exact bit-for-bit identical path and identical charged cell budget (Opened), with fewer CellsWorked!
        Assert.Equal(pathFull.Count, pathHope.Count);
        for (int i = 0; i < pathFull.Count; i++)
        {
            Assert.Equal(BitConverter.DoubleToInt64Bits(pathFull[i].X), BitConverter.DoubleToInt64Bits(pathHope[i].X));
            Assert.Equal(BitConverter.DoubleToInt64Bits(pathFull[i].Y), BitConverter.DoubleToInt64Bits(pathHope[i].Y));
        }
        Assert.Equal(navNoHope.Opened, navWithHope.Opened);
        Assert.True(navWithHope.HopelessWays > 0, "Expected Hope early-exit to trigger");
        Assert.True(navWithHope.CellsWorked < navNoHope.CellsWorked,
            $"Expected Hope to work fewer cells ({navWithHope.CellsWorked} vs {navNoHope.CellsWorked})");
    }

    [Fact]
    public void TeamBarrierBlocksEnemiesWhileFriendliesPassThrough()
    {
        var src = new ProceduralClearanceSource(0, 0, 40, 40);
        var gate = new TeamGateBarrier(ownerTeam: 1, new Vec2D(20, 0), new Vec2D(20, 40), halfThick: 1.0);
        var grid = new ClearanceGrid(src, gate);
        var nav = new ClearanceNavigator(grid);

        Vec2D left = new(8, 20);
        Vec2D right = new(32, 20);

        Assert.True(nav.Straight(left, right, radius: 0.5, team: 1));
        Assert.False(nav.Straight(left, right, radius: 0.5, team: 2));

        // Opening gate invalidates barrier cache via BarrierVersion
        gate.OpenForEveryone();
        Assert.True(nav.Straight(left, right, radius: 0.5, team: 2));
    }

    [Fact]
    public void FloodAndPathLengthRespectCliffDetours()
    {
        var src = new ProceduralClearanceSource(0, 0, 50, 50)
            .AddCliffWithRamp(new Vec2D(0, 25), new Vec2D(50, 25), rampT: 0.85, rampWidth: 5.0, halfThickness: 1.0);
        var grid = new ClearanceGrid(src);
        var nav = new ClearanceNavigator(grid);

        Vec2D a = new(8, 18);
        Vec2D b = new(8, 32); // 14 m straight across cliff, but ~75+ m via ramp at x=42.5

        Assert.True(double.IsPositiveInfinity(nav.PathLength(a, b, maxDistance: 30.0, radius: 0.5)));
        double actualLen = nav.PathLength(a, b, maxDistance: 120.0, radius: 0.5);
        Assert.True(actualLen > 60.0 && actualLen < 110.0, $"Unexpected ramp walk length: {actualLen:F2}");

        Assert.True(nav.Flood(a, maxDistance: 120.0, radius: 0.5));
        double floodedDist = nav.ReachedDistance(b);
        Assert.True(DetMath.Abs(floodedDist - actualLen) < 5.0, $"Flood {floodedDist:F2} vs PathLength {actualLen:F2}");
    }
}
