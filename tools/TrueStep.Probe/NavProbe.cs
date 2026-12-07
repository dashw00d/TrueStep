using TrueStep.Math;
using TrueStep.Nav;

namespace TrueStep.Probe;

/// <summary>
/// Deterministic probe exercising <see cref="ClearanceGrid"/>, <see cref="ClearanceNavigator"/> (with and without
/// hopeless-search early exit), dynamic obstacle stamping, and <see cref="ClearanceFlowField"/>.
/// </summary>
public static class NavProbe
{
    public static List<string> Run()
    {
        var lines = new List<string>();
        var src = new ProceduralClearanceSource(0, 0, 64, 64)
            .AddCliffWithRamp(new Vec2D(0, 22), new Vec2D(64, 22), rampT: 0.25, rampWidth: 4.5, halfThickness: 1.0)
            .AddCliffWithRamp(new Vec2D(0, 44), new Vec2D(64, 44), rampT: 0.72, rampWidth: 3.0, halfThickness: 1.0)
            .AddCircle(new Vec2D(16, 12), 2.5)
            .AddCircle(new Vec2D(40, 33), 3.0)
            .AddBox(new Vec2D(24, 30), new Vec2D(32, 36))
            .AddStream(new Vec2D(0, 54), new Vec2D(64, 54), halfWidth: 2.0, bridged: true)
            .AddBridgeDeck(new Vec2D(18, 51), new Vec2D(24, 57));

        var grid = new ClearanceGrid(src);
        var nav = new ClearanceNavigator(grid);
        nav.Prepare();

        ulong staticHash = grid.ComputeHash();

        var obstacles = new List<DynamicObstacle>
        {
            new(1, new Vec2D(16, 28), 2.2),
            new(2, new Vec2D(22, 33), 2.0),
            new(3, new Vec2D(46, 39), 2.4),
        };
        grid.SyncObstacles(obstacles);
        ulong dynamicHash = grid.ComputeHash();

        var pathHasher = new StateHasher();
        var rng = new DetRng(9001UL);
        double[] radii = { 0.35, 0.7, 1.2 };
        for (int i = 0; i < 48; i++)
        {
            double r = radii[i % radii.Length];
            Vec2D a = new(rng.Range(3, 61), rng.Range(3, 61));
            Vec2D b = new(rng.Range(3, 61), rng.Range(3, 61));
            var way = nav.FindPath(a, b, r, obstacles);
            pathHasher.Add(way.Count);
            pathHasher.Add(nav.Opened);
            for (int w = 0; w < way.Count; w++)
            {
                pathHasher.Add(way[w]);
            }
            double len = nav.PathLength(a, b, 120.0, r, slack: 0.5, obstacles);
            pathHasher.Add(len);
        }

        // Verify Forget + re-sync yields exact identical grid hash
        grid.ForgetDynamicObstacles();
        grid.SyncObstacles(obstacles);
        ulong resyncHash = grid.ComputeHash();
        if (resyncHash != dynamicHash)
        {
            throw new InvalidOperationException($"NavProbe: Forget+Sync hash mismatch 0x{resyncHash:X16} != 0x{dynamicHash:X16}");
        }

        // Flow field toward 2 targets
        var flow = new ClearanceFlowField(grid);
        var targets = new[] { new Vec2D(10, 58), new Vec2D(52, 10) };
        flow.Rebuild(targets, radius: 0.4, obstacles);
        ulong flowSmall = flow.ComputeHash();
        flow.Rebuild(targets, radius: 1.1, obstacles);
        ulong flowLarge = flow.ComputeHash();

        lines.Add($"nav static={staticHash:x16} dynamic={dynamicHash:x16} paths={pathHasher.Value:x16} flow_small={flowSmall:x16} flow_large={flowLarge:x16}");
        return lines;
    }
}
