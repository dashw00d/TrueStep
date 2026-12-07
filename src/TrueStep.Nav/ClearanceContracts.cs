using TrueStep.Math;

namespace TrueStep.Nav;

/// <summary>Per-cell water / special terrain tag stored in <see cref="ClearanceGrid"/>.</summary>
public enum TerrainTag : byte
{
    /// <summary>Standard dry walkable ground.</summary>
    Normal = 0,

    /// <summary>Wadeable shallow water / slow ground (walks at <see cref="IClearanceSource.WadeSpeedMultiplier"/>).</summary>
    Wadeable = 1,

    /// <summary>Bridged water / hazard kept off by paths unless start or goal lies in it.</summary>
    BridgedWater = 2,
}

/// <summary>A dynamic circular obstacle (building, barricade, destructible pillar) stamped into <see cref="ClearanceGrid"/>.</summary>
/// <param name="Id">Stable unique obstacle identifier.</param>
/// <param name="Position">Center position in world metres.</param>
/// <param name="Radius">Solid footprint radius in metres.</param>
public readonly record struct DynamicObstacle(long Id, Vec2D Position, double Radius);

/// <summary>Static terrain &amp; clearance data source consumed by <see cref="ClearanceGrid"/>.</summary>
public interface IClearanceSource
{
    /// <summary>Minimum X coordinate of the navigable world in metres.</summary>
    double OriginX { get; }

    /// <summary>Minimum Z (Y) coordinate of the navigable world in metres.</summary>
    double OriginZ { get; }

    /// <summary>World width along X in metres.</summary>
    double Width { get; }

    /// <summary>World height along Z (Y) in metres.</summary>
    double Height { get; }

    /// <summary>Number of macro regions (at least 1; single-zone arenas return 1).</summary>
    int RegionCount { get; }

    /// <summary>Speed multiplier in <see cref="TerrainTag.Wadeable"/> cells (e.g. 0.5; 1.0 when frozen/normal).</summary>
    double WadeSpeedMultiplier => 0.65;

    /// <summary>Returns the macro region index at <paramref name="point"/>, or -1 if outside the navigable map.</summary>
    int RegionAt(Vec2D point);

    /// <summary>Returns whether macro region <paramref name="regionIndex"/> is passable at all.</summary>
    bool IsRegionPassable(int regionIndex);

    /// <summary>
    /// Movement speed multiplier in <paramref name="regionIndex"/> (1.0 = normal, &gt; 1 = road, &lt; 1 = mud, 0 = impassable).
    /// </summary>
    double RegionPace(int regionIndex, bool heavy) => 1.0;

    /// <summary>
    /// Exact continuous clearance (distance in metres from <paramref name="point"/> to the nearest impassable
    /// land edge: cliff band, ramp wall, pond, chasm, etc.), capped at <paramref name="cap"/>, or &lt; 0 if unwalkable.
    /// </summary>
    double SampleLandClearance(Vec2D point, double cap);

    /// <summary>Terrain tag at <paramref name="point"/> (normal, wadeable stream, bridged water).</summary>
    TerrainTag SampleTerrainTag(Vec2D point) => TerrainTag.Normal;

    /// <summary>Static solid circular obstacles (boulders, pillars) stamped once at grid build time.</summary>
    IReadOnlyList<(Vec2D Position, double Radius)> StaticObstacles => Array.Empty<(Vec2D, double)>();
}

/// <summary>
/// Optional team-filtered barrier source (walls with team gates, forcefields) queried lazily and cached per team
/// until <see cref="BarrierVersion"/> increments.
/// </summary>
public interface ITeamBarrierSource
{
    /// <summary>Monotonically incremented whenever a barrier is built, destroyed, opened, or closed.</summary>
    int BarrierVersion { get; }

    /// <summary>True when no team-filtered barriers currently exist on the map.</summary>
    bool IsEmpty { get; }

    /// <summary>True if macro region <paramref name="regionIndex"/> contains or borders any active barrier.</summary>
    bool HasBarrierInRegion(int regionIndex);

    /// <summary>
    /// Continuous clearance from <paramref name="point"/> to the nearest barrier that blocks <paramref name="team"/>,
    /// capped at <paramref name="cap"/> (or &lt; 0 if inside a blocking barrier).
    /// </summary>
    double SampleBarrierClearance(Vec2D point, long team, double cap);

    /// <summary>True if crossing directly from <paramref name="regionA"/> to <paramref name="regionB"/> is blocked by a barrier for <paramref name="team"/>.</summary>
    bool BarrierBlocksEdge(int regionA, int regionB, long team) => false;
}

/// <summary>
/// Optional macro region graph for corridor-guided A* (limits cell search to the route's regions + adjacent regions
/// and supplies portal segment heuristics around cliffs/ramps).
/// </summary>
public interface IRegionGraph
{
    /// <summary>Computes a macro route of region indices from <paramref name="startRegion"/> to <paramref name="goalRegion"/>.</summary>
    List<int> FindRegionChain(int startRegion, int goalRegion, long team, bool heavy, bool[]? closedRegions = null);

    /// <summary>Neighboring region indices adjacent to <paramref name="regionIndex"/>.</summary>
    IReadOnlyList<int> GetNeighbors(int regionIndex);

    /// <summary>Returns the crossing portal segment (A, B) and midpoint between adjacent regions <paramref name="regionA"/> and <paramref name="regionB"/>.</summary>
    (Vec2D PortalA, Vec2D PortalB, Vec2D Mid) GetPortal(int regionA, int regionB);
}

/// <summary>Tunable geometry and search parameters for <see cref="ClearanceGrid"/> and <see cref="ClearanceNavigator"/>.</summary>
public sealed class NavConfig
{
    /// <summary>Grid cell size in metres (default: 0.5 m).</summary>
    public double CellSize { get; init; } = 0.5;

    /// <summary>Maximum clearance recorded per cell in metres (must exceed largest agent radius + Margin + CellFuzz).</summary>
    public double RoomCap { get; init; } = 3.0;

    /// <summary>Maximum rate at which land clearance can change per metre (1.0 for true Euclidean SDFs, up to 1.5 for warped spaces).</summary>
    public double RoomRate { get; init; } = 1.05;

    /// <summary>Step size in metres for exact distance-field raymarching inside boundary cells.</summary>
    public double ExactStep { get; init; } = 0.1;

    /// <summary>Extra clearance margin (metres) paths prefer to keep off obstacles when room allows.</summary>
    public double Margin { get; init; } = 0.25;

    /// <summary>A* heuristic weight (1.0 = exact optimal, 1.5 = fast weighted A* within ~2% of optimal).</summary>
    public double HeuristicWeight { get; init; } = 1.5;

    /// <summary>Cost multiplier applied to tight cells (enough room for the body, less than CellSlack + Margin spare).</summary>
    public double TightCost { get; init; } = 3.0;

    /// <summary>Maximum Lazy Theta* parent sight reach in metres.</summary>
    public double AnyAngleReach { get; init; } = 30.0;

    /// <summary>Hard cap on opened cells per search before returning the closest reached cell.</summary>
    public int MaxOpenedCells { get; init; } = 400_000;

    /// <summary>Radius classes for precomputed connected-component reachability (<see cref="ClearanceNavigator.Joined"/>).</summary>
    public double[] AreaBodyRadii { get; init; } = { 0.0, 0.5, 0.8, 1.1, 1.4 };

    /// <summary>Cells opened before hopeless-search detection begins (default: 1000).</summary>
    public int HopeAfter { get; init; } = 1000;

    /// <summary>Geometric growth factor between successive hopeless-search checks.</summary>
    public int HopeLookGrowth { get; init; } = 4;

    /// <summary>Cell count threshold above which a static land connected component is marked as a big part.</summary>
    public int LandPartMaxCells { get; init; } = 30_000;

    /// <summary>Maximum number of cached land-only paths before cache reset.</summary>
    public int MaxCachedPaths { get; init; } = 4096;

    /// <summary>Number of coarse string-pulling passes in <c>Taut</c>.</summary>
    public int TautRounds { get; init; } = 3;

    /// <summary>Binary-search bisection steps per corner slide in <c>Taut</c>.</summary>
    public int TautSteps { get; init; } = 8;

    /// <summary>Half-diagonal slack of one grid cell.</summary>
    public double CellSlack => CellSize * 0.7072;

    /// <summary>Worst-case clearance difference between a cell center and any point inside that cell.</summary>
    public double CellFuzz => CellSlack * RoomRate;
}

/// <summary>Optional diagnostics recorder attached to <see cref="ClearanceNavigator"/> for profiling and heatmap visualization.</summary>
public sealed class NavRecorder
{
    /// <summary>Number of times each cell index was opened across recorded searches.</summary>
    public int[] OpenedPerCell { get; }

    /// <summary>Current simulation tick tag set by the caller.</summary>
    public long Tick { get; set; }

    /// <summary>Caller label (e.g. unit role or AI task name).</summary>
    public string Caller { get; set; } = "";

    /// <summary>Recorded search outcomes.</summary>
    public List<NavSearchRecord> Searches { get; } = new();

    /// <summary>Dynamic obstacle restamp events recorded with tick, position, and radius.</summary>
    public List<(long Tick, Vec2D Position, double Radius)> Stamps { get; } = new();

    /// <summary>Creates a recorder sized for <paramref name="cellCount"/> grid cells.</summary>
    public NavRecorder(int cellCount) => OpenedPerCell = new int[cellCount];
}

/// <summary>Telemetry record for one pathfinding search.</summary>
public readonly record struct NavSearchRecord(
    long Tick,
    Vec2D From,
    Vec2D To,
    long Team,
    double Radius,
    int WorkedCells,
    bool ReachedGoal,
    bool BarrierCut,
    bool Short,
    string Why,
    string Caller);
