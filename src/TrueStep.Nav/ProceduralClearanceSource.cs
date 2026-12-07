using TrueStep.Math;

namespace TrueStep.Nav;

/// <summary>
/// Ready-to-use continuous signed-distance clearance source composed from geometric primitives:
/// world boundary, solid line-segment cliff bands (with ramp cuts), solid boxes, solid circles/boulders,
/// wadeable streams, and bridge corridors. Ideal for arenas, tests, and procedural maps.
/// </summary>
public sealed class ProceduralClearanceSource : IClearanceSource
{
    readonly List<(Vec2D Position, double Radius)> _staticCircles = new();
    readonly List<(Vec2D Min, Vec2D Max)> _solidBoxes = new();
    readonly List<(Vec2D A, Vec2D B, double HalfThickness)> _solidSegments = new();
    readonly List<(Vec2D A, Vec2D B, double HalfWidth, bool Bridged)> _streams = new();
    readonly List<(Vec2D Min, Vec2D Max)> _bridgeDecks = new();

    /// <inheritdoc />
    public double OriginX { get; }

    /// <inheritdoc />
    public double OriginZ { get; }

    /// <inheritdoc />
    public double Width { get; }

    /// <inheritdoc />
    public double Height { get; }

    /// <inheritdoc />
    public int RegionCount => 1;

    /// <inheritdoc />
    public double WadeSpeedMultiplier { get; set; } = 0.6;

    /// <inheritdoc />
    public IReadOnlyList<(Vec2D Position, double Radius)> StaticObstacles => _staticCircles;

    /// <summary>Creates a bounded rectangular navigable arena.</summary>
    public ProceduralClearanceSource(double originX, double originZ, double width, double height)
    {
        OriginX = originX;
        OriginZ = originZ;
        Width = width;
        Height = height;
    }

    /// <summary>Adds a static solid circular obstacle (boulder, pillar, tree trunk).</summary>
    public ProceduralClearanceSource AddCircle(Vec2D center, double radius)
    {
        _staticCircles.Add((center, radius));
        return this;
    }

    /// <summary>Adds a static solid axis-aligned rectangular obstacle (ruin wall, cliff block).</summary>
    public ProceduralClearanceSource AddBox(Vec2D min, Vec2D max)
    {
        _solidBoxes.Add((min, max));
        return this;
    }

    /// <summary>Adds a static solid capsule/cliff band from <paramref name="a"/> to <paramref name="b"/> with <paramref name="halfThickness"/>.</summary>
    public ProceduralClearanceSource AddCliffSegment(Vec2D a, Vec2D b, double halfThickness = 0.5)
    {
        _solidSegments.Add((a, b, halfThickness));
        return this;
    }

    /// <summary>
    /// Adds a cliff line across <paramref name="a"/>-<paramref name="b"/> with a walkable ramp cut centered at
    /// fraction <paramref name="rampT"/> of total width <paramref name="rampWidth"/>.
    /// </summary>
    public ProceduralClearanceSource AddCliffWithRamp(Vec2D a, Vec2D b, double rampT, double rampWidth, double halfThickness = 0.5)
    {
        double len = a.DistanceTo(b);
        Vec2D dir = (b - a) / len;
        double cutMid = rampT * len;
        double halfCut = rampWidth * 0.5;
        if (cutMid - halfCut > 0.1)
        {
            AddCliffSegment(a, a + dir * (cutMid - halfCut), halfThickness);
        }
        if (cutMid + halfCut < len - 0.1)
        {
            AddCliffSegment(a + dir * (cutMid + halfCut), b, halfThickness);
        }
        return this;
    }

    /// <summary>Adds a wadeable or bridged stream band.</summary>
    public ProceduralClearanceSource AddStream(Vec2D a, Vec2D b, double halfWidth, bool bridged = false)
    {
        _streams.Add((a, b, halfWidth, bridged));
        return this;
    }

    /// <summary>Adds a dry bridge deck rectangle over a bridged stream.</summary>
    public ProceduralClearanceSource AddBridgeDeck(Vec2D min, Vec2D max)
    {
        _bridgeDecks.Add((min, max));
        return this;
    }

    /// <inheritdoc />
    public int RegionAt(Vec2D point) =>
        point.X >= OriginX && point.X <= OriginX + Width &&
        point.Y >= OriginZ && point.Y <= OriginZ + Height
            ? 0
            : -1;

    /// <inheritdoc />
    public bool IsRegionPassable(int regionIndex) => regionIndex == 0;

    /// <inheritdoc />
    public double SampleLandClearance(Vec2D point, double cap)
    {
        double dxMin = point.X - OriginX;
        double dxMax = (OriginX + Width) - point.X;
        double dzMin = point.Y - OriginZ;
        double dzMax = (OriginZ + Height) - point.Y;
        double room = DetMath.Min(DetMath.Min(dxMin, dxMax), DetMath.Min(dzMin, dzMax));
        if (room < 0.0)
        {
            return -1.0;
        }
        if (room > cap)
        {
            room = cap;
        }

        for (int i = 0; i < _solidBoxes.Count; i++)
        {
            var (min, max) = _solidBoxes[i];
            double d = BoxSignedDistance(point, min, max);
            if (d < room)
            {
                room = d;
            }
        }

        for (int i = 0; i < _solidSegments.Count; i++)
        {
            var (a, b, half) = _solidSegments[i];
            double d = DetMath.Sqrt(Vec2D.SegmentPointDistanceSquared(a, b, point)) - half;
            if (d < room)
            {
                room = d;
            }
        }

        return room < 0.0 ? -1.0 : room;
    }

    /// <inheritdoc />
    public TerrainTag SampleTerrainTag(Vec2D point)
    {
        for (int i = 0; i < _bridgeDecks.Count; i++)
        {
            var (min, max) = _bridgeDecks[i];
            if (point.X >= min.X && point.X <= max.X && point.Y >= min.Y && point.Y <= max.Y)
            {
                return TerrainTag.Normal;
            }
        }
        for (int i = 0; i < _streams.Count; i++)
        {
            var (a, b, halfWidth, bridged) = _streams[i];
            if (Vec2D.SegmentPointDistanceSquared(a, b, point) <= halfWidth * halfWidth)
            {
                return bridged ? TerrainTag.BridgedWater : TerrainTag.Wadeable;
            }
        }
        return TerrainTag.Normal;
    }

    static double BoxSignedDistance(Vec2D p, Vec2D min, Vec2D max)
    {
        double cx = (min.X + max.X) * 0.5;
        double cz = (min.Y + max.Y) * 0.5;
        double hx = (max.X - min.X) * 0.5;
        double hz = (max.Y - min.Y) * 0.5;
        double qx = DetMath.Abs(p.X - cx) - hx;
        double qz = DetMath.Abs(p.Y - cz) - hz;
        double ox = DetMath.Max(qx, 0.0);
        double oz = DetMath.Max(qz, 0.0);
        double outside = DetMath.Sqrt(ox * ox + oz * oz);
        double inside = DetMath.Min(DetMath.Max(qx, qz), 0.0);
        return outside + inside;
    }
}
