using System.Globalization;

namespace TrueStep.Math;

/// <summary>
/// Deterministic double-precision 2D vector using <see cref="DetMath"/> for all angular operations
/// and canonical IEEE-754 hashing for dictionary/set safety across runs and platforms.
/// </summary>
public readonly struct Vec2D : IEquatable<Vec2D>
{
    /// <summary>X coordinate.</summary>
    public readonly double X;

    /// <summary>Y coordinate (or Z in top-down XZ worlds).</summary>
    public readonly double Y;

    /// <summary>(0, 0).</summary>
    public static readonly Vec2D Zero = new(0.0, 0.0);

    /// <summary>(1, 1).</summary>
    public static readonly Vec2D One = new(1.0, 1.0);

    /// <summary>(1, 0).</summary>
    public static readonly Vec2D UnitX = new(1.0, 0.0);

    /// <summary>(0, 1).</summary>
    public static readonly Vec2D UnitY = new(0.0, 1.0);

    /// <summary>Constructs a vector from <paramref name="x"/> and <paramref name="y"/>.</summary>
    public Vec2D(double x, double y)
    {
        X = x;
        Y = y;
    }

    /// <summary>Squared Euclidean length.</summary>
    public double LengthSquared() => X * X + Y * Y;

    /// <summary>Euclidean length.</summary>
    public double Length() => DetMath.Sqrt(X * X + Y * Y);

    /// <summary>Unit-length vector in the same direction, or <see cref="Zero"/> if zero or non-finite.</summary>
    public Vec2D Normalized()
    {
        if (!IsFinite())
        {
            return Zero;
        }
        double lenSq = X * X + Y * Y;
        if (lenSq == 0.0)
        {
            return Zero;
        }
        double len = DetMath.Sqrt(lenSq);
        return new Vec2D(X / len, Y / len);
    }

    /// <summary>True if both components are finite numbers.</summary>
    public bool IsFinite() => double.IsFinite(X) && double.IsFinite(Y);

    /// <summary>Squared distance to <paramref name="other"/>.</summary>
    public double DistanceSquaredTo(Vec2D other)
    {
        double dx = X - other.X;
        double dy = Y - other.Y;
        return dx * dx + dy * dy;
    }

    /// <summary>Euclidean distance to <paramref name="other"/>.</summary>
    public double DistanceTo(Vec2D other) => DetMath.Sqrt(DistanceSquaredTo(other));

    /// <summary>Dot product with <paramref name="other"/>.</summary>
    public double Dot(Vec2D other) => X * other.X + Y * other.Y;

    /// <summary>2D scalar cross product (<c>X * other.Y - Y * other.X</c>).</summary>
    public double Cross(Vec2D other) => X * other.Y - Y * other.X;

    /// <summary>Perpendicular vector rotated 90 degrees (<c>(Y, -X)</c>).</summary>
    public Vec2D Orthogonal() => new(Y, -X);

    /// <summary>Bit-exact angle in radians from the +X axis via <see cref="DetMath.Atan2"/>.</summary>
    public double Angle() => DetMath.Atan2(Y, X);

    /// <summary>Bit-exact signed angle from this vector to <paramref name="other"/>.</summary>
    public double AngleTo(Vec2D other) => DetMath.Atan2(Cross(other), Dot(other));

    /// <summary>Bit-exact unit vector at <paramref name="radians"/> via <see cref="DetMath.SinCos"/>.</summary>
    public static Vec2D FromAngle(double radians)
    {
        var (s, c) = DetMath.SinCos(radians);
        return new Vec2D(c, s);
    }

    /// <summary>Rotates this vector by <paramref name="radians"/> using <see cref="DetMath.SinCos"/>.</summary>
    public Vec2D Rotated(double radians)
    {
        var (s, c) = DetMath.SinCos(radians);
        return new Vec2D(X * c - Y * s, X * s + Y * c);
    }

    /// <summary>Linearly interpolates toward <paramref name="to"/> by <paramref name="t"/>.</summary>
    public Vec2D Lerp(Vec2D to, double t) => new(DetMath.Lerp(X, to.X, t), DetMath.Lerp(Y, to.Y, t));

    /// <summary>Moves toward <paramref name="target"/> by at most <paramref name="maxDelta"/>.</summary>
    public Vec2D MoveToward(Vec2D target, double maxDelta)
    {
        Vec2D d = target - this;
        double len = d.Length();
        if (len <= maxDelta || len <= 1e-12)
        {
            return target;
        }
        return this + d * (maxDelta / len);
    }

    /// <summary>Caps the length of this vector to <paramref name="maxLength"/>.</summary>
    public Vec2D LimitLength(double maxLength)
    {
        double len = Length();
        if (len > 0.0 && maxLength < len)
        {
            return this * (maxLength / len);
        }
        return this;
    }

    /// <summary>Closest point on line segment <paramref name="a"/>-<paramref name="b"/> to <paramref name="p"/>.</summary>
    public static Vec2D ClosestPointOnSegment(Vec2D p, Vec2D a, Vec2D b)
    {
        Vec2D ab = b - a;
        double lenSq = ab.LengthSquared();
        if (lenSq <= 1e-24)
        {
            return a;
        }
        double t = DetMath.Clamp((p - a).Dot(ab) / lenSq, 0.0, 1.0);
        return a + ab * t;
    }

    /// <summary>Squared distance from point <paramref name="p"/> to line segment <paramref name="a"/>-<paramref name="b"/>.</summary>
    public static double SegmentPointDistanceSquared(Vec2D a, Vec2D b, Vec2D p) =>
        p.DistanceSquaredTo(ClosestPointOnSegment(p, a, b));

    /// <summary>Converts to a single-precision <see cref="Vec2F"/>.</summary>
    public Vec2F ToFloat() => new((float)X, (float)Y);

    /// <summary>Component-wise addition.</summary>
    public static Vec2D operator +(Vec2D a, Vec2D b) => new(a.X + b.X, a.Y + b.Y);

    /// <summary>Component-wise subtraction.</summary>
    public static Vec2D operator -(Vec2D a, Vec2D b) => new(a.X - b.X, a.Y - b.Y);

    /// <summary>Unary negation.</summary>
    public static Vec2D operator -(Vec2D a) => new(-a.X, -a.Y);

    /// <summary>Scalar multiplication.</summary>
    public static Vec2D operator *(Vec2D a, double s) => new(a.X * s, a.Y * s);

    /// <summary>Scalar multiplication.</summary>
    public static Vec2D operator *(double s, Vec2D a) => new(a.X * s, a.Y * s);

    /// <summary>Scalar division.</summary>
    public static Vec2D operator /(Vec2D a, double s) => new(a.X / s, a.Y / s);

    /// <summary>Value equality.</summary>
    public static bool operator ==(Vec2D a, Vec2D b) => a.Equals(b);

    /// <summary>Value inequality.</summary>
    public static bool operator !=(Vec2D a, Vec2D b) => !a.Equals(b);

    /// <inheritdoc />
    public bool Equals(Vec2D other) =>
        (X == other.X || (double.IsNaN(X) && double.IsNaN(other.X))) &&
        (Y == other.Y || (double.IsNaN(Y) && double.IsNaN(other.Y)));

    /// <inheritdoc />
    public override bool Equals(object? obj) => obj is Vec2D other && Equals(other);

    /// <inheritdoc />
    public override int GetHashCode()
    {
        var h = new StateHasher();
        h.Add(X);
        h.Add(Y);
        return unchecked((int)h.Value);
    }

    /// <inheritdoc />
    public override string ToString() =>
        string.Create(CultureInfo.InvariantCulture, $"({X:R}, {Y:R})");
}
