using System.Globalization;

namespace TrueStep.Math;

/// <summary>
/// Deterministic single-precision 2D vector using <see cref="DetMath"/> for angular operations
/// and canonical IEEE-754 hashing.
/// </summary>
public readonly struct Vec2F : IEquatable<Vec2F>
{
    /// <summary>X coordinate.</summary>
    public readonly float X;

    /// <summary>Y coordinate (or Z in top-down XZ worlds).</summary>
    public readonly float Y;

    /// <summary>(0, 0).</summary>
    public static readonly Vec2F Zero = new(0f, 0f);

    /// <summary>(1, 1).</summary>
    public static readonly Vec2F One = new(1f, 1f);

    /// <summary>Constructs a float32 vector.</summary>
    public Vec2F(float x, float y)
    {
        X = x;
        Y = y;
    }

    /// <summary>Constructs a float32 vector by narrowing doubles.</summary>
    public Vec2F(double x, double y)
    {
        X = (float)x;
        Y = (float)y;
    }

    /// <summary>Squared length.</summary>
    public float LengthSquared() => X * X + Y * Y;

    /// <summary>Euclidean length.</summary>
    public float Length() => DetMath.Sqrt(X * X + Y * Y);

    /// <summary>Normalized unit vector, or <see cref="Zero"/> if zero or non-finite.</summary>
    public Vec2F Normalized()
    {
        if (!IsFinite())
        {
            return Zero;
        }
        float lenSq = X * X + Y * Y;
        if (lenSq == 0f)
        {
            return Zero;
        }
        float len = DetMath.Sqrt(lenSq);
        return new Vec2F(X / len, Y / len);
    }

    /// <summary>True if both components are finite.</summary>
    public bool IsFinite() => float.IsFinite(X) && float.IsFinite(Y);

    /// <summary>Squared distance to <paramref name="other"/>.</summary>
    public float DistanceSquaredTo(Vec2F other)
    {
        float dx = X - other.X;
        float dy = Y - other.Y;
        return dx * dx + dy * dy;
    }

    /// <summary>Euclidean distance to <paramref name="other"/>.</summary>
    public float DistanceTo(Vec2F other) => DetMath.Sqrt(DistanceSquaredTo(other));

    /// <summary>Dot product.</summary>
    public float Dot(Vec2F other) => X * other.X + Y * other.Y;

    /// <summary>2D cross product.</summary>
    public float Cross(Vec2F other) => X * other.Y - Y * other.X;

    /// <summary>Bit-exact angle via <see cref="DetMath.Atan2F"/>.</summary>
    public float Angle() => DetMath.Atan2F(Y, X);

    /// <summary>Bit-exact unit vector at <paramref name="radians"/>.</summary>
    public static Vec2F FromAngle(float radians)
    {
        var (s, c) = DetMath.SinCos(radians);
        return new Vec2F((float)c, (float)s);
    }

    /// <summary>Rotates this vector by <paramref name="radians"/> using <see cref="DetMath.SinCos"/>.</summary>
    public Vec2F Rotated(float radians)
    {
        var (s, c) = DetMath.SinCos(radians);
        float sf = (float)s;
        float cf = (float)c;
        return new Vec2F(X * cf - Y * sf, X * sf + Y * cf);
    }

    /// <summary>Linear interpolation.</summary>
    public Vec2F Lerp(Vec2F to, float t) => new(DetMath.Lerp(X, to.X, t), DetMath.Lerp(Y, to.Y, t));

    /// <summary>Widens to <see cref="Vec2D"/>.</summary>
    public Vec2D ToDouble() => new(X, Y);

    /// <summary>Addition.</summary>
    public static Vec2F operator +(Vec2F a, Vec2F b) => new(a.X + b.X, a.Y + b.Y);

    /// <summary>Subtraction.</summary>
    public static Vec2F operator -(Vec2F a, Vec2F b) => new(a.X - b.X, a.Y - b.Y);

    /// <summary>Negation.</summary>
    public static Vec2F operator -(Vec2F a) => new(-a.X, -a.Y);

    /// <summary>Scalar multiplication.</summary>
    public static Vec2F operator *(Vec2F a, float s) => new(a.X * s, a.Y * s);

    /// <summary>Scalar multiplication.</summary>
    public static Vec2F operator *(float s, Vec2F a) => new(a.X * s, a.Y * s);

    /// <summary>Scalar division.</summary>
    public static Vec2F operator /(Vec2F a, float s) => new(a.X / s, a.Y / s);

    /// <summary>Equality.</summary>
    public static bool operator ==(Vec2F a, Vec2F b) => a.Equals(b);

    /// <summary>Inequality.</summary>
    public static bool operator !=(Vec2F a, Vec2F b) => !a.Equals(b);

    /// <inheritdoc />
    public bool Equals(Vec2F other) =>
        (X == other.X || (float.IsNaN(X) && float.IsNaN(other.X))) &&
        (Y == other.Y || (float.IsNaN(Y) && float.IsNaN(other.Y)));

    /// <inheritdoc />
    public override bool Equals(object? obj) => obj is Vec2F other && Equals(other);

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
