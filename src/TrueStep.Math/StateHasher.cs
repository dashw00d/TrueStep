using System.Text;

namespace TrueStep.Math;

/// <summary>
/// Allocation-free deterministic 64-bit rolling state hasher for lockstep verification and desync detection.
/// Normalizes NaN payloads and <c>-0.0</c> so hashes stay identical across x64 and ARM64 CPUs, and hashes
/// strings by Unicode scalar value (never <see cref="string.GetHashCode()"/>, which .NET randomizes per process).
/// </summary>
public struct StateHasher
{
    const ulong InitialSeed = 0xCBF29CE484222325UL;
    const ulong MixPrime = 0x9E3779B97F4A7C15UL;

    ulong _state;
    bool _initialized;

    /// <summary>Creates a state hasher initialized with <paramref name="seed"/>.</summary>
    public StateHasher(ulong seed)
    {
        _state = seed;
        _initialized = true;
    }

    /// <summary>Finalized 64-bit unsigned hash value.</summary>
    public readonly ulong Value => Finalize(_initialized ? _state : InitialSeed);

    /// <summary>Finalized 64-bit signed hash value.</summary>
    public readonly long SignedValue => unchecked((long)Value);

    /// <summary>Mixes an unsigned 64-bit integer.</summary>
    public void Add(ulong value)
    {
        ulong h = _initialized ? _state : InitialSeed;
        _initialized = true;
        h ^= value + MixPrime + (h << 6) + (h >> 2);
        h *= 0xBF58476D1CE4E5B9UL;
        h ^= h >> 31;
        _state = h;
    }

    /// <summary>Mixes a signed 64-bit integer.</summary>
    public void Add(long value) => Add(unchecked((ulong)value));

    /// <summary>Mixes a 32-bit signed integer.</summary>
    public void Add(int value) => Add(unchecked((ulong)(long)value));

    /// <summary>Mixes a 32-bit unsigned integer.</summary>
    public void Add(uint value) => Add((ulong)value);

    /// <summary>Mixes a boolean.</summary>
    public void Add(bool value) => Add(value ? 1UL : 0UL);

    /// <summary>
    /// Mixes a <see cref="double"/> using its canonical IEEE-754 bit representation
    /// (all NaNs canonicalized; <c>-0.0</c> normalized to <c>+0.0</c>).
    /// </summary>
    public void Add(double value) => Add(DetMath.CanonicalBits(value, normalizeNegativeZero: true));

    /// <summary>
    /// Mixes a <see cref="float"/> using its canonical IEEE-754 bit representation
    /// (all NaNs canonicalized; <c>-0.0f</c> normalized to <c>+0.0f</c>).
    /// </summary>
    public void Add(float value) => Add((ulong)DetMath.CanonicalBits(value, normalizeNegativeZero: true));

    /// <summary>Mixes a double quantized to an integer at the given <paramref name="scale"/> (e.g. 1000.0 for millimetres).</summary>
    public void AddQuantized(double value, double scale) => Add(DetMath.ToInt64Trunc(value * scale));

    /// <summary>Mixes a <see cref="Vec2D"/>.</summary>
    public void Add(Vec2D value)
    {
        Add(value.X);
        Add(value.Y);
    }

    /// <summary>Mixes a <see cref="Vec2F"/>.</summary>
    public void Add(Vec2F value)
    {
        Add(value.X);
        Add(value.Y);
    }

    /// <summary>Mixes a string deterministically by Unicode scalar values (never process-randomized <c>GetHashCode</c>).</summary>
    public void Add(string? value)
    {
        if (value is null)
        {
            Add(0xDEAD_BEEF_0000_0000UL);
            return;
        }
        Add((ulong)value.Length);
        foreach (Rune rune in value.EnumerateRunes())
        {
            Add((ulong)(uint)rune.Value);
        }
    }

    /// <summary>Mixes a raw byte span deterministically.</summary>
    public void Add(ReadOnlySpan<byte> bytes)
    {
        Add((ulong)bytes.Length);
        int i = 0;
        while (i + 8 <= bytes.Length)
        {
            ulong lane =
                (ulong)bytes[i] |
                ((ulong)bytes[i + 1] << 8) |
                ((ulong)bytes[i + 2] << 16) |
                ((ulong)bytes[i + 3] << 24) |
                ((ulong)bytes[i + 4] << 32) |
                ((ulong)bytes[i + 5] << 40) |
                ((ulong)bytes[i + 6] << 48) |
                ((ulong)bytes[i + 7] << 56);
            Add(lane);
            i += 8;
        }
        if (i < bytes.Length)
        {
            ulong tail = 0;
            int shift = 0;
            while (i < bytes.Length)
            {
                tail |= (ulong)bytes[i++] << shift;
                shift += 8;
            }
            Add(tail);
        }
    }

    static ulong Finalize(ulong h)
    {
        h ^= h >> 30;
        h *= 0xBF58476D1CE4E5B9UL;
        h ^= h >> 27;
        h *= 0x94D049BB133111EBUL;
        h ^= h >> 31;
        return h;
    }
}
