namespace TrueStep.Math;

/// <summary>
/// Fast, integer-only deterministic 32-bit xorshift PRNG with trivially serializable state.
/// Bit-identical across every OS, CPU architecture, and .NET runtime.
/// </summary>
public sealed class DetRng32
{
    const uint DefaultState = 2463534242U;

    /// <summary>Current internal RNG state (serialized in snapshots and mixed into state hashes).</summary>
    public uint State { get; set; }

    /// <summary>Creates a new generator seeded with <paramref name="seed"/>.</summary>
    public DetRng32(ulong seed = 1)
    {
        Seed(seed);
    }

    /// <summary>Reseeds the generator deterministically from <paramref name="seed"/>.</summary>
    public void Seed(ulong seed)
    {
        uint s = unchecked((uint)((seed & 0xFFFFFFFFUL) * 747796405UL + 2891336453UL));
        State = s == 0 ? DefaultState : s;
        for (int i = 0; i < 4; i++)
        {
            NextUInt32();
        }
    }

    /// <summary>Restores the exact internal state captured from a snapshot.</summary>
    public void Restore(uint state) => State = state == 0 ? DefaultState : state;

    /// <summary>Returns the next non-zero 32-bit unsigned integer.</summary>
    public uint NextUInt32()
    {
        uint x = State;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        State = x;
        return x;
    }

    /// <summary>Returns a double uniformly distributed in <c>[0, 1)</c> with 24 bits of mantissa.</summary>
    public double NextDouble() => (NextUInt32() >> 8) * (1.0 / 16777216.0);

    /// <summary>Returns a float uniformly distributed in <c>[0, 1)</c>.</summary>
    public float NextFloat() => (NextUInt32() >> 8) * (1.0f / 16777216.0f);

    /// <summary>Returns a double uniformly distributed in <c>[min, max)</c>.</summary>
    public double Range(double min, double max) => min + (max - min) * NextDouble();

    /// <summary>Returns an integer in <c>[0, maxExclusive)</c>, or 0 if <paramref name="maxExclusive"/> &lt;= 0.</summary>
    public int NextInt(int maxExclusive)
    {
        if (maxExclusive <= 0)
        {
            return 0;
        }
        return (int)(NextUInt32() % (uint)maxExclusive);
    }

    /// <summary>Returns an integer in <c>[minInclusive, maxExclusive)</c>.</summary>
    public int RangeInt(int minInclusive, int maxExclusive)
    {
        if (maxExclusive <= minInclusive)
        {
            return minInclusive;
        }
        return minInclusive + NextInt(maxExclusive - minInclusive);
    }

    /// <summary>Fisher-Yates deterministic in-place shuffle.</summary>
    public void Shuffle<T>(IList<T> list)
    {
        for (int i = list.Count - 1; i > 0; i--)
        {
            int j = NextInt(i + 1);
            (list[i], list[j]) = (list[j], list[i]);
        }
    }
}

/// <summary>
/// High-quality 64-bit deterministic PRNG (<c>xoshiro256**</c>, seeded via SplitMix64) supporting independent
/// named subsystem streams via <see cref="Fork(ulong)"/> and <see cref="Fork(string)"/>.
/// </summary>
public sealed class DetRng
{
    ulong _s0, _s1, _s2, _s3;

    /// <summary>Creates a new 256-bit state generator from a 64-bit seed.</summary>
    public DetRng(ulong seed = 1)
    {
        Seed(seed);
    }

    /// <summary>Creates a generator directly from a saved 4x64-bit state tuple.</summary>
    public DetRng(ulong s0, ulong s1, ulong s2, ulong s3)
    {
        Restore(s0, s1, s2, s3);
    }

    /// <summary>Reseeds via SplitMix64.</summary>
    public void Seed(ulong seed)
    {
        ulong z = seed;
        _s0 = SplitMix64(ref z);
        _s1 = SplitMix64(ref z);
        _s2 = SplitMix64(ref z);
        _s3 = SplitMix64(ref z);
        if ((_s0 | _s1 | _s2 | _s3) == 0)
        {
            _s0 = 0x9E3779B97F4A7C15UL;
        }
    }

    /// <summary>Captures the exact 256-bit internal state for snapshots or state hashing.</summary>
    public (ulong S0, ulong S1, ulong S2, ulong S3) Capture() => (_s0, _s1, _s2, _s3);

    /// <summary>Restores the exact 256-bit internal state from a snapshot.</summary>
    public void Restore(ulong s0, ulong s1, ulong s2, ulong s3)
    {
        _s0 = s0;
        _s1 = s1;
        _s2 = s2;
        _s3 = s3;
        if ((_s0 | _s1 | _s2 | _s3) == 0)
        {
            _s0 = 0x9E3779B97F4A7C15UL;
        }
    }

    /// <summary>Mixes the full RNG state into <paramref name="hasher"/>.</summary>
    public void HashInto(ref StateHasher hasher)
    {
        hasher.Add(_s0);
        hasher.Add(_s1);
        hasher.Add(_s2);
        hasher.Add(_s3);
    }

    /// <summary>Creates an independent child stream deterministically without advancing this generator.</summary>
    public DetRng Fork(ulong streamId)
    {
        ulong mixed = _s0 ^ (_s1 * 0xBF58476D1CE4E5B9UL) ^ (streamId * 0x94D049BB133111EBUL);
        return new DetRng(mixed);
    }

    /// <summary>Creates an independent child stream from a stable ASCII/UTF-8 name without advancing this generator.</summary>
    public DetRng Fork(string streamName)
    {
        var h = new StateHasher();
        h.Add(streamName);
        return Fork(h.Value);
    }

    /// <summary>Returns the next 64-bit unsigned integer.</summary>
    public ulong NextUInt64()
    {
        ulong result = RotateLeft(_s1 * 5UL, 7) * 9UL;
        ulong t = _s1 << 17;

        _s2 ^= _s0;
        _s3 ^= _s1;
        _s1 ^= _s2;
        _s0 ^= _s3;
        _s2 ^= t;
        _s3 = RotateLeft(_s3, 45);

        return result;
    }

    /// <summary>Returns the next 32-bit unsigned integer.</summary>
    public uint NextUInt32() => (uint)(NextUInt64() >> 32);

    /// <summary>Returns a double uniformly distributed in <c>[0, 1)</c> with 53 bits of precision.</summary>
    public double NextDouble() => (NextUInt64() >> 11) * (1.0 / 9007199254740992.0);

    /// <summary>Returns a float uniformly distributed in <c>[0, 1)</c> with 24 bits of precision.</summary>
    public float NextFloat() => (NextUInt32() >> 8) * (1.0f / 16777216.0f);

    /// <summary>Returns a double uniformly distributed in <c>[min, max)</c>.</summary>
    public double Range(double min, double max) => min + (max - min) * NextDouble();

    /// <summary>Returns a float uniformly distributed in <c>[min, max)</c>.</summary>
    public float Range(float min, float max) => min + (max - min) * NextFloat();

    /// <summary>Returns an unbiased integer in <c>[0, maxExclusive)</c>, or 0 if <paramref name="maxExclusive"/> &lt;= 0.</summary>
    public int NextInt(int maxExclusive)
    {
        if (maxExclusive <= 0)
        {
            return 0;
        }
        uint bound = (uint)maxExclusive;
        ulong prod = (ulong)NextUInt32() * bound;
        uint low = (uint)prod;
        if (low < bound)
        {
            uint threshold = unchecked((uint)-(int)bound) % bound;
            while (low < threshold)
            {
                prod = (ulong)NextUInt32() * bound;
                low = (uint)prod;
            }
        }
        return (int)(prod >> 32);
    }

    /// <summary>Returns an unbiased integer in <c>[minInclusive, maxExclusive)</c>.</summary>
    public int RangeInt(int minInclusive, int maxExclusive)
    {
        if (maxExclusive <= minInclusive)
        {
            return minInclusive;
        }
        return minInclusive + NextInt(maxExclusive - minInclusive);
    }

    /// <summary>Returns <see langword="true"/> with probability <paramref name="probability"/> in [0, 1].</summary>
    public bool Chance(double probability) => NextDouble() < probability;

    /// <summary>Fisher-Yates deterministic in-place shuffle.</summary>
    public void Shuffle<T>(IList<T> list)
    {
        for (int i = list.Count - 1; i > 0; i--)
        {
            int j = NextInt(i + 1);
            (list[i], list[j]) = (list[j], list[i]);
        }
    }

    /// <summary>Picks one element uniformly from <paramref name="list"/>, or default if empty.</summary>
    public T? Pick<T>(IReadOnlyList<T> list) => list.Count == 0 ? default : list[NextInt(list.Count)];

    static ulong RotateLeft(ulong x, int k) => (x << k) | (x >> (64 - k));

    static ulong SplitMix64(ref ulong x)
    {
        ulong z = (x += 0x9E3779B97F4A7C15UL);
        z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9UL;
        z = (z ^ (z >> 27)) * 0x94D049BB133111EBUL;
        return z ^ (z >> 31);
    }
}
