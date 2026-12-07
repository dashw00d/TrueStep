using TrueStep.Math;
using TrueStep.Probe;
using Xunit;

namespace TrueStep.Tests;

public sealed class DetMathTests
{
    static long UlpDistance(double a, double b)
    {
        if (double.IsNaN(a) && double.IsNaN(b)) return 0;
        if (a == b) return 0;
        if (double.IsInfinity(a) || double.IsInfinity(b) || double.IsNaN(a) || double.IsNaN(b)) return long.MaxValue;
        long ia = BitConverter.DoubleToInt64Bits(a);
        long ib = BitConverter.DoubleToInt64Bits(b);
        if (ia < 0) ia = long.MinValue - ia;
        if (ib < 0) ib = long.MinValue - ib;
        return System.Math.Abs(ia - ib);
    }

    [Fact]
    public void MatchesGoldenDigestBitForBit()
    {
        string goldenPath = Path.Combine(AppContext.BaseDirectory, "Golden", "detmath_golden.txt");
        Assert.True(File.Exists(goldenPath), $"Missing golden file at {goldenPath}");
        string expected = File.ReadAllText(goldenPath).Trim();
        string actual = DetMathCases.DigestLine().Trim();
        Assert.Equal(expected, actual);
    }

    [Fact]
    public void ExpOfOneEqualsEExactly()
    {
        Assert.Equal(BitConverter.DoubleToInt64Bits(DetMath.E), BitConverter.DoubleToInt64Bits(DetMath.Exp(1.0)));
        Assert.Equal(BitConverter.DoubleToInt64Bits(System.Math.E), BitConverter.DoubleToInt64Bits(DetMath.Exp(1.0)));
    }

    [Fact]
    public void SinCosMatchesSeparateSinAndCosBitForBit()
    {
        var rng = new DetRng(42UL);
        double[] extras = { 0.0, -0.0, 1e-10, 0.5, DetMath.HalfPi, DetMath.PI, 1e6, 1e22, DetMath.Scalbn(6381956970095103.0, 797), double.PositiveInfinity, double.NaN };
        foreach (double x in extras)
        {
            var (s, c) = DetMath.SinCos(x);
            Assert.Equal(DetMath.CanonicalBits(DetMath.Sin(x)), DetMath.CanonicalBits(s));
            Assert.Equal(DetMath.CanonicalBits(DetMath.Cos(x)), DetMath.CanonicalBits(c));
        }
        for (int i = 0; i < 500; i++)
        {
            double x = rng.Range(-1000.0, 1000.0);
            var (s, c) = DetMath.SinCos(x);
            Assert.Equal(DetMath.CanonicalBits(DetMath.Sin(x)), DetMath.CanonicalBits(s));
            Assert.Equal(DetMath.CanonicalBits(DetMath.Cos(x)), DetMath.CanonicalBits(c));
        }
    }

    [Fact]
    public void TranscendentalsStayWithinExpectedUlpBounds()
    {
        var rng = new DetRng(98765UL);
        for (int i = 0; i < 1000; i++)
        {
            double x = rng.Range(-20.0, 20.0);
            Assert.True(UlpDistance(DetMath.Sin(x), System.Math.Sin(x)) <= 2, $"Sin({x})");
            Assert.True(UlpDistance(DetMath.Cos(x), System.Math.Cos(x)) <= 2, $"Cos({x})");
            Assert.True(UlpDistance(DetMath.Atan(x), System.Math.Atan(x)) <= 2, $"Atan({x})");
            Assert.True(UlpDistance(DetMath.Tanh(x), System.Math.Tanh(x)) <= 3, $"Tanh({x})");
            Assert.True(UlpDistance(DetMath.Exp(x), System.Math.Exp(x)) <= 2, $"Exp({x})");
            Assert.True(UlpDistance(DetMath.Sinh(x), System.Math.Sinh(x)) <= 3, $"Sinh({x})");
            Assert.True(UlpDistance(DetMath.Cosh(x), System.Math.Cosh(x)) <= 3, $"Cosh({x})");

            double y = rng.Range(-20.0, 20.0);
            Assert.True(UlpDistance(DetMath.Atan2(y, x), System.Math.Atan2(y, x)) <= 2, $"Atan2({y}, {x})");

            double pos = rng.Range(1e-6, 1e6);
            Assert.True(UlpDistance(DetMath.Log(pos), System.Math.Log(pos)) <= 2, $"Log({pos})");
            Assert.True(UlpDistance(DetMath.Log2(pos), System.Math.Log2(pos)) <= 3, $"Log2({pos})");
            Assert.True(UlpDistance(DetMath.Log10(pos), System.Math.Log10(pos)) <= 3, $"Log10({pos})");

            double unit = rng.Range(-1.0, 1.0);
            Assert.True(UlpDistance(DetMath.Asin(unit), System.Math.Asin(unit)) <= 4, $"Asin({unit})");
            Assert.True(UlpDistance(DetMath.Acos(unit), System.Math.Acos(unit)) <= 4, $"Acos({unit})");

            double baseVal = rng.Range(0.05, 50.0);
            double expVal = rng.Range(-5.0, 5.0);
            Assert.True(UlpDistance(DetMath.Pow(baseVal, expVal), System.Math.Pow(baseVal, expVal)) <= 2, $"Pow({baseVal}, {expVal})");
        }
    }

    [Fact]
    public void PayneHanekExtremeReductionMatches400DigitReferenceExactly()
    {
        // 6381956970095103 * 2^797 is the IEEE-754 double closest to a multiple of pi/2.
        // True 400-digit values: sin = 1.0 (0x3FF0000000000000), cos = -4.68716592425462761112e-19 (0xBC214AE72E6BA22F).
        // DetMath (FreeBSD msun Payne-Hanek) hits both to 0 ULP (whereas some platform libm builds drift by ~8 ULP!).
        double hardest = DetMath.Scalbn(6381956970095103.0, 797);
        Assert.Equal(0x3FF0000000000000UL, DetMath.CanonicalBits(DetMath.Sin(hardest)));
        Assert.Equal(0xBC214AE72E6BA22FUL, DetMath.CanonicalBits(DetMath.Cos(hardest)));
    }

    [Fact]
    public void Log2IsExactForPowersOfTwo()
    {
        for (int p = -100; p <= 100; p++)
        {
            double v = DetMath.Scalbn(1.0, p);
            Assert.Equal((double)p, DetMath.Log2(v));
        }
    }

    [Fact]
    public void StateHasherCanonicalizesNegativeZeroAndNaN()
    {
        var h1 = new StateHasher();
        h1.Add(0.0);
        h1.Add(double.NaN);
        h1.Add("hello-world");

        var h2 = new StateHasher();
        h2.Add(-0.0);
        h2.Add(BitConverter.Int64BitsToDouble(unchecked((long)0xFFF8_0000_0000_1234UL)));
        h2.Add("hello-world");

        Assert.Equal(h1.Value, h2.Value);
    }

    [Fact]
    public void DetRngForkAndRestoreAreBitIdentical()
    {
        var a = new DetRng(123456UL);
        var streamA = a.Fork("loot");
        var b = new DetRng(123456UL);
        var streamB = b.Fork("loot");

        for (int i = 0; i < 50; i++)
        {
            Assert.Equal(streamA.NextUInt64(), streamB.NextUInt64());
        }

        var snap = streamA.Capture();
        ulong expected = streamA.NextUInt64();
        streamB.Restore(snap.S0, snap.S1, snap.S2, snap.S3);
        Assert.Equal(expected, streamB.NextUInt64());
    }
}
