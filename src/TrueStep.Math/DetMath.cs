// ====================================================
// Copyright (C) 1993 by Sun Microsystems, Inc. All rights reserved.
//
// Developed at SunPro, a Sun Microsystems, Inc. business.
// Permission to use, copy, modify, and distribute this
// software is freely granted, provided that this notice
// is preserved.
// ====================================================
//
// (e_exp.c and e_pow.c: Copyright (C) 2004 by Sun Microsystems, Inc. All rights reserved.
// Permission to use, copy, modify, and distribute this
// software is freely granted, provided that this notice
// is preserved.)

namespace TrueStep.Math;

/// <summary>
/// Cross-platform bit-exact IEEE-754 floating-point math for deterministic simulations.
/// </summary>
/// <remarks>
/// <para>
/// <see cref="Sin"/>, <see cref="Cos"/>, <see cref="Atan"/>, <see cref="Atan2"/>, <see cref="Exp"/>,
/// <see cref="Expm1"/>, <see cref="Log"/>, <see cref="Pow"/>, <see cref="Tanh"/>, <see cref="Scalbn"/>,
/// and <see cref="Floor"/> are line-for-line C# transliterations of FreeBSD's <c>msun</c> (<c>lib/msun/src</c>,
/// derived from Sun's <c>fdlibm</c> with FreeBSD's fixes). They use only IEEE-754 <c>+</c>, <c>-</c>, <c>*</c>,
/// <c>/</c>, <see cref="System.Math.Sqrt"/>, and bit manipulation of doubles—no fused multiply-add (FMA) and no
/// calls into the host OS C library (<c>glibc</c> on Linux, UCRT on Windows, <c>libSystem</c> on macOS), which can
/// disagree in the last bit and cause lockstep desyncs.
/// </para>
/// <para>
/// Bit-for-bit identical to FreeBSD's <c>msun</c> with one preference matching V8's <c>fdlibm</c> port:
/// <c>Exp(1.0)</c> returns <see cref="E"/> exactly rather than the next double up. Derived functions
/// (<see cref="SinCos"/>, <see cref="Tan"/>, <see cref="Asin"/>, <see cref="Acos"/>, <see cref="Sinh"/>,
/// <see cref="Cosh"/>, <see cref="Log2"/>, <see cref="Log10"/>) are built strictly from these primitives and
/// IEEE-754 arithmetic, so they are likewise bit-exact across platforms.
/// </para>
/// </remarks>
public static class DetMath
{
    /// <summary>Ratio of a circle's circumference to its diameter.</summary>
    public const double PI = 3.1415926535897932384626433833;

    /// <summary>Two times <see cref="PI"/> (a full turn in radians).</summary>
    public const double Tau = 6.2831853071795864769252867666;

    /// <summary>Euler's number <c>e</c>.</summary>
    public const double E = 2.7182818284590452354;

    /// <summary><see cref="PI"/> / 2.</summary>
    public const double HalfPi = 1.5707963267948966192313216916;

    /// <summary><see cref="PI"/> / 4.</summary>
    public const double QuarterPi = 0.7853981633974483096156608458;

    /// <summary>Multiplier to convert degrees to radians (<see cref="PI"/> / 180).</summary>
    public const double DegToRad = PI / 180.0;

    /// <summary>Multiplier to convert radians to degrees (180 / <see cref="PI"/>).</summary>
    public const double RadToDeg = 180.0 / PI;

    /// <summary>Canonical positive quiet NaN bit pattern for double (matches ARM64 and avoids x64/ARM64 NaN sign drift when hashing).</summary>
    public const ulong CanonicalNaNDoubleBits = 0x7FF8_0000_0000_0000UL;

    /// <summary>Canonical positive quiet NaN bit pattern for float.</summary>
    public const uint CanonicalNaNFloatBits = 0x7FC0_0000U;

    // --- IEEE-754 double word manipulation (math_private.h) -------------------------------------------------

    static int Hi(double x) => (int)(BitConverter.DoubleToInt64Bits(x) >> 32);

    static uint Lo(double x) => (uint)BitConverter.DoubleToInt64Bits(x);

    static double Words(int hi, uint lo) => BitConverter.Int64BitsToDouble(((long)hi << 32) | lo);

    static double WithHi(double x, int hi) => Words(hi, Lo(x));

    static double WithLo(double x, uint lo) => Words(Hi(x), lo);

    static double Fabs(double x) => BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(x) & long.MaxValue);

    static double Copysign(double x, double y) =>
        BitConverter.Int64BitsToDouble((BitConverter.DoubleToInt64Bits(x) & long.MaxValue) | (BitConverter.DoubleToInt64Bits(y) & long.MinValue));

    const double Zero = 0.0;
    const double One = 1.0;
    const double Two = 2.0;
    const double Half = 0.5;
    const double Huge = 1.0e300;
    const double Tiny = 1.0e-300;
    const double Two24 = 1.67772160000000000000e+07; // 0x41700000, 0x00000000
    const double Twon24 = 5.96046447753906250000e-08; // 0x3E700000, 0x00000000
    const double Two53 = 9007199254740992.0; // 0x43400000, 0x00000000
    const double Two54 = 1.80143985094819840000e+16; // 0x43500000, 0x00000000
    const double Twom54 = 5.55111512312578270212e-17; // 0x3C900000, 0x00000000
    const double Two1023 = 8.98846567431157953865e+307; // 0x7FE00000, 0x00000000 (0x1p1023)
    const double InvLn10 = 4.34294481903251827651e-01; // 1 / ln(10)

    // --- Bit canonicalization & safe cross-ISA casts --------------------------------------------------------

    /// <summary>
    /// Returns the IEEE-754 bits of <paramref name="x"/> with all NaNs normalized to
    /// <see cref="CanonicalNaNDoubleBits"/> and optionally <c>-0.0</c> normalized to <c>+0.0</c>.
    /// </summary>
    public static ulong CanonicalBits(double x, bool normalizeNegativeZero = false)
    {
        if (double.IsNaN(x))
        {
            return CanonicalNaNDoubleBits;
        }
        if (normalizeNegativeZero && x == 0.0)
        {
            return 0UL;
        }
        return BitConverter.DoubleToUInt64Bits(x);
    }

    /// <summary>
    /// Returns the IEEE-754 bits of <paramref name="x"/> with all NaNs normalized to
    /// <see cref="CanonicalNaNFloatBits"/> and optionally <c>-0.0f</c> normalized to <c>+0.0f</c>.
    /// </summary>
    public static uint CanonicalBits(float x, bool normalizeNegativeZero = false)
    {
        if (float.IsNaN(x))
        {
            return CanonicalNaNFloatBits;
        }
        if (normalizeNegativeZero && x == 0.0f)
        {
            return 0U;
        }
        return BitConverter.SingleToUInt32Bits(x);
    }

    /// <summary>
    /// Truncates <paramref name="x"/> toward zero into an <see cref="int"/> deterministically across x64 and ARM64.
    /// Out-of-range values and NaN return <see cref="int.MinValue"/> (avoiding x64 vs ARM64 overflow-cast divergence).
    /// </summary>
    public static int ToInt32Trunc(double x) =>
        x > -2147483649.0 && x < 2147483648.0 ? (int)x : int.MinValue;

    /// <summary>
    /// Truncates <paramref name="x"/> toward zero into a <see cref="long"/> deterministically across x64 and ARM64.
    /// Out-of-range values and NaN return <see cref="long.MinValue"/>.
    /// </summary>
    public static long ToInt64Trunc(double x) =>
        x >= -9223372036854775808.0 && x < 9223372036854775808.0 ? (long)x : long.MinValue;

    // --- IEEE-754 exact scalar operations -------------------------------------------------------------------

    /// <summary>Square root (IEEE-754 exact to 0.5 ulp on every platform).</summary>
    public static double Sqrt(double x) => System.Math.Sqrt(x);

    /// <summary>Float32 square root (IEEE-754 exact to 0.5 ulp on every platform).</summary>
    public static float Sqrt(float x) => MathF.Sqrt(x);

    /// <summary>Absolute value by clearing the IEEE-754 sign bit.</summary>
    public static double Abs(double x) => Fabs(x);

    /// <summary>Float32 absolute value.</summary>
    public static float Abs(float x) => MathF.Abs(x);

    /// <summary>Integer absolute value; <see cref="long.MinValue"/> wraps without throwing.</summary>
    public static long Abs(long x) => x < 0 ? unchecked(-x) : x;

    /// <summary>Integer absolute value; <see cref="int.MinValue"/> wraps without throwing.</summary>
    public static int Abs(int x) => x < 0 ? unchecked(-x) : x;

    /// <summary>Returns <paramref name="x"/> with the sign bit of <paramref name="y"/>.</summary>
    public static double CopySign(double x, double y) => Copysign(x, y);

    /// <summary>Sign of <paramref name="x"/>: +1.0, -1.0, or 0.0 (for ±0 and NaN).</summary>
    public static double Sign(double x) => x > 0.0 ? 1.0 : (x < 0.0 ? -1.0 : 0.0);

    /// <summary>Sign of <paramref name="x"/>: +1, -1, or 0.</summary>
    public static int Sign(long x) => x > 0 ? 1 : (x < 0 ? -1 : 0);

    /// <summary>Deterministic minimum (comparison-based, no platform minNum ambiguity).</summary>
    public static double Min(double a, double b) => a < b ? a : b;

    /// <summary>Deterministic maximum (comparison-based).</summary>
    public static double Max(double a, double b) => a > b ? a : b;

    /// <summary>Deterministic float32 minimum.</summary>
    public static float Min(float a, float b) => a < b ? a : b;

    /// <summary>Deterministic float32 maximum.</summary>
    public static float Max(float a, float b) => a > b ? a : b;

    /// <summary>Deterministic integer minimum.</summary>
    public static int Min(int a, int b) => a < b ? a : b;

    /// <summary>Deterministic integer maximum.</summary>
    public static int Max(int a, int b) => a > b ? a : b;

    /// <summary>Deterministic 64-bit integer minimum.</summary>
    public static long Min(long a, long b) => a < b ? a : b;

    /// <summary>Deterministic 64-bit integer maximum.</summary>
    public static long Max(long a, long b) => a > b ? a : b;

    /// <summary>Clamps <paramref name="x"/> to [<paramref name="min"/>, <paramref name="max"/>].</summary>
    public static double Clamp(double x, double min, double max) => x < min ? min : (x > max ? max : x);

    /// <summary>Clamps <paramref name="x"/> to [<paramref name="min"/>, <paramref name="max"/>].</summary>
    public static float Clamp(float x, float min, float max) => x < min ? min : (x > max ? max : x);

    /// <summary>Clamps <paramref name="x"/> to [<paramref name="min"/>, <paramref name="max"/>].</summary>
    public static int Clamp(int x, int min, int max) => x < min ? min : (x > max ? max : x);

    /// <summary>Clamps <paramref name="x"/> to [<paramref name="min"/>, <paramref name="max"/>].</summary>
    public static long Clamp(long x, long min, long max) => x < min ? min : (x > max ? max : x);

    /// <summary>Linear interpolation <c>a + (b - a) * t</c>.</summary>
    public static double Lerp(double a, double b, double t) => a + (b - a) * t;

    /// <summary>Float32 linear interpolation <c>a + (b - a) * t</c>.</summary>
    public static float Lerp(float a, float b, float t) => a + (b - a) * t;

    /// <summary>Inverse linear interpolation; returns 0 when <paramref name="a"/> == <paramref name="b"/>.</summary>
    public static double InverseLerp(double a, double b, double value) => a == b ? 0.0 : (value - a) / (b - a);

    /// <summary>Moves <paramref name="current"/> toward <paramref name="target"/> by at most <paramref name="maxDelta"/>.</summary>
    public static double MoveToward(double current, double target, double maxDelta) =>
        Fabs(target - current) <= maxDelta ? target : current + Sign(target - current) * maxDelta;

    /// <summary>Smallest integral double not less than <paramref name="x"/>.</summary>
    public static double Ceiling(double x) => System.Math.Ceiling(x);

    /// <summary>Integral part of <paramref name="x"/> truncated toward zero.</summary>
    public static double Truncate(double x) => System.Math.Truncate(x);

    /// <summary>C-style round (ties away from zero, preserving sign of zero).</summary>
    public static double RoundAwayFromZero(double x)
    {
        double t = System.Math.Truncate(x);
        if (Fabs(x - t) >= 0.5)
        {
            t += Copysign(1.0, x);
        }
        return t;
    }

    /// <summary>Floored integer modulus with the sign of <paramref name="divisor"/> (returns 0 if divisor is 0).</summary>
    public static long Posmod(long x, long divisor)
    {
        if (divisor == 0)
        {
            return 0;
        }
        long r = x % divisor;
        if ((r < 0 && divisor > 0) || (r > 0 && divisor < 0))
        {
            r += divisor;
        }
        return r;
    }

    /// <summary>Floored floating-point modulus with the sign of <paramref name="divisor"/>.</summary>
    public static double Fposmod(double x, double divisor)
    {
        double r = x % divisor;
        if ((r < 0.0 && divisor > 0.0) || (r > 0.0 && divisor < 0.0))
        {
            r += divisor;
        }
        return r + 0.0;
    }

    // --- s_scalbn.c, s_floor.c ------------------------------------------------------------------------------

    /// <summary>Computes <c>x * 2^n</c> by adjusting the IEEE-754 exponent.</summary>
    public static double Scalbn(double x, int n)
    {
        int hx = Hi(x);
        uint lx = Lo(x);
        int k = (hx & 0x7ff00000) >> 20; // extract exponent
        if (k == 0) // 0 or subnormal x
        {
            if ((lx | (uint)(hx & 0x7fffffff)) == 0)
            {
                return x; // +-0
            }
            x *= Two54;
            hx = Hi(x);
            k = ((hx & 0x7ff00000) >> 20) - 54;
            if (n < -50000)
            {
                return Tiny * x; // underflow
            }
        }
        if (k == 0x7ff)
        {
            return x + x; // NaN or Inf
        }
        k = k + n;
        if (k > 0x7fe)
        {
            return Huge * Copysign(Huge, x); // overflow
        }
        if (k > 0) // normal result
        {
            return WithHi(x, (hx & unchecked((int)0x800fffff)) | (k << 20));
        }
        if (k <= -54)
        {
            if (n > 50000) // in case integer overflow in n+k
            {
                return Huge * Copysign(Huge, x); // overflow
            }
            return Tiny * Copysign(Tiny, x); // underflow
        }
        k += 54; // subnormal result
        x = WithHi(x, (hx & unchecked((int)0x800fffff)) | (k << 20));
        return x * Twom54;
    }

    /// <summary>Largest integral value not greater than <paramref name="x"/> (fdlibm <c>s_floor.c</c>).</summary>
    public static double Floor(double x)
    {
        int i0 = Hi(x);
        uint i1 = Lo(x);
        int j0 = ((i0 >> 20) & 0x7ff) - 0x3ff;
        if (j0 < 20)
        {
            if (j0 < 0) // raise inexact if x != 0
            {
                if (Huge + x > 0.0) // return 0*sign(x) if |x|<1
                {
                    if (i0 >= 0)
                    {
                        i0 = 0;
                        i1 = 0;
                    }
                    else if (((uint)(i0 & 0x7fffffff) | i1) != 0)
                    {
                        i0 = unchecked((int)0xbff00000);
                        i1 = 0;
                    }
                }
            }
            else
            {
                int i = 0x000fffff >> j0;
                if (((uint)(i0 & i) | i1) == 0)
                {
                    return x; // x is integral
                }
                if (Huge + x > 0.0) // raise inexact flag
                {
                    if (i0 < 0)
                    {
                        i0 += 0x00100000 >> j0;
                    }
                    i0 &= ~i;
                    i1 = 0;
                }
            }
        }
        else if (j0 > 51)
        {
            if (j0 == 0x400)
            {
                return x + x; // inf or NaN
            }
            return x; // x is integral
        }
        else
        {
            uint i = 0xffffffffu >> (j0 - 20);
            if ((i1 & i) == 0)
            {
                return x; // x is integral
            }
            if (Huge + x > 0.0) // raise inexact flag
            {
                if (i0 < 0)
                {
                    if (j0 == 20)
                    {
                        i0 += 1;
                    }
                    else
                    {
                        uint j = i1 + (1u << (52 - j0));
                        if (j < i1)
                        {
                            i0 += 1; // got a carry
                        }
                        i1 = j;
                    }
                }
                i1 &= ~i;
            }
        }
        return Words(i0, i1);
    }

    // --- k_rem_pio2.c: x - N*pi/2 for any x (Payne and Hanek) -----------------------------------------------

    // 2/pi in 24-bit chunks (396 hex digits, 476 decimal): ipio2[i] * 2^(-24(i+1))
    static readonly int[] Ipio2 =
    {
        0xA2F983, 0x6E4E44, 0x1529FC, 0x2757D1, 0xF534DD, 0xC0DB62,
        0x95993C, 0x439041, 0xFE5163, 0xABDEBB, 0xC561B7, 0x246E3A,
        0x424DD2, 0xE00649, 0x2EEA09, 0xD1921C, 0xFE1DEB, 0x1CB129,
        0xA73EE8, 0x8235F5, 0x2EBB44, 0x84E99C, 0x7026B4, 0x5F7E41,
        0x3991D6, 0x398353, 0x39F49C, 0x845F8B, 0xBDF928, 0x3B1FF8,
        0x97FFDE, 0x05980F, 0xEF2F11, 0x8B5A0A, 0x6D1F6D, 0x367ECF,
        0x27CB09, 0xB74F46, 0x3F669E, 0x5FEA2D, 0x7527BA, 0xC7EBE5,
        0xF17B3D, 0x0739F7, 0x8A5292, 0xEA6BFB, 0x5FB11F, 0x8D5D08,
        0x560330, 0x46FC7B, 0x6BABF0, 0xCFBC20, 0x9AF436, 0x1DA9E3,
        0x91615E, 0xE61B08, 0x659985, 0x5F14A0, 0x68408D, 0xFFD880,
        0x4D7327, 0x310606, 0x1556CA, 0x73A8C9, 0x60E27B, 0xC08C6B,
    };

    // pi/2 cut into 24-bit chunks
    static readonly double[] PIo2 =
    {
        1.57079625129699707031e+00, // 0x3FF921FB, 0x40000000
        7.54978941586159635335e-08, // 0x3E74442D, 0x00000000
        5.39030252995776476554e-15, // 0x3CF84698, 0x80000000
        3.28200341580791294123e-22, // 0x3B78CC51, 0x60000000
        1.27065575308067607349e-29, // 0x39F01B83, 0x80000000
        1.22933308981111328932e-36, // 0x387A2520, 0x40000000
        2.73370053816464559624e-44, // 0x36E38222, 0x80000000
        2.16741683877804819444e-51, // 0x3569F31D, 0x00000000
    };

    static int KernelRemPio2(ReadOnlySpan<double> x, out double y0, out double y1, int e0, int nx)
    {
        const int jk = 4;
        const int jp = jk;
        Span<int> iq = stackalloc int[20];
        Span<double> f = stackalloc double[20];
        Span<double> fq = stackalloc double[20];
        Span<double> q = stackalloc double[20];
        int jz, jx, jv, carry, n, i, j, k, m, q0, ih;
        double z, fw;

        jx = nx - 1;
        jv = (e0 - 3) / 24;
        if (jv < 0)
        {
            jv = 0;
        }
        q0 = e0 - 24 * (jv + 1);

        j = jv - jx;
        m = jx + jk;
        for (i = 0; i <= m; i++, j++)
        {
            f[i] = j < 0 ? Zero : Ipio2[j];
        }

        for (i = 0; i <= jk; i++)
        {
            for (j = 0, fw = 0.0; j <= jx; j++)
            {
                fw += x[j] * f[jx + i - j];
            }
            q[i] = fw;
        }

        jz = jk;
    recompute:
        for (i = 0, j = jz, z = q[jz]; j > 0; i++, j--)
        {
            fw = (int)(Twon24 * z);
            iq[i] = (int)(z - Two24 * fw);
            z = q[j - 1] + fw;
        }

        z = Scalbn(z, q0);
        z -= 8.0 * Floor(z * 0.125);
        n = (int)z;
        z -= n;
        ih = 0;
        if (q0 > 0)
        {
            i = iq[jz - 1] >> (24 - q0);
            n += i;
            iq[jz - 1] -= i << (24 - q0);
            ih = iq[jz - 1] >> (23 - q0);
        }
        else if (q0 == 0)
        {
            ih = iq[jz - 1] >> 23;
        }
        else if (z >= 0.5)
        {
            ih = 2;
        }

        if (ih > 0)
        {
            n += 1;
            carry = 0;
            for (i = 0; i < jz; i++)
            {
                j = iq[i];
                if (carry == 0)
                {
                    if (j != 0)
                    {
                        carry = 1;
                        iq[i] = 0x1000000 - j;
                    }
                }
                else
                {
                    iq[i] = 0xffffff - j;
                }
            }
            if (q0 > 0)
            {
                switch (q0)
                {
                    case 1:
                        iq[jz - 1] &= 0x7fffff;
                        break;
                    case 2:
                        iq[jz - 1] &= 0x3fffff;
                        break;
                }
            }
            if (ih == 2)
            {
                z = One - z;
                if (carry != 0)
                {
                    z -= Scalbn(One, q0);
                }
            }
        }

        if (z == Zero)
        {
            j = 0;
            for (i = jz - 1; i >= jk; i--)
            {
                j |= iq[i];
            }
            if (j == 0)
            {
                for (k = 1; iq[jk - k] == 0; k++)
                {
                }

                for (i = jz + 1; i <= jz + k; i++)
                {
                    f[jx + i] = Ipio2[jv + i];
                    for (j = 0, fw = 0.0; j <= jx; j++)
                    {
                        fw += x[j] * f[jx + i - j];
                    }
                    q[i] = fw;
                }
                jz += k;
                goto recompute;
            }
        }

        if (z == 0.0)
        {
            jz -= 1;
            q0 -= 24;
            while (iq[jz] == 0)
            {
                jz--;
                q0 -= 24;
            }
        }
        else
        {
            z = Scalbn(z, -q0);
            if (z >= Two24)
            {
                fw = (int)(Twon24 * z);
                iq[jz] = (int)(z - Two24 * fw);
                jz += 1;
                q0 += 24;
                iq[jz] = (int)fw;
            }
            else
            {
                iq[jz] = (int)z;
            }
        }

        fw = Scalbn(One, q0);
        for (i = jz; i >= 0; i--)
        {
            q[i] = fw * iq[i];
            fw *= Twon24;
        }

        for (i = jz; i >= 0; i--)
        {
            for (fw = 0.0, k = 0; k <= jp && k <= jz - i; k++)
            {
                fw += PIo2[k] * q[i + k];
            }
            fq[jz - i] = fw;
        }

        fw = 0.0;
        for (i = jz; i >= 0; i--)
        {
            fw += fq[i];
        }
        y0 = ih == 0 ? fw : -fw;
        fw = fq[0] - fw;
        for (i = 1; i <= jz; i++)
        {
            fw += fq[i];
        }
        y1 = ih == 0 ? fw : -fw;
        return n & 7;
    }

    // --- e_rem_pio2.c: x - n*pi/2 ---------------------------------------------------------------------------

    const double Invpio2 = 6.36619772367581382433e-01; // 0x3FE45F30, 0x6DC9C883: 53 bits of 2/pi
    const double Pio2_1 = 1.57079632673412561417e+00; // 0x3FF921FB, 0x54400000: first 33 bits of pi/2
    const double Pio2_1t = 6.07710050650619224932e-11; // 0x3DD0B461, 0x1A626331: pi/2 - pio2_1
    const double Pio2_2 = 6.07710050630396597660e-11; // 0x3DD0B461, 0x1A600000: second 33 bits of pi/2
    const double Pio2_2t = 2.02226624879595063154e-21; // 0x3BA3198A, 0x2E037073: pi/2 - (pio2_1+pio2_2)
    const double Pio2_3 = 2.02226624871116645580e-21; // 0x3BA3198A, 0x2E000000: third 33 bits of pi/2
    const double Pio2_3t = 8.47842766036889956997e-32; // 0x397B839A, 0x252049C1: pi/2 - (pio2_1+pio2_2+pio2_3)
    const double Toint = 6755399441055744.0; // 0x43380000, 0x00000000

    static int RemPio2(double x, out double y0, out double y1)
    {
        double z, w, t, r, fn;
        int e0, i, j, nx, n, ix, hx;
        uint low;

        hx = Hi(x);
        ix = hx & 0x7fffffff;
        if (ix <= 0x400f6a7a) // |x| ~<= 5pi/4
        {
            if ((ix & 0xfffff) != 0x921fb)
            {
                if (ix <= 0x4002d97c) // |x| ~<= 3pi/4
                {
                    if (hx > 0)
                    {
                        z = x - Pio2_1;
                        y0 = z - Pio2_1t;
                        y1 = (z - y0) - Pio2_1t;
                        return 1;
                    }
                    z = x + Pio2_1;
                    y0 = z + Pio2_1t;
                    y1 = (z - y0) + Pio2_1t;
                    return -1;
                }
                if (hx > 0)
                {
                    z = x - 2 * Pio2_1;
                    y0 = z - 2 * Pio2_1t;
                    y1 = (z - y0) - 2 * Pio2_1t;
                    return 2;
                }
                z = x + 2 * Pio2_1;
                y0 = z + 2 * Pio2_1t;
                y1 = (z - y0) + 2 * Pio2_1t;
                return -2;
            }
        }
        else if (ix <= 0x401c463b) // |x| ~<= 9pi/4
        {
            if (ix <= 0x4015fdbc) // |x| ~<= 7pi/4
            {
                if (ix != 0x4012d97c)
                {
                    if (hx > 0)
                    {
                        z = x - 3 * Pio2_1;
                        y0 = z - 3 * Pio2_1t;
                        y1 = (z - y0) - 3 * Pio2_1t;
                        return 3;
                    }
                    z = x + 3 * Pio2_1;
                    y0 = z + 3 * Pio2_1t;
                    y1 = (z - y0) + 3 * Pio2_1t;
                    return -3;
                }
            }
            else if (ix != 0x401921fb)
            {
                if (hx > 0)
                {
                    z = x - 4 * Pio2_1;
                    y0 = z - 4 * Pio2_1t;
                    y1 = (z - y0) - 4 * Pio2_1t;
                    return 4;
                }
                z = x + 4 * Pio2_1;
                y0 = z + 4 * Pio2_1t;
                y1 = (z - y0) + 4 * Pio2_1t;
                return -4;
            }
        }
        if (ix < 0x413921fb) // |x| ~< 2^20*(pi/2), medium size
        {
            fn = (x * Invpio2 + Toint) - Toint;
            n = (int)fn;
            r = x - fn * Pio2_1;
            w = fn * Pio2_1t;
            j = ix >> 20;
            y0 = r - w;
            int high = Hi(y0);
            i = j - ((high >> 20) & 0x7ff);
            if (i > 16)
            {
                t = r;
                w = fn * Pio2_2;
                r = t - w;
                w = fn * Pio2_2t - ((t - r) - w);
                y0 = r - w;
                high = Hi(y0);
                i = j - ((high >> 20) & 0x7ff);
                if (i > 49)
                {
                    t = r;
                    w = fn * Pio2_3;
                    r = t - w;
                    w = fn * Pio2_3t - ((t - r) - w);
                    y0 = r - w;
                }
            }
            y1 = (r - y0) - w;
            return n;
        }

        if (ix >= 0x7ff00000) // inf or NaN
        {
            y0 = y1 = x - x;
            return 0;
        }
        low = Lo(x);
        e0 = (ix >> 20) - 1046;
        z = Words(ix - (int)((uint)e0 << 20), low);
        Span<double> tx = stackalloc double[3];
        for (i = 0; i < 2; i++)
        {
            tx[i] = (int)z;
            z = (z - tx[i]) * Two24;
        }
        tx[2] = z;
        nx = 3;
        while (tx[nx - 1] == Zero)
        {
            nx--;
        }
        n = KernelRemPio2(tx, out var ty0, out var ty1, e0, nx);
        if (hx < 0)
        {
            y0 = -ty0;
            y1 = -ty1;
            return -n;
        }
        y0 = ty0;
        y1 = ty1;
        return n;
    }

    // --- k_sin.c, k_cos.c -----------------------------------------------------------------------------------

    const double S1 = -1.66666666666666324348e-01; // 0xBFC55555, 0x55555549
    const double S2 = 8.33333333332248946124e-03; // 0x3F811111, 0x1110F8A6
    const double S3 = -1.98412698298579493134e-04; // 0xBF2A01A0, 0x19C161D5
    const double S4 = 2.75573137070700676789e-06; // 0x3EC71DE3, 0x57B1FE7D
    const double S5 = -2.50507602534068634195e-08; // 0xBE5AE5E6, 0x8A2B9CEB
    const double S6 = 1.58969099521155010221e-10; // 0x3DE5D93A, 0x5ACFD57C

    static double KernelSin(double x, double y, int iy)
    {
        double z, r, v, w;

        z = x * x;
        w = z * z;
        r = S2 + z * (S3 + z * S4) + z * w * (S5 + z * S6);
        v = z * x;
        if (iy == 0)
        {
            return x + v * (S1 + z * r);
        }
        return x - ((z * (Half * y - v * r) - y) - v * S1);
    }

    const double C1 = 4.16666666666666019037e-02; // 0x3FA55555, 0x5555554C
    const double C2 = -1.38888888888741095749e-03; // 0xBF56C16C, 0x16C15177
    const double C3 = 2.48015872894767294178e-05; // 0x3EFA01A0, 0x19CB1590
    const double C4 = -2.75573143513906633035e-07; // 0xBE927E4F, 0x809C52AD
    const double C5 = 2.08757232129817482790e-09; // 0x3E21EE9E, 0xBDB4B1C4
    const double C6 = -1.13596475577881948265e-11; // 0xBDA8FAE9, 0xBE8838D4

    static double KernelCos(double x, double y)
    {
        double hz, z, r, w;

        z = x * x;
        w = z * z;
        r = z * (C1 + z * (C2 + z * C3)) + w * w * (C4 + z * (C5 + z * C6));
        hz = 0.5 * z;
        w = One - hz;
        return w + (((One - w) - hz) + (z * r - x * y));
    }

    // --- s_sin.c, s_cos.c, SinCos, Tan ----------------------------------------------------------------------

    /// <summary>Bit-exact sine of <paramref name="x"/> (radians).</summary>
    public static double Sin(double x)
    {
        int ix = Hi(x) & 0x7fffffff;

        if (ix <= 0x3fe921fb) // |x| ~< pi/4
        {
            if (ix < 0x3e500000) // |x| < 2**-26
            {
                if ((int)x == 0)
                {
                    return x;
                }
            }
            return KernelSin(x, Zero, 0);
        }

        if (ix >= 0x7ff00000) // Inf or NaN
        {
            return x - x;
        }

        int n = RemPio2(x, out var y0, out var y1);
        return (n & 3) switch
        {
            0 => KernelSin(y0, y1, 1),
            1 => KernelCos(y0, y1),
            2 => -KernelSin(y0, y1, 1),
            _ => -KernelCos(y0, y1),
        };
    }

    /// <summary>Bit-exact cosine of <paramref name="x"/> (radians).</summary>
    public static double Cos(double x)
    {
        int ix = Hi(x) & 0x7fffffff;

        if (ix <= 0x3fe921fb) // |x| ~< pi/4
        {
            if (ix < 0x3e46a09e) // |x| < 2**-27 * sqrt(2)
            {
                if ((int)x == 0)
                {
                    return 1.0;
                }
            }
            return KernelCos(x, Zero);
        }

        if (ix >= 0x7ff00000) // Inf or NaN
        {
            return x - x;
        }

        int n = RemPio2(x, out var y0, out var y1);
        return (n & 3) switch
        {
            0 => KernelCos(y0, y1),
            1 => -KernelSin(y0, y1, 1),
            2 => -KernelCos(y0, y1),
            _ => KernelSin(y0, y1, 1),
        };
    }

    /// <summary>
    /// Computes both <see cref="Sin"/> and <see cref="Cos"/> of <paramref name="x"/> with a single range reduction,
    /// returning the exact same bits as calling <see cref="Sin"/> and <see cref="Cos"/> separately.
    /// </summary>
    public static (double Sin, double Cos) SinCos(double x)
    {
        int ix = Hi(x) & 0x7fffffff;

        if (ix <= 0x3fe921fb)
        {
            double s = ix < 0x3e500000 && (int)x == 0 ? x : KernelSin(x, Zero, 0);
            double c = ix < 0x3e46a09e && (int)x == 0 ? 1.0 : KernelCos(x, Zero);
            return (s, c);
        }

        if (ix >= 0x7ff00000)
        {
            double nan = x - x;
            return (nan, nan);
        }

        int n = RemPio2(x, out var y0, out var y1);
        double ks = KernelSin(y0, y1, 1);
        double kc = KernelCos(y0, y1);
        return (n & 3) switch
        {
            0 => (ks, kc),
            1 => (kc, -ks),
            2 => (-ks, -kc),
            _ => (-kc, ks),
        };
    }

    /// <summary>Bit-exact tangent of <paramref name="x"/> (radians), computed via <see cref="SinCos"/>.</summary>
    public static double Tan(double x)
    {
        var (s, c) = SinCos(x);
        return s / c;
    }

    // --- s_atan.c, e_atan2.c, Asin, Acos --------------------------------------------------------------------

    static readonly double[] Atanhi =
    {
        4.63647609000806093515e-01, // atan(0.5)hi 0x3FDDAC67, 0x0561BB4F
        7.85398163397448278999e-01, // atan(1.0)hi 0x3FE921FB, 0x54442D18
        9.82793723247329054082e-01, // atan(1.5)hi 0x3FEF730B, 0xD281F69B
        1.57079632679489655800e+00, // atan(inf)hi 0x3FF921FB, 0x54442D18
    };

    static readonly double[] Atanlo =
    {
        2.26987774529616870924e-17, // atan(0.5)lo 0x3C7A2B7F, 0x222F65E2
        3.06161699786838301793e-17, // atan(1.0)lo 0x3C81A626, 0x33145C07
        1.39033110312309984516e-17, // atan(1.5)lo 0x3C700788, 0x7AF0CBBD
        6.12323399573676603587e-17, // atan(inf)lo 0x3C91A626, 0x33145C07
    };

    static readonly double[] AT =
    {
        3.33333333333329318027e-01, // 0x3FD55555, 0x5555550D
        -1.99999999998764832476e-01, // 0xBFC99999, 0x9998EBC4
        1.42857142725034663711e-01, // 0x3FC24924, 0x920083FF
        -1.11111104054623557880e-01, // 0xBFBC71C6, 0xFE231671
        9.09088713343650656196e-02, // 0x3FB745CD, 0xC54C206E
        -7.69187620504482999495e-02, // 0xBFB3B0F2, 0xAF749A6D
        6.66107313738753120669e-02, // 0x3FB10D66, 0xA0D03D51
        -5.83357013379057348645e-02, // 0xBFADDE2D, 0x52DEFD9A
        4.97687799461593236017e-02, // 0x3FA97B4B, 0x24760DEB
        -3.65315727442169155270e-02, // 0xBFA2B444, 0x2C6A6C2F
        1.62858201153657823623e-02, // 0x3F90AD3A, 0xE322DA11
    };

    /// <summary>Bit-exact arctangent of <paramref name="x"/> (radians).</summary>
    public static double Atan(double x)
    {
        double w, s1, s2, z;
        int ix, hx, id;

        hx = Hi(x);
        ix = hx & 0x7fffffff;
        if (ix >= 0x44100000) // |x| >= 2^66
        {
            uint low = Lo(x);
            if (ix > 0x7ff00000 || (ix == 0x7ff00000 && low != 0))
            {
                return x + x; // NaN
            }
            if (hx > 0)
            {
                return Atanhi[3] + Atanlo[3];
            }
            return -Atanhi[3] - Atanlo[3];
        }
        if (ix < 0x3fdc0000) // |x| < 0.4375
        {
            if (ix < 0x3e400000) // |x| < 2^-27
            {
                if (Huge + x > One)
                {
                    return x;
                }
            }
            id = -1;
        }
        else
        {
            x = Fabs(x);
            if (ix < 0x3ff30000) // |x| < 1.1875
            {
                if (ix < 0x3fe60000) // 7/16 <= |x| < 11/16
                {
                    id = 0;
                    x = (2.0 * x - One) / (2.0 + x);
                }
                else // 11/16 <= |x| < 19/16
                {
                    id = 1;
                    x = (x - One) / (x + One);
                }
            }
            else
            {
                if (ix < 0x40038000) // |x| < 2.4375
                {
                    id = 2;
                    x = (x - 1.5) / (One + 1.5 * x);
                }
                else // 2.4375 <= |x| < 2^66
                {
                    id = 3;
                    x = -1.0 / x;
                }
            }
        }
        z = x * x;
        w = z * z;
        s1 = z * (AT[0] + w * (AT[2] + w * (AT[4] + w * (AT[6] + w * (AT[8] + w * AT[10])))));
        s2 = w * (AT[1] + w * (AT[3] + w * (AT[5] + w * (AT[7] + w * AT[9]))));
        if (id < 0)
        {
            return x - x * (s1 + s2);
        }
        z = Atanhi[id] - ((x * (s1 + s2) - Atanlo[id]) - x);
        return hx < 0 ? -z : z;
    }

    const double Pi_o_4 = 7.8539816339744827900E-01; // 0x3FE921FB, 0x54442D18
    const double Pi_o_2 = 1.5707963267948965580E+00; // 0x3FF921FB, 0x54442D18
    const double PiConst = 3.1415926535897931160E+00; // 0x400921FB, 0x54442D18
    const double Pi_lo = 1.2246467991473531772E-16; // 0x3CA1A626, 0x33145C07

    /// <summary>Bit-exact two-argument arctangent of <paramref name="y"/>/<paramref name="x"/> (radians).</summary>
    public static double Atan2(double y, double x)
    {
        double z;
        int k, m, hx, hy, ix, iy;
        uint lx, ly;

        hx = Hi(x);
        lx = Lo(x);
        ix = hx & 0x7fffffff;
        hy = Hi(y);
        ly = Lo(y);
        iy = hy & 0x7fffffff;
        if ((ix | (int)((lx | (0u - lx)) >> 31)) > 0x7ff00000 || (iy | (int)((ly | (0u - ly)) >> 31)) > 0x7ff00000)
        {
            return x + y; // NaN
        }
        if (hx == 0x3ff00000 && lx == 0)
        {
            return Atan(y); // x = 1.0
        }
        m = ((hy >> 31) & 1) | ((hx >> 30) & 2); // 2*sign(x) + sign(y)

        if (((uint)iy | ly) == 0) // y == 0
        {
            switch (m)
            {
                case 0:
                case 1:
                    return y;
                case 2:
                    return PiConst + Tiny;
                case 3:
                    return -PiConst - Tiny;
            }
        }
        if (((uint)ix | lx) == 0) // x == 0
        {
            return hy < 0 ? -Pi_o_2 - Tiny : Pi_o_2 + Tiny;
        }

        if (ix == 0x7ff00000) // x is INF
        {
            if (iy == 0x7ff00000)
            {
                switch (m)
                {
                    case 0:
                        return Pi_o_4 + Tiny;
                    case 1:
                        return -Pi_o_4 - Tiny;
                    case 2:
                        return 3.0 * Pi_o_4 + Tiny;
                    case 3:
                        return -3.0 * Pi_o_4 - Tiny;
                }
            }
            else
            {
                switch (m)
                {
                    case 0:
                        return Zero;
                    case 1:
                        return -Zero;
                    case 2:
                        return PiConst + Tiny;
                    case 3:
                        return -PiConst - Tiny;
                }
            }
        }
        if (iy == 0x7ff00000) // y is INF
        {
            return hy < 0 ? -Pi_o_2 - Tiny : Pi_o_2 + Tiny;
        }

        k = (iy - ix) >> 20;
        if (k > 60) // |y/x| > 2**60
        {
            z = Pi_o_2 + 0.5 * Pi_lo;
            m &= 1;
        }
        else if (hx < 0 && k < -60)
        {
            z = 0.0;
        }
        else
        {
            z = Atan(Fabs(y / x));
        }
        return m switch
        {
            0 => z,
            1 => -z,
            2 => PiConst - (z - Pi_lo),
            _ => (z - Pi_lo) - PiConst,
        };
    }

    /// <summary>Bit-exact arcsine of <paramref name="x"/> in [-pi/2, pi/2].</summary>
    public static double Asin(double x)
    {
        if (double.IsNaN(x) || Fabs(x) > 1.0)
        {
            return double.NaN;
        }
        if (x == 1.0)
        {
            return Pi_o_2 + 0.5 * Pi_lo;
        }
        if (x == -1.0)
        {
            return -(Pi_o_2 + 0.5 * Pi_lo);
        }
        if ((Hi(x) & 0x7fffffff) < 0x3e400000) // |x| < 2^-27
        {
            return x;
        }
        return Atan2(x, System.Math.Sqrt((1.0 - x) * (1.0 + x)));
    }

    /// <summary>Bit-exact arccosine of <paramref name="x"/> in [0, pi].</summary>
    public static double Acos(double x)
    {
        if (double.IsNaN(x) || Fabs(x) > 1.0)
        {
            return double.NaN;
        }
        if (x == 1.0)
        {
            return 0.0;
        }
        if (x == -1.0)
        {
            return PiConst + Pi_lo;
        }
        return Atan2(System.Math.Sqrt((1.0 - x) * (1.0 + x)), x);
    }

    // --- e_exp.c --------------------------------------------------------------------------------------------

    static readonly double[] HalF = { 0.5, -0.5 };
    static readonly double[] Ln2HI = { 6.93147180369123816490e-01, -6.93147180369123816490e-01 }; // 0x3fe62e42, 0xfee00000
    static readonly double[] Ln2LO = { 1.90821492927058770002e-10, -1.90821492927058770002e-10 }; // 0x3dea39ef, 0x35793c76
    const double O_threshold = 7.09782712893383973096e+02; // 0x40862E42, 0xFEFA39EF
    const double U_threshold = -7.45133219101941108420e+02; // 0xc0874910, 0xD52D3051
    const double Invln2 = 1.44269504088896338700e+00; // 0x3ff71547, 0x652b82fe
    const double P1 = 1.66666666666666019037e-01; // 0x3FC55555, 0x5555553E
    const double P2 = -2.77777777770155933842e-03; // 0xBF66C16C, 0x16BEBD93
    const double P3 = 6.61375632143793436117e-05; // 0x3F11566A, 0xAF25DE2C
    const double P4 = -1.65339022054652515390e-06; // 0xBEBBBD41, 0xC5D26BF1
    const double P5 = 4.13813679705723846039e-08; // 0x3E663769, 0x72BEA4D0
    const double Twom1000 = 9.33263618503218878990e-302; // 2**-1000=0x01700000,0

    /// <summary>Bit-exact exponential <c>e^x</c> (with <c>Exp(1.0) == E</c>).</summary>
    public static double Exp(double x)
    {
        double y, hi = 0.0, lo = 0.0, c, t, twopk;
        int k = 0, xsb;
        uint hx;

        hx = (uint)Hi(x);
        xsb = (int)((hx >> 31) & 1);
        hx &= 0x7fffffff;

        if (hx >= 0x40862E42) // |x| >= 709.78...
        {
            if (hx >= 0x7ff00000)
            {
                uint lx = Lo(x);
                if (((hx & 0xfffff) | lx) != 0)
                {
                    return x + x; // NaN
                }
                return xsb == 0 ? x : 0.0;
            }
            if (x > O_threshold)
            {
                return Huge * Huge; // overflow
            }
            if (x < U_threshold)
            {
                return Twom1000 * Twom1000; // underflow
            }
        }

        if (x == 1.0)
        {
            return E;
        }

        if (hx > 0x3fd62e42) // |x| > 0.5 ln2
        {
            if (hx < 0x3FF0A2B2) // |x| < 1.5 ln2
            {
                hi = x - Ln2HI[xsb];
                lo = Ln2LO[xsb];
                k = 1 - xsb - xsb;
            }
            else
            {
                k = (int)(Invln2 * x + HalF[xsb]);
                t = k;
                hi = x - t * Ln2HI[0];
                lo = t * Ln2LO[0];
            }
            x = hi - lo;
        }
        else if (hx < 0x3e300000) // |x| < 2**-28
        {
            if (Huge + x > One)
            {
                return One + x;
            }
        }
        else
        {
            k = 0;
        }

        t = x * x;
        if (k >= -1021)
        {
            twopk = Words((0x3ff + k) << 20, 0);
        }
        else
        {
            twopk = Words((0x3ff + (k + 1000)) << 20, 0);
        }
        c = x - t * (P1 + t * (P2 + t * (P3 + t * (P4 + t * P5))));
        if (k == 0)
        {
            return One - ((x * c) / (c - 2.0) - x);
        }
        y = One - ((lo - (x * c) / (2.0 - c)) - hi);
        if (k >= -1021)
        {
            if (k == 1024)
            {
                return y * 2.0 * Two1023;
            }
            return y * twopk;
        }
        return y * twopk * Twom1000;
    }

    // --- e_log.c, Log2, Log10 -------------------------------------------------------------------------------

    const double Ln2_hi = 6.93147180369123816490e-01; // 3fe62e42 fee00000
    const double Ln2_lo = 1.90821492927058770002e-10; // 3dea39ef 35793c76
    const double Lg1 = 6.666666666666735130e-01; // 3FE55555 55555593
    const double Lg2 = 3.999999999940941908e-01; // 3FD99999 9997FA04
    const double Lg3 = 2.857142874366239149e-01; // 3FD24924 94229359
    const double Lg4 = 2.222219843214978396e-01; // 3FCC71C5 1D8E78AF
    const double Lg5 = 1.818357216161805012e-01; // 3FC74664 96CB03DE
    const double Lg6 = 1.531383769920937332e-01; // 3FC39A09 D078C69F
    const double Lg7 = 1.479819860511658591e-01; // 3FC2F112 DF3E5244

    /// <summary>Bit-exact natural logarithm <c>ln(x)</c>.</summary>
    public static double Log(double x)
    {
        double hfsq, f, s, z, R, w, t1, t2, dk;
        int k, hx, i, j;
        uint lx;

        hx = Hi(x);
        lx = Lo(x);

        k = 0;
        if (hx < 0x00100000) // x < 2**-1022
        {
            if (((uint)(hx & 0x7fffffff) | lx) == 0)
            {
                return -Two54 / Zero; // log(+-0) = -inf
            }
            if (hx < 0)
            {
                return (x - x) / Zero; // log(-#) = NaN
            }
            k -= 54;
            x *= Two54;
            hx = Hi(x);
        }
        if (hx >= 0x7ff00000)
        {
            return x + x;
        }
        if (hx == 0x3ff00000 && lx == 0)
        {
            return Zero; // log(1) = +0
        }
        k += (hx >> 20) - 1023;
        hx &= 0x000fffff;
        i = (hx + 0x95f64) & 0x100000;
        x = WithHi(x, hx | (i ^ 0x3ff00000));
        k += i >> 20;
        f = x - 1.0;
        if ((0x000fffff & (2 + hx)) < 3)
        {
            if (f == Zero)
            {
                if (k == 0)
                {
                    return Zero;
                }
                dk = k;
                return dk * Ln2_hi + dk * Ln2_lo;
            }
            R = f * f * (0.5 - 0.33333333333333333 * f);
            if (k == 0)
            {
                return f - R;
            }
            dk = k;
            return dk * Ln2_hi - ((R - dk * Ln2_lo) - f);
        }
        s = f / (2.0 + f);
        dk = k;
        z = s * s;
        i = hx - 0x6147a;
        w = z * z;
        j = 0x6b851 - hx;
        t1 = w * (Lg2 + w * (Lg4 + w * Lg6));
        t2 = z * (Lg1 + w * (Lg3 + w * (Lg5 + w * Lg7)));
        i |= j;
        R = t2 + t1;
        if (i > 0)
        {
            hfsq = 0.5 * f * f;
            if (k == 0)
            {
                return f - (hfsq - s * (hfsq + R));
            }
            return dk * Ln2_hi - ((hfsq - (s * (hfsq + R) + dk * Ln2_lo)) - f);
        }
        if (k == 0)
        {
            return f - s * (f - R);
        }
        return dk * Ln2_hi - ((s * (f - R) - dk * Ln2_lo) - f);
    }

    /// <summary>Bit-exact base-2 logarithm <c>log2(x)</c> (exact for all positive powers of 2).</summary>
    public static double Log2(double x)
    {
        int hx = Hi(x);
        uint lx = Lo(x);
        if (hx > 0 && hx < 0x7ff00000 && lx == 0 && (hx & 0x000fffff) == 0)
        {
            return (hx >> 20) - 1023;
        }
        return Log(x) * Invln2;
    }

    /// <summary>Bit-exact base-10 logarithm <c>log10(x)</c>.</summary>
    public static double Log10(double x) => Log(x) * InvLn10;

    // --- e_pow.c --------------------------------------------------------------------------------------------

    static readonly double[] Bp = { 1.0, 1.5 };
    static readonly double[] Dp_h = { 0.0, 5.84962487220764160156e-01 }; // 0x3FE2B803, 0x40000000
    static readonly double[] Dp_l = { 0.0, 1.35003920212974897128e-08 }; // 0x3E4CFDEB, 0x43CFD006
    const double L1 = 5.99999999999994648725e-01; // 0x3FE33333, 0x33333303
    const double L2 = 4.28571428578550184252e-01; // 0x3FDB6DB6, 0xDB6FABFF
    const double L3 = 3.33333329818377432918e-01; // 0x3FD55555, 0x518F264D
    const double L4 = 2.72728123808534006489e-01; // 0x3FD17460, 0xA91D4101
    const double L5 = 2.30660745775561754067e-01; // 0x3FCD864A, 0x93C9DB65
    const double L6 = 2.06975017800338417784e-01; // 0x3FCA7E28, 0x4A454EEF
    const double Lg2_ = 6.93147180559945286227e-01; // 0x3FE62E42, 0xFEFA39EF
    const double Lg2_h = 6.93147182464599609375e-01; // 0x3FE62E43, 0x00000000
    const double Lg2_l = -1.90465429995776804525e-09; // 0xBE205C61, 0x0CA86C39
    const double Ovt = 8.0085662595372944372e-17;
    const double Cp = 9.61796693925975554329e-01; // 0x3FEEC709, 0xDC3A03FD = 2/(3ln2)
    const double Cp_h = 9.61796700954437255859e-01; // 0x3FEEC709, 0xE0000000
    const double Cp_l = -7.02846165095275826516e-09; // 0xBE3E2FE0, 0x145B01F5
    const double Ivln2 = 1.44269504088896338700e+00; // 0x3FF71547, 0x652B82FE
    const double Ivln2_h = 1.44269502162933349609e+00; // 0x3FF71547, 0x60000000
    const double Ivln2_l = 1.92596299112661746887e-08; // 0x3E54AE0B, 0xF85DDF44

    /// <summary>Bit-exact power <c>x^y</c> (follows C99 special cases; <c>y == 2</c> is <c>x*x</c>, <c>y == 0.5</c> is <c>Sqrt(x)</c>).</summary>
    public static double Pow(double x, double y)
    {
        double z, ax, z_h, z_l, p_h, p_l;
        double y1, t1, t2, r, s, t, u, v, w;
        int i, j, k, yisint, n;
        int hx, hy, ix, iy;
        uint lx, ly;

        hx = Hi(x);
        lx = Lo(x);
        hy = Hi(y);
        ly = Lo(y);
        ix = hx & 0x7fffffff;
        iy = hy & 0x7fffffff;

        if (((uint)iy | ly) == 0)
        {
            return One; // x**0 = 1
        }
        if (hx == 0x3ff00000 && lx == 0)
        {
            return One; // 1**y = 1, even if y is NaN
        }
        if (ix > 0x7ff00000 || (ix == 0x7ff00000 && lx != 0) || iy > 0x7ff00000 || (iy == 0x7ff00000 && ly != 0))
        {
            return x + y; // NaN
        }

        yisint = 0;
        if (hx < 0)
        {
            if (iy >= 0x43400000)
            {
                yisint = 2;
            }
            else if (iy >= 0x3ff00000)
            {
                k = (iy >> 20) - 0x3ff;
                if (k > 20)
                {
                    uint jl = ly >> (52 - k);
                    if ((jl << (52 - k)) == ly)
                    {
                        yisint = 2 - (int)(jl & 1);
                    }
                }
                else if (ly == 0)
                {
                    j = iy >> (20 - k);
                    if ((j << (20 - k)) == iy)
                    {
                        yisint = 2 - (j & 1);
                    }
                }
            }
        }

        if (ly == 0)
        {
            if (iy == 0x7ff00000)
            {
                if (((uint)(ix - 0x3ff00000) | lx) == 0)
                {
                    return One;
                }
                if (ix >= 0x3ff00000)
                {
                    return hy >= 0 ? y : Zero;
                }
                return hy < 0 ? -y : Zero;
            }
            if (iy == 0x3ff00000)
            {
                return hy < 0 ? One / x : x;
            }
            if (hy == 0x40000000)
            {
                return x * x;
            }
            if (hy == 0x3fe00000 && hx >= 0)
            {
                return System.Math.Sqrt(x);
            }
        }

        ax = Fabs(x);
        if (lx == 0)
        {
            if (ix == 0x7ff00000 || ix == 0 || ix == 0x3ff00000)
            {
                z = ax;
                if (hy < 0)
                {
                    z = One / z;
                }
                if (hx < 0)
                {
                    if (((ix - 0x3ff00000) | yisint) == 0)
                    {
                        z = (z - z) / (z - z);
                    }
                    else if (yisint == 1)
                    {
                        z = -z;
                    }
                }
                return z;
            }
        }

        n = (int)((uint)hx >> 31) - 1;
        if ((n | yisint) == 0)
        {
            return (x - x) / (x - x);
        }

        s = One;
        if ((n | (yisint - 1)) == 0)
        {
            s = -One;
        }

        if (iy > 0x41e00000) // |y| > 2**31
        {
            if (iy > 0x43f00000)
            {
                if (ix <= 0x3fefffff)
                {
                    return hy < 0 ? Huge * Huge : Tiny * Tiny;
                }
                if (ix >= 0x3ff00000)
                {
                    return hy > 0 ? Huge * Huge : Tiny * Tiny;
                }
            }
            if (ix < 0x3fefffff)
            {
                return hy < 0 ? s * Huge * Huge : s * Tiny * Tiny;
            }
            if (ix > 0x3ff00000)
            {
                return hy > 0 ? s * Huge * Huge : s * Tiny * Tiny;
            }
            t = ax - One;
            w = (t * t) * (0.5 - t * (0.3333333333333333333333 - t * 0.25));
            u = Ivln2_h * t;
            v = t * Ivln2_l - w * Ivln2;
            t1 = u + v;
            t1 = WithLo(t1, 0);
            t2 = v - (t1 - u);
        }
        else
        {
            double ss, s2, s_h, s_l, t_h, t_l;
            n = 0;
            if (ix < 0x00100000)
            {
                ax *= Two53;
                n -= 53;
                ix = Hi(ax);
            }
            n += (ix >> 20) - 0x3ff;
            j = ix & 0x000fffff;
            ix = j | 0x3ff00000;
            if (j <= 0x3988E)
            {
                k = 0;
            }
            else if (j < 0xBB67A)
            {
                k = 1;
            }
            else
            {
                k = 0;
                n += 1;
                ix -= 0x00100000;
            }
            ax = WithHi(ax, ix);

            u = ax - Bp[k];
            v = One / (ax + Bp[k]);
            ss = u * v;
            s_h = ss;
            s_h = WithLo(s_h, 0);
            t_h = Words(((ix >> 1) | 0x20000000) + 0x00080000 + (k << 18), 0);
            t_l = ax - (t_h - Bp[k]);
            s_l = v * ((u - s_h * t_h) - s_h * t_l);
            s2 = ss * ss;
            r = s2 * s2 * (L1 + s2 * (L2 + s2 * (L3 + s2 * (L4 + s2 * (L5 + s2 * L6)))));
            r += s_l * (s_h + ss);
            s2 = s_h * s_h;
            t_h = 3.0 + s2 + r;
            t_h = WithLo(t_h, 0);
            t_l = r - ((t_h - 3.0) - s2);
            u = s_h * t_h;
            v = s_l * t_h + t_l * ss;
            p_h = u + v;
            p_h = WithLo(p_h, 0);
            p_l = v - (p_h - u);
            z_h = Cp_h * p_h;
            z_l = Cp_l * p_h + p_l * Cp + Dp_l[k];
            t = n;
            t1 = ((z_h + z_l) + Dp_h[k]) + t;
            t1 = WithLo(t1, 0);
            t2 = z_l - (((t1 - t) - Dp_h[k]) - z_h);
        }

        y1 = y;
        y1 = WithLo(y1, 0);
        p_l = (y - y1) * t1 + y * t2;
        p_h = y1 * t1;
        z = p_l + p_h;
        j = Hi(z);
        i = (int)Lo(z);
        if (j >= 0x40900000)
        {
            if (((j - 0x40900000) | i) != 0)
            {
                return s * Huge * Huge;
            }
            if (p_l + Ovt > z - p_h)
            {
                return s * Huge * Huge;
            }
        }
        else if ((j & 0x7fffffff) >= 0x4090cc00)
        {
            if (((j - unchecked((int)0xc090cc00)) | i) != 0)
            {
                return s * Tiny * Tiny;
            }
            if (p_l <= z - p_h)
            {
                return s * Tiny * Tiny;
            }
        }

        i = j & 0x7fffffff;
        k = (i >> 20) - 0x3ff;
        n = 0;
        if (i > 0x3fe00000)
        {
            n = j + (0x00100000 >> (k + 1));
            k = ((n & 0x7fffffff) >> 20) - 0x3ff;
            t = Words(n & ~(0x000fffff >> k), 0);
            n = ((n & 0x000fffff) | 0x00100000) >> (20 - k);
            if (j < 0)
            {
                n = -n;
            }
            p_h -= t;
        }
        t = p_l + p_h;
        t = WithLo(t, 0);
        u = t * Lg2_h;
        v = (p_l - (t - p_h)) * Lg2_ + t * Lg2_l;
        z = u + v;
        w = v - (z - u);
        t = z * z;
        t1 = z - t * (P1 + t * (P2 + t * (P3 + t * (P4 + t * P5))));
        r = (z * t1) / (t1 - Two) - (w + z * w);
        z = One - (r - z);
        j = Hi(z);
        j += n << 20;
        if ((j >> 20) <= 0)
        {
            z = Scalbn(z, n);
        }
        else
        {
            z = WithHi(z, j);
        }
        return s * z;
    }

    // --- s_expm1.c, s_tanh.c, Sinh, Cosh --------------------------------------------------------------------

    const double Q1 = -3.33333333333331316428e-02; // BFA11111 111110F4
    const double Q2 = 1.58730158725481460165e-03; // 3F5A01A0 19FE5585
    const double Q3 = -7.93650757867487942473e-05; // BF14CE19 9EAADBB7
    const double Q4 = 4.00821782732936239552e-06; // 3ED0CFCA 86E65239
    const double Q5 = -2.01099218183624371326e-07; // BE8AFDB7 6E09C32D

    /// <summary>Bit-exact <c>exp(x) - 1</c> without catastrophic cancellation near 0.</summary>
    public static double Expm1(double x)
    {
        double y, hi, lo, c, t, e, hxs, hfx, r1, twopk;
        int k;
        uint hx, xsb;

        hx = (uint)Hi(x);
        xsb = hx & 0x80000000;
        hx &= 0x7fffffff;

        if (hx >= 0x4043687A) // |x| >= 56*ln2
        {
            if (hx >= 0x40862E42)
            {
                if (hx >= 0x7ff00000)
                {
                    uint low = Lo(x);
                    if (((hx & 0xfffff) | low) != 0)
                    {
                        return x + x;
                    }
                    return xsb == 0 ? x : -1.0;
                }
                if (x > O_threshold)
                {
                    return Huge * Huge;
                }
            }
            if (xsb != 0)
            {
                if (x + Tiny < 0.0)
                {
                    return Tiny - One;
                }
            }
        }

        if (hx > 0x3fd62e42)
        {
            if (hx < 0x3FF0A2B2)
            {
                if (xsb == 0)
                {
                    hi = x - Ln2_hi;
                    lo = Ln2_lo;
                    k = 1;
                }
                else
                {
                    hi = x + Ln2_hi;
                    lo = -Ln2_lo;
                    k = -1;
                }
            }
            else
            {
                k = (int)(Invln2 * x + (xsb == 0 ? 0.5 : -0.5));
                t = k;
                hi = x - t * Ln2_hi;
                lo = t * Ln2_lo;
            }
            x = hi - lo;
            c = (hi - x) - lo;
        }
        else if (hx < 0x3c900000) // |x| < 2**-54
        {
            t = Huge + x;
            return x - (t - (Huge + x));
        }
        else
        {
            k = 0;
            c = 0.0;
        }

        hfx = 0.5 * x;
        hxs = x * hfx;
        r1 = One + hxs * (Q1 + hxs * (Q2 + hxs * (Q3 + hxs * (Q4 + hxs * Q5))));
        t = 3.0 - r1 * hfx;
        e = hxs * ((r1 - t) / (6.0 - x * t));
        if (k == 0)
        {
            return x - (x * e - hxs);
        }
        twopk = Words((0x3ff + k) << 20, 0);
        e = (x * (e - c) - c);
        e -= hxs;
        if (k == -1)
        {
            return 0.5 * (x - e) - 0.5;
        }
        if (k == 1)
        {
            if (x < -0.25)
            {
                return -2.0 * (e - (x + 0.5));
            }
            return One + 2.0 * (x - e);
        }
        if (k <= -2 || k > 56)
        {
            y = One - (e - x);
            if (k == 1024)
            {
                y = y * 2.0 * Two1023;
            }
            else
            {
                y = y * twopk;
            }
            return y - One;
        }
        if (k < 20)
        {
            t = Words(0x3ff00000 - (0x200000 >> k), 0);
            y = t - (e - x);
            y = y * twopk;
        }
        else
        {
            t = Words((0x3ff - k) << 20, 0);
            y = x - (e + t);
            y += One;
            y = y * twopk;
        }
        return y;
    }

    /// <summary>Bit-exact hyperbolic tangent <c>tanh(x)</c>.</summary>
    public static double Tanh(double x)
    {
        double t, z;
        int jx, ix;

        jx = Hi(x);
        ix = jx & 0x7fffffff;

        if (ix >= 0x7ff00000)
        {
            if (jx >= 0)
            {
                return One / x + One;
            }
            return One / x - One;
        }

        if (ix < 0x40360000) // |x| < 22
        {
            if (ix < 0x3e300000) // |x| < 2**-28
            {
                if (Huge + x > One)
                {
                    return x;
                }
            }
            if (ix >= 0x3ff00000) // |x| >= 1
            {
                t = Expm1(Two * Fabs(x));
                z = One - Two / (t + Two);
            }
            else
            {
                t = Expm1(-Two * Fabs(x));
                z = -t / (t + Two);
            }
        }
        else
        {
            z = One - Tiny;
        }
        return jx >= 0 ? z : -z;
    }

    /// <summary>Bit-exact hyperbolic sine <c>sinh(x)</c>.</summary>
    public static double Sinh(double x)
    {
        int jx = Hi(x);
        int ix = jx & 0x7fffffff;
        if (ix >= 0x7ff00000)
        {
            return x + x;
        }
        double h = jx < 0 ? -0.5 : 0.5;
        double ax = Fabs(x);
        if (ix < 0x40360000) // |x| < 22
        {
            if (ix < 0x3e300000)
            {
                return x;
            }
            double t = Expm1(ax);
            if (ix < 0x3ff00000)
            {
                return h * (2.0 * t - t * t / (t + One));
            }
            return h * (t + t / (t + One));
        }
        if (ix < 0x40862E42) // |x| < 709.78
        {
            return h * Exp(ax);
        }
        if (ax <= 710.47586007394386)
        {
            double w = Exp(0.5 * ax);
            double t = h * w;
            return t * w;
        }
        return x * Huge;
    }

    /// <summary>Bit-exact hyperbolic cosine <c>cosh(x)</c>.</summary>
    public static double Cosh(double x)
    {
        int ix = Hi(x) & 0x7fffffff;
        if (ix >= 0x7ff00000)
        {
            return x * x;
        }
        double ax = Fabs(x);
        if (ix < 0x3fd62e42) // |x| < 0.5*ln2
        {
            double t = Expm1(ax);
            double w = One + t;
            if (ix < 0x3c800000)
            {
                return w;
            }
            return One + (t * t) / (w + w);
        }
        if (ix < 0x40360000) // |x| < 22
        {
            double t = Exp(ax);
            return Half * t + Half / t;
        }
        if (ix < 0x40862E42) // |x| < 709.78
        {
            return Half * Exp(ax);
        }
        if (ax <= 710.47586007394386)
        {
            double w = Exp(Half * ax);
            double t = Half * w;
            return t * w;
        }
        return Huge * Huge;
    }

    // --- Float32 convenience wrappers (computed in double, rounded to float32 via IEEE-754) ------------------

    /// <summary>Bit-exact float32 sine.</summary>
    public static float SinF(float x) => (float)Sin(x);

    /// <summary>Bit-exact float32 cosine.</summary>
    public static float CosF(float x) => (float)Cos(x);

    /// <summary>Bit-exact float32 tangent.</summary>
    public static float TanF(float x) => (float)Tan(x);

    /// <summary>Bit-exact float32 arctangent.</summary>
    public static float AtanF(float x) => (float)Atan(x);

    /// <summary>Bit-exact float32 two-argument arctangent.</summary>
    public static float Atan2F(float y, float x) => (float)Atan2(y, x);

    /// <summary>Bit-exact float32 arcsine.</summary>
    public static float AsinF(float x) => (float)Asin(x);

    /// <summary>Bit-exact float32 arccosine.</summary>
    public static float AcosF(float x) => (float)Acos(x);

    /// <summary>Bit-exact float32 exponential.</summary>
    public static float ExpF(float x) => (float)Exp(x);

    /// <summary>Bit-exact float32 natural logarithm.</summary>
    public static float LogF(float x) => (float)Log(x);

    /// <summary>Bit-exact float32 power.</summary>
    public static float PowF(float x, float y) => (float)Pow(x, y);

    /// <summary>Bit-exact float32 hyperbolic tangent.</summary>
    public static float TanhF(float x) => (float)Tanh(x);
}
