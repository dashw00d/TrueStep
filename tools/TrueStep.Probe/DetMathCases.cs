using System.Globalization;
using System.Security.Cryptography;
using System.Text;
using TrueStep.Math;

namespace TrueStep.Probe;

/// <summary>
/// Deterministic IEEE-754 bit-exact test corpus for <see cref="DetMath"/>.
/// Generates thousands of edge cases, cancellation boundaries, Payne-Hanek extremes, and seeded random samples
/// using <see cref="DetRng"/>, normalizing NaN bit patterns via <see cref="DetMath.CanonicalBits(double, bool)"/>
/// so Linux x64, Windows x64, and macOS ARM64 produce identical digests byte for byte.
/// </summary>
public static class DetMathCases
{
    public sealed record FunctionGroup(string Name, int Arity, List<string> Lines);

    public static List<FunctionGroup> BuildAll()
    {
        var rng = new DetRng(20261015UL);
        double Uni(double a, double b) => a + (b - a) * rng.NextDouble();
        double Sign() => rng.NextInt(2) == 0 ? 1.0 : -1.0;
        double LogUni(double lo, double hi) => DetMath.Exp(Uni(DetMath.Log(lo), DetMath.Log(hi)));

        double[] special =
        {
            0.0, -0.0, double.PositiveInfinity, double.NegativeInfinity, double.NaN,
            double.Epsilon, -double.Epsilon, double.MaxValue, -double.MaxValue,
            2.2250738585072014e-308, 1.0, -1.0, 0.5, -0.5, 2.0, -2.0, 1e-300,
            7.450580596923828e-09, 3.725290298461914e-09, 1.4901161193847656e-08,
        };

        var sc = new List<double>(special);
        for (int i = 1; i <= 40; i++)
        {
            double c = i * (DetMath.PI / 2.0);
            sc.Add(c);
            sc.Add(System.Math.BitIncrement(c));
            sc.Add(System.Math.BitDecrement(c));
            sc.Add(-c);
        }
        // Payne-Hanek hardest case: double closest to a multiple of pi/2
        sc.Add(DetMath.Scalbn(6381956970095103.0, 797));
        sc.Add(1e22);
        sc.Add(1e300);
        sc.Add(1048576.0 * DetMath.PI / 2.0);
        sc.Add(0.7853981633974483);
        for (int i = 0; i < 300; i++)
        {
            double a = Uni(-4.0 * DetMath.PI, 4.0 * DetMath.PI);
            sc.Add(a);
            if (i < 100)
            {
                sc.Add((float)a);
            }
        }
        for (int i = 0; i < 100; i++)
        {
            sc.Add(Uni(-1e6, 1e6));
            sc.Add(Sign() * LogUni(1e6, 1e308));
        }

        var at = new List<double>(special);
        for (int i = 0; i < 400; i++) at.Add(Sign() * LogUni(1e-20, 1e20));
        for (int i = 0; i < 200; i++) at.Add(Uni(-3.0, 3.0));

        var unitRange = new List<double>(special);
        unitRange.AddRange(new[] { -1.0001, 1.0001, -0.9999999, 0.9999999, -0.7071067811865475, 0.7071067811865475 });
        for (int i = 0; i < 300; i++) unitRange.Add(Uni(-1.0, 1.0));

        double[] edges = { 0.0, -0.0, 1.0, -1.0, double.PositiveInfinity, double.NegativeInfinity, double.NaN };
        var at2 = new List<double[]>();
        foreach (double y in edges)
        {
            foreach (double x in edges)
            {
                at2.Add(new[] { y, x });
            }
        }
        for (int i = 0; i < 400; i++) at2.Add(new double[] { (float)Uni(-500, 500), (float)Uni(-500, 500) });
        for (int i = 0; i < 200; i++) at2.Add(new[] { Sign() * LogUni(1e-300, 1e300), Sign() * LogUni(1e-300, 1e300) });

        var ex = new List<double>(special)
        {
            709.782712893384, 709.7827128933841, -745.1332191019411, -745.1332191019412,
            0.34657359027997264, 1.0397207708399179, 710.47586007394386,
        };
        for (int i = 0; i < 300; i++) ex.Add(Uni(-50.0, 50.0));
        for (int i = 0; i < 200; i++) ex.Add(Uni(-746.0, 710.0));
        for (int i = 0; i < 100; i++) ex.Add(Sign() * LogUni(1e-20, 1.0));

        var lg = new List<double>(special);
        for (int i = 0; i < 300; i++) lg.Add(LogUni(1e-3, 1e3));
        for (int i = 0; i < 200; i++) lg.Add(LogUni(4.9e-324, 1.7e308));
        for (int i = 0; i < 100; i++) lg.Add(1.0 + Uni(-1e-3, 1e-3));
        for (int p = -20; p <= 20; p++) lg.Add(DetMath.Scalbn(1.0, p));

        var pw = new List<double[]>();
        double[] bases = { 0.0, -0.0, 1.0, -1.0, 2.0, -2.0, 0.5, -0.5, -8.0, double.PositiveInfinity, double.NegativeInfinity, double.NaN };
        double[] powers = { 0.0, -0.0, 1.0, -1.0, 2.0, -2.0, 0.5, 3.0, -3.0, 1.3, 1.0 / 3.0, double.PositiveInfinity, double.NegativeInfinity, double.NaN };
        foreach (double x in bases)
        {
            foreach (double y in powers)
            {
                pw.Add(new[] { x, y });
            }
        }
        for (int i = 0; i <= 200; i++) pw.Add(new[] { (double)i, 1.3 });
        for (int i = 0; i <= 40; i++)
        {
            pw.Add(new[] { 1.15, (double)i });
            pw.Add(new[] { 1.5, (double)i });
        }
        for (int i = 0; i < 200; i++) pw.Add(new[] { Uni(0.0, 100.0), Uni(-10.0, 10.0) });
        for (int i = 0; i < 100; i++)
        {
            pw.Add(new[] { -Uni(0.0, 10.0), (double)rng.RangeInt(-40, 40) });
            pw.Add(new[] { LogUni(1e-10, 1e10), Uni(-30.0, 30.0) });
        }

        var hyp = new List<double>(special);
        for (int i = 0; i < 300; i++) hyp.Add(Uni(-25.0, 25.0));
        for (int i = 0; i < 200; i++) hyp.Add(Sign() * LogUni(1e-12, 1.0));

        static string FormatLine(IEnumerable<double> values) =>
            string.Join(" ", values.Select(d => DetMath.CanonicalBits(d).ToString("x16", CultureInfo.InvariantCulture)));

        var groups = new List<FunctionGroup>();
        void Add1(string name, List<double> xs, Func<double, double> f) =>
            groups.Add(new FunctionGroup(name, 1, xs.Select(x => FormatLine(new[] { x, f(x) })).ToList()));
        void Add2(string name, List<double[]> pairs, Func<double, double, double> f) =>
            groups.Add(new FunctionGroup(name, 2, pairs.Select(p => FormatLine(new[] { p[0], p[1], f(p[0], p[1]) })).ToList()));

        Add1("sin", sc, DetMath.Sin);
        Add1("cos", sc, DetMath.Cos);
        Add1("tan", sc, DetMath.Tan);
        Add1("atan", at, DetMath.Atan);
        Add2("atan2", at2, DetMath.Atan2);
        Add1("asin", unitRange, DetMath.Asin);
        Add1("acos", unitRange, DetMath.Acos);
        Add1("exp", ex, DetMath.Exp);
        Add1("expm1", ex, DetMath.Expm1);
        Add1("log", lg, DetMath.Log);
        Add1("log2", lg, DetMath.Log2);
        Add1("log10", lg, DetMath.Log10);
        Add2("pow", pw, DetMath.Pow);
        Add1("tanh", hyp, DetMath.Tanh);
        Add1("sinh", hyp, DetMath.Sinh);
        Add1("cosh", hyp, DetMath.Cosh);
        Add1("floor", ex, DetMath.Floor);
        return groups;
    }

    public static string Sha16(IEnumerable<string> lines)
    {
        string text = string.Concat(lines.Select(l => l + "\n"));
        return Convert.ToHexString(SHA256.HashData(Encoding.UTF8.GetBytes(text)))[..16].ToLowerInvariant();
    }

    public static string DigestLine()
    {
        var groups = BuildAll();
        string questions = Sha16(groups.SelectMany(g => g.Lines.Select(l => g.Name + " " + l[..l.LastIndexOf(' ')])));
        string all = Sha16(groups.SelectMany(g => g.Lines.Select(l => g.Name + " " + l)));
        int totalCases = groups.Sum(g => g.Lines.Count);
        return $"detmath cases={totalCases} questions={questions} " +
               string.Join(" ", groups.Select(g => $"{g.Name}={Sha16(g.Lines)}")) +
               $" all={all}";
    }
}
