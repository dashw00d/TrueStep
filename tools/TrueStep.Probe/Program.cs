using System.Runtime.InteropServices;

namespace TrueStep.Probe;

/// <summary>
/// Cross-platform determinism verification CLI used by GitHub Actions CI to compare Linux x64, Windows x64,
/// and macOS ARM64 outputs byte for byte.
/// </summary>
public static class Program
{
    public static string MachineTag =>
        (OperatingSystem.IsWindows() ? "windows" : OperatingSystem.IsMacOS() ? "osx" : OperatingSystem.IsLinux() ? "linux" : "other") +
        "-" + RuntimeInformation.ProcessArchitecture.ToString().ToLowerInvariant();

    public static List<string> GenerateReport()
    {
        var lines = new List<string>
        {
            "# truestep-probe v1",
            DetMathCases.DigestLine(),
        };
        lines.AddRange(NavProbe.Run());
        lines.AddRange(LockstepProbe.Run());
        lines.Add($"truestep: digest {DetMathCases.Sha16(lines)}");
        return lines;
    }

    public static List<string> CompareReports(IReadOnlyList<string> a, IReadOnlyList<string> b)
    {
        var diffs = new List<string>();
        int max = System.Math.Max(a.Count, b.Count);
        for (int i = 0; i < max; i++)
        {
            string la = i < a.Count ? a[i] : "<missing>";
            string lb = i < b.Count ? b[i] : "<missing>";
            if (la != lb)
            {
                diffs.Add($"line {i + 1} differs:\n  A: {la}\n  B: {lb}");
            }
        }
        return diffs;
    }

    public static int Main(string[] args)
    {
        string cmd = args.Length > 0 && !args[0].StartsWith("--", StringComparison.Ordinal) ? args[0] : "run";

        if (cmd == "compare")
        {
            if (args.Length < 3)
            {
                Console.Error.WriteLine("Usage: TrueStep.Probe compare <fileA> <fileB>");
                return 2;
            }
            string[] a = File.ReadAllLines(args[1]);
            string[] b = File.ReadAllLines(args[2]);
            var diffs = CompareReports(a, b);
            if (diffs.Count == 0)
            {
                Console.WriteLine($"IDENTICAL ({a.Length} lines): {args[1]} == {args[2]}");
                return 0;
            }
            Console.Error.WriteLine($"DIVERGED ({diffs.Count} difference(s)):");
            foreach (string d in diffs)
            {
                Console.Error.WriteLine(d);
            }
            return 1;
        }

        string? outPath = null;
        string? againstPath = null;
        foreach (string arg in args)
        {
            if (arg.StartsWith("--out=", StringComparison.Ordinal))
            {
                outPath = arg["--out=".Length..];
            }
            else if (arg.StartsWith("--against=", StringComparison.Ordinal))
            {
                againstPath = arg["--against=".Length..];
            }
        }

        Console.Error.WriteLine($"TrueStep.Probe on {MachineTag} ({RuntimeInformation.OSDescription}, {RuntimeInformation.FrameworkDescription})");
        var lines = GenerateReport();
        foreach (string line in lines)
        {
            Console.WriteLine(line);
        }

        if (!string.IsNullOrEmpty(outPath))
        {
            string full = Path.GetFullPath(outPath);
            string? dir = Path.GetDirectoryName(full);
            if (!string.IsNullOrEmpty(dir))
            {
                Directory.CreateDirectory(dir);
            }
            File.WriteAllText(full, string.Concat(lines.Select(l => l + "\n")));
            Console.Error.WriteLine($"Wrote {full}");
        }

        if (!string.IsNullOrEmpty(againstPath))
        {
            string[] reference = File.ReadAllLines(againstPath);
            var diffs = CompareReports(reference, lines);
            if (diffs.Count > 0)
            {
                Console.Error.WriteLine($"Mismatch against {againstPath}:");
                foreach (string d in diffs)
                {
                    Console.Error.WriteLine(d);
                }
                return 1;
            }
            Console.Error.WriteLine($"Matched {againstPath} byte-for-byte.");
        }

        return 0;
    }
}
