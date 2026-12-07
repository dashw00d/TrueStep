using TrueStep.Lockstep;
using TrueStep.Math;
using TrueStep.Nav;
using TrueStep.Samples.HybridHorde;
using Xunit;

namespace TrueStep.Tests;

public sealed class DeterminismGuardTests
{
    // Sample impure class in a dedicated nested namespace to verify the IL scanner catches every rule category.
    static class DeliberatelyImpureFixture
    {
        public static double BadMath(double x) => System.Math.Sin(x) + MathF.Pow((float)x, 1.5f);
        public static double BadFma(double a, double b, double c) => System.Math.FusedMultiplyAdd(a, b, c);
        public static int BadRandom() => new Random().Next();
        public static long BadClock() => DateTime.UtcNow.Ticks + Environment.TickCount64;
        public static int BadIdentity(string s) => Guid.NewGuid().GetHashCode() ^ s.GetHashCode();

        [AllowNonDeterministic("Explicitly exempt diagnostic helper.")]
        public static double ExemptHelper(double x) => System.Math.Cos(x) + DateTime.UtcNow.Second;
    }

    [Fact]
    public void CatchesPlatformMathRngClockAndRandomizedIdentity()
    {
        var options = new DeterminismGuardOptions();
        options.IncludeNamespaces.Add(typeof(DeliberatelyImpureFixture).FullName!);

        var violations = DeterminismGuard.Verify(typeof(DeliberatelyImpureFixture).Assembly, options);

        Assert.Contains(violations, v => v.Kind == DeterminismViolationKind.PlatformMath && v.TargetMember == "Sin");
        Assert.Contains(violations, v => v.Kind == DeterminismViolationKind.PlatformMath && v.TargetMember == "Pow");
        Assert.Contains(violations, v => v.Kind == DeterminismViolationKind.PlatformMath && v.TargetMember == "FusedMultiplyAdd");
        Assert.Contains(violations, v => v.Kind == DeterminismViolationKind.NonDeterministicRng && v.TargetType == "System.Random");
        Assert.Contains(violations, v => v.Kind == DeterminismViolationKind.WallClock && v.TargetMember == "get_UtcNow");
        Assert.Contains(violations, v => v.Kind == DeterminismViolationKind.WallClock && v.TargetMember == "get_TickCount64");
        Assert.Contains(violations, v => v.Kind == DeterminismViolationKind.RandomizedIdentity && v.TargetMember == "NewGuid");
        Assert.Contains(violations, v => v.Kind == DeterminismViolationKind.RandomizedIdentity && v.TargetMember == "GetHashCode");

        // Exempt method must not appear in violations
        Assert.DoesNotContain(violations, v => v.CallerMethod == nameof(DeliberatelyImpureFixture.ExemptHelper));
    }

    [Fact]
    public void TrueStepCoreAssembliesAre100PercentPure()
    {
        DeterminismGuard.AssertPure(typeof(DetMath).Assembly);
        DeterminismGuard.AssertPure(typeof(LockstepSession<>).Assembly);
        DeterminismGuard.AssertPure(typeof(ClearanceGrid).Assembly);
        DeterminismGuard.AssertPure(typeof(HordeWorldSim).Assembly);
    }
}
