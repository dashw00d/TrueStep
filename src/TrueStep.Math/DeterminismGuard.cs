using System.Buffers.Binary;
using System.Reflection;
using System.Reflection.Metadata;
using System.Reflection.Metadata.Ecma335;
using System.Reflection.PortableExecutable;

namespace TrueStep.Math;

/// <summary>
/// Opts a type, method, or assembly out of <see cref="DeterminismGuard"/> checks with an explicit reason
/// (for example, diagnostic timestamping, file I/O, or visualization helpers that never influence simulation state).
/// </summary>
[AttributeUsage(AttributeTargets.Assembly | AttributeTargets.Class | AttributeTargets.Struct | AttributeTargets.Method | AttributeTargets.Constructor, Inherited = false)]
public sealed class AllowNonDeterministicAttribute : Attribute
{
    /// <summary>Human-readable justification for why this member is exempt from determinism checks.</summary>
    public string Reason { get; }

    /// <summary>Marks a member as intentionally non-deterministic with <paramref name="reason"/>.</summary>
    public AllowNonDeterministicAttribute(string reason)
    {
        Reason = reason;
    }
}

/// <summary>Category of a non-determinism violation detected by <see cref="DeterminismGuard"/>.</summary>
public enum DeterminismViolationKind
{
    /// <summary>Call to a platform C-library transcendental, FMA, or hardware approximation intrinsic (e.g. <c>System.Math.Sin</c>, <c>MathF.Pow</c>).</summary>
    PlatformMath,

    /// <summary>Call to a non-deterministic RNG (e.g. <c>System.Random</c>).</summary>
    NonDeterministicRng,

    /// <summary>Read of wall-clock time or high-resolution host timers (e.g. <c>DateTime.Now</c>, <c>Stopwatch</c>).</summary>
    WallClock,

    /// <summary>Process-randomized hash codes or GUID generation (e.g. <c>string.GetHashCode()</c>, <c>Guid.NewGuid()</c>).</summary>
    RandomizedIdentity,

    /// <summary>Concurrency primitives whose scheduling order can introduce non-determinism (strict mode).</summary>
    Concurrency,

    /// <summary>Custom user-configured forbidden call.</summary>
    Custom,
}

/// <summary>One forbidden call site discovered inside a scanned assembly.</summary>
/// <param name="CallerType">Full name of the type containing the offending method.</param>
/// <param name="CallerMethod">Name of the offending method.</param>
/// <param name="TargetType">Full name of the forbidden declaring type.</param>
/// <param name="TargetMember">Name of the forbidden method or constructor.</param>
/// <param name="Kind">Violation category.</param>
/// <param name="Suggestion">Actionable replacement recommendation.</param>
public sealed record DeterminismViolation(
    string CallerType,
    string CallerMethod,
    string TargetType,
    string TargetMember,
    DeterminismViolationKind Kind,
    string Suggestion)
{
    /// <inheritdoc />
    public override string ToString() =>
        $"[{Kind}] {CallerType}.{CallerMethod} calls {TargetType}.{TargetMember} — {Suggestion}";
}

/// <summary>Configuration for <see cref="DeterminismGuard"/> assembly scanning.</summary>
public sealed class DeterminismGuardOptions
{
    /// <summary>Forbid platform-dependent libm transcendentals, FMA, and approximate intrinsics (default: true).</summary>
    public bool CheckPlatformMath { get; set; } = true;

    /// <summary>Forbid <c>System.Random</c> and crypto RNGs (default: true).</summary>
    public bool CheckRng { get; set; } = true;

    /// <summary>Forbid <c>DateTime.Now/UtcNow</c>, <c>Environment.TickCount</c>, <c>Stopwatch</c>, etc. (default: true).</summary>
    public bool CheckWallClock { get; set; } = true;

    /// <summary>Forbid <c>Guid.NewGuid</c>, <c>string.GetHashCode</c>, <c>System.HashCode</c> (default: true).</summary>
    public bool CheckRandomizedIdentity { get; set; } = true;

    /// <summary>Also flag <c>Parallel.*</c> and <c>Thread</c> usage inside simulation code (default: false).</summary>
    public bool CheckConcurrency { get; set; }

    /// <summary>If non-empty, only scan types whose full name starts with one of these prefixes.</summary>
    public List<string> IncludeNamespaces { get; } = new();

    /// <summary>Skip types whose full name starts with any of these prefixes.</summary>
    public List<string> ExcludeNamespaces { get; } = new();

    /// <summary>Additional custom forbidden targets as <c>(TargetTypeFullName, MemberNameOrWildcard, Suggestion)</c>.</summary>
    public List<(string TargetType, string TargetMember, string Suggestion)> CustomRules { get; } = new();
}

/// <summary>
/// Zero-dependency IL metadata verifier that scans compiled .NET simulation assemblies and reports calls to
/// platform-dependent math (<c>System.Math.Sin</c>, <c>MathF.Pow</c>, <c>FusedMultiplyAdd</c>), <c>System.Random</c>,
/// wall-clock timers, and process-randomized hash codes.
/// </summary>
/// <remarks>
/// Designed to run as a fast unit test in CI so a single accidental <c>Math.Cos</c> or <c>DateTime.UtcNow</c>
/// in simulation code breaks the build immediately rather than causing a subtle Linux-vs-Windows lockstep desync.
/// </remarks>
public static class DeterminismGuard
{
    static readonly HashSet<string> PlatformMathMethods = new(StringComparer.Ordinal)
    {
        "Sin", "Cos", "Tan", "SinCos",
        "Sinh", "Cosh", "Tanh",
        "Asin", "Acos", "Atan", "Atan2",
        "Asinh", "Acosh", "Atanh",
        "Exp", "Exp2", "Exp10", "ExpM1", "Exp2M1", "Exp10M1",
        "Log", "Log2", "Log10", "LogP1", "Log2P1", "Log10P1",
        "Pow", "Cbrt", "Hypot", "RootN",
        "FusedMultiplyAdd", "ReciprocalEstimate", "ReciprocalSqrtEstimate",
        "SinPi", "CosPi", "TanPi", "AsinPi", "AcosPi", "AtanPi", "Atan2Pi",
    };

    static readonly HashSet<string> PlatformMathTypes = new(StringComparer.Ordinal)
    {
        "System.Math",
        "System.MathF",
        "System.Double",
        "System.Single",
    };

    static readonly HashSet<string> WallClockDateTimeMembers = new(StringComparer.Ordinal)
    {
        "get_Now", "get_UtcNow", "get_Today",
    };

    static readonly HashSet<string> WallClockEnvMembers = new(StringComparer.Ordinal)
    {
        "get_TickCount", "get_TickCount64",
    };

    /// <summary>Scans a loaded <see cref="Assembly"/> by reading its on-disk PE/IL metadata.</summary>
    public static IReadOnlyList<DeterminismViolation> Verify(Assembly assembly, DeterminismGuardOptions? options = null)
    {
        ArgumentNullException.ThrowIfNull(assembly);
        string location = assembly.Location;
        if (string.IsNullOrEmpty(location) || !File.Exists(location))
        {
            throw new InvalidOperationException($"Assembly '{assembly.FullName}' has no readable file path on disk; pass the DLL path to Verify(string).");
        }
        return Verify(location, options);
    }

    /// <summary>Scans a compiled .NET assembly file at <paramref name="assemblyPath"/>.</summary>
    public static IReadOnlyList<DeterminismViolation> Verify(string assemblyPath, DeterminismGuardOptions? options = null)
    {
        ArgumentException.ThrowIfNullOrWhiteSpace(assemblyPath);
        options ??= new DeterminismGuardOptions();
        var violations = new List<DeterminismViolation>();

        using var stream = File.OpenRead(assemblyPath);
        using var peReader = new PEReader(stream);
        if (!peReader.HasMetadata)
        {
            return violations;
        }

        MetadataReader reader = peReader.GetMetadataReader();
        if (HasAllowAttribute(reader, reader.GetAssemblyDefinition().GetCustomAttributes()))
        {
            return violations;
        }

        // Precompute full names & opt-out status for every TypeDef (including nested types).
        var typeNames = new Dictionary<TypeDefinitionHandle, string>();
        var typeExempt = new Dictionary<TypeDefinitionHandle, bool>();

        string GetTypeFullName(TypeDefinitionHandle handle)
        {
            if (typeNames.TryGetValue(handle, out var cached))
            {
                return cached;
            }
            TypeDefinition td = reader.GetTypeDefinition(handle);
            string name = reader.GetString(td.Name);
            string full;
            if (td.IsNested)
            {
                full = GetTypeFullName(td.GetDeclaringType()) + "+" + name;
            }
            else
            {
                string ns = reader.GetString(td.Namespace);
                full = string.IsNullOrEmpty(ns) ? name : ns + "." + name;
            }
            typeNames[handle] = full;
            return full;
        }

        bool IsTypeExempt(TypeDefinitionHandle handle)
        {
            if (typeExempt.TryGetValue(handle, out var cached))
            {
                return cached;
            }
            TypeDefinition td = reader.GetTypeDefinition(handle);
            bool exempt = HasAllowAttribute(reader, td.GetCustomAttributes());
            if (!exempt && td.IsNested)
            {
                exempt = IsTypeExempt(td.GetDeclaringType());
            }
            typeExempt[handle] = exempt;
            return exempt;
        }

        // Track methods exempt on declaring type so compiler-generated state machines for an exempt method
        // (e.g. `<MyExemptMethod>d__5`) inherit its [AllowNonDeterministic] attribute too.
        var exemptMethodNamesByType = new Dictionary<TypeDefinitionHandle, HashSet<string>>();

        foreach (TypeDefinitionHandle typeHandle in reader.TypeDefinitions)
        {
            TypeDefinition td = reader.GetTypeDefinition(typeHandle);
            foreach (MethodDefinitionHandle mh in td.GetMethods())
            {
                MethodDefinition md = reader.GetMethodDefinition(mh);
                if (HasAllowAttribute(reader, md.GetCustomAttributes()))
                {
                    if (!exemptMethodNamesByType.TryGetValue(typeHandle, out var set))
                    {
                        set = new HashSet<string>(StringComparer.Ordinal);
                        exemptMethodNamesByType[typeHandle] = set;
                    }
                    set.Add(reader.GetString(md.Name));
                }
            }
        }

        foreach (TypeDefinitionHandle typeHandle in reader.TypeDefinitions)
        {
            TypeDefinition td = reader.GetTypeDefinition(typeHandle);
            string fullTypeName = GetTypeFullName(typeHandle);
            if (fullTypeName == "<Module>")
            {
                continue;
            }
            if (!MatchesNamespaceFilter(fullTypeName, options))
            {
                continue;
            }
            if (IsTypeExempt(typeHandle))
            {
                continue;
            }

            // If this is a compiler-generated nested state machine / display class for an exempt parent method, skip it.
            if (td.IsNested && IsCompilerGeneratedFromExemptMethod(reader, td, exemptMethodNamesByType))
            {
                continue;
            }

            foreach (MethodDefinitionHandle methodHandle in td.GetMethods())
            {
                MethodDefinition md = reader.GetMethodDefinition(methodHandle);
                if (md.RelativeVirtualAddress == 0)
                {
                    continue;
                }
                if (HasAllowAttribute(reader, md.GetCustomAttributes()))
                {
                    continue;
                }
                string methodName = reader.GetString(md.Name);
                if (IsLocalFunctionOfExemptMethod(methodName, typeHandle, exemptMethodNamesByType))
                {
                    continue;
                }

                MethodBodyBlock body = peReader.GetMethodBody(md.RelativeVirtualAddress);
                ReadOnlySpan<byte> il = body.GetILBytes();
                ScanMethodIl(reader, il, fullTypeName, methodName, options, violations);
            }
        }

        return violations;
    }

    /// <summary>Throws an <see cref="InvalidOperationException"/> listing all violations if the assembly is not pure.</summary>
    public static void AssertPure(Assembly assembly, DeterminismGuardOptions? options = null)
    {
        var violations = Verify(assembly, options);
        if (violations.Count > 0)
        {
            throw new InvalidOperationException(
                $"DeterminismGuard found {violations.Count} violation(s) in {assembly.GetName().Name}:\n  " +
                string.Join("\n  ", violations));
        }
    }

    static bool MatchesNamespaceFilter(string fullTypeName, DeterminismGuardOptions options)
    {
        if (options.IncludeNamespaces.Count > 0)
        {
            bool included = false;
            foreach (string prefix in options.IncludeNamespaces)
            {
                if (fullTypeName.StartsWith(prefix, StringComparison.Ordinal))
                {
                    included = true;
                    break;
                }
            }
            if (!included)
            {
                return false;
            }
        }
        foreach (string prefix in options.ExcludeNamespaces)
        {
            if (fullTypeName.StartsWith(prefix, StringComparison.Ordinal))
            {
                return false;
            }
        }
        return true;
    }

    static bool IsCompilerGeneratedFromExemptMethod(
        MetadataReader reader,
        TypeDefinition nestedType,
        Dictionary<TypeDefinitionHandle, HashSet<string>> exemptMethodNamesByType)
    {
        string name = reader.GetString(nestedType.Name);
        int lt = name.IndexOf('<');
        int gt = lt >= 0 ? name.IndexOf('>', lt + 1) : -1;
        if (lt != 0 || gt <= 1)
        {
            return false;
        }
        string ownerMethod = name.Substring(1, gt - 1);
        TypeDefinitionHandle declaring = nestedType.GetDeclaringType();
        return exemptMethodNamesByType.TryGetValue(declaring, out var set) && set.Contains(ownerMethod);
    }

    static bool IsLocalFunctionOfExemptMethod(
        string methodName,
        TypeDefinitionHandle typeHandle,
        Dictionary<TypeDefinitionHandle, HashSet<string>> exemptMethodNamesByType)
    {
        if (!methodName.StartsWith('<'))
        {
            return false;
        }
        int gt = methodName.IndexOf('>');
        if (gt <= 1)
        {
            return false;
        }
        string ownerMethod = methodName.Substring(1, gt - 1);
        return exemptMethodNamesByType.TryGetValue(typeHandle, out var set) && set.Contains(ownerMethod);
    }

    static bool HasAllowAttribute(MetadataReader reader, CustomAttributeHandleCollection attrs)
    {
        foreach (CustomAttributeHandle ah in attrs)
        {
            CustomAttribute attr = reader.GetCustomAttribute(ah);
            var (attrType, _) = ResolveCallTarget(reader, attr.Constructor);
            if (attrType == typeof(AllowNonDeterministicAttribute).FullName)
            {
                return true;
            }
        }
        return false;
    }

    static void ScanMethodIl(
        MetadataReader reader,
        ReadOnlySpan<byte> il,
        string callerType,
        string callerMethod,
        DeterminismGuardOptions options,
        List<DeterminismViolation> violations)
    {
        int i = 0;
        string? constrainedType = null;
        while (i < il.Length)
        {
            byte op = il[i++];
            if (op == 0xFE)
            {
                if (i >= il.Length)
                {
                    break;
                }
                byte op2 = il[i++];
                switch (op2)
                {
                    case 0x06: // ldftn
                    case 0x07: // ldvirtftn
                        if (i + 4 <= il.Length)
                        {
                            int token = BinaryPrimitives.ReadInt32LittleEndian(il.Slice(i, 4));
                            CheckToken(reader, token, constrainedType, callerType, callerMethod, options, violations);
                        }
                        constrainedType = null;
                        i += 4;
                        break;
                    case 0x16: // constrained.
                        if (i + 4 <= il.Length)
                        {
                            int token = BinaryPrimitives.ReadInt32LittleEndian(il.Slice(i, 4));
                            constrainedType = ResolveTypeHandle(reader, MetadataTokens.EntityHandle(token));
                        }
                        i += 4;
                        break;
                    case 0x15: // initobj
                    case 0x1C: // sizeof
                        constrainedType = null;
                        i += 4;
                        break;
                    case 0x09:
                    case 0x0A:
                    case 0x0B:
                    case 0x0C:
                    case 0x0D:
                    case 0x0E:
                        constrainedType = null;
                        i += 2;
                        break;
                    case 0x12: // unaligned.
                    case 0x19: // no.
                        constrainedType = null;
                        i += 1;
                        break;
                    default:
                        constrainedType = null;
                        break;
                }
                continue;
            }

            switch (op)
            {
                // Call/constructor instructions carrying a MethodDef/MemberRef/MethodSpec token
                case 0x27: // jmp
                case 0x28: // call
                case 0x6F: // callvirt
                case 0x73: // newobj
                    if (i + 4 <= il.Length)
                    {
                        int token = BinaryPrimitives.ReadInt32LittleEndian(il.Slice(i, 4));
                        CheckToken(reader, token, constrainedType, callerType, callerMethod, options, violations);
                    }
                    constrainedType = null;
                    i += 4;
                    break;

                // Variable-length switch table
                case 0x45:
                    constrainedType = null;
                    if (i + 4 <= il.Length)
                    {
                        uint count = BinaryPrimitives.ReadUInt32LittleEndian(il.Slice(i, 4));
                        i += 4 + checked((int)(count * 4));
                    }
                    else
                    {
                        i = il.Length;
                    }
                    break;

                // 1-byte operand
                case 0x0E:
                case 0x0F:
                case 0x10:
                case 0x11:
                case 0x12:
                case 0x13:
                case 0x1F:
                case 0x2B:
                case 0x2C:
                case 0x2D:
                case 0x2E:
                case 0x2F:
                case 0x30:
                case 0x31:
                case 0x32:
                case 0x33:
                case 0x34:
                case 0x35:
                case 0x36:
                case 0x37:
                case 0xDE:
                    constrainedType = null;
                    i += 1;
                    break;

                // 8-byte operand
                case 0x21:
                case 0x23:
                    constrainedType = null;
                    i += 8;
                    break;

                // 4-byte operand (non-call)
                case 0x20:
                case 0x22:
                case 0x29:
                case 0x38:
                case 0x39:
                case 0x3A:
                case 0x3B:
                case 0x3C:
                case 0x3D:
                case 0x3E:
                case 0x3F:
                case 0x40:
                case 0x41:
                case 0x42:
                case 0x43:
                case 0x44:
                case 0x70:
                case 0x71:
                case 0x72:
                case 0x74:
                case 0x75:
                case 0x79:
                case 0x7B:
                case 0x7C:
                case 0x7D:
                case 0x7E:
                case 0x7F:
                case 0x80:
                case 0x81:
                case 0x8C:
                case 0x8D:
                case 0x8F:
                case 0xA3:
                case 0xA4:
                case 0xA5:
                case 0xC2:
                case 0xC6:
                case 0xD0:
                case 0xDD:
                    constrainedType = null;
                    i += 4;
                    break;

                default:
                    constrainedType = null;
                    break;
            }
        }
    }

    static void CheckToken(
        MetadataReader reader,
        int token,
        string? constrainedType,
        string callerType,
        string callerMethod,
        DeterminismGuardOptions options,
        List<DeterminismViolation> violations)
    {
        EntityHandle handle = MetadataTokens.EntityHandle(token);
        var (targetType, targetMember) = ResolveCallTarget(reader, handle);
        if (string.IsNullOrEmpty(targetType) || string.IsNullOrEmpty(targetMember))
        {
            return;
        }

        if (ClassifyViolation(targetType, targetMember, constrainedType, options, out var kind, out var suggestion))
        {
            violations.Add(new DeterminismViolation(callerType, callerMethod, targetType, targetMember, kind, suggestion));
        }
    }

    static (string TypeName, string MemberName) ResolveCallTarget(MetadataReader reader, EntityHandle handle)
    {
        if (handle.IsNil)
        {
            return ("", "");
        }

        if (handle.Kind == HandleKind.MethodSpecification)
        {
            MethodSpecification spec = reader.GetMethodSpecification((MethodSpecificationHandle)handle);
            handle = spec.Method;
        }

        switch (handle.Kind)
        {
            case HandleKind.MemberReference:
                {
                    MemberReference mr = reader.GetMemberReference((MemberReferenceHandle)handle);
                    string member = reader.GetString(mr.Name);
                    string type = ResolveTypeHandle(reader, mr.Parent);
                    return (type, member);
                }
            case HandleKind.MethodDefinition:
                {
                    MethodDefinition md = reader.GetMethodDefinition((MethodDefinitionHandle)handle);
                    string member = reader.GetString(md.Name);
                    string type = ResolveTypeHandle(reader, md.GetDeclaringType());
                    return (type, member);
                }
            default:
                return ("", "");
        }
    }

    static string ResolveTypeHandle(MetadataReader reader, EntityHandle handle)
    {
        switch (handle.Kind)
        {
            case HandleKind.TypeReference:
                {
                    TypeReference tr = reader.GetTypeReference((TypeReferenceHandle)handle);
                    string name = reader.GetString(tr.Name);
                    if (tr.ResolutionScope.Kind == HandleKind.TypeReference)
                    {
                        return ResolveTypeHandle(reader, tr.ResolutionScope) + "+" + name;
                    }
                    string ns = reader.GetString(tr.Namespace);
                    return string.IsNullOrEmpty(ns) ? name : ns + "." + name;
                }
            case HandleKind.TypeDefinition:
                {
                    TypeDefinition td = reader.GetTypeDefinition((TypeDefinitionHandle)handle);
                    string name = reader.GetString(td.Name);
                    if (td.IsNested)
                    {
                        return ResolveTypeHandle(reader, td.GetDeclaringType()) + "+" + name;
                    }
                    string ns = reader.GetString(td.Namespace);
                    return string.IsNullOrEmpty(ns) ? name : ns + "." + name;
                }
            case HandleKind.TypeSpecification:
                {
                    TypeSpecification ts = reader.GetTypeSpecification((TypeSpecificationHandle)handle);
                    BlobReader sig = reader.GetBlobReader(ts.Signature);
                    return ReadTypeSpecName(reader, ref sig);
                }
            default:
                return "";
        }
    }

    static string ReadTypeSpecName(MetadataReader reader, ref BlobReader sig)
    {
        if (sig.RemainingBytes == 0)
        {
            return "";
        }
        SignatureTypeCode code = sig.ReadSignatureTypeCode();
        switch (code)
        {
            case SignatureTypeCode.GenericTypeInstance:
                _ = sig.ReadSignatureTypeCode(); // Class or ValueType
                return ResolveTypeHandle(reader, sig.ReadTypeHandle());
            case SignatureTypeCode.TypeHandle:
                return ResolveTypeHandle(reader, sig.ReadTypeHandle());
            case SignatureTypeCode.Double:
                return "System.Double";
            case SignatureTypeCode.Single:
                return "System.Single";
            case SignatureTypeCode.String:
                return "System.String";
            default:
                return "";
        }
    }

    static bool ClassifyViolation(
        string targetType,
        string targetMember,
        string? constrainedType,
        DeterminismGuardOptions options,
        out DeterminismViolationKind kind,
        out string suggestion)
    {
        if (options.CheckPlatformMath)
        {
            if (PlatformMathTypes.Contains(targetType) && PlatformMathMethods.Contains(targetMember))
            {
                kind = DeterminismViolationKind.PlatformMath;
                suggestion = $"Use TrueStep.Math.DetMath.{targetMember} instead of {targetType}.{targetMember}.";
                return true;
            }
            if ((targetType == "System.Numerics.Vector2" || targetType == "System.Numerics.Vector3" || targetType == "System.Numerics.Vector4") &&
                (targetMember == "Sin" || targetMember == "Cos" || targetMember == "SinCos"))
            {
                kind = DeterminismViolationKind.PlatformMath;
                suggestion = "Use TrueStep.Math.DetMath or Vec2D/Vec2F instead of platform SIMD transcendentals.";
                return true;
            }
            if (targetType.StartsWith("System.Runtime.Intrinsics.", StringComparison.Ordinal) &&
                (targetMember.Contains("FusedMultiply", StringComparison.Ordinal) || targetMember.Contains("Reciprocal", StringComparison.Ordinal)))
            {
                kind = DeterminismViolationKind.PlatformMath;
                suggestion = "Avoid hardware-specific FMA or approximate reciprocal intrinsics in deterministic simulation code.";
                return true;
            }
        }

        if (options.CheckRng)
        {
            if (targetType == "System.Random" || targetType == "System.Security.Cryptography.RandomNumberGenerator")
            {
                kind = DeterminismViolationKind.NonDeterministicRng;
                suggestion = "Use TrueStep.Math.DetRng or DetRng32 seeded from the match seed.";
                return true;
            }
        }

        if (options.CheckWallClock)
        {
            if ((targetType == "System.DateTime" || targetType == "System.DateTimeOffset") && WallClockDateTimeMembers.Contains(targetMember))
            {
                kind = DeterminismViolationKind.WallClock;
                suggestion = "Use the simulation tick counter instead of wall-clock time.";
                return true;
            }
            if (targetType == "System.Environment" && WallClockEnvMembers.Contains(targetMember))
            {
                kind = DeterminismViolationKind.WallClock;
                suggestion = "Use the simulation tick counter instead of Environment.TickCount.";
                return true;
            }
            if (targetType == "System.Diagnostics.Stopwatch" || targetType == "System.TimeProvider")
            {
                kind = DeterminismViolationKind.WallClock;
                suggestion = "Do not read host timers inside deterministic simulation code.";
                return true;
            }
        }

        if (options.CheckRandomizedIdentity)
        {
            if (targetType == "System.Guid" && (targetMember == "NewGuid" || targetMember == "CreateVersion7"))
            {
                kind = DeterminismViolationKind.RandomizedIdentity;
                suggestion = "Allocate sequential deterministic IDs from the simulation instead of Guid.NewGuid().";
                return true;
            }
            if ((targetType == "System.String" && targetMember == "GetHashCode") ||
                (targetType == "System.Object" && targetMember == "GetHashCode" &&
                 (constrainedType is null || constrainedType == "System.String" || constrainedType == "System.Object")))
            {
                kind = DeterminismViolationKind.RandomizedIdentity;
                suggestion = "string/object.GetHashCode() is randomized per process in .NET; use StateHasher instead.";
                return true;
            }
            if (targetType == "System.HashCode")
            {
                kind = DeterminismViolationKind.RandomizedIdentity;
                suggestion = "System.HashCode uses a randomized per-process seed; use TrueStep.Math.StateHasher instead.";
                return true;
            }
        }

        if (options.CheckConcurrency)
        {
            if (targetType == "System.Threading.Tasks.Parallel" || targetType == "System.Threading.Thread")
            {
                kind = DeterminismViolationKind.Concurrency;
                suggestion = "Keep simulation steps single-threaded or aggregate results in deterministic index order.";
                return true;
            }
        }

        foreach (var rule in options.CustomRules)
        {
            if (targetType == rule.TargetType && (rule.TargetMember == "*" || targetMember == rule.TargetMember))
            {
                kind = DeterminismViolationKind.Custom;
                suggestion = rule.Suggestion;
                return true;
            }
        }

        kind = default;
        suggestion = "";
        return false;
    }
}
