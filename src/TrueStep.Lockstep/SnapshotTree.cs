using System.Collections;
using System.Globalization;
using System.IO.Compression;
using System.Text;
using TrueStep.Math;

namespace TrueStep.Lockstep;

/// <summary>
/// Engine-agnostic tagged binary codec for snapshots, replays, and desync dumps.
/// Preserves exact numeric types (int64 vs double vs float32), guards against nested stack-overflow attacks
/// (<see cref="MaxDepth"/>), validates collection lengths against remaining stream bytes before allocating,
/// and supports Brotli compression via <see cref="Pack"/> / <see cref="Unpack"/>.
/// </summary>
public static class SnapshotCodec
{
    const byte TagNull = 0;
    const byte TagFalse = 1;
    const byte TagTrue = 2;
    const byte TagInt64 = 3;
    const byte TagUInt64 = 4;
    const byte TagDouble = 5;
    const byte TagFloat = 6;
    const byte TagString = 7;
    const byte TagVec2D = 8;
    const byte TagVec2F = 9;
    const byte TagBytes = 10;
    const byte TagList = 11;
    const byte TagMapString = 12;
    const byte TagMapInt64 = 13;

    /// <summary>Maximum allowed nesting depth when decoding untrusted payloads.</summary>
    public const int MaxDepth = 128;

    /// <summary>Encodes a value tree into a compact binary buffer.</summary>
    public static byte[] Encode(object? value)
    {
        using var ms = new MemoryStream();
        using (var writer = new BinaryWriter(ms, Encoding.UTF8, leaveOpen: true))
        {
            WriteValue(writer, value, 0);
        }
        return ms.ToArray();
    }

    /// <summary>Decodes a binary buffer previously written by <see cref="Encode"/>.</summary>
    public static object? Decode(byte[] bytes) => Decode(bytes, 0, bytes.Length);

    /// <summary>Decodes a slice of <paramref name="bytes"/> previously written by <see cref="Encode"/>.</summary>
    public static object? Decode(byte[] bytes, int index, int count)
    {
        using var ms = new MemoryStream(bytes, index, count, writable: false);
        using var reader = new BinaryReader(ms, Encoding.UTF8);
        return ReadValue(reader, 0);
    }

    /// <summary>Encodes and Brotli-compresses a value tree.</summary>
    public static byte[] Pack(object? value, CompressionLevel level = CompressionLevel.Optimal)
    {
        byte[] raw = Encode(value);
        using var ms = new MemoryStream();
        using (var brotli = new BrotliStream(ms, level, leaveOpen: true))
        {
            brotli.Write(raw, 0, raw.Length);
        }
        return ms.ToArray();
    }

    /// <summary>Decompresses and decodes a Brotli-compressed payload with an optional decompressed size cap.</summary>
    public static object? Unpack(byte[] bytes, int maxUncompressedBytes = 64 * 1024 * 1024)
    {
        using var input = new MemoryStream(bytes, writable: false);
        using var brotli = new BrotliStream(input, CompressionMode.Decompress);
        using var output = new MemoryStream();
        byte[] chunk = new byte[16384];
        int total = 0;
        int read;
        while ((read = brotli.Read(chunk, 0, chunk.Length)) > 0)
        {
            total += read;
            if (total > maxUncompressedBytes)
            {
                throw new InvalidDataException($"SnapshotCodec: decompressed payload exceeds limit of {maxUncompressedBytes} bytes.");
            }
            output.Write(chunk, 0, read);
        }
        return Decode(output.GetBuffer(), 0, (int)output.Length);
    }

    static void WriteValue(BinaryWriter w, object? value, int depth)
    {
        if (depth > MaxDepth)
        {
            throw new InvalidOperationException($"SnapshotCodec: nesting exceeds MaxDepth ({MaxDepth}).");
        }

        switch (value)
        {
            case null:
                w.Write(TagNull);
                return;
            case bool b:
                w.Write(b ? TagTrue : TagFalse);
                return;
            case ulong ul:
                w.Write(TagUInt64);
                w.Write(ul);
                return;
            case long or int or short or sbyte or byte or ushort or uint:
                w.Write(TagInt64);
                w.Write(Convert.ToInt64(value, CultureInfo.InvariantCulture));
                return;
            case double d:
                w.Write(TagDouble);
                w.Write(BitConverter.DoubleToInt64Bits(d));
                return;
            case float f:
                w.Write(TagFloat);
                w.Write(BitConverter.SingleToInt32Bits(f));
                return;
            case string s:
                w.Write(TagString);
                w.Write(s);
                return;
            case Vec2D vd:
                w.Write(TagVec2D);
                w.Write(BitConverter.DoubleToInt64Bits(vd.X));
                w.Write(BitConverter.DoubleToInt64Bits(vd.Y));
                return;
            case Vec2F vf:
                w.Write(TagVec2F);
                w.Write(BitConverter.SingleToInt32Bits(vf.X));
                w.Write(BitConverter.SingleToInt32Bits(vf.Y));
                return;
            case byte[] bytes:
                w.Write(TagBytes);
                w.Write(bytes.Length);
                w.Write(bytes);
                return;
            case IDictionary<string, object?> strMap:
                w.Write(TagMapString);
                w.Write(strMap.Count);
                foreach (var kv in strMap)
                {
                    w.Write(kv.Key);
                    WriteValue(w, kv.Value, depth + 1);
                }
                return;
            case IDictionary<long, object?> longMap:
                w.Write(TagMapInt64);
                w.Write(longMap.Count);
                foreach (var kv in longMap)
                {
                    w.Write(kv.Key);
                    WriteValue(w, kv.Value, depth + 1);
                }
                return;
            case IList list:
                w.Write(TagList);
                w.Write(list.Count);
                for (int i = 0; i < list.Count; i++)
                {
                    WriteValue(w, list[i], depth + 1);
                }
                return;
            default:
                throw new InvalidOperationException($"SnapshotCodec: unsupported value type '{value.GetType().FullName}'.");
        }
    }

    static object? ReadValue(BinaryReader r, int depth)
    {
        if (depth > MaxDepth)
        {
            throw new InvalidDataException($"SnapshotCodec: payload nested deeper than {MaxDepth}.");
        }

        byte tag = r.ReadByte();
        switch (tag)
        {
            case TagNull:
                return null;
            case TagFalse:
                return false;
            case TagTrue:
                return true;
            case TagInt64:
                return r.ReadInt64();
            case TagUInt64:
                return r.ReadUInt64();
            case TagDouble:
                return BitConverter.Int64BitsToDouble(r.ReadInt64());
            case TagFloat:
                return BitConverter.Int32BitsToSingle(r.ReadInt32());
            case TagString:
                return r.ReadString();
            case TagVec2D:
                return new Vec2D(BitConverter.Int64BitsToDouble(r.ReadInt64()), BitConverter.Int64BitsToDouble(r.ReadInt64()));
            case TagVec2F:
                return new Vec2F(BitConverter.Int32BitsToSingle(r.ReadInt32()), BitConverter.Int32BitsToSingle(r.ReadInt32()));
            case TagBytes:
                {
                    int len = ReadBoundedCount(r, 1);
                    return r.ReadBytes(len);
                }
            case TagList:
                {
                    int count = ReadBoundedCount(r, 1);
                    var list = new List<object?>(count);
                    for (int i = 0; i < count; i++)
                    {
                        list.Add(ReadValue(r, depth + 1));
                    }
                    return list;
                }
            case TagMapString:
                {
                    int count = ReadBoundedCount(r, 2);
                    var dict = new Dictionary<string, object?>(count, StringComparer.Ordinal);
                    for (int i = 0; i < count; i++)
                    {
                        string key = r.ReadString();
                        dict[key] = ReadValue(r, depth + 1);
                    }
                    return dict;
                }
            case TagMapInt64:
                {
                    int count = ReadBoundedCount(r, 9);
                    var dict = new SortedDictionary<long, object?>();
                    for (int i = 0; i < count; i++)
                    {
                        long key = r.ReadInt64();
                        dict[key] = ReadValue(r, depth + 1);
                    }
                    return dict;
                }
            default:
                throw new InvalidDataException($"SnapshotCodec: unknown tag {tag}.");
        }
    }

    static int ReadBoundedCount(BinaryReader r, int minBytesPerEntry)
    {
        int n = r.ReadInt32();
        long remaining = r.BaseStream.Length - r.BaseStream.Position;
        if (n < 0 || (long)n * minBytesPerEntry > remaining)
        {
            throw new InvalidDataException($"SnapshotCodec: forged length {n} with only {remaining} bytes remaining.");
        }
        return n;
    }
}

/// <summary>One field-level difference discovered by <see cref="SnapshotDiff"/>.</summary>
/// <param name="Path">Dot/bracket path to the diverging field (e.g. <c>units[12].hp</c>).</param>
/// <param name="Left">Formatted value from the left snapshot.</param>
/// <param name="Right">Formatted value from the right snapshot.</param>
public sealed record SnapshotDifference(string Path, string Left, string Right)
{
    /// <inheritdoc />
    public override string ToString() => $"{Path}: left={Left} vs right={Right}";
}

/// <summary>
/// Recursive structural differ for snapshot trees (<see cref="SnapshotCodec"/>) and raw binary snapshots,
/// used to pinpoint the exact field that diverged between two lockstep peers' desync dumps.
/// </summary>
public static class SnapshotDiff
{
    /// <summary>Compares two structured snapshot trees and returns up to <paramref name="maxDifferences"/> field-level differences.</summary>
    public static IReadOnlyList<SnapshotDifference> Compare(object? left, object? right, int maxDifferences = 32)
    {
        var diffs = new List<SnapshotDifference>();
        CompareRecursive("$", left, right, diffs, maxDifferences);
        return diffs;
    }

    /// <summary>Compares two raw byte snapshots, reporting the first differing offset and length mismatch.</summary>
    public static IReadOnlyList<SnapshotDifference> CompareBytes(byte[] left, byte[] right, int maxDifferences = 8)
    {
        var diffs = new List<SnapshotDifference>();
        if (left.Length != right.Length)
        {
            diffs.Add(new SnapshotDifference("$.length", left.Length.ToString(CultureInfo.InvariantCulture), right.Length.ToString(CultureInfo.InvariantCulture)));
        }
        int min = DetMath.Min(left.Length, right.Length);
        for (int i = 0; i < min && diffs.Count < maxDifferences; i++)
        {
            if (left[i] != right[i])
            {
                diffs.Add(new SnapshotDifference($"$[{i}]", $"0x{left[i]:X2}", $"0x{right[i]:X2}"));
            }
        }
        return diffs;
    }

    static void CompareRecursive(string path, object? left, object? right, List<SnapshotDifference> diffs, int max)
    {
        if (diffs.Count >= max)
        {
            return;
        }
        if (left is null && right is null)
        {
            return;
        }
        if (left is null || right is null)
        {
            diffs.Add(new SnapshotDifference(path, Format(left), Format(right)));
            return;
        }

        if (left is IDictionary<string, object?> lm && right is IDictionary<string, object?> rm)
        {
            var keys = new SortedSet<string>(lm.Keys, StringComparer.Ordinal);
            keys.UnionWith(rm.Keys);
            foreach (string key in keys)
            {
                if (diffs.Count >= max)
                {
                    return;
                }
                bool hasL = lm.TryGetValue(key, out var lv);
                bool hasR = rm.TryGetValue(key, out var rv);
                string child = $"{path}.{key}";
                if (!hasL)
                {
                    diffs.Add(new SnapshotDifference(child, "<missing>", Format(rv)));
                }
                else if (!hasR)
                {
                    diffs.Add(new SnapshotDifference(child, Format(lv), "<missing>"));
                }
                else
                {
                    CompareRecursive(child, lv, rv, diffs, max);
                }
            }
            return;
        }

        if (left is IDictionary<long, object?> llm && right is IDictionary<long, object?> rlm)
        {
            var keys = new SortedSet<long>(llm.Keys);
            keys.UnionWith(rlm.Keys);
            foreach (long key in keys)
            {
                if (diffs.Count >= max)
                {
                    return;
                }
                bool hasL = llm.TryGetValue(key, out var lv);
                bool hasR = rlm.TryGetValue(key, out var rv);
                string child = $"{path}[{key}]";
                if (!hasL)
                {
                    diffs.Add(new SnapshotDifference(child, "<missing>", Format(rv)));
                }
                else if (!hasR)
                {
                    diffs.Add(new SnapshotDifference(child, Format(lv), "<missing>"));
                }
                else
                {
                    CompareRecursive(child, lv, rv, diffs, max);
                }
            }
            return;
        }

        if (left is IList ll && right is IList rl)
        {
            if (ll.Count != rl.Count)
            {
                diffs.Add(new SnapshotDifference($"{path}.Count", ll.Count.ToString(CultureInfo.InvariantCulture), rl.Count.ToString(CultureInfo.InvariantCulture)));
            }
            int min = DetMath.Min(ll.Count, rl.Count);
            for (int i = 0; i < min && diffs.Count < max; i++)
            {
                CompareRecursive($"{path}[{i}]", ll[i], rl[i], diffs, max);
            }
            return;
        }

        if (left is byte[] lb && right is byte[] rb)
        {
            if (!lb.AsSpan().SequenceEqual(rb))
            {
                int first = 0;
                int min = DetMath.Min(lb.Length, rb.Length);
                while (first < min && lb[first] == rb[first])
                {
                    first++;
                }
                diffs.Add(new SnapshotDifference(path, $"byte[{lb.Length}] (first diff @{first})", $"byte[{rb.Length}]"));
            }
            return;
        }

        if (left is double ld && right is double rd)
        {
            if (DetMath.CanonicalBits(ld) != DetMath.CanonicalBits(rd))
            {
                diffs.Add(new SnapshotDifference(path, Format(ld), Format(rd)));
            }
            return;
        }

        if (left is float lf && right is float rf)
        {
            if (DetMath.CanonicalBits(lf) != DetMath.CanonicalBits(rf))
            {
                diffs.Add(new SnapshotDifference(path, Format(lf), Format(rf)));
            }
            return;
        }

        if (!Equals(left, right))
        {
            diffs.Add(new SnapshotDifference(path, Format(left), Format(right)));
        }
    }

    static string Format(object? v) => v switch
    {
        null => "null",
        double d => string.Create(CultureInfo.InvariantCulture, $"{d:R} (0x{DetMath.CanonicalBits(d):X16})"),
        float f => string.Create(CultureInfo.InvariantCulture, $"{f:R} (0x{DetMath.CanonicalBits(f):X8})"),
        byte[] b => $"byte[{b.Length}]",
        IFormattable fmt => fmt.ToString(null, CultureInfo.InvariantCulture),
        _ => v.ToString() ?? "",
    };
}
