# TrueStep

**Cross-platform deterministic simulation toolkit for .NET games.**

[![CI](https://github.com/dashw00d/TrueStep/actions/workflows/ci.yml/badge.svg)](https://github.com/dashw00d/TrueStep/actions/workflows/ci.yml)
[![Cross-Platform Determinism](https://github.com/dashw00d/TrueStep/actions/workflows/determinism.yml/badge.svg)](https://github.com/dashw00d/TrueStep/actions/workflows/determinism.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

TrueStep extracts three production-tested systems into zero-dependency pure .NET (`net8.0` + `net10.0`) libraries that work in **Godot C#**, **Unity**, **MonoGame**, **Stride**, or headless dedicated servers:

1. **`TrueStep.Math` — Cross-platform bit-exact IEEE-754 floating-point math + IL purity verification.**
   Keep writing normal `double` / `float` gameplay math instead of wrestling with fixed-point `i32` overflow, while staying **bit-identical** across Linux x64, Windows x64, and macOS ARM64.
2. **`TrueStep.Lockstep` — Classic lockstep, desync forensics, and client-predicted Hybrid Action/Horde lockstep.**
   Tick command batching, drop-to-AI and rejoin scheduling, mid-run snapshot `Resume(...)`, rolling state-hash verification, periodic checkpoints with replay self-checks, structured snapshot field diffs — plus an action-game hybrid mode where local heroes stay client-predicted (zero lockstep lag) while 50,000 deterministic enemies stay synchronized at **~2 KiB/s**.
3. **`TrueStep.Nav` — Deterministic 2D clearance-field navigation & multi-target flow fields.**
   A single shared 0.5 m clearance grid (`Land[]`, `Built[]`, `Region[]`, `Water[]`) answers exact passability for **any agent radius** (`Room(cell, team) >= radius`), stamps dynamic buildings order-independently, runs Lazy Theta* with exact distance-field string pulling and hopeless-search early exit, and builds multi-target flow fields for massive hordes.

---

## Packages & Architecture

All core libraries target `net8.0;net10.0` with **zero third-party NuGet dependencies**:

| Project | Purpose | Dependencies |
|---|---|---|
| [`src/TrueStep.Math`](src/TrueStep.Math) | `DetMath` (FreeBSD `msun`/`fdlibm` port), `DetRng` / `DetRng32`, `StateHasher`, `Vec2D` / `Vec2F`, `DeterminismGuard` IL purity verifier | None (BCL only) |
| [`src/TrueStep.Lockstep`](src/TrueStep.Lockstep) | `LockstepSession<T>`, `DesyncRecorder<T>`, `SnapshotCodec`, `SnapshotDiff`, `LoopbackNetwork<T>`, and `Hybrid/` (`PredictedActorBuffer`, `HybridHost`, `HybridClient`) | `TrueStep.Math` |
| [`src/TrueStep.Nav`](src/TrueStep.Nav) | `ClearanceGrid`, `ClearanceNavigator` (Lazy Theta*, `Taut`, `Hope` early exit), `ClearanceFlowField`, `ProceduralClearanceSource` | `TrueStep.Math` |
| [`tools/TrueStep.Probe`](tools/TrueStep.Probe) | Cross-OS/CPU determinism probe CLI (10,551 `DetMath` bit-exact cases + nav + flow field + lockstep digest) | All core libs |
| [`samples/TrueStep.Samples.HybridHorde`](samples/TrueStep.Samples.HybridHorde) | Runnable 4-hero co-op horde benchmark (1,000 → 50,000 enemies), mid-run rejoin, and desync forensics demo | All core libs |

---

## 1. `TrueStep.Math` — Bit-Exact Float Math & IL Purity Guard

`System.Math` transcendentals delegate to the host OS C library (`glibc` on Linux, UCRT on Windows, `libSystem` on macOS), which can disagree in the last bit—and a single last-bit difference causes lockstep desyncs.

`DetMath` is a line-for-line C# port of FreeBSD's `msun` / Sun's `fdlibm` (`Sin`, `Cos`, `SinCos`, `Tan`, `Atan`, `Atan2`, `Asin`, `Acos`, `Exp`, `Expm1`, `Log`, `Log2`, `Log10`, `Pow`, `Tanh`, `Sinh`, `Cosh`, `Scalbn`, `Floor`), using only IEEE-754 `+ - * / sqrt` and double bit operations—**no FMA, no C-library calls**. On IEEE-754's hardest range-reduction test case (`6381956970095103 * 2^797`), `DetMath.Cos` hits **0 ULP** against a 400-digit reference.

```csharp
using TrueStep.Math;

// Bit-exact across Linux x64, Windows x64, macOS ARM64, Debug & Release
var (sin, cos) = DetMath.SinCos(angle);
double heading = DetMath.Atan2(dy, dx);
double falloff = DetMath.Exp(-dist * 0.25);

// Serializable xoshiro256** RNG with independent named streams
var rng = new DetRng(matchSeed);
var lootRng = rng.Fork("loot");

// Allocation-free 64-bit state hasher (canonicalizes NaN payloads and -0.0)
var hasher = new StateHasher();
hasher.Add(tick);
rng.HashInto(ref hasher);
hasher.Add(position); // Vec2D / Vec2F
ulong hash = hasher.Value;
```

### Automated IL Determinism Purity Guard (`DeterminismGuard`)

Catch accidental `Math.Sin`, `MathF.Pow`, `Math.FusedMultiplyAdd`, `System.Random`, `DateTime.UtcNow`, `Environment.TickCount64`, `Guid.NewGuid`, or process-randomized `string.GetHashCode()` calls **at test time** by scanning your compiled simulation assembly's CIL metadata:

```csharp
[Fact]
public void SimulationAssemblyIsDeterministic()
{
    DeterminismGuard.AssertPure(typeof(MyGameSim).Assembly);
}
```

Diagnostics or I/O helpers that never touch simulation state can opt out explicitly with `[AllowNonDeterministic("reason")]`.

---

## 2. `TrueStep.Lockstep` — Lockstep, Desync Forensics & Hybrid Horde Mode

### Classic Peer-to-Peer / Host-Relayed Lockstep

`LockstepSession<TCommand>` manages tick-delayed command batching (`PreStep`, `Ready`, `WaitingOn`, `Apply`, `AfterStep`), spectators, rolling state-hash verification, host-scheduled drops to AI and seamless rejoins (`ScheduleDrop` / `ScheduleRejoin`), and mid-run snapshot `Resume(...)`.

When any two peers' hashes diverge, `DesyncRecorder<TCommand>` replays from the newest checkpoint before `DesyncTick` to produce a self-contained Brotli-compressed `.tsdump` artifact containing:
- The pre-desync checkpoint snapshot and every tick's canonical inputs up to `DesyncTick`,
- A **`SelfCheckResult`** proving whether the local machine reproduced its own live hash (immediately separating local non-determinism from cross-peer/input divergence),
- Recursive field-level diffs via **`SnapshotDiff.Compare(...)`** naming the exact diverging field (e.g., `$.units[1].hp`).

### Action-Game / Horde Hybrid Lockstep (`TrueStep.Lockstep.Hybrid`)

Pure RTS lockstep forces every local move input through a multi-tick delay (e.g. 150 ms). In action co-op / horde-survivor games:

1. **Local heroes stay client-predicted** via `PredictedActorBuffer<TInput, TState>` (zero-delay local control with deterministic rewind-and-replay reconciliation if the host corrects a position).
2. **Authoritative hero states + spawns + hits + barricade events** are packed into a compact `HybridTickFrame` (~107 bytes/tick for 4 heroes) by `HybridHost` and fed into every peer's deterministic horde simulation via `HybridClient`.
3. **Enemy positions never cross the wire**—so bandwidth stays completely flat regardless of horde size.

#### Measured Benchmark (`TrueStep.Samples.HybridHorde`)

4 co-op client-predicted heroes, 20 Hz tick, 80 m × 80 m cliff/ramp/boulder/barricade arena with multi-target clearance flow field (Linux x64, .NET 10 Release):

| Live Enemies | Avg Wire Bytes / Tick | Peak Frame | Wire Bandwidth | Host Sim Time / Tick | Host vs Client Hash |
|---:|---:|---:|---:|---:|---|
| **1,000** | 107.2 B | 139 B | **2.09 KiB/s** | 3.28 ms | BIT-EXACT |
| **10,000** | 107.2 B | 139 B | **2.09 KiB/s** | 2.49 ms | BIT-EXACT |
| **50,000** | 107.2 B | 139 B | **2.09 KiB/s** | 2.85 ms | BIT-EXACT |

---

## 3. `TrueStep.Nav` — Clearance-Field Navigation & Multi-Target Flow Fields

Instead of baking separate navmeshes per agent radius, `ClearanceGrid` stores signed clearance (metres to the nearest impassable cliff, ramp wall, boulder, or dynamic building) in four flat per-cell arrays (`Land[]`, `Built[]`, `Region[]`, `Water[]`).

- **Arbitrary agent radius from one grid:** A body of radius `r` stands anywhere `Room(cell, team) >= r`. Small enemies squeeze through narrow alleys while large bosses automatically route through wide ramps.
- **Order-independent dynamic buildings:** `SyncObstacles(...)` re-evaluates only dirty cells against nearby standing footprints; `ForgetDynamicObstacles()` guarantees snapshot restores and rollbacks produce bit-identical grids.
- **Smooth boundary-hugging paths (`ClearanceNavigator`):** Combines precomputed per-radius reachability (`Joined`), optional hierarchical `IRegionGraph` corridors, Lazy Theta* weighted A* with deterministic cell-index tie-breaking, sphere-traced exact distance-field raymarching (`ExactRoom` / `PieceRoom`), and `Taut` string pulling—no grid staircases.
- **Hopeless-search early exit (`Hope`):** Detects goals sealed off by cliffs or dynamic building rings via a cheap reverse BFS and exits early while returning the **bit-identical** nearest-reachable path and `Opened` budget as a full flood.
- **Multi-target clearance flow fields (`ClearanceFlowField`):** Deterministic multi-source Dijkstra integration toward 1–N targets (e.g. 1–4 co-op heroes) for O(1) per-enemy steering across tens of thousands of horde units.

```csharp
using TrueStep.Math;
using TrueStep.Nav;

var terrain = new ProceduralClearanceSource(0, 0, 60, 50)
    .AddCliffWithRamp(new Vec2D(0, 25), new Vec2D(60, 25), rampT: 0.75, rampWidth: 6.0)
    .AddCircle(new Vec2D(20, 12), radius: 2.5);

var grid = new ClearanceGrid(terrain);
var nav = new ClearanceNavigator(grid);
nav.Prepare();

// Dynamic building footprints update only dirty cells deterministically
var buildings = new[] { new DynamicObstacle(id: 1, new Vec2D(30, 18), radius: 2.2) };

// Any-angle path for a specific unit radius
List<Vec2D> bossPath = nav.FindPath(start, goal, radius: 1.35, obstacles: buildings);

// Or rebuild one shared flow field for 50,000 horde enemies chasing 4 heroes
var flow = new ClearanceFlowField(grid);
flow.Rebuild(heroPositions, radius: 0.35, obstacles: buildings);
Vec2D steer = flow.SampleDirection(enemyPos); // O(1), zero allocations
```

---

## Quick Start

```bash
# Build all libraries (net8.0 + net10.0), tools, sample, and tests
dotnet build TrueStep.sln -c Release

# Run the full xUnit suite (DetMath golden, IL purity guard, lockstep, hybrid, clearance nav & flow fields)
dotnet test TrueStep.sln -c Release

# Run the 1,000 -> 50,000 enemy hybrid horde benchmark + rejoin & desync demo
dotnet run --project samples/TrueStep.Samples.HybridHorde -c Release

# Run the cross-platform determinism probe (writes canonical digest)
dotnet run --project tools/TrueStep.Probe -c Release -- run --out=det/local.txt
```

---

## Cross-Platform Determinism CI

[`.github/workflows/determinism.yml`](.github/workflows/determinism.yml) runs `TrueStep.Probe` on **`ubuntu-latest` (Linux x64)**, **`windows-latest` (Windows x64)**, and **`macos-latest` (macOS ARM64)**—verifying both Debug vs Release parity on each OS and byte-for-byte identity across all three platforms via `cmp`.

---

## License & Attributions

- **TrueStep**: [MIT License](LICENSE).
- **`DetMath.cs`**: Direct C# port of FreeBSD `msun` / Sun Microsystems `fdlibm` (permissive SunPro notice preserved in [`src/TrueStep.Math/DetMath.cs`](src/TrueStep.Math/DetMath.cs) and [`THIRD_PARTY_NOTICES.md`](THIRD_PARTY_NOTICES.md)).
