namespace TrueStep.Lockstep.Hybrid;

/// <summary>
/// Pure deterministic movement/action step shared identically between a client's local hero prediction
/// and the host's authoritative hero simulation.
/// </summary>
/// <typeparam name="TInput">Per-tick local player input (e.g. move axis, aim angle, dash/attack flags).</typeparam>
/// <typeparam name="TState">Authoritative hero state (e.g. position, velocity, facing, cooldowns).</typeparam>
public interface IPredictedActorModel<in TInput, TState>
{
    /// <summary>Advances <paramref name="state"/> by one fixed tick of duration <paramref name="dt"/> under <paramref name="input"/>.</summary>
    TState Step(TState state, TInput input, double dt);
}

/// <summary>
/// Client-side prediction and authoritative reconciliation buffer for a local action-game hero.
/// Keeps local movement zero-latency (never waiting for the multi-tick RTS lockstep window) while
/// smoothly snapping and replaying unacknowledged inputs whenever the host corrects a prediction.
/// </summary>
/// <typeparam name="TInput">Player input sample for one tick.</typeparam>
/// <typeparam name="TState">Actor state produced by <see cref="IPredictedActorModel{TInput, TState}"/>.</typeparam>
public sealed class PredictedActorBuffer<TInput, TState>
{
    readonly IPredictedActorModel<TInput, TState> _model;
    readonly List<Entry> _history = new();
    readonly int _maxHistory;

    /// <summary>Latest locally predicted hero state (render this for zero-delay local feel).</summary>
    public TState CurrentState { get; private set; }

    /// <summary>Highest tick locally predicted.</summary>
    public long LastPredictedTick { get; private set; }

    /// <summary>Highest tick acknowledged by the host.</summary>
    public long LastAuthoritativeTick { get; private set; }

    /// <summary>Number of unacknowledged local inputs currently queued for replay.</summary>
    public int PendingInputCount => _history.Count;

    /// <summary>Total number of reconciliations that required rewinding and replaying inputs.</summary>
    public long ReconciliationCount { get; private set; }

    /// <summary>Creates a prediction buffer initialized at <paramref name="initialState"/> and <paramref name="initialTick"/>.</summary>
    public PredictedActorBuffer(
        IPredictedActorModel<TInput, TState> model,
        TState initialState,
        long initialTick = 0,
        int maxHistory = 128)
    {
        _model = model ?? throw new ArgumentNullException(nameof(model));
        if (maxHistory < 1) throw new ArgumentOutOfRangeException(nameof(maxHistory));
        CurrentState = initialState;
        LastPredictedTick = initialTick;
        LastAuthoritativeTick = initialTick;
        _maxHistory = maxHistory;
    }

    /// <summary>Resets prediction state directly to an authoritative snapshot (e.g. on spawn or mid-run rejoin).</summary>
    public void Reset(TState authoritativeState, long authoritativeTick)
    {
        _history.Clear();
        CurrentState = authoritativeState;
        LastPredictedTick = authoritativeTick;
        LastAuthoritativeTick = authoritativeTick;
    }

    /// <summary>
    /// Applies <paramref name="input"/> immediately to <see cref="CurrentState"/> for <paramref name="tick"/>
    /// and stores the input/result pair for later reconciliation against the host.
    /// </summary>
    public TState RecordAndPredict(long tick, TInput input, double dt)
    {
        TState next = _model.Step(CurrentState, input, dt);
        CurrentState = next;
        LastPredictedTick = tick;
        _history.Add(new Entry(tick, input, next));
        if (_history.Count > _maxHistory)
        {
            _history.RemoveAt(0);
        }
        return next;
    }

    /// <summary>
    /// Reconciles local prediction against the host's authoritative state at <paramref name="authoritativeTick"/>.
    /// Returns <see langword="true"/> if a mismatch occurred and unacknowledged inputs were replayed.
    /// </summary>
    public bool Reconcile(
        long authoritativeTick,
        TState authoritativeState,
        double dt,
        Func<TState, TState, bool> matches)
    {
        if (authoritativeTick < LastAuthoritativeTick)
        {
            return false; // stale/out-of-order authoritative frame
        }
        LastAuthoritativeTick = authoritativeTick;

        int matchIdx = -1;
        for (int i = 0; i < _history.Count; i++)
        {
            if (_history[i].Tick == authoritativeTick)
            {
                matchIdx = i;
                break;
            }
        }

        if (matchIdx >= 0)
        {
            TState predictedAtAuth = _history[matchIdx].PredictedState;
            // Drop every entry up to and including authoritativeTick
            _history.RemoveRange(0, matchIdx + 1);

            if (matches(predictedAtAuth, authoritativeState))
            {
                return false; // prediction was exact; zero snap!
            }
        }
        else
        {
            // Discard entries at or before authoritativeTick
            int dropCount = 0;
            while (dropCount < _history.Count && _history[dropCount].Tick <= authoritativeTick)
            {
                dropCount++;
            }
            if (dropCount > 0)
            {
                _history.RemoveRange(0, dropCount);
            }
        }

        // Rewind to host's authoritative state and replay all unacknowledged local inputs deterministically.
        ReconciliationCount++;
        TState state = authoritativeState;
        for (int i = 0; i < _history.Count; i++)
        {
            Entry e = _history[i];
            state = _model.Step(state, e.Input, dt);
            _history[i] = new Entry(e.Tick, e.Input, state);
        }
        CurrentState = state;
        return true;
    }

    readonly record struct Entry(long Tick, TInput Input, TState PredictedState);
}
