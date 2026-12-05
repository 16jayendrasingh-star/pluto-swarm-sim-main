import { useCallback, useEffect, useMemo, useState } from 'react';

/**
 * Mission Setup → Edit parameters (2026-12-05, tag dashparams).
 *
 * Talks to the SIMULATION adapter (run_adapter.py, /api/overrides). It writes only its own file
 * (src/swarm_v4/config/dashboard_overrides.yaml = mission.yaml + the changed values); mission.yaml and hardware.yaml
 * are never edited. Simulation runs from the dashboard use it automatically; a real flight only with params_file:=…
 * "Default" (per row) puts a value back to mission.yaml; "Reset all to default" deletes the file.
 */
interface Field {
  key: string;
  label: string;
  unit: string;
  min: number;
  max: number;
  step: number;
  group: string;
  note: string;
  default: number | null;
  value: number | null;
}
interface OverrideState {
  ok: boolean;
  file: string;
  fileAbs: string;
  active: boolean;
  fields: Field[];
  notes: string[];
  errors?: string[];
}

async function fetchState(): Promise<{ s?: OverrideState; err?: string }> {
  try {
    const r = await fetch('/api/overrides');
    const body = (await r.json()) as OverrideState;
    if (!r.ok || !body.ok) return { err: body.errors?.join('; ') || `HTTP ${r.status}` };
    return { s: body };
  } catch (e) {
    return { err: e instanceof Error ? e.message : String(e) };
  }
}

const fmt = (v: number | null | undefined) => (v === null || v === undefined ? '—' : String(+v.toFixed(4)));

export function ParamEditor({ onActiveChange }: { onActiveChange?: (active: boolean) => void }) {
  const [st, setSt] = useState<OverrideState | null>(null);
  const [loadError, setLoadError] = useState<string | null>(null);
  const [draft, setDraft] = useState<Record<string, string>>({});
  const [busy, setBusy] = useState(false);
  const [msg, setMsg] = useState<{ kind: 'ok' | 'err'; lines: string[] } | null>(null);
  const [task, setTask] = useState('line');
  const [drones, setDrones] = useState('4');

  const apply = useCallback(
    (s: OverrideState) => {
      setSt(s);
      setDraft(Object.fromEntries(s.fields.map((f) => [f.key, fmt(f.value ?? f.default)])));
      onActiveChange?.(s.active);
    },
    [onActiveChange],
  );

  const handleLoad = useCallback(
    (r: { s?: OverrideState; err?: string }) => {
      if (r.s) {
        setLoadError(null);
        apply(r.s);
      } else {
        setLoadError(
          `Parameters cannot be edited: the simulation adapter is not reachable (${r.err}). ` +
            'Start it: python3 dashboard/adapter/run_adapter.py',
        );
      }
    },
    [apply],
  );
  const load = useCallback(() => void fetchState().then(handleLoad), [handleLoad]);

  useEffect(() => {
    let alive = true;
    void fetchState().then((r) => {
      if (alive) handleLoad(r);
    });
    return () => {
      alive = false;
    };
  }, [handleLoad]);

  const changed = useMemo(() => {
    if (!st) return new Set<string>();
    return new Set(st.fields.filter((f) => draft[f.key] !== fmt(f.value ?? f.default)).map((f) => f.key));
  }, [st, draft]);

  const post = async (url: string, body: unknown, okText: string) => {
    setBusy(true);
    setMsg(null);
    try {
      const r = await fetch(url, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body) });
      const res = (await r.json()) as OverrideState;
      if (!r.ok || !res.ok) {
        setMsg({ kind: 'err', lines: res.errors ?? [`HTTP ${r.status}`] });
        return;
      }
      apply(res);
      setMsg({ kind: 'ok', lines: [okText, ...res.notes] });
    } catch (e) {
      setMsg({ kind: 'err', lines: [e instanceof Error ? e.message : String(e)] });
    } finally {
      setBusy(false);
    }
  };

  const save = () => {
    if (!st) return;
    const values: Record<string, number | null> = {};
    for (const f of st.fields) {
      const raw = (draft[f.key] ?? '').trim();
      values[f.key] = raw === '' ? null : Number(raw);
    }
    void post('/api/overrides', { values }, 'Saved. The next simulation run uses these values.');
  };

  const resetAll = () => {
    if (!window.confirm('Set every parameter back to its mission.yaml default (deletes the dashboard override file)?')) return;
    void post('/api/overrides/reset', {}, 'All parameters are back to the mission.yaml defaults.');
  };

  if (loadError) {
    return (
      <section className="panel setup-card" aria-labelledby="params-title">
        <h2 id="params-title" className="panel-title">Edit parameters</h2>
        <p className="warn-text" data-testid="params-error">{loadError}</p>
        <button type="button" className="ghost-btn" onClick={load}>Retry</button>
      </section>
    );
  }
  if (!st) return null;

  const groups = [...new Set(st.fields.map((f) => f.group))];
  const saved = st.fields.filter((f) => f.value !== null);
  const cmd = `ros2 launch swarm_v4 hardware_mission.launch.py drones:=${drones} task:=${task} params_file:=${st.fileAbs} dry_run:=false`;

  return (
    <section className="panel setup-card param-editor" aria-labelledby="params-title">
      <h2 id="params-title" className="panel-title">
        Edit parameters{' '}
        <span className={st.active ? 'param-badge is-active' : 'param-badge'} data-testid="params-active">
          {st.active ? `${saved.length} changed from mission.yaml` : 'all mission.yaml defaults'}
        </span>
        <button type="button" className="ghost-btn" onClick={resetAll} disabled={busy || (!st.active && changed.size === 0)} data-testid="params-reset-all">
          Reset all to default
        </button>
      </h2>
      <p className="muted small">
        Saved to <code>{st.file}</code> only (mission.yaml and hardware.yaml are never edited). Simulation runs started here use it
        automatically. A real flight uses it only with the command below.
      </p>
      <table className="setup-table param-table">
        <thead>
          <tr>
            <th>Parameter</th>
            <th>mission.yaml</th>
            <th>Value</th>
            <th>Range</th>
            <th aria-label="Default" />
          </tr>
        </thead>
        {groups.map((g) => (
          <tbody key={g}>
            <tr className="param-group">
              <th colSpan={5}>{g}</th>
            </tr>
            {st.fields
              .filter((f) => f.group === g)
              .map((f) => {
                const isSaved = f.value !== null;
                const isEdited = changed.has(f.key);
                const atDefault = draft[f.key] === fmt(f.default);
                return (
                  <tr key={f.key} className={isEdited ? 'is-edited' : isSaved ? 'is-saved' : ''}>
                    <td>
                      <label htmlFor={`p-${f.key}`}>{f.label}</label>
                      <div className="muted small">{f.note}</div>
                    </td>
                    <td className="num">{fmt(f.default)} {f.unit}</td>
                    <td>
                      <input
                        id={`p-${f.key}`}
                        className="param-input"
                        type="number"
                        inputMode="decimal"
                        min={f.min}
                        max={f.max}
                        step={f.step}
                        value={draft[f.key] ?? ''}
                        onChange={(ev) => setDraft((d) => ({ ...d, [f.key]: ev.target.value }))}
                        onKeyDown={(ev) => {
                          if (ev.key === 'Enter') save();
                        }}
                        data-testid={`param-${f.key}`}
                      />{' '}
                      {f.unit}
                      {isSaved && !isEdited && <span className="param-tag">changed</span>}
                      {isEdited && <span className="param-tag is-edited">not saved</span>}
                    </td>
                    <td className="muted small">
                      {f.min}–{f.max} {f.unit}
                    </td>
                    <td>
                      <button
                        type="button"
                        className="ghost-btn small-btn"
                        disabled={atDefault}
                        onClick={() => setDraft((d) => ({ ...d, [f.key]: fmt(f.default) }))}
                        title="Back to the mission.yaml value (press Save to apply)"
                      >
                        Default
                      </button>
                    </td>
                  </tr>
                );
              })}
          </tbody>
        ))}
      </table>
      <div className="param-actions">
        <button type="button" className="btn btn-start param-save" onClick={save} disabled={busy || changed.size === 0} data-testid="params-save">
          Save{changed.size ? ` (${changed.size})` : ''}
        </button>
        <button type="button" className="ghost-btn" onClick={() => st && apply(st)} disabled={busy || changed.size === 0}>
          Undo edits
        </button>
        <span className="muted small">Enter saves · values are checked with the same rules as the launch (wave speed/acceleration, ranges)</span>
      </div>
      {msg && (
        <div className={msg.kind === 'err' ? 'warn-text' : 'ok-text'} data-testid="params-msg" role="status">
          {msg.lines.map((l) => (
            <p key={l}>{l}</p>
          ))}
        </div>
      )}
      {st.active && (
        <div className="param-hw">
          <h3>Real flight with these values</h3>
          <p className="muted small">
            Without <code>params_file:=…</code> a hardware launch still uses mission.yaml. The tracker's start-spot guide also stays on
            mission.yaml (radius / spacing).{' '}
            <label>
              drones <input className="param-input short" value={drones} onChange={(e) => setDrones(e.target.value)} />
            </label>{' '}
            <label>
              task{' '}
              <select value={task} onChange={(e) => setTask(e.target.value)}>
                <option value="line">line</option>
                <option value="circle">circle</option>
              </select>
            </label>
          </p>
          <pre className="param-cmd" data-testid="params-cmd">{cmd}</pre>
          <button type="button" className="ghost-btn" onClick={() => void navigator.clipboard?.writeText(cmd)}>
            Copy command
          </button>
        </div>
      )}
    </section>
  );
}
