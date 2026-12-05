import { useRef } from 'react';
import { formatClock, humanCode, humanMessage } from '../format';
import { useClock, useClockState, useClockTimeQuantized } from '../playback/hooks';
import type { TelemetryModel } from '../telemetry/model';
import { droneColor } from '../theme';

/** Phases as bands, events as markers (drone colour + severity), on the same time axis as the charts. Click to jump. */
export function MissionTimeline({ model }: { model: TelemetryModel }) {
  const clock = useClock();
  const box = useRef<HTMLDivElement>(null);
  const t0 = model.tStart;
  const span = Math.max(1e-6, model.tEnd - t0);
  const pct = (v: number) => `${Math.min(100, Math.max(0, ((v - t0) / span) * 100))}%`;
  const seekAt = (clientX: number) => {
    const r = box.current?.getBoundingClientRect();
    if (!r) return;
    clock.seek(t0 + ((clientX - r.left) / r.width) * span);
  };
  const shown = model.events.filter((e) => e.code !== 'PHASE');

  return (
    <div className="timeline" aria-label="Mission timeline">
      <span className="timeline-label">Mission</span>
      <div className="timeline-track" ref={box} onClick={(e) => seekAt(e.clientX)} data-testid="timeline">
        {model.phases.map((p, i) => (
          <div
            key={`${p.t0}-${i}`}
            className={`tl-phase ph-${p.phase.toLowerCase()}`}
            style={{ left: pct(p.t0), width: `calc(${pct(p.t1)} - ${pct(p.t0)})` }}
            title={`${p.phase} ${formatClock(p.t0)}–${formatClock(p.t1)}`}
            data-phase={p.phase}
          >
            <span>{humanCode(p.phase)}</span>
          </div>
        ))}
        {shown.map((e, i) => {
          const di = e.droneId ? model.droneIds.indexOf(e.droneId) : -1;
          return (
            <button
              key={`${e.t}-${e.code}-${i}`}
              type="button"
              className={`tl-event sev-${e.severity}`}
              style={{ left: pct(e.t), ...(di >= 0 ? ({ '--drone': droneColor(di) } as React.CSSProperties) : {}) }}
              title={`${formatClock(e.t)} ${e.message}`}
              aria-label={`${formatClock(e.t)} ${e.message}`}
              data-code={e.code}
              onClick={(ev) => {
                ev.stopPropagation();
                clock.seek(e.t);
              }}
            >
              {di >= 0 && <span className="tl-drone" aria-hidden />}
            </button>
          );
        })}
        <TimelineCursor t0={t0} span={span} />
      </div>
    </div>
  );
}

/** Only the cursor follows the clock every frame (transform, no layout); the bands and events above stay put. */
function TimelineCursor({ t0, span }: { t0: number; span: number }) {
  const { t } = useClockState();
  const f = Math.min(1, Math.max(0, (t - t0) / span));
  return <div className="tl-cursor" style={{ transform: `translateX(${f * 100}%)` }} aria-hidden />;
}

/** Full event list of the run (newest last), click to jump. Re-renders at 4 Hz, not every frame. */
export function EventLog({ model }: { model: TelemetryModel }) {
  const clock = useClock();
  const t = useClockTimeQuantized(0.25);
  return (
    <div className="event-log">
      <h3>Mission log</h3>
      <ol data-testid="event-log">
        {model.events.map((e, i) => {
          const di = e.droneId ? model.droneIds.indexOf(e.droneId) : -1;
          return (
            <li key={`${e.t}-${i}`} className={`${e.severity}${e.t > t + 1e-6 ? ' is-future' : ''}`}>
              <button type="button" onClick={() => clock.seek(e.t)}>
                <span className="event-time">{formatClock(e.t)}</span>
                {di >= 0 && <span className="ev-drone" style={{ background: droneColor(di) }} aria-hidden />}
                <span className="event-code" title={e.code}>{humanCode(e.code)}</span>
                <span className="event-msg" title={e.message}>{humanMessage(e.message, e.code)}</span>
              </button>
            </li>
          );
        })}
        {model.events.length === 0 && <li className="events-empty">No events yet</li>}
      </ol>
    </div>
  );
}
