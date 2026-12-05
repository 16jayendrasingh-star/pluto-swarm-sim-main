export function formatClock(t: number): string {
  const s = Math.max(0, Math.floor(t + 1e-6));
  return `${String(Math.floor(s / 60)).padStart(2, '0')}:${String(s % 60).padStart(2, '0')}`;
}

export function formatAxisTime(t: number): string {
  const s = Math.round(t);
  return `${Math.floor(s / 60)}:${String(s % 60).padStart(2, '0')}`;
}

/** ALTITUDE_DEFICIT -> "Altitude deficit": plain words for status and fault codes (keep the code in a tooltip). */
const ACRONYMS = new Set(['rc', 'xy', 'acc', 'gcs', 'rtt', 'id', 'ok', 'imu', 'msp', 'ros', 'gps', 'cbs']);
export function humanCode(code: string): string {
  const words = code.replace(/_/g, ' ').toLowerCase().split(' ');
  const t = words.map((w) => (ACRONYMS.has(w) ? w.toUpperCase() : w)).join(' ');
  return t.charAt(0).toUpperCase() + t.slice(1);
}

/** toFixed without "-0.00". */
export function fixed(v: number, d: number): string {
  const s = v.toFixed(d);
  return Number(s) === 0 ? (0).toFixed(d) : s;
}

/** Event text in plain words: drops a leading repeat of the code ("Phase Phase WAVE" -> "Wave") and turns
 *  ENUM_CODES inside the message into words (ESTIMATOR_PREDICTED -> "Estimator predicted"). Keep the raw text in a title. */
export function humanMessage(message: string, code?: string): string {
  let m = message;
  if (code) {
    const lead = code.replace(/_/g, ' ');
    if (m.toLowerCase().startsWith(lead.toLowerCase() + ' ')) m = m.slice(lead.length + 1);
  }
  m = m.replace(/\b[A-Z][A-Z0-9]*(?:_[A-Z0-9]+)+\b|\b[A-Z]{4,}\b/g, (w) => humanCode(w));
  return m.charAt(0).toUpperCase() + m.slice(1);
}
