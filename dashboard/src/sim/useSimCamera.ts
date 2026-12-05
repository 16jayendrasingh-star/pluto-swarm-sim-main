import { useEffect, useState } from 'react';

/** Info the adapter sends with each frame (header X-Camera-Info) or with a 503 (JSON body). */
export interface SimCameraInfo {
  topic?: string;
  frames?: number;
  width?: number;
  height?: number;
  sourceWidth?: number;
  sourceHeight?: number;
  ageS?: number;
  reason?: string;
}

export interface SimCameraState {
  url: string | null;
  info: SimCameraInfo | null;
  reason: string | null;
}

const FRAME_INTERVAL_MS = 200; // ~5 fps while watched
const RETRY_MS = 1000;

/**
 * Polls the simulation adapter's GET /api/camera.jpg (tag simcam) while `active` and the page is visible.
 * The adapter subscribes to the simulator's camera overlay only while these requests keep coming.
 */
export function useSimCamera(active: boolean, runKey?: string): SimCameraState {
  const [state, setState] = useState<SimCameraState>({ url: null, info: null, reason: null });

  useEffect(() => {
    if (!active) return;
    let stopped = false;
    let timer: ReturnType<typeof setTimeout> | undefined;
    const ctrl = new AbortController();

    const tick = async () => {
      if (stopped) return;
      if (document.visibilityState !== 'visible') {
        timer = setTimeout(tick, RETRY_MS);
        return;
      }
      let wait = FRAME_INTERVAL_MS;
      try {
        const res = await fetch('/api/camera.jpg', { cache: 'no-store', signal: ctrl.signal });
        if (res.ok) {
          let info: SimCameraInfo | null = null;
          try {
            info = JSON.parse(res.headers.get('X-Camera-Info') ?? 'null') as SimCameraInfo | null;
          } catch {
            info = null;
          }
          const url = URL.createObjectURL(await res.blob());
          if (stopped) {
            URL.revokeObjectURL(url);
            return;
          }
          setState((s) => {
            if (s.url) URL.revokeObjectURL(s.url);
            return { url, info, reason: null };
          });
        } else {
          let reason = `Camera not available (HTTP ${res.status}).`;
          try {
            const body = (await res.json()) as SimCameraInfo;
            if (body.reason) reason = body.reason;
          } catch {
            /* keep the generic reason */
          }
          if (stopped) return;
          // Keep the last frame on screen if there was one; just report why there is no new one.
          setState((s) => ({ ...s, reason }));
          wait = RETRY_MS;
        }
      } catch {
        if (stopped) return;
        setState((s) => ({ ...s, reason: 'Adapter not reachable.' }));
        wait = RETRY_MS;
      }
      if (!stopped) timer = setTimeout(tick, wait);
    };
    void tick();
    return () => {
      stopped = true;
      ctrl.abort();
      if (timer) clearTimeout(timer);
      // Run gone / adapter disconnected / unmount: drop the frame so a new run never shows the old picture.
      setState((s) => {
        if (s.url) URL.revokeObjectURL(s.url);
        return { url: null, info: null, reason: null };
      });
    };
  }, [active, runKey]); // a new run restarts polling and clears the old frame

  return state;
}
