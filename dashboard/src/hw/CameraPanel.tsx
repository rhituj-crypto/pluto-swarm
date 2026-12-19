import { useEffect, useRef, useState } from 'react';
import { getJson, HW_STALE_S, type HwSnapshot } from './client';

/**
 * Camera video for the hardware Live Demo. Video availability is shown apart from tracking health: tracking runs on
 * the existing ROS path whether or not anybody watches.
 *   RGB webcam (vision:=browser): newest detection overlay of the port 8080 service, relayed read-only by the adapter
 *     (/hw/camera/webcam/overlay.jpg; the service sends no CORS headers). Its POST /control is never used.
 *   Native D455F: the tracker's own opt-in preview (--preview-port), loaded straight from the tracker as MJPEG.
 *     Opening it starts encoding in the tracker's preview thread; closing (or leaving the tab) ends the stream.
 */
type Source = 'auto' | 'webcam' | 'd455';

interface TrackerPreviewStatus {
  viewers?: { color: number; depth: number };
  encodeFps?: number;
  annotated?: boolean;
  depthAvailable?: boolean | null;
  cameraHealth?: string;
  error?: string | null;
  unreachable?: boolean;
}

interface WebcamStatus {
  [k: string]: unknown;
  unreachable?: boolean;
  error?: string;
}

function usePoll<T>(url: string | null, ms: number) {
  const [res, setRes] = useState<{ ok: boolean; status: number; body: T | null; at: number } | null>(null);
  useEffect(() => {
    if (!url) return;
    let alive = true;
    const run = async () => {
      const r = await getJson<T>(url);
      if (alive) setRes({ ...r, at: Date.now() });
    };
    void run();
    const id = window.setInterval(run, ms);
    return () => {
      alive = false;
      window.clearInterval(id);
    };
  }, [url, ms]);
  return url ? res : null;
}

function WebcamVideo() {
  const status = usePoll<WebcamStatus>('/hw/camera/webcam/status', 2000);
  const [img, setImg] = useState<string | null>(null);
  const [note, setNote] = useState('Waiting for the first overlay frame…');
  const last = useRef<string | null>(null);
  useEffect(() => {
    let alive = true;
    const tick = async () => {
      try {
        const r = await fetch('/hw/camera/webcam/overlay.jpg', { cache: 'no-store' });
        if (!alive) return;
        if (r.status === 204) setNote('Webcam service reachable, no detection overlay yet (204).');
        else if (r.ok) {
          const url = URL.createObjectURL(await r.blob());
          if (last.current) URL.revokeObjectURL(last.current);
          last.current = url;
          setImg(url);
        } else setNote(`Overlay not available (HTTP ${r.status}).`);
      } catch (e) {
        if (alive) setNote(`Overlay not available (${String(e)}).`);
      }
    };
    void tick();
    const id = window.setInterval(tick, 500);
    return () => {
      alive = false;
      window.clearInterval(id);
      if (last.current) URL.revokeObjectURL(last.current);
    };
  }, []);
  const reachable = status?.ok ?? null;
  return (
    <>
      <p className={`video-state ${reachable ? 'ok-text' : 'warn-text'}`} data-testid="video-state">
        Video:{' '}
        {reachable === null
          ? 'checking the webcam service…'
          : reachable
            ? img
              ? 'available (webcam overlay, port 8080)'
              : 'webcam service up, no frame yet'
            : `unavailable: ${status?.body?.error ?? 'webcam service on port 8080 not reachable'}`}
      </p>
      {img ? (
        <figure className="camera-frame">
          <img src={img} alt="Webcam detection overlay" data-testid="video-img" />
          <figcaption>Newest detection overlay · refreshed twice a second</figcaption>
        </figure>
      ) : (
        <div className="camera-frame camera-empty" role="status">
          <span>{reachable === false ? 'Start the hardware launch with vision:=browser (webcam service on 8080).' : note}</span>
        </div>
      )}
    </>
  );
}

/** MJPEG <img> that really closes its stream: browsers may keep a multipart request open after the element is
 *  removed, so the source is cleared first (the tracker then sees the viewer leave). */
function MjpegImg({ src, alt, onError }: { src: string; alt: string; onError: () => void }) {
  const ref = useRef<HTMLImageElement>(null);
  useEffect(() => {
    const img = ref.current;
    if (!img) return;
    img.src = src;
    return () => {
      img.removeAttribute('src');
      img.src = 'data:,';
    };
  }, [src]);
  return <img ref={ref} alt={alt} onError={(e) => (e.currentTarget.src.startsWith('data:') ? undefined : onError())} data-testid="video-img" />;
}

function D455Video({ baseUrl }: { baseUrl: string }) {
  const [open, setOpen] = useState(false);
  const [view, setView] = useState<'color' | 'depth'>('color');
  const [broken, setBroken] = useState(false);
  const st = usePoll<TrackerPreviewStatus>('/hw/camera/tracker/status', 2000);
  const reachable = st ? st.ok : null;
  const s = st?.body;
  const state = reachable === null
    ? 'checking the tracker preview…'
    : !reachable
      ? `unavailable: tracker preview not running at ${baseUrl} (start the tracker with --preview-port 8092)`
      : s?.error
        ? `preview stopped: ${s.error}`
        : `available · ${s?.annotated ? 'annotated colour' : 'raw colour + marker outlines'}${s?.depthAvailable === false ? ' · no depth' : ''}${open ? ` · ${s?.encodeFps ?? 0} fps` : ''}`;
  return (
    <>
      <p className={`video-state ${reachable && !s?.error ? 'ok-text' : 'warn-text'}`} data-testid="video-state">
        Video: {state}
      </p>
      <div className="video-controls">
        <button type="button" className="ghost-btn" onClick={() => { setOpen(!open); setBroken(false); }} disabled={!reachable} data-testid="preview-toggle">
          {open ? 'Close RGB-D preview' : 'Open RGB-D preview'}
        </button>
        {open && (
          <span className="seg" role="group" aria-label="Preview stream">
            <button type="button" aria-pressed={view === 'color'} onClick={() => setView('color')}>Colour</button>
            <button type="button" aria-pressed={view === 'depth'} onClick={() => setView('depth')} disabled={s?.depthAvailable === false}>Depth</button>
          </span>
        )}
      </div>
      {open && !broken ? (
        <figure className="camera-frame">
          <MjpegImg
            key={view}
            src={`${baseUrl}/preview/${view}.mjpg`}
            alt={view === 'color' ? 'D455F annotated colour preview' : 'D455F depth preview'}
            onError={() => setBroken(true)}
          />
          <figcaption>Tracker preview ({view}) · closing it leaves tracking running</figcaption>
        </figure>
      ) : (
        <div className="camera-frame camera-empty" role="status">
          <span>{broken ? 'The preview stream ended or could not be opened.' : 'Preview closed. Tracking does not depend on it.'}</span>
        </div>
      )}
    </>
  );
}

export function CameraPanel({ snap }: { snap: HwSnapshot }) {
  const [src, setSrc] = useState<Source>('auto');
  const setup = snap.setup && snap.setup.ok ? snap.setup : null;
  const fileMode = setup?.effective.camera.mode ?? null;
  const mode: 'webcam' | 'd455' = src !== 'auto' ? src : fileMode === 'webcam' ? 'webcam' : 'd455';
  const perc = snap.status?.status.perception;
  const percAge = snap.status?.ages.perception;
  const tracking =
    percAge === undefined
      ? { text: 'no perception status received', cls: 'muted' }
      : percAge > HW_STALE_S
        ? { text: `perception status stale (${percAge.toFixed(0)} s)`, cls: 'warn-text' }
        : perc?.ready
          ? { text: `ready · ${perc.source ?? ''} · ${perc.frames ?? 0} frames${perc.latencyMsMean ? ` · ${perc.latencyMsMean} ms` : ''}`, cls: 'ok-text' }
          : { text: `not ready: ${perc?.reason ?? perc?.error ?? 'no reason given'}`, cls: 'warn-text' };
  return (
    <section className="camera-panel" aria-label="Camera">
      <header>
        <span className="camera-title">Camera</span>
        <label className="camera-src">
          <span className="visually-hidden">Video source</span>
          <select value={src} onChange={(e) => setSrc(e.target.value as Source)} data-testid="video-source">
            <option value="auto">{fileMode ? `Auto (${fileMode === 'webcam' ? 'RGB webcam' : 'D455F RGB-D'})` : 'Auto'}</option>
            <option value="webcam">RGB webcam (8080)</option>
            <option value="d455">D455F RGB-D (tracker preview)</option>
          </select>
        </label>
      </header>
      <p className={`tracking-state ${tracking.cls}`} data-testid="tracking-state">
        Tracking: {tracking.text}
      </p>
      {mode === 'webcam' ? <WebcamVideo /> : <D455Video baseUrl={snap.adapter?.camera.trackerPreviewUrl ?? 'http://127.0.0.1:8092'} />}
    </section>
  );
}
