import { useEffect, useMemo, useState, useSyncExternalStore } from 'react';
import { snapshotAt } from './data/query';
import { getMissionSource } from './data/source';
import type { MissionRecording } from './data/types';
import { formatClock } from './format';
import { PlaybackClock } from './playback/clock';
import { ClockContext, useClockState } from './playback/hooks';
import { LiveDemo, type LiveMode } from './views/LiveDemo';
import { MissionSetup } from './views/MissionSetup';
import { FlightsView, type ReplayTarget } from './flights/FlightsView';
import { HwClient, hwSourceInfo, type HwSnapshot } from './hw/client';
import { SimClient, type SimSnapshot } from './sim/client';
import { sourceInfo } from './sim/fromLiveStore';
import { SimulationView } from './sim/SimulationView';

type TabId = 'simulation' | 'mission' | 'live' | 'flights';
const TABS: { id: TabId; label: string }[] = [
  { id: 'simulation', label: 'Simulation' },
  { id: 'mission', label: 'Mission Setup' },
  { id: 'live', label: 'Live Demo' },
  { id: 'flights', label: 'Previous Flights' },
];
const PREVIEW_START_S = 42;

function tabFromHash(): TabId {
  const h = window.location.hash.replace('#/', '').split('/')[0];
  return (TABS.find((t) => t.id === h)?.id ?? 'live') as TabId;
}

/** #/flights/<run folder>[?drone=D2&at=<epoch s>] opens that recorded flight (at that drone and time). */
function flightFromHash(): string | null {
  const m = window.location.hash.match(/^#\/flights\/([^?]+)/);
  return m ? decodeURIComponent(m[1]!) : null;
}

function replayTargetFromHash(): ReplayTarget | null {
  const m = window.location.hash.match(/^#\/flights\/[^?]+\?(.*)$/);
  if (!m) return null;
  const q = new URLSearchParams(m[1]);
  const at = q.get('at');
  return { drone: q.get('drone'), at: at === null || at === '' ? null : Number(at), key: window.location.hash };
}

function Logo() {
  return (
    <svg width="30" height="30" viewBox="0 0 30 30" aria-hidden>
      {[
        [8, 8],
        [22, 8],
        [8, 22],
        [22, 22],
      ].map(([cx, cy]) => (
        <circle key={`${cx}${cy}`} cx={cx} cy={cy} r="5.2" fill="none" stroke="#7fd6ec" strokeWidth="2.2" />
      ))}
      <rect x="12" y="12" width="6" height="6" rx="1.5" fill="#7fd6ec" />
    </svg>
  );
}

function HeaderMeta({ rec }: { rec: MissionRecording }) {
  const { t, duration } = useClockState();
  const m = rec.meta;
  return (
    <div className="header-meta">
      <span>{m.task === 'circle' ? 'Circle wave' : m.task}</span>
      <span>{m.droneIds.length} drones</span>
      <span>{m.perception}</span>
      <span className="tabular" data-testid="header-time">
        t = {formatClock(t)} / {formatClock(duration)}
      </span>
      <span className="source-pill" title={m.source.detail}>
        <span className="source-dot" aria-hidden />
        {m.source.label}
      </span>
    </div>
  );
}

function HwHeaderMeta({ snap, showTime }: { snap: HwSnapshot; showTime: boolean }) {
  const { t, duration } = useClockState();
  const src = hwSourceInfo(snap);
  const m = snap.status?.status.mission;
  return (
    <div className="header-meta">
      {m?.task && <span>{m.task}</span>}
      {m?.phase && <span>{m.phase}</span>}
      {showTime && (
        <span className="tabular" data-testid="header-time">
          t = {formatClock(t)} / {formatClock(duration)}
        </span>
      )}
      <span className="source-pill" title={src.detail} data-testid="hw-pill">
        <span className={`source-dot src-${src.kind}`} aria-hidden />
        {snap.connection === 'open' ? src.label : 'Hardware adapter offline'}
      </span>
    </div>
  );
}

function SimHeaderMeta({ snap }: { snap: SimSnapshot }) {
  const { t, duration } = useClockState();
  const run = snap.run;
  const src = sourceInfo(snap.adapter);
  return (
    <div className="header-meta">
      {run && <span>{run.config.formation === 'circle' ? 'Circle wave' : run.config.formation}</span>}
      {run && <span>{run.config.drones} drones</span>}
      <span className="tabular" data-testid="header-time">
        t = {formatClock(t)} / {formatClock(duration)}
      </span>
      <span className="source-pill" title={src.detail}>
        <span className={`source-dot src-${src.kind}`} aria-hidden />
        {snap.connection === 'open' ? src.label : 'Adapter offline'}
      </span>
    </div>
  );
}

export default function App() {
  const source = useMemo(() => getMissionSource(), []);
  const [rec, setRec] = useState<MissionRecording | null>(null);
  const [error, setError] = useState<string | null>(null);
  const [tab, setTab] = useState<TabId>(tabFromHash);
  const [selectedId, setSelectedId] = useState('D1');
  const [clock, setClock] = useState<PlaybackClock | null>(null);
  // Simulation tab: its own live clock and adapter client; connects on first visit, then keeps buffering.
  const [simClient] = useState(() => new SimClient());
  const [simClock] = useState(() => new PlaybackClock(0, 0, true));
  const simSnap = useSyncExternalStore(simClient.subscribe, simClient.getSnapshot);
  // Mission Setup, hardware Live Demo, Previous Flights: the READ-ONLY hardware adapter (separate from simClient)
  const [hwClient] = useState(() => new HwClient());
  const [hwClock] = useState(() => new PlaybackClock(0, 0, true));
  const hwSnap = useSyncExternalStore(hwClient.subscribe, hwClient.getSnapshot);
  const [liveChoice, setLiveChoice] = useState<LiveMode | null>(null);
  const liveMode: LiveMode = liveChoice ?? (hwSnap.connection === 'open' ? 'hardware' : 'sample');
  const [flightId, setFlightId] = useState<string | null>(flightFromHash);
  const [replayTarget, setReplayTarget] = useState<ReplayTarget | null>(replayTargetFromHash);

  useEffect(() => {
    let alive = true;
    source
      .load()
      .then((r) => {
        if (!alive) return;
        const c = new PlaybackClock(r.meta.durationS, Math.min(PREVIEW_START_S, r.meta.durationS));
        setRec(r);
        setSelectedId(r.meta.droneIds[0] ?? 'D1');
        setClock(c);
        c.play();
        if (import.meta.env.DEV) {
          // Dev-only handle for automated preview checks (not in production builds).
          (window as unknown as Record<string, unknown>).__plutoPreview = { clock: c, rec: r, snapshotAt };
        }
      })
      .catch((e: unknown) => alive && setError(String(e)));
    return () => {
      alive = false;
    };
  }, [source]);

  useEffect(() => () => clock?.dispose(), [clock]);

  useEffect(() => {
    if (tab === 'simulation') simClient.start();
  }, [tab, simClient]);
  useEffect(() => () => simClient.stopAll(), [simClient]);
  useEffect(() => {
    if (tab === 'mission' || tab === 'live' || tab === 'flights') hwClient.start();
  }, [tab, hwClient]);
  useEffect(() => () => hwClient.stopAll(), [hwClient]);
  useEffect(() => {
    if (import.meta.env.DEV) {
      // Dev-only handle for automated checks of the Simulation tab (not in production builds).
      (window as unknown as Record<string, unknown>).__plutoSim = { client: simClient, clock: simClock };
      (window as unknown as Record<string, unknown>).__plutoHw = { client: hwClient, clock: hwClock };
    }
  }, [simClient, simClock, hwClient, hwClock]);

  useEffect(() => {
    const onHash = () => {
      setTab(tabFromHash());
      setFlightId(flightFromHash());
      setReplayTarget(replayTargetFromHash());
    };
    window.addEventListener('hashchange', onHash);
    return () => window.removeEventListener('hashchange', onHash);
  }, []);

  // Space = play/pause, arrows = step 1 s (Live Demo sample preview only, not while typing in a control).
  useEffect(() => {
    if (!clock || tab !== 'live' || liveMode !== 'sample') return;
    const onKey = (e: KeyboardEvent) => {
      const el = e.target as HTMLElement;
      if (el.closest('input, select, textarea')) return;
      if (e.code === 'Space') {
        e.preventDefault();
        clock.toggle();
      } else if (e.key === 'ArrowRight') clock.seek(clock.getTime() + 1);
      else if (e.key === 'ArrowLeft') clock.seek(clock.getTime() - 1);
    };
    window.addEventListener('keydown', onKey);
    return () => window.removeEventListener('keydown', onKey);
  }, [clock, tab, liveMode]);

  // Leaving Live Demo (or its sample preview) pauses the preview.
  useEffect(() => {
    if (tab !== 'live' || liveMode !== 'sample') clock?.pause();
  }, [tab, clock, liveMode]);

  // Hardware Live Demo: Space = play/pause while browsing the buffer, L = back to live.
  useEffect(() => {
    if (tab !== 'live' || liveMode !== 'hardware') return;
    const onKey = (e: KeyboardEvent) => {
      const el = e.target as HTMLElement;
      if (el.closest('input, select, textarea, button')) return;
      if (e.code === 'Space' && !hwClock.getState().live) {
        e.preventDefault();
        hwClock.toggle();
      } else if (e.key === 'l' || e.key === 'L') hwClock.goLive();
    };
    window.addEventListener('keydown', onKey);
    return () => window.removeEventListener('keydown', onKey);
  }, [tab, liveMode, hwClock]);

  // Space = play/pause while browsing buffered simulator telemetry; L = back to live.
  useEffect(() => {
    if (tab !== 'simulation') return;
    const onKey = (e: KeyboardEvent) => {
      const el = e.target as HTMLElement;
      if (el.closest('input, select, textarea, button')) return;
      if (e.code === 'Space' && !simClock.getState().live) {
        e.preventDefault();
        simClock.toggle();
      } else if (e.key === 'l' || e.key === 'L') simClock.goLive();
    };
    window.addEventListener('keydown', onKey);
    return () => window.removeEventListener('keydown', onKey);
  }, [tab, simClock]);

  if (error) return <div className="app-message">Could not load mission data: {error}</div>;
  if (!rec || !clock) return <div className="app-message">Loading mission…</div>;

  return (
    <ClockContext.Provider value={tab === 'simulation' ? simClock : tab === 'live' && liveMode === 'hardware' ? hwClock : clock}>
      <div className="app">
        <header className="app-header">
          <div className="brand">
            <Logo />
            <span>Pluto Swarm</span>
          </div>
          <nav className="tabs" aria-label="Sections">
            {TABS.map((t) => (
              <a
                key={t.id}
                href={`#/${t.id}`}
                className={`tab${tab === t.id ? ' is-active' : ''}`}
                aria-current={tab === t.id ? 'page' : undefined}
              >
                {t.label}
              </a>
            ))}
          </nav>
          {tab === 'simulation' ? (
            <SimHeaderMeta snap={simSnap} />
          ) : tab === 'live' && liveMode === 'sample' ? (
            <HeaderMeta rec={rec} />
          ) : (
            <HwHeaderMeta snap={hwSnap} showTime={tab === 'live'} />
          )}
        </header>

        {tab === 'live' && (
          <LiveDemo
            rec={rec}
            selectedId={selectedId}
            onSelect={setSelectedId}
            mode={liveMode}
            onMode={setLiveChoice}
            hwSnap={hwSnap}
            hwClock={hwClock}
          />
        )}
        {tab === 'simulation' && (
          <SimulationView client={simClient} snap={simSnap} clock={simClock} selectedId={selectedId} onSelect={setSelectedId} />
        )}
        {tab === 'mission' && <MissionSetup client={hwClient} snap={hwSnap} />}
        {tab === 'flights' && (
          <FlightsView
            flightId={flightId}
            target={replayTarget}
            onOpen={(id) => {
              window.location.hash = id ? `#/flights/${encodeURIComponent(id)}` : '#/flights';
            }}
            selectedId={selectedId}
            onSelect={setSelectedId}
          />
        )}
      </div>
    </ClockContext.Provider>
  );
}
