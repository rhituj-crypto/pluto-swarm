/**
 * Shared preview clock. One timestamp drives the arena, charts, readout and scrubber.
 * Kept outside React so the 3D scene can read it every frame without re-rendering.
 *
 * Two uses:
 *  - recorded data (Live Demo): fixed duration, play / pause / seek.
 *  - streamed data (Simulation): the duration grows with the buffer. While `live` is true the clock
 *    follows the newest sample; any seek into the past switches to browsing the buffer until
 *    `goLive()` is called.
 */
export type ClockListener = () => void;

export interface ClockState {
  t: number;
  playing: boolean;
  rate: number;
  duration: number;
  /** Following the newest streamed sample (only meaningful for streamed data). */
  live: boolean;
}

export class PlaybackClock {
  private state: ClockState;
  private listeners = new Set<ClockListener>();
  private raf = 0;
  private last = 0;

  constructor(duration: number, startT = 0, live = false) {
    this.state = { t: startT, playing: false, rate: 1, duration, live };
  }

  getState = (): ClockState => this.state;
  getTime = (): number => this.state.t;

  subscribe = (fn: ClockListener): (() => void) => {
    this.listeners.add(fn);
    return () => this.listeners.delete(fn);
  };

  private set(patch: Partial<ClockState>) {
    this.state = { ...this.state, ...patch };
    this.listeners.forEach((fn) => fn());
  }

  play = () => {
    if (this.state.playing || this.state.live) return;
    const t = this.state.t >= this.state.duration ? 0 : this.state.t;
    this.set({ playing: true, t });
    this.last = performance.now();
    this.raf = requestAnimationFrame(this.tick);
  };

  pause = () => {
    cancelAnimationFrame(this.raf);
    if (this.state.playing) this.set({ playing: false });
  };

  toggle = () => (this.state.playing ? this.pause() : this.play());

  /** Seeking leaves live-follow mode (unless it lands on the newest sample). */
  seek = (t: number) => {
    const c = Math.min(this.state.duration, Math.max(0, t));
    const live = this.state.live && c >= this.state.duration - 1e-6;
    if (!live) cancelAnimationFrame(this.raf);
    this.set({ t: c, live, playing: live ? false : this.state.playing });
    if (this.state.playing) {
      this.last = performance.now();
      this.raf = requestAnimationFrame(this.tick);
    }
  };

  setRate = (rate: number) => this.set({ rate });

  /** Streamed data grew (or a new run started): extend the axis; a live clock jumps to the newest sample. */
  setDuration = (duration: number) => {
    const d = Math.max(0, duration);
    if (this.state.live) this.set({ duration: d, t: d });
    else this.set({ duration: d, t: Math.min(this.state.t, d) });
  };

  /** Return to the newest sample and keep following it. */
  goLive = () => {
    cancelAnimationFrame(this.raf);
    this.set({ live: true, playing: false, t: this.state.duration });
  };

  /** New run: empty axis, following live. */
  reset = (live = true) => {
    cancelAnimationFrame(this.raf);
    this.set({ t: 0, duration: 0, live, playing: false });
  };

  /** Stops the animation loop; subscribers stay attached (safe under React StrictMode). */
  dispose = () => this.pause();

  private tick = (now: number) => {
    const dt = Math.min(0.1, (now - this.last) / 1000);
    this.last = now;
    const t = this.state.t + dt * this.state.rate;
    if (t >= this.state.duration) {
      this.set({ t: this.state.duration, playing: false });
      return;
    }
    this.set({ t });
    this.raf = requestAnimationFrame(this.tick);
  };
}
