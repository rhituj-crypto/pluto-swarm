import { memo, useLayoutEffect, useMemo, useRef, useState } from 'react';
import { formatAxisTime, formatClock } from '../../format';
import { useClock, useClockState } from '../../playback/hooks';
import { timeTickStep } from '../../telemetry/scale';
import type { LegendItem, PlotSpec, SeriesLine, TelemetryModel } from '../../telemetry/model';
import { droneColor, UI } from '../../theme';

// ---- layout ---------------------------------------------------------------------------------
const M0 = { left: 132, right: 18, top: 8, bottom: 40 };
const GAP = 14;
const DASH: Record<SeriesLine['style'], string | undefined> = { solid: undefined, dashed: '6 4', dotted: '1.5 3' };

interface Row {
  def: PlotSpec;
  y0: number;
  h: number;
}

interface Layout {
  left: number;
  width: number;
  height: number;
  plotW: number;
  rows: Row[];
  t0: number;
  t1: number;
  x: (t: number) => number;
  tOf: (px: number) => number;
}

function computeLayout(plots: PlotSpec[], width: number, height: number, t0: number, t1: number, left = M0.left): Layout {
  const M = { ...M0, left };
  const plotW = Math.max(50, width - M.left - M.right);
  const avail = Math.max(120, height - M.top - M.bottom - GAP * (plots.length - 1));
  const total = plots.reduce((a, p) => a + p.weight, 0);
  let y = M.top;
  const rows = plots.map((def) => {
    const h = (avail * def.weight) / total;
    const row = { def, y0: y, h };
    y += h + GAP;
    return row;
  });
  const span = Math.max(1e-6, t1 - t0);
  return {
    left,
    width,
    height,
    plotW,
    rows,
    t0,
    t1,
    x: (t) => M.left + ((t - t0) / span) * plotW,
    tOf: (px) => Math.min(t1, Math.max(t0, t0 + ((px - M.left) / plotW) * span)),
  };
}

const yOf = (row: Row, v: number) => {
  const [d0, d1] = row.def.domain;
  const f = Math.min(1, Math.max(0, (v - d0) / (d1 - d0)));
  return row.y0 + row.h - f * row.h;
};

/** SVG path of a series; breaks at gaps and skips points closer than ~1 px to the last one drawn. */
function pathFor(line: SeriesLine, layout: Layout, row: Row) {
  const { t, v } = line;
  let d = '';
  let lastX = -1e9;
  let lastY = -1e9;
  let prevT = -1e9;
  let open = false;
  const n = Math.min(t.length, v.length);
  for (let i = 0; i < n; i++) {
    const ti = t[i]!;
    const vi = v[i]!;
    if (!Number.isFinite(vi)) {
      open = false;
      continue;
    }
    if (line.maxGapS !== undefined && ti - prevT > line.maxGapS) open = false;
    prevT = ti;
    const x = layout.x(ti);
    const y = yOf(row, vi);
    if (!open) {
      d += `M${x.toFixed(1)},${y.toFixed(1)}`;
      open = true;
      lastX = x;
      lastY = y;
    } else if (Math.abs(x - lastX) >= 0.8 || Math.abs(y - lastY) >= 1 || i === n - 1) {
      d += `L${x.toFixed(1)},${y.toFixed(1)}`;
      lastX = x;
      lastY = y;
    }
  }
  return d;
}

function LegendSwatch({ item }: { item: LegendItem }) {
  if (item.style === 'band') {
    return (
      <svg width="14" height="10" aria-hidden>
        <rect width="14" height="10" fill={UI.warning} opacity="0.3" />
      </svg>
    );
  }
  return (
    <svg width="26" height="8" aria-hidden>
      <line
        x1="1"
        x2="25"
        y1="4"
        y2="4"
        stroke={UI.text}
        strokeWidth={item.style === 'solid' ? 2 : 1.6}
        strokeDasharray={DASH[item.style]}
      />
    </svg>
  );
}

// ---- static layer (memoised: redraws on resize, selection or new data) ----------------------
const StaticLayer = memo(function StaticLayer({
  model,
  layout,
  selectedId,
}: {
  model: TelemetryModel;
  layout: Layout;
  selectedId: string;
}) {
  const ids = model.droneIds;
  const paths = useMemo(
    () => layout.rows.map((row) => row.def.lines.map((line) => ({ line, d: pathFor(line, layout, row) }))),
    [layout],
  );
  const marks = model.phaseMarks.filter((m) => m.t >= layout.t0 && m.t <= layout.t1);
  // Stagger phase labels that would collide with the previous one.
  const lowered: boolean[] = [];
  marks.forEach((m, i) => {
    const prev = marks[i - 1];
    const close = prev !== undefined && layout.x(m.t) - layout.x(prev.t) < 70;
    lowered.push(close && !lowered[i - 1]);
  });
  const bottom = layout.rows[layout.rows.length - 1]!;
  const span = layout.t1 - layout.t0;
  const step = timeTickStep(span);
  const xTicks: number[] = [];
  for (let s = Math.ceil(layout.t0 / step) * step; s <= layout.t1 + 1e-6; s += step) xTicks.push(s);
  if (span > 20 && layout.t1 - xTicks[xTicks.length - 1]! > step * 0.27) xTicks.push(layout.t1);

  return (
    <g>
      {layout.rows.map((row, ri) => {
        const order = [...paths[ri]!].sort(
          (a, b) => Number(a.line.droneId === selectedId) - Number(b.line.droneId === selectedId),
        );
        return (
          <g key={row.def.key}>
            <text className="plot-title" x={12} y={row.y0 + 13}>
              {row.def.title}
            </text>
            <text className="plot-unit" x={12} y={row.y0 + 29}>
              ({row.def.unit})
            </text>
            {row.def.note && row.h >= 58 && (
              <text className="plot-note" x={12} y={row.y0 + 44}>
                {row.def.note}
              </text>
            )}
            {(row.h < 80 ? [row.def.ticks[0]!, row.def.ticks[row.def.ticks.length - 1]!] : row.def.ticks).map((v) => (
              <g key={v}>
                <line x1={layout.left} x2={layout.left + layout.plotW} y1={yOf(row, v)} y2={yOf(row, v)} stroke={UI.grid} strokeWidth={1} />
                <text className="tick" x={layout.left - 8} y={yOf(row, v) + 4} textAnchor="end">
                  {row.def.tickFormat(v)}
                </text>
              </g>
            ))}
            {(row.def.bands ?? []).map((b, i) => {
              const x0 = Math.max(layout.left, layout.x(b.t0));
              const x1 = Math.min(layout.left + layout.plotW, layout.x(b.t1));
              if (x1 < layout.left || x0 > layout.left + layout.plotW) return null;
              const di = b.droneId ? ids.indexOf(b.droneId) : -1;
              return (
                <rect
                  key={i}
                  x={x0 - 1}
                  width={Math.max(2, x1 - x0) + 2}
                  y={row.y0}
                  height={row.h}
                  fill={b.kind === 'fault' ? '#ff6b6b' : UI.warning}
                  opacity={b.droneId && b.droneId !== selectedId ? 0.05 : 0.12}
                  data-band={b.droneId ?? 'all'}
                >
                  <title>{`${b.label ?? 'Warning'}${di >= 0 ? ` (${b.droneId})` : ''}`}</title>
                </rect>
              );
            })}
            {row.def.limit && (
              <g>
                <line
                  x1={layout.left}
                  x2={layout.left + layout.plotW}
                  y1={yOf(row, row.def.limit.value)}
                  y2={yOf(row, row.def.limit.value)}
                  stroke={UI.muted}
                  strokeDasharray="2 4"
                  strokeWidth={1}
                />
                <text className="limit-label" x={layout.left + layout.plotW - 4} y={yOf(row, row.def.limit.value) - 4} textAnchor="end">
                  {row.def.limit.label}
                </text>
              </g>
            )}
            <rect x={layout.left} y={row.y0} width={layout.plotW} height={row.h} fill="none" stroke={UI.axis} strokeWidth={1} />
            <clipPath id={`clip-${row.def.key}`}>
              <rect x={layout.left} y={row.y0 - 1} width={layout.plotW} height={row.h + 2} />
            </clipPath>
            <g clipPath={`url(#clip-${row.def.key})`}>
              {ids.map((id) => {
                const own = order.filter((p) => p.line.droneId === id);
                if (!own.length) return null;
                const i = ids.indexOf(id);
                const sel = id === selectedId;
                return (
                  <g key={id} opacity={sel ? 1 : 0.32} data-drone={id}>
                    {own.map((p, k) =>
                      p.line.selectedOnly && !sel ? null : (
                        <path
                          key={k}
                          d={p.d}
                          fill="none"
                          stroke={droneColor(i)}
                          strokeWidth={p.line.style === 'solid' ? (sel ? 2 : 1.25) : sel ? 1.6 : 1.2}
                          strokeDasharray={DASH[p.line.style]}
                          strokeLinejoin="round"
                          data-style={p.line.style}
                        />
                      ),
                    )}
                  </g>
                );
              })}
              {order
                .filter((p) => p.line.droneId === null)
                .map((p, k) => (
                  <path key={`all-${k}`} d={p.d} fill="none" stroke={UI.accent} strokeWidth={1.6} strokeDasharray={DASH[p.line.style]} />
                ))}
            </g>
          </g>
        );
      })}
      {marks.map((m, i) => {
        const top = layout.rows[0]!;
        const x = layout.x(m.t);
        const atEnd = x + 8 + m.label.length * 7 > layout.left + layout.plotW;
        return (
          <g key={`${m.t}-${m.label}-${i}`}>
            <line x1={x} x2={x} y1={top.y0} y2={bottom.y0 + bottom.h} stroke={UI.faint} strokeDasharray="1 3" />
            <text className="phase-label" x={atEnd ? x - 4 : x + 4} y={top.y0 + (lowered[i] ? 25 : 12)} textAnchor={atEnd ? 'end' : 'start'}>
              {m.label}
            </text>
          </g>
        );
      })}
      {xTicks.map((s) => (
        <text key={s} className="tick" x={layout.x(s)} y={bottom.y0 + bottom.h + 16} textAnchor="middle">
          {formatAxisTime(s)}
        </text>
      ))}
      <text className="axis-label" x={layout.left + layout.plotW / 2} y={layout.height - 4} textAnchor="middle">
        {model.timeLabel}
      </text>
    </g>
  );
});

// ---- cursor layer (re-renders with the clock) -----------------------------------------------
function CursorLayer({ model, layout, selectedId }: { model: TelemetryModel; layout: Layout; selectedId: string }) {
  const { t } = useClockState();
  if (t < layout.t0 - 1e-6 || t > layout.t1 + 1e-6) return null;
  const x = layout.x(t);
  const top = layout.rows[0]!;
  const bottom = layout.rows[layout.rows.length - 1]!;
  const ids = model.droneIds;
  const labelRow = layout.rows.find((r) => r.def.directLabels) ?? top;

  // Direct labels next to the dots, pushed apart so they never overlap.
  const labels = ids
    .map((id, i) => {
      const v = labelRow.def.valueAt(id, t);
      return v === null ? null : { id, i, y: yOf(labelRow, v) };
    })
    .filter((l): l is { id: string; i: number; y: number } => l !== null)
    .sort((a, b) => a.y - b.y);
  for (let k = 1; k < labels.length; k++) labels[k]!.y = Math.max(labels[k]!.y, labels[k - 1]!.y + 15);
  const overflow = labels.length ? labels[labels.length - 1]!.y - (labelRow.y0 + labelRow.h - 4) : 0;
  if (overflow > 0) labels.forEach((l) => (l.y -= overflow));
  const flip = x > layout.left + layout.plotW - 60;

  return (
    <g pointerEvents="none" data-testid="chart-cursor" data-t={t.toFixed(2)}>
      <line x1={x} x2={x} y1={top.y0 - 2} y2={bottom.y0 + bottom.h + 2} stroke={UI.text} strokeWidth={1.5} />
      {layout.rows.map((row) =>
        ids.map((id, i) => {
          const v = row.def.valueAt(id, t);
          if (v === null) return null;
          const sel = id === selectedId;
          return (
            <circle
              key={`${row.def.key}-${id}`}
              cx={x}
              cy={yOf(row, v)}
              r={sel ? 5 : 3.5}
              fill={droneColor(i)}
              stroke={UI.panel}
              strokeWidth={2}
              opacity={sel ? 1 : 0.6}
            />
          );
        }),
      )}
      {labels.map((l) => (
        <text
          key={l.id}
          className={`direct-label${l.id === selectedId ? ' is-selected' : ''}`}
          x={flip ? x - 10 : x + 10}
          y={l.y + 4}
          textAnchor={flip ? 'end' : 'start'}
        >
          <tspan fill={droneColor(l.i)}>■ </tspan>
          {l.id}
        </text>
      ))}
      <rect x={x - 22} y={bottom.y0 + bottom.h + 4} width={44} height={17} rx={3} fill={UI.text} />
      <text className="cursor-time" x={x} y={bottom.y0 + bottom.h + 16} textAnchor="middle">
        {formatClock(t)}
      </text>
    </g>
  );
}

// ---- main -----------------------------------------------------------------------------------
interface Props {
  model: TelemetryModel;
  selectedId: string;
  onSelect: (id: string) => void;
  /** Accessible name of the chart image. */
  label?: string;
}

export function TelemetryCharts({ model, selectedId, onSelect, label }: Props) {
  const clock = useClock();
  const box = useRef<HTMLDivElement>(null);
  const [size, setSize] = useState({ w: 900, h: 420 });
  const [hover, setHover] = useState<{ t: number; px: number; py: number; row: number } | null>(null);
  const dragging = useRef(false);
  const layout = useMemo(
    () => computeLayout(model.plots, size.w, size.h, model.tStart, model.tEnd, model.chartLeftPx),
    [model, size],
  );

  useLayoutEffect(() => {
    const el = box.current;
    if (!el) return;
    const ro = new ResizeObserver(([e]) => {
      const r = e!.contentRect;
      setSize({ w: Math.round(r.width), h: Math.round(r.height) });
    });
    ro.observe(el);
    return () => ro.disconnect();
  }, []);

  const locate = (e: React.PointerEvent<SVGSVGElement>) => {
    const r = e.currentTarget.getBoundingClientRect();
    const px = e.clientX - r.left;
    const py = e.clientY - r.top;
    const row = layout.rows.findIndex((rw) => py >= rw.y0 - GAP / 2 && py <= rw.y0 + rw.h + GAP / 2);
    const inside = px >= layout.left && px <= layout.left + layout.plotW && row >= 0;
    return { px, py, row, inside, t: layout.tOf(px) };
  };

  const hoverRow = hover ? layout.rows[hover.row] : undefined;
  const tipRows = hover && hoverRow
    ? hoverRow.def.tooltipAt
      ? hoverRow.def.tooltipAt(hover.t)
      : model.droneIds.map((id) => {
          const v = hoverRow.def.valueAt(id, hover.t);
          return { key: id, label: id, droneId: id, value: v === null ? '—' : `${v.toFixed(hoverRow.def.digits)} ${hoverRow.def.unit}` };
        })
    : [];

  return (
    <div className="charts">
      <div className="charts-head">
        <div className="drone-legend" role="group" aria-label="Select drone">
          {model.droneIds.map((id, i) => (
            <button
              key={id}
              type="button"
              className={`legend-chip${id === selectedId ? ' is-selected' : ''}`}
              style={{ '--drone': droneColor(i) } as React.CSSProperties}
              onClick={() => onSelect(id)}
              aria-pressed={id === selectedId}
            >
              <span className="chip-line" aria-hidden />
              {id}
            </button>
          ))}
        </div>
        <div className="style-legend" aria-label="Line styles">
          {model.legend.map((item) => (
            <span key={item.label}>
              <LegendSwatch item={item} />
              {item.label}
            </span>
          ))}
        </div>
      </div>
      <div className="charts-body" ref={box}>
        <svg
          width={size.w}
          height={size.h}
          role="img"
          aria-label={label ?? `${model.plots.map((p) => p.title).join(', ')} for all drones`}
          onPointerDown={(e) => {
            const p = locate(e);
            if (!p.inside) return;
            dragging.current = true;
            e.currentTarget.setPointerCapture(e.pointerId);
            clock.seek(p.t);
          }}
          onPointerMove={(e) => {
            const p = locate(e);
            if (dragging.current) clock.seek(p.t);
            setHover(p.inside ? { t: p.t, px: p.px, py: p.py, row: p.row } : null);
          }}
          onPointerUp={(e) => {
            dragging.current = false;
            e.currentTarget.releasePointerCapture(e.pointerId);
          }}
          onPointerLeave={() => setHover(null)}
        >
          <StaticLayer model={model} layout={layout} selectedId={selectedId} />
          {hover && (
            <line
              x1={hover.px}
              x2={hover.px}
              y1={layout.rows[0]!.y0}
              y2={layout.rows[layout.rows.length - 1]!.y0 + layout.rows[layout.rows.length - 1]!.h}
              stroke={UI.muted}
              strokeDasharray="3 3"
              pointerEvents="none"
            />
          )}
          <CursorLayer model={model} layout={layout} selectedId={selectedId} />
        </svg>
        {hover && hoverRow && (
          <div
            className="chart-tooltip"
            style={{
              left: Math.min(hover.px + 14, size.w - 230),
              top: Math.max(4, Math.min(hover.py - 20, size.h - 150)),
            }}
          >
            <div className="tt-head">
              {hoverRow.def.title} · {formatClock(hover.t)}
              <span className="tt-hint">click to jump</span>
            </div>
            {tipRows.map((r) => {
              const i = r.droneId ? model.droneIds.indexOf(r.droneId) : -1;
              return (
                <div key={r.key} className={`tt-row${r.droneId === selectedId ? ' is-selected' : ''}`}>
                  <span className="tt-swatch" style={{ background: i >= 0 ? droneColor(i) : UI.accent }} />
                  <span className="tt-id">{r.label}</span>
                  <span className="tt-val">{r.value}</span>
                </div>
              );
            })}
          </div>
        )}
      </div>
    </div>
  );
}
