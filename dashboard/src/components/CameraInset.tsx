import type { MissionMeta } from '../data/types';

/**
 * RealSense inset. The repo holds no camera preview image, so Step 1 shows the unavailable
 * state. Step 2+ can pass `imageUrl` (a recorded frame or a live stream) without layout changes.
 */
export function CameraInset({
  meta,
  imageUrl,
  note = 'No preview image in this build. Live view arrives with ROS.',
}: {
  meta: Pick<MissionMeta, 'camera' | 'perception'>;
  imageUrl?: string;
  note?: string;
}) {
  return (
    <section className="camera-inset" aria-label={`${meta.camera.model} camera`}>
      <header>
        <span className="camera-title">{meta.camera.model}</span>
        <span className="camera-sub">{meta.perception} · {meta.camera.heightM.toFixed(2)} m</span>
      </header>
      {imageUrl ? (
        <figure className="camera-frame">
          <img src={imageUrl} alt={`${meta.camera.model} preview frame`} />
          <figcaption>Preview image</figcaption>
        </figure>
      ) : (
        <div className="camera-frame camera-empty" role="status">
          <svg width="28" height="28" viewBox="0 0 24 24" aria-hidden>
            <path
              d="M3 7h3l2-2h8l2 2h3v12H3z M3 3l18 18"
              fill="none"
              stroke="currentColor"
              strokeWidth="1.6"
              strokeLinejoin="round"
            />
            <circle cx="12" cy="13" r="3.2" fill="none" stroke="currentColor" strokeWidth="1.6" />
          </svg>
          <strong>Camera feed unavailable</strong>
          <span>{note}</span>
        </div>
      )}
    </section>
  );
}
