import { record } from "../api.ts";

export interface CameraFeedProps {
  image: string;
  activeCamera: string;
  autoStream: boolean;
  busy: boolean;
  controlStopped: boolean;
  garments: Record<string, unknown>[];
  onToggleStream: () => void;
  onSnapshot: () => void;
  onSelectCamera: (cam: "front" | "gripper") => void;
}

export function CameraFeed({
  image, activeCamera, autoStream, busy, controlStopped, garments,
  onToggleStream, onSnapshot, onSelectCamera,
}: CameraFeedProps) {
  return <section className="card camera-card">
    <div className="section-heading" style={{ marginBottom: 12 }}>
      <div>
        <p className="eyebrow">LIVE PERCEPTION FEED</p>
        <h2>Camera ({activeCamera})</h2>
      </div>
      <div className="button-row" style={{ margin: 0 }}>
        <button type="button" className={activeCamera === "front" ? "primary" : "quiet"} disabled={busy || controlStopped} onClick={() => onSelectCamera("front")}>Front</button>
        <button type="button" className={activeCamera === "gripper" ? "primary" : "quiet"} disabled={busy || controlStopped} onClick={() => onSelectCamera("gripper")}>Gripper</button>
        <button type="button" className={autoStream ? "primary" : "quiet"} disabled={controlStopped} onClick={onToggleStream}>{autoStream ? "Stop Stream" : "Live Stream"}</button>
        <button type="button" className="quiet" disabled={controlStopped} onClick={onSnapshot}>Snapshot</button>
      </div>
    </div>

    <div className="video-stage" style={{ marginBottom: 8 }}>
      {image ? (
        <img src={image} alt={`Latest ${activeCamera} camera frame`} style={{ width: "100%", height: "100%", objectFit: "contain", display: "block" }} />
      ) : (
        <div className="camera-placeholder">
          <strong>No camera frame loaded</strong>
          <span>Click Snapshot or Live Stream to view the {activeCamera} camera.</span>
        </div>
      )}
      {garments.length > 0 && (
        <div className="video-overlay">
          <span>{garments.length} garment track{garments.length === 1 ? "" : "s"} in view</span>
          <span>{garments.map(g => String(record(g).category ?? "item")).slice(0, 4).join(" · ")}</span>
        </div>
      )}
    </div>
  </section>;
}
