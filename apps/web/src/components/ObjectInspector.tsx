import { thumbnailUrl, type ObjectDecision, type WorldObject } from "../api.ts";
import { objectStatusColor } from "./MapWorkspace.tsx";

export interface ObjectInspectorProps {
  entries: WorldObject[];
  selectedObject: WorldObject | null;
  busy: boolean;
  controlStopped: boolean;
  onSelectObject: (obj: WorldObject | null) => void;
  onDecide: (obj: WorldObject, decision: ObjectDecision, reason: string) => void;
  onPrioritize: (obj: WorldObject) => void;
  onClearWorld: () => void;
}

function suitabilityText(s?: number): string {
  if (s === 1) return "Small Lift";
  if (s === 2) return "Tow Candidate";
  if (s === 3) return "Unsupported / Obstacle";
  return "Uncertain";
}

export function ObjectInspector({
  entries, selectedObject, busy, controlStopped,
  onSelectObject, onDecide, onPrioritize, onClearWorld,
}: ObjectInspectorProps) {
  const pendingReview = entries.filter(e => e.decision === "pending_review" && e.relevance !== "completed");
  const activeObj = selectedObject ?? pendingReview[0] ?? entries[0] ?? null;
  const thumb = activeObj?.thumbnail_id ? thumbnailUrl(activeObj.thumbnail_id) : "";

  return <section className="card ops-inspector-card">
    <div className="section-heading" style={{ marginBottom: 14 }}>
      <div>
        <p className="eyebrow">OBJECT TRIAGE · GO / NO-GO</p>
        <h2>Detected Objects ({entries.length})</h2>
      </div>
      {entries.length > 0 && (
        <button type="button" className="quiet" disabled={busy || controlStopped} onClick={onClearWorld}>Clear Map Objects</button>
      )}
    </div>

    {pendingReview.length > 0 && (
      <div className="ops-review-banner">
        <strong>{pendingReview.length} uncertain {pendingReview.length === 1 ? "object needs" : "objects need"} your Go / No-Go decision</strong>
        <div className="chip-row" style={{ marginTop: 8 }}>
          {pendingReview.map(obj => (
            <button
              key={obj.id}
              type="button"
              className={`chip ${activeObj?.id === obj.id ? "chip-active" : ""}`}
              onClick={() => onSelectObject(obj)}
            >
              ⚠ {obj.category} ({obj.decision_reason || "review"})
            </button>
          ))}
        </div>
      </div>
    )}

    {activeObj ? (
      <div className="ops-selected-object">
        <div className="ops-object-header">
          <div>
            <strong style={{ fontSize: 16 }}>{activeObj.category}</strong>
            <span className="badge" style={{ marginLeft: 8, borderColor: objectStatusColor(activeObj).fill, color: objectStatusColor(activeObj).stroke }}>
              {objectStatusColor(activeObj).label}
            </span>
          </div>
          <span className="caption" style={{ margin: 0 }}>ID: <code>{activeObj.id.slice(0, 12)}</code></span>
        </div>

        {thumb && (
          <div className="ops-thumb-wrap">
            <img src={thumb} alt={`Snapshot of ${activeObj.category}`} />
          </div>
        )}

        <dl className="facts" style={{ margin: "12px 0" }}>
          <div><dt>Map position</dt><dd>({activeObj.x.toFixed(2)}, {activeObj.y.toFixed(2)}) m</dd></div>
          <div><dt>Footprint</dt><dd>{Math.round(activeObj.width_m * 100)} × {Math.round(activeObj.depth_m * 100)} cm</dd></div>
          <div><dt>Suitability</dt><dd>{suitabilityText(activeObj.suitability)}</dd></div>
          <div><dt>Confidence</dt><dd>{activeObj.confidence != null ? `${Math.round(activeObj.confidence * 100)}%` : "—"}</dd></div>
          <div><dt>Attempts / Hits</dt><dd>{activeObj.attempts} attempts · {activeObj.hits} sightings</dd></div>
          {(activeObj.decision_reason || activeObj.detail) && (
            <div><dt>Reason</dt><dd className="warning-text">{activeObj.decision_reason || activeObj.detail}</dd></div>
          )}
        </dl>

        <div className="ops-triage-actions">
          <button
            type="button"
            className={`primary ${activeObj.decision === "approved_lift" ? "triage-active" : ""}`}
            disabled={busy || controlStopped}
            onClick={() => onDecide(activeObj, "approved_lift", "OPERATOR_APPROVED_LIFT")}
          >
            Go · Lift
          </button>
          <button
            type="button"
            className={`primary ${activeObj.decision === "approved_tow" ? "triage-active" : ""}`}
            style={{ background: "#38bdf8", borderColor: "#38bdf8", color: "#0b1920" }}
            disabled={busy || controlStopped}
            onClick={() => onDecide(activeObj, "approved_tow", "OPERATOR_APPROVED_TOW")}
          >
            Go · Tow
          </button>
          <button
            type="button"
            className={`danger ${activeObj.decision === "rejected_obstacle" ? "triage-active" : ""}`}
            disabled={busy || controlStopped}
            onClick={() => onDecide(activeObj, "rejected_obstacle", "OPERATOR_NO_GO_OBSTACLE")}
          >
            No-Go · Obstacle
          </button>
          <button
            type="button"
            className={`quiet ${activeObj.decision === "ignored" ? "triage-active" : ""}`}
            disabled={busy || controlStopped}
            onClick={() => onDecide(activeObj, "ignored", "OPERATOR_IGNORED")}
          >
            Ignore
          </button>
          <button
            type="button"
            className="quiet"
            disabled={busy || controlStopped || activeObj.relevance === "completed"}
            onClick={() => onPrioritize(activeObj)}
          >
            Deliver Next
          </button>
        </div>
      </div>
    ) : (
      <div className="empty-description">
        No objects detected on the map yet. Start a patrol or point the robot at items to populate the object layer.
      </div>
    )}

    {entries.length > 1 && (
      <ul className="ops-object-list" aria-label="Detected world objects">
        {entries.map(obj => {
          const st = objectStatusColor(obj);
          const selected = activeObj?.id === obj.id;
          return (
            <li key={obj.id} className={selected ? "selected" : ""}>
              <button type="button" className="ops-object-row" onClick={() => onSelectObject(obj)}>
                <span>
                  <span className="dot" style={{ background: st.fill, marginRight: 8 }} />
                  <strong>{obj.category}</strong>
                  <small className="muted" style={{ marginLeft: 8 }}>({obj.x.toFixed(2)}, {obj.y.toFixed(2)})</small>
                </span>
                <span className="caption" style={{ margin: 0 }}>{st.label}</span>
              </button>
            </li>
          );
        })}
      </ul>
    )}
  </section>;
}
