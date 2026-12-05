import type { OpsPlan, Task, TaskRequest } from "../api.ts";

export interface ActionTimelineProps {
  opsPlan: OpsPlan | null;
  tasks: Task[];
  busy: boolean;
  controlStopped: boolean;
  navX: string;
  navY: string;
  garmentCategory: string;
  dryRun: boolean;
  allowTowing: boolean;
  setNavX: (v: string) => void;
  setNavY: (v: string) => void;
  setGarmentCategory: (v: string) => void;
  setDryRun: (v: boolean) => void;
  setAllowTowing: (v: boolean) => void;
  onLaunchTask: (task: TaskRequest) => void;
  onOpsControl: (payload: Record<string, unknown>) => void;
  onCancelTask: (id: string) => void;
  onHighlightTarget?: (xy: [number, number]) => void;
}

export function ActionTimeline({
  opsPlan, busy, controlStopped, navX, navY, garmentCategory, dryRun, allowTowing,
  setNavX, setNavY, setGarmentCategory, setDryRun, setAllowTowing,
  onLaunchTask, onOpsControl, onCancelTask, onHighlightTarget,
}: ActionTimelineProps) {
  const mode = opsPlan?.mode ?? "idle";
  const isPaused = mode === "paused";
  const isRunning = mode === "running" || mode === "paused";
  const current = opsPlan?.current_action ?? null;
  const upcoming = opsPlan?.upcoming_actions ?? [];

  return <section className="card ops-timeline-card">
    <div className="section-heading" style={{ marginBottom: 14 }}>
      <div>
        <p className="eyebrow">MISSION QUEUE &amp; INTERACTION</p>
        <h2>Upcoming Actions</h2>
      </div>
      <span className={`badge ${mode === "running" ? "good" : mode === "paused" ? "warning" : ""}`}>
        <span className="dot" />{mode.toUpperCase()}
      </span>
    </div>

    {current ? (
      <div className="ops-current-action">
        <div className="eyebrow" style={{ marginBottom: 4 }}>NOW EXECUTING</div>
        <div style={{ display: "flex", justifyContent: "space-between", alignItems: "center", gap: 10 }}>
          <div>
            <strong>{current.label}</strong>
            {current.stage && <span className="caption" style={{ marginLeft: 8 }}>{current.stage}</span>}
          </div>
          <div className="button-row" style={{ margin: 0 }}>
            <button
              type="button"
              className="quiet"
              disabled={busy || controlStopped}
              onClick={() => onOpsControl({ action: isPaused ? "resume" : "pause" })}
            >
              {isPaused ? "Resume" : "Pause"}
            </button>
            <button
              type="button"
              className="quiet"
              disabled={busy || controlStopped}
              onClick={() => onOpsControl({ action: "skip_current" })}
            >
              Skip Step
            </button>
            {opsPlan?.active_task_id && (
              <button
                type="button"
                className="danger"
                disabled={busy}
                onClick={() => onCancelTask(opsPlan.active_task_id)}
              >
                Cancel
              </button>
            )}
          </div>
        </div>
      </div>
    ) : (
      <div className="ops-idle-controls">
        <div className="form-grid" style={{ marginBottom: 10 }}>
          <label>Target / Drop X (m)<input type="number" step={0.1} value={navX} onChange={e => setNavX(e.target.value)} /></label>
          <label>Target / Drop Y (m)<input type="number" step={0.1} value={navY} onChange={e => setNavY(e.target.value)} /></label>
        </div>
        <div className="form-grid" style={{ marginBottom: 10 }}>
          <label>Garment category<input value={garmentCategory} onChange={e => setGarmentCategory(e.target.value)} placeholder="any, sock, towel…" /></label>
          <div style={{ display: "flex", flexDirection: "column", justifyContent: "center", gap: 6, paddingTop: 14 }}>
            <label className="checkbox-row" style={{ margin: 0 }}>
              <input type="checkbox" checked={dryRun} onChange={e => setDryRun(e.target.checked)} />
              <span>Dry run (no motion)</span>
            </label>
            <label className="checkbox-row" style={{ margin: 0 }}>
              <input type="checkbox" checked={allowTowing} onChange={e => setAllowTowing(e.target.checked)} />
              <span>Allow towing for draggable items</span>
            </label>
          </div>
        </div>
        <div className="button-row" style={{ margin: "10px 0 0" }}>
          <button
            type="button"
            className="primary"
            disabled={busy || controlStopped}
            onClick={() => onLaunchTask({
              kind: "patrol_collect",
              goal: { drop_x_m: Number(navX), drop_y_m: Number(navY), max_duration_s: 600, max_items: 5, allow_towing: allowTowing, dry_run: dryRun },
            })}
          >
            Patrol &amp; Collect
          </button>
          <button
            type="button"
            disabled={busy || controlStopped}
            onClick={() => onLaunchTask({
              kind: "deliver_garment",
              goal: { category: garmentCategory || "any", drop_x_m: Number(navX), drop_y_m: Number(navY), max_duration_s: 300, allow_towing: allowTowing, dry_run: dryRun },
            })}
          >
            Deliver Garment
          </button>
          <button
            type="button"
            className="quiet"
            disabled={busy || controlStopped}
            onClick={() => onLaunchTask({
              kind: "pin_and_go",
              goal: { target_x_m: Number(navX), target_y_m: Number(navY), max_duration_s: 120, dry_run: dryRun },
            })}
          >
            Pin &amp; Go
          </button>
        </div>
      </div>
    )}

    {isRunning && !current && (
      <div className="button-row" style={{ marginTop: 10 }}>
        <button type="button" className="quiet" disabled={busy || controlStopped} onClick={() => onOpsControl({ action: isPaused ? "resume" : "pause" })}>
          {isPaused ? "Resume" : "Pause"}
        </button>
      </div>
    )}

    <div style={{ marginTop: 14 }}>
      <div className="eyebrow">UP NEXT ({upcoming.length})</div>
      {upcoming.length > 0 ? (
        <ol className="ops-upcoming-list">
          {upcoming.map((act, i) => (
            <li key={`${act.op}-${act.target_id ?? i}`}>
              <button
                type="button"
                className="ops-upcoming-row"
                onClick={() => { if (act.target_xy) onHighlightTarget?.(act.target_xy); }}
              >
                <span className="ops-step-num">{i + 1}</span>
                <span className="ops-step-label">{act.label}</span>
                {act.target_xy && <span className="caption" style={{ margin: 0 }}>({act.target_xy[0].toFixed(1)}, {act.target_xy[1].toFixed(1)})</span>}
              </button>
            </li>
          ))}
        </ol>
      ) : (
        <p className="caption" style={{ margin: 0 }}>No upcoming actions queued.</p>
      )}
    </div>
  </section>;
}
