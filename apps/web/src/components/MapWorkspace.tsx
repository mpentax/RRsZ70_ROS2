import { useEffect, useRef, useState, type MouseEvent } from "react";
import { record, type OpsPlan, type WorldObject } from "../api.ts";

export interface MapWorkspaceProps {
  mapData: Record<string, unknown> | null;
  opsPlan: OpsPlan | null;
  busy: boolean;
  controlStopped?: boolean;
  armUnknown?: boolean;
  onReadMap: () => void;
  selectedTarget?: { x: number; y: number } | null;
  onSelectTarget?: (x: number, y: number) => void;
  onNavigateTo?: (x: number, y: number) => void;
  onAnchorArmStowed?: () => void;
  selectedObjectId?: string | null;
  onSelectObject?: (obj: WorldObject | null) => void;
  onSetDropZone?: (x: number, y: number) => void;
}

function unwrapGrid(mapData: Record<string, unknown> | null): Record<string, unknown> | null {
  if (!mapData) return null;
  const nested = record(mapData.map);
  return Object.keys(nested).length > 0 ? nested : mapData;
}

export function objectStatusColor(obj: WorldObject): { fill: string; stroke: string; label: string } {
  if (obj.relevance === "completed") return { fill: "#22c55e", stroke: "#dcfce7", label: "Delivered" };
  if (obj.decision === "pending_review") return { fill: "#f59e0b", stroke: "#fef3c7", label: "Needs Go/No-Go" };
  if (obj.decision === "rejected_obstacle" || obj.is_obstacle) return { fill: "#ef4444", stroke: "#fee2e2", label: "No-Go / Obstacle" };
  if (obj.decision === "approved_tow" || obj.mobility === "draggable") return { fill: "#38bdf8", stroke: "#e0f2fe", label: obj.decision === "approved_tow" ? "Go · Tow" : "Tow Candidate" };
  return { fill: "#3b82f6", stroke: "#dbeafe", label: obj.decision === "approved_lift" ? "Go · Lift" : "Objective" };
}

export function MapWorkspace({
  mapData, opsPlan, busy, controlStopped = false, armUnknown = false,
  onReadMap, selectedTarget, onSelectTarget, onNavigateTo, onAnchorArmStowed,
  selectedObjectId, onSelectObject, onSetDropZone,
}: MapWorkspaceProps) {
  const mapCanvasRef = useRef<HTMLCanvasElement | null>(null);
  const [clickMode, setClickMode] = useState<"inspect" | "drop" | "nav">("nav");
  const [draftNav, setDraftNav] = useState<{ x: number; y: number } | null>(null);

  const grid = unwrapGrid(mapData);
  const dynGrid = record(mapData?.dynamic_obstacles);
  const worldObjects = record(mapData?.world_objects);
  const entries: WorldObject[] = Array.isArray(worldObjects.entries)
    ? (worldObjects.entries as WorldObject[])
    : [];
  const spatial = record(mapData?.spatial_context);
  const robotPose = record(spatial.robot_pose_map);
  const dockPose = record(spatial.dock);
  const currentRoom = record(spatial.current_room);
  const rooms = Array.isArray(spatial.rooms) ? spatial.rooms.map(record) : [];
  const info = record(grid?.info);
  const originPos = record(record(info.origin).position);
  const width = Number(info.width) || 0;
  const height = Number(info.height) || 0;
  const resolution = Number(info.resolution) || 0.05;
  const originX = Number(originPos.x) || 0;
  const originY = Number(originPos.y) || 0;

  const toPct = (mx: number, my: number): { left: number; top: number } | null => {
    if (width <= 0 || height <= 0) return null;
    const gx = (mx - originX) / resolution;
    const gy = height - 1 - (my - originY) / resolution;
    if (gx < 0 || gx > width || gy < 0 || gy > height) return null;
    return { left: (gx / width) * 100, top: (gy / height) * 100 };
  };

  useEffect(() => {
    const canvas = mapCanvasRef.current;
    if (!canvas || !grid) return;
    const data = Array.isArray(grid.data) ? grid.data as number[] : [];
    if (width <= 0 || height <= 0 || data.length < width * height) return;
    const dynData = Array.isArray(dynGrid.data) && dynGrid.data.length >= width * height
      ? dynGrid.data as number[]
      : null;

    canvas.width = width;
    canvas.height = height;
    const ctx = canvas.getContext("2d");
    if (!ctx) return;
    const img = ctx.createImageData(width, height);
    for (let y = 0; y < height; y++) {
      for (let x = 0; x < width; x++) {
        const idx = y * width + x;
        const v = data[idx];
        const dyn = dynData ? dynData[idx] : 0;
        const py = height - 1 - y;
        const off = (py * width + x) * 4;
        let r = 13, g = 21, b = 25;
        if (v === 0) { r = 34; g = 54; b = 64; }
        else if (v > 0) { r = 216; g = 230; b = 236; }
        if (dyn >= 100) { r = 215; g = 55; b = 60; }
        else if (dyn >= 50) { r = 34; g = 135; b = 88; }
        img.data[off] = r; img.data[off + 1] = g; img.data[off + 2] = b; img.data[off + 3] = 255;
      }
    }
    ctx.putImageData(img, 0, 0);

    const toPx = (mx: number, my: number): [number, number] => [
      (mx - originX) / resolution,
      height - 1 - (my - originY) / resolution,
    ];

    // Draw planned A* path
    const pathPts = opsPlan?.planned_path_m ?? [];
    if (pathPts.length > 0) {
      ctx.save();
      ctx.strokeStyle = "#38bdf8";
      ctx.lineWidth = Math.max(1.5, width / 110);
      ctx.setLineDash([4, 3]);
      ctx.beginPath();
      const rx = Number(robotPose.x), ry = Number(robotPose.y);
      if (Number.isFinite(rx) && Number.isFinite(ry)) {
        const [sx, sy] = toPx(rx, ry);
        ctx.moveTo(sx, sy);
      }
      for (const [px, py] of pathPts) {
        const [cx, cy] = toPx(px, py);
        ctx.lineTo(cx, cy);
      }
      ctx.stroke();
      ctx.restore();
    }
  }, [grid, dynGrid, width, height, resolution, originX, originY, robotPose, opsPlan]);

  function handleCanvasClick(event: MouseEvent<HTMLCanvasElement>) {
    if (width <= 0 || height <= 0) return;
    const rect = event.currentTarget.getBoundingClientRect();
    if (rect.width <= 0 || rect.height <= 0) return;
    const px = ((event.clientX - rect.left) / rect.width) * width;
    const py = ((event.clientY - rect.top) / rect.height) * height;
    const mx = Number((originX + px * resolution).toFixed(2));
    const my = Number((originY + (height - 1 - py) * resolution).toFixed(2));
    if (clickMode === "drop" && onSetDropZone) {
      onSetDropZone(mx, my);
      onSelectTarget?.(mx, my);
      setDraftNav(null);
    } else {
      onSelectTarget?.(mx, my);
      if (clickMode === "nav") setDraftNav({ x: mx, y: my });
    }
  }

  const pendingReviewCount = entries.filter(e => e.decision === "pending_review" && e.relevance !== "completed").length;
  const robotPct = Number.isFinite(Number(robotPose.x)) && Number.isFinite(Number(robotPose.y))
    ? toPct(Number(robotPose.x), Number(robotPose.y)) : null;
  const robotYawDeg = Number.isFinite(Number(robotPose.yaw))
    ? -((Number(robotPose.yaw) * 180) / Math.PI) : 0;
  const dockPct = Number.isFinite(Number(dockPose.x)) && Number.isFinite(Number(dockPose.y))
    ? toPct(Number(dockPose.x), Number(dockPose.y)) : null;
  const activeDrop = opsPlan?.drop_zone ?? (selectedTarget && (selectedTarget.x !== 0 || selectedTarget.y !== 0) ? selectedTarget : null);
  const dropPct = activeDrop && Number.isFinite(activeDrop.x) && Number.isFinite(activeDrop.y)
    ? toPct(activeDrop.x, activeDrop.y) : null;

  return <section className="card ops-map-card">
    <div className="section-heading" style={{ marginBottom: 12 }}>
      <div>
        <p className="eyebrow">LIVE OPERATIONS MAP · /MAP + /Z70/WORLD/OBJECTS</p>
        <h2>Apartment Map &amp; Object Layer</h2>
      </div>
      <div className="button-row" style={{ margin: 0 }}>
        {pendingReviewCount > 0 && (
          <span className="badge warning"><span className="dot" />{pendingReviewCount} need Go/No-Go</span>
        )}
        <button className="quiet" disabled={busy} onClick={onReadMap}>Read ROS map</button>
      </div>
    </div>

    <div className="ops-map-toolbar">
      <div className="chip-row" style={{ margin: 0 }}>
        <button type="button" className={`chip ${clickMode === "nav" ? "chip-active" : ""}`} onClick={() => setClickMode("nav")}>Click to Navigate</button>
        <button type="button" className={`chip ${clickMode === "drop" ? "chip-active" : ""}`} onClick={() => setClickMode("drop")}>Click to Set Drop Zone</button>
        <button type="button" className={`chip ${clickMode === "inspect" ? "chip-active" : ""}`} onClick={() => setClickMode("inspect")}>Inspect Objects</button>
      </div>
      <span className="caption" style={{ margin: 0 }}>
        {typeof currentRoom.name === "string" ? `Robot in ${currentRoom.name}` : "Robot localized"}
        {selectedTarget ? ` · Target (${selectedTarget.x.toFixed(2)}, ${selectedTarget.y.toFixed(2)} m)` : ""}
      </span>
    </div>

    {armUnknown && onAnchorArmStowed && (
      <div className="ops-review-banner" style={{ marginTop: 10, marginBottom: 0, display: "flex", justifyContent: "space-between", alignItems: "center", gap: 10, flexWrap: "wrap" }}>
        <span><strong>Arm estimator is unanchored</strong> — confirm the arm is stowed in the compartment before navigating.</span>
        <button type="button" className="primary" style={{ minHeight: 34, padding: "5px 12px", fontSize: 12 }} disabled={busy || controlStopped} onClick={onAnchorArmStowed}>
          Confirm Arm Stowed
        </button>
      </div>
    )}

    {draftNav && (
      <div className="map-draft" style={{ marginTop: 10 }}>
        <span>Map point: <strong>({draftNav.x.toFixed(2)}, {draftNav.y.toFixed(2)}) m</strong></span>
        {onNavigateTo && (
          <button type="button" className="primary" style={{ minHeight: 34, padding: "5px 12px", fontSize: 12 }} disabled={busy || controlStopped} onClick={() => { onNavigateTo(draftNav.x, draftNav.y); setDraftNav(null); }}>
            Go Here (Pin &amp; Go)
          </button>
        )}
        {onSetDropZone && (
          <button type="button" className="quiet" style={{ minHeight: 34, padding: "5px 12px", fontSize: 12 }} disabled={busy || controlStopped} onClick={() => { onSetDropZone(draftNav.x, draftNav.y); setDraftNav(null); }}>
            Set as Drop Zone
          </button>
        )}
        <button type="button" className="quiet" style={{ minHeight: 34, padding: "5px 10px", fontSize: 12 }} onClick={() => setDraftNav(null)}>Dismiss</button>
      </div>
    )}

    {rooms.length > 0 && (
      <div className="chip-row" style={{ marginTop: 10 }}>
        {rooms.filter(r => r.reachable !== false).map(r => {
          const c = Array.isArray(r.safe_waypoint) ? r.safe_waypoint : (Array.isArray(r.centroid) ? r.centroid : []);
          const cx = Number(c[0]), cy = Number(c[1]);
          return Number.isFinite(cx) && Number.isFinite(cy) ? (
            <button key={String(r.segment_id)} type="button" className="chip" onClick={() => onSelectTarget?.(cx, cy)}>
              {String(r.name ?? `Room ${String(r.segment_id)}`)} ({cx.toFixed(1)}, {cy.toFixed(1)})
            </button>
          ) : null;
        })}
      </div>
    )}

    {grid && width > 0 && height > 0 ? (
      <div className="ops-map-stage">
        <div className="ops-map-canvas-wrap">
          <canvas
            ref={mapCanvasRef}
            onClick={handleCanvasClick}
            className="ops-map-canvas"
          />
          {rooms.map(r => {
            const c = Array.isArray(r.centroid) ? r.centroid : [];
            const pos = Number.isFinite(Number(c[0])) && Number.isFinite(Number(c[1])) ? toPct(Number(c[0]), Number(c[1])) : null;
            if (!pos) return null;
            return (
              <span key={`room-${String(r.segment_id)}`} className="ops-room-label" style={{ left: `${pos.left}%`, top: `${pos.top}%` }}>
                {String(r.name ?? `S${String(r.segment_id)}`)}
              </span>
            );
          })}
          {dockPct && (
            <span className="ops-dock-pin" style={{ left: `${dockPct.left}%`, top: `${dockPct.top}%` }} title={`Dock (${Number(dockPose.x).toFixed(2)}, ${Number(dockPose.y).toFixed(2)} m)`}>D</span>
          )}
          {dropPct && activeDrop && (
            <span className="ops-drop-pin" style={{ left: `${dropPct.left}%`, top: `${dropPct.top}%` }} title={`Drop / Target (${activeDrop.x.toFixed(2)}, ${activeDrop.y.toFixed(2)} m)`}>
              <span>DROP</span>
            </span>
          )}
          {robotPct && (
            <span
              className="ops-robot-pin"
              style={{ left: `${robotPct.left}%`, top: `${robotPct.top}%`, transform: `translate(-50%, -50%) rotate(${robotYawDeg}deg)` }}
              title={`Robot (${Number(robotPose.x).toFixed(2)}, ${Number(robotPose.y).toFixed(2)} m)`}
            />
          )}
          {entries.map(obj => {
            const pos = toPct(obj.x, obj.y);
            if (!pos) return null;
            const style = objectStatusColor(obj);
            const selected = obj.id === selectedObjectId;
            const needsReview = obj.decision === "pending_review" && obj.relevance !== "completed";
            return (
              <button
                key={obj.id}
                type="button"
                className={`ops-object-pin ${selected ? "selected" : ""} ${needsReview ? "needs-review" : ""}`}
                style={{
                  left: `${pos.left}%`,
                  top: `${pos.top}%`,
                  background: style.fill,
                  borderColor: selected ? "#ffffff" : style.stroke,
                }}
                title={`${obj.category} — ${style.label} (${obj.x.toFixed(2)}, ${obj.y.toFixed(2)} m)`}
                onClick={e => { e.stopPropagation(); onSelectObject?.(obj); }}
              >
                <span className="ops-pin-label">{obj.category}</span>
              </button>
            );
          })}
          {(opsPlan?.upcoming_actions ?? []).slice(0, 6).map((act, i) => {
            if (!act.target_xy || act.target_id) return null;
            const pos = toPct(act.target_xy[0], act.target_xy[1]);
            if (!pos) return null;
            return (
              <span
                key={`wp-${i}`}
                className="ops-waypoint-badge"
                style={{ left: `${pos.left}%`, top: `${pos.top}%` }}
                title={act.label}
              >
                {i + 1}
              </span>
            );
          })}
        </div>
        <div className="ops-map-legend">
          <span><i style={{ background: "#f59e0b" }} />Needs Go/No-Go</span>
          <span><i style={{ background: "#3b82f6" }} />Objective (Lift)</span>
          <span><i style={{ background: "#38bdf8" }} />Tow</span>
          <span><i style={{ background: "#ef4444" }} />No-Go / Obstacle</span>
          <span><i style={{ background: "#22c55e" }} />Delivered</span>
          <span className="muted">Grid {width}×{height} @ {resolution.toFixed(2)} m/cell · {entries.length} objects</span>
        </div>
      </div>
    ) : (
      <div className="empty-description" style={{ marginTop: 14 }}>
        Waiting for SLAM map from <code>/api/ros/map</code>. Click <strong>Read ROS map</strong> or start simulation.
      </div>
    )}
  </section>;
}
