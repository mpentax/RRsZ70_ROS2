import { useEffect, useRef, useState } from "react";
import {
  ApiError, cancelTask, deleteSession, json, listTasks, readOpsPlan, record,
  robotRpc, sendOpsControl, SESSION_EXPIRED, setControlSession, snapshot, startTask, stopRobot,
  updateWorld, type ObjectDecision, type OpsPlan, type RosState, type SessionStatus, type Setup,
  type Task, type TaskRequest, type WorldObject,
} from "./api.ts";
import { ActionTimeline } from "./components/ActionTimeline.tsx";
import { ArmControlPanel } from "./components/ArmControlPanel.tsx";
import { CameraFeed } from "./components/CameraFeed.tsx";
import { EngineeringPanel } from "./components/EngineeringPanel.tsx";
import { MapWorkspace } from "./components/MapWorkspace.tsx";
import { ObjectInspector } from "./components/ObjectInspector.tsx";
import { SetupForm } from "./components/SetupForm.tsx";
import { TankControls } from "./components/TankControls.tsx";
import { TaskList } from "./components/TaskList.tsx";

export { ArmControlPanel, MapWorkspace as MapCanvas, SetupForm, TaskList };

const ARM_STATES: Record<number, string> = { 0: 'UNKNOWN', 1: 'IN_ROBOT', 2: 'IN_PROCESS_POS', 3: 'WORKING_POS', 4: 'TRANSFER_POS' };
const GRAB_MODES: Record<number, string> = { 0: 'OFF', 1: 'MANUAL (flag=1)', 2: 'REMOTE_PICKUP (flag=2)' };
const GRAB_ACTIONS: Record<number, string> = {
  0: 'STOWED', 1: 'DEPLOYING', 2: 'STOWING', 3: 'WAITING', 4: 'GRASPING',
  5: 'PUTTING_DOWN', 7: 'CONTINUE', 8: 'MODE_CHANGING', 9: 'CONTINUE_GRAB', 10: 'CONTINUE_PUT_DOWN',
};
const ROBOT_STATES: Record<number, string> = {
  1: 'STARTING', 2: 'CHARGER_DISCONNECTED', 3: 'IDLE', 4: 'REMOTE_CONTROL_ACTIVE',
  5: 'CLEANING', 6: 'RETURNING_HOME', 7: 'MANUAL_MODE', 8: 'CHARGING',
  9: 'CHARGING_PROBLEM', 10: 'PAUSED', 11: 'SPOT_CLEANING', 12: 'ERROR',
  15: 'DOCKING', 16: 'GOING_TO_TARGET', 17: 'ZONED_CLEANING', 18: 'SEGMENT_CLEANING',
  26: 'GOING_TO_WASH_THE_MOP', 29: 'WASHING_THE_MOP', 32: 'PATROL',
  39: 'REMOTE_MANUAL', 40: 'PROGRAM_MODE', 41: 'ARM_RESETTING', 42: 'REMOTE_PICKUP', 100: 'CHARGING_COMPLETE',
};

function fmtDeg(val: unknown, transform: (deg: number) => number = d => d): string {
  return typeof val === 'number' && Number.isFinite(val) ? `${Math.round(transform(val * 180 / Math.PI))}°` : '—';
}

function urdfToVendorDeg(urdfRad: unknown[]): [string, string, string] {
  if (urdfRad.length < 3) return ['—', '—', '—'];
  const [r3, r4, r5] = urdfRad;
  return [fmtDeg(r3, d => d + 270), fmtDeg(r4, d => 180 - d), fmtDeg(r5, d => -d)];
}

export function App({ session }: { session: Promise<SessionStatus> }) {
  const [authenticated, setAuthenticated] = useState(false);
  const [setupSession, setSetupSession] = useState(false);
  const [setupAvailable, setSetupAvailable] = useState(false);
  const [accessMessage, setAccessMessage] = useState('');
  const [pin, setPin] = useState("");
  const [activeTab, setActiveTab] = useState<"operations" | "engineering">("operations");

  const [state, setState] = useState<RosState | null>(null);
  const [setup, setSetup] = useState<Setup | null>(null);
  const [tasks, setTasks] = useState<Task[]>([]);
  const [mapData, setMapData] = useState<Record<string, unknown> | null>(null);
  const [opsPlan, setOpsPlan] = useState<OpsPlan | null>(null);
  const [selectedObjectId, setSelectedObjectId] = useState<string | null>(null);

  const [color, setColor] = useState('yellow');
  const [dryRun, setDryRun] = useState(true);
  const [allowTowing, setAllowTowing] = useState(false);
  const [targetM3, setTargetM3] = useState('190');
  const [targetM4, setTargetM4] = useState('65');
  const [targetM5, setTargetM5] = useState('0');
  const [navX, setNavX] = useState('0.0');
  const [navY, setNavY] = useState('0.0');
  const [garmentCategory, setGarmentCategory] = useState('any');
  const [outcome, setOutcome] = useState<unknown>(null);
  const [error, setError] = useState("");
  const [connectionError, setConnectionError] = useState('');
  const [busy, setBusy] = useState(false);
  const [image, setImage] = useState("");
  const [autoStream, setAutoStream] = useState(false);
  const [sessionStopped, setSessionStopped] = useState(false);
  const [sessionBusy, setSessionBusy] = useState(false);
  const [holdToJog, setHoldToJog] = useState(false);
  const [tankMode, setTankMode] = useState(false);

  const holdTimerRef = useRef<ReturnType<typeof setInterval> | null>(null);
  const holdActiveRef = useRef(false);
  const imageGeneration = useRef(0);
  const controlStopped = sessionStopped || state?.session_enabled === false;

  function stopHoldJog(sendStop = true) {
    if (holdTimerRef.current !== null) {
      clearInterval(holdTimerRef.current);
      holdTimerRef.current = null;
    }
    if (holdActiveRef.current) {
      holdActiveRef.current = false;
      if (sendStop && !controlStopped) {
        void robotRpc({ method: 'app_stop_grasp', params: [], timeoutMs: 4000 }).then(setOutcome).catch(() => {});
      }
    }
  }

  function startHoldJog(command: { method: string; params: Record<string, unknown> }) {
    if (!holdToJog || busy || controlStopped) return;
    stopHoldJog(false);
    holdActiveRef.current = true;
    const fire = () => {
      if (!holdActiveRef.current || controlStopped) return;
      void robotRpc({ ...command, timeoutMs: 5000 }).then(setOutcome).catch(() => {});
    };
    fire();
    holdTimerRef.current = setInterval(fire, 650);
  }

  useEffect(() => () => stopHoldJog(false), []);

  async function controlSession(enabled: boolean) {
    setSessionBusy(true); setError('');
    if (!enabled) { setSessionStopped(true); setAutoStream(false); imageGeneration.current++; setImage(''); }
    try {
      const result = await setControlSession(enabled); setOutcome(result);
      setSessionStopped(!result.enabled);
      setState(previous => previous ? { ...previous, session_enabled: result.enabled } : previous);
      if (enabled && !result.enabled) setError('Resume failed; control and streams remain stopped.');
      else if (!enabled && (!result.streams_released || result.outcomes.some(o => o.dispatch !== 1 || o.response !== 1 || o.error_code !== 'NONE')))
        setError('Session release incomplete; check outcome details.');
    } catch { setError('Session stop/resume request failed.'); }
    finally { setSessionBusy(false); }
  }

  function applySession(value: SessionStatus) {
    setAuthenticated(value.authenticated);
    setSetupSession(value.scope === 'setup');
    setSetupAvailable(value.setupAvailable === true);
  }
  function clearControlState() {
    setAuthenticated(false); setState(null); setOutcome(null); setImage(""); setAutoStream(false);
  }
  async function setupUpdated() {
    if (setupSession) {
      const status = await json<SessionStatus>('/api/session');
      applySession(status);
      if (status.scope !== 'setup') {
        setSetup(null); setPin('');
        setAccessMessage('Setup complete. Sign in with your camera PIN.');
        return;
      }
    }
    setSetup(await json<Setup>('/api/setup'));
  }

  useEffect(() => {
    let active = true;
    void session.then(value => { if (active) applySession(value); }).catch(() => { if (active) setError("Session check failed."); });
    const expired = () => {
      clearControlState(); setSetupSession(false); setSetupAvailable(false); setPin(''); setSetup(null); setTasks([]);
      void json<SessionStatus>('/api/session').then(value => { if (active) applySession(value); }).catch(() => {});
    };
    window.addEventListener(SESSION_EXPIRED, expired);
    return () => { active = false; window.removeEventListener(SESSION_EXPIRED, expired); };
  }, [session]);

  useEffect(() => {
    if (!authenticated && !setupSession) return;
    const controller = new AbortController();
    void json<Setup>('/api/setup', { signal: controller.signal }).then(value => {
      if (!controller.signal.aborted) setSetup(value);
    }).catch(e => { if (!controller.signal.aborted) setError(e instanceof Error ? e.message : 'Setup unavailable.'); });
    return () => controller.abort();
  }, [authenticated, setupSession]);

  useEffect(() => () => { if (image) URL.revokeObjectURL(image); }, [image]);

  useEffect(() => {
    if (!authenticated) return;
    const controller = new AbortController();
    let timer: ReturnType<typeof setTimeout>;
    async function refresh() {
      try {
        const [s, t] = await Promise.all([
          json<RosState>('/api/ros/state', { signal: controller.signal }),
          listTasks(controller.signal),
        ]);
        if (!controller.signal.aborted) { setState(s); setTasks(t.tasks); setConnectionError(''); }
        const [mRes, pRes] = await Promise.allSettled([
          json<Record<string, unknown>>('/api/ros/map', { signal: controller.signal }),
          readOpsPlan(controller.signal),
        ]);
        if (!controller.signal.aborted) {
          if (mRes.status === 'fulfilled') setMapData(mRes.value);
          if (pRes.status === 'fulfilled') setOpsPlan(pRes.value);
        }
      } catch (e) {
        if (!controller.signal.aborted) { setState(null); setConnectionError(e instanceof Error ? e.message : 'ROS unavailable.'); }
      } finally {
        if (!controller.signal.aborted) timer = setTimeout(() => void refresh(), 1500);
      }
    }
    void refresh();
    return () => { controller.abort(); clearTimeout(timer); };
  }, [authenticated]);

  useEffect(() => {
    if (!authenticated || !autoStream || controlStopped) return;
    const controller = new AbortController();
    let timer: ReturnType<typeof setTimeout>;
    async function tick() {
      try {
        const generation = imageGeneration.current;
        const frame = await snapshot(controller.signal);
        if (!controller.signal.aborted && generation === imageGeneration.current) {
          setImage(URL.createObjectURL(frame));
        }
      } catch { /* retain last frame on transient timeout */ }
      finally {
        if (!controller.signal.aborted) timer = setTimeout(() => void tick(), 250);
      }
    }
    void tick();
    return () => { controller.abort(); clearTimeout(timer); };
  }, [authenticated, autoStream, controlStopped]);

  async function run(task: () => Promise<void>) {
    setBusy(true); setError("");
    try { await task(); } catch (e) {
      if (e instanceof ApiError && e.evidence) setOutcome(e.evidence);
      setError(e instanceof Error ? e.message : "Request failed; outcome unknown.");
    }
    finally { setBusy(false); }
  }

  function launchTask(request: TaskRequest, refreshList = false) {
    void run(async () => {
      const task = await startTask(request);
      setOutcome(task);
      if (refreshList) setTasks((await listTasks()).tasks);
    });
  }

  async function sendRpc(command: { method: string; params: unknown }, transport: "" | "local" | "cloud", timeout: string) {
    setOutcome(null);
    const timeoutMs = Number(timeout);
    if (!Number.isSafeInteger(timeoutMs) || timeoutMs <= 0) throw new Error("Timeout must be a positive integer.");
    if (timeoutMs > 30000) throw new Error('Timeout must not exceed 30000 ms.');
    setOutcome(await robotRpc({ ...command, ...(transport ? { transport } : {}), timeoutMs }));
  }

  async function refreshMapNow() {
    const [m, p] = await Promise.all([
      json<Record<string, unknown>>('/api/ros/map'),
      readOpsPlan().catch(() => null),
    ]);
    setMapData(m);
    if (p) setOpsPlan(p);
  }

  if (setupSession) return <main className="app-shell">
    <h1>Initial local setup</h1>
    <p className="muted">Setup only: control, camera and ROS access remain locked. Saving the camera PIN ends this setup session; then sign in normally.</p>
    {error && <p role="alert" className="error">{error}</p>}
    <SetupForm setup={setup} onUpdated={setupUpdated} />
    <button className="quiet" onClick={() => void run(async () => { await deleteSession(); setSetupSession(false); setSetup(null); })}>Exit setup</button>
  </main>;

  if (!authenticated) return <main className="access-page">
    <div className="access-shell">
      <div className="brand">
        <div className="brand-mark">R<span /></div>
        <div>
          <span className="brand-name">RoboClaw</span>
          <span className="brand-subtitle">ROBOROCK SAROS Z70 · ROBOT OPERATIONS PLATFORM</span>
        </div>
      </div>
      <section className="card access-card">
        <p className="eyebrow">OPERATOR AUTHENTICATION</p>
        <h1>RoboClaw</h1>
        {accessMessage && <p role="status" className="notice">{accessMessage}</p>}
        {setupAvailable ? <>
          <p className="muted">No camera PIN is saved. Pair your account and device locally before signing in. No service token is needed.</p>
          <button className="primary" disabled={busy} onClick={() => void run(async () => {
            try {
              applySession(await json<SessionStatus>('/api/session', { body: { setup: true } }));
            } catch (e) {
              if (e instanceof ApiError && e.status === 409) applySession(await json<SessionStatus>('/api/session'));
              throw e;
            }
          })}>Start local setup</button>
        </> : <>
          <p className="muted">Enter your configured Roborock camera pattern to unlock the local ROS 2 operations platform.</p>
          <form onSubmit={e => { e.preventDefault(); const value = pin; setPin(""); void run(async () => {
            const result = await json<SessionStatus>("/api/session", { body: { pin: value } }); applySession(result); setAccessMessage('');
          }); }}>
            <label>Camera PIN<input type="password" inputMode="numeric" pattern="[1-9]{4,12}" placeholder="4–12 digits (1–9)" autoComplete="off" value={pin} onChange={e => setPin(e.target.value)} /></label>
            <button className="primary" disabled={busy || !pin}>Sign in</button>
          </form>
        </>}
        {error && <p role="alert" className="error">{error}</p>}
        <div className="access-footnote">
          <span className="dot good-text" />
          <span>Camera PIN creates a same-origin session; never stored in browser storage.</span>
        </div>
      </section>
    </div>
  </main>;

  const robotState = record(state?.state);
  const cameraState = record(state?.camera);
  const armState = record(state?.arm);
  const batteryPct = state?.state?.battery_known ? Math.round(state.state.battery_fraction * 100) : null;
  const selectedCam = cameraState.selected_camera === 2 ? 'gripper' : 'front';
  const armValidity = record(armState.validity);
  const armJointsMsg = record(armState.joints);
  const armJointPositions = Array.isArray(armJointsMsg.position) ? armJointsMsg.position : [];
  const armPositions = Array.isArray(armState.position_rad) ? armState.position_rad : [];
  const armStateLabel = (typeof armState.state === 'number'
    ? (ARM_STATES[armState.state] ?? `STATE_${armState.state}`)
    : armValidity.value === 1 ? 'DEPLOYED (DEAD-RECKONED)'
    : armValidity.value === 2 ? 'DEPLOYED (OPTICALLY CALIBRATED)'
    : armValidity.value === 3 ? 'IN_ROBOT (STOWED)'
    : typeof armValidity.reason === 'string' && armValidity.reason ? armValidity.reason : 'UNAVAILABLE') + (armState.restored === true ? ' · RESTORED' : '');
  const [vendorM3, vendorM4, vendorM5] = armJointPositions.length >= 3
    ? urdfToVendorDeg(armJointPositions)
    : [fmtDeg(armPositions[0]), fmtDeg(armPositions[1]), fmtDeg(armPositions[2])];
  const robotStateCode = typeof robotState.robot_state === 'number' ? robotState.robot_state : typeof robotState.state_code === 'number' ? robotState.state_code : null;
  const robotStateName = robotStateCode !== null ? (ROBOT_STATES[robotStateCode] ?? `CODE_${robotStateCode}`) : 'UNKNOWN';
  const commonStatus = typeof robotState.common_status === 'number' ? robotState.common_status : null;
  const grabModeCode = commonStatus !== null ? ((commonStatus >> 10) & 3) : null;
  const grabActionCode = typeof robotState.grab_status === 'number' && robotState.grab_status_known
    ? robotState.grab_status
    : commonStatus !== null ? ((commonStatus >> 6) & 15) : null;
  const grabModeLabel = grabModeCode !== null ? (GRAB_MODES[grabModeCode] ?? `MODE_${grabModeCode}`) : '—';
  const grabActionLabel = grabActionCode !== null ? (GRAB_ACTIONS[grabActionCode] ?? `ACT_${grabActionCode}`) : '—';

  const worldObjects = record(mapData?.world_objects);
  const entries: WorldObject[] = Array.isArray(worldObjects.entries) ? (worldObjects.entries as WorldObject[]) : [];
  const selectedObject = entries.find(e => e.id === selectedObjectId) ?? null;
  const garmentsMsg = record(state?.garments);
  const liveGarments = Array.isArray(garmentsMsg.garments) ? garmentsMsg.garments.map(record) : [];
  const armUnknown = armValidity.value === 0 || armStateLabel.includes('UNKNOWN') || armStateLabel.includes('UNRECONCILED');
  const latestTask = tasks.length > 0 ? tasks[tasks.length - 1] : null;

  return <main className="app-shell">
    <header className="app-header ops-header">
      <div className="brand">
        <div className="brand-mark">R<span /></div>
        <div>
          <span className="brand-name">RoboClaw</span>
          <span className="brand-subtitle">SAROS Z70 · OPERATIONS PLATFORM</span>
        </div>
      </div>
      <div className="ops-tabs" role="tablist">
        <button type="button" role="tab" aria-selected={activeTab === "operations"} className={activeTab === "operations" ? "primary" : "quiet"} onClick={() => setActiveTab("operations")}>
          Operations
        </button>
        <button type="button" role="tab" aria-selected={activeTab === "engineering"} className={activeTab === "engineering" ? "primary" : "quiet"} onClick={() => setActiveTab("engineering")}>
          Engineering
        </button>
      </div>
      <div className="header-actions ops-header-actions">
        <span className={`badge ${state?.available ? 'good' : 'warning'}`}>
          <span className="dot" />{state?.available ? 'ROS driver available' : 'ROS unavailable'}{batteryPct !== null ? ` · ${batteryPct}%` : ''}
        </span>
        <button className="stop danger-stop" style={{ minHeight: 38, padding: "6px 14px", fontSize: 13 }} onClick={() => {
          stopHoldJog(false);
          void stopRobot().then(setOutcome).catch(e => setError(`Stop failed: ${e instanceof Error ? e.message : 'ROS response unavailable.'}`));
        }}>STOP ALL</button>
        <button className="stop danger" style={{ minHeight: 38, padding: "6px 11px", fontSize: 12 }} onClick={() => { stopHoldJog(false); void controlSession(false); }}>Stop control &amp; streams</button>
        {controlStopped && <button className="primary" style={{ minHeight: 38, padding: "6px 11px", fontSize: 12 }} disabled={sessionBusy} onClick={() => void controlSession(true)}>Resume control &amp; streams</button>}
        <button className="quiet" style={{ minHeight: 38, padding: "6px 11px", fontSize: 12 }} disabled={busy} onClick={() => void run(async () => { await deleteSession(); clearControlState(); })}>Sign out</button>
      </div>
    </header>

    {connectionError && <p role="alert" className="error" style={{ marginTop: 12 }}>{connectionError}</p>}
    {error && <p role="alert" className="error" style={{ marginTop: 10 }}>{error}</p>}
    {latestTask && (
      <div className="notice" role="status" style={{ marginTop: 10, display: "flex", justifyContent: "space-between", alignItems: "center", gap: 10, flexWrap: "wrap" }}>
        <span>
          Latest task: <strong>{latestTask.kind}</strong> · <code>{latestTask.status.toUpperCase()}</code>
          {typeof record(latestTask.result).status_code === "string" ? ` · ${String(record(latestTask.result).status_code)}` : ""}
          {typeof record(latestTask.result).detail === "string" && record(latestTask.result).detail ? ` — ${String(record(latestTask.result).detail)}` : ""}
        </span>
      </div>
    )}

    <section className="card operator-status ops-compact-bar">
      <div><span className="eyebrow">STATE</span><strong>{robotStateName}</strong><small>{state?.state?.connected ? 'Connected' : 'Offline'}</small></div>
      <div><span className="eyebrow">BATTERY</span><strong>{batteryPct !== null ? `${batteryPct}%` : '—'}</strong><small>{grabModeLabel}</small></div>
      <div><span className="eyebrow">ARM</span><strong>{armStateLabel}</strong><small>M3 {vendorM3} · M4 {vendorM4} · M5 {vendorM5}</small></div>
      <div><span className="eyebrow">OBJECTS</span><strong>{entries.length} tracked</strong><small>{entries.filter(e => e.decision === "pending_review" && e.relevance !== "completed").length} need Go/No-Go</small></div>
      <div><span className="eyebrow">OPS MODE</span><strong>{(opsPlan?.mode ?? 'idle').toUpperCase()}</strong><small>{opsPlan?.current_action?.label ?? 'Ready'}</small></div>
    </section>

    <div className={`ops-workspace-grid ${activeTab === "engineering" ? "ops-view-hidden" : ""}`}>
      <div className="ops-main-col">
        <MapWorkspace
          mapData={mapData}
          opsPlan={opsPlan}
          busy={busy}
          controlStopped={controlStopped}
          armUnknown={armUnknown}
          onReadMap={() => void run(refreshMapNow)}
          selectedTarget={{ x: Number(navX) || 0, y: Number(navY) || 0 }}
          onSelectTarget={(x, y) => { setNavX(x.toFixed(2)); setNavY(y.toFixed(2)); }}
          onNavigateTo={(x, y) => launchTask({
            kind: "pin_and_go",
            goal: { target_x_m: x, target_y_m: y, max_duration_s: 120, dry_run: false },
          }, true)}
          onAnchorArmStowed={() => void run(async () => {
            setOutcome(await json('/api/ros/arm/anchor', { body: { anchor: 'stowed', reason: 'OPERATOR_CONFIRMED_STOWED' }, action: true }));
          })}
          selectedObjectId={selectedObjectId}
          onSelectObject={obj => setSelectedObjectId(obj?.id ?? null)}
          onSetDropZone={(x, y) => void run(async () => {
            await sendOpsControl({ action: "set_drop_zone", x_m: x, y_m: y });
            await refreshMapNow();
          })}
        />
        <CameraFeed
          image={image}
          activeCamera={selectedCam}
          autoStream={autoStream}
          busy={busy}
          controlStopped={controlStopped}
          garments={liveGarments}
          onToggleStream={() => setAutoStream(v => !v)}
          onSnapshot={() => void run(async () => {
            const gen = imageGeneration.current;
            const blob = await snapshot(new AbortController().signal);
            if (gen === imageGeneration.current) setImage(URL.createObjectURL(blob));
          })}
          onSelectCamera={cam => void run(async () => {
            setOutcome(await json('/api/ros/camera/select', { body: { camera: cam }, action: true }));
          })}
        />
        <TankControls
          enabled={tankMode}
          autonomousActive={opsPlan?.mode === "running"}
          activeCamera={selectedCam}
          controlStopped={controlStopped}
          onSetEnabled={next => {
            setTankMode(next);
            if (next && opsPlan?.mode === "running") {
              void sendOpsControl({ action: "pause" }).catch(() => {});
            }
          }}
          onToggleCamera={() => void run(async () => {
            const next = selectedCam === "front" ? "gripper" : "front";
            setOutcome(await json('/api/ros/camera/select', { body: { camera: next }, action: true }));
          })}
          onToggleAutonomous={() => {
            if (tankMode) {
              setTankMode(false);
              if (opsPlan?.mode === "paused") {
                void run(async () => {
                  setOutcome(await sendOpsControl({ action: "resume" }));
                  await refreshMapNow();
                });
              } else {
                const drop = opsPlan?.drop_zone ?? { x: Number(navX) || 0, y: Number(navY) || 0 };
                launchTask({
                  kind: "patrol_collect",
                  goal: { drop_x_m: drop.x, drop_y_m: drop.y, max_duration_s: 600, max_items: 5, allow_towing: allowTowing, dry_run: false },
                }, true);
              }
            } else {
              if (opsPlan?.mode === "running") {
                void sendOpsControl({ action: "pause" }).catch(() => {});
              }
              setTankMode(true);
            }
          }}
          onOutcome={setOutcome}
        />
      </div>

      <div className="ops-side-col">
        <ObjectInspector
          entries={entries}
          selectedObject={selectedObject}
          busy={busy}
          controlStopped={controlStopped}
          onSelectObject={obj => setSelectedObjectId(obj?.id ?? null)}
          onDecide={(obj: WorldObject, decision: ObjectDecision, reason: string) => void run(async () => {
            setOutcome(await updateWorld({ action: "decide", id: obj.id, track_id: obj.track_id || obj.id, decision, reason }));
            await refreshMapNow();
          })}
          onPrioritize={(obj: WorldObject) => void run(async () => {
            setOutcome(await sendOpsControl({ action: "prioritize_object", id: obj.id }));
            await refreshMapNow();
          })}
          onClearWorld={() => void run(async () => {
            setOutcome(await updateWorld({ action: "clear" }));
            setSelectedObjectId(null);
            await refreshMapNow();
          })}
        />

        <ActionTimeline
          opsPlan={opsPlan}
          tasks={tasks}
          busy={busy}
          controlStopped={controlStopped}
          navX={navX}
          navY={navY}
          garmentCategory={garmentCategory}
          dryRun={dryRun}
          allowTowing={allowTowing}
          setNavX={setNavX}
          setNavY={setNavY}
          setGarmentCategory={setGarmentCategory}
          setDryRun={setDryRun}
          setAllowTowing={setAllowTowing}
          onLaunchTask={req => launchTask(req, true)}
          onOpsControl={payload => void run(async () => {
            setOutcome(await sendOpsControl(payload));
            await refreshMapNow();
          })}
          onCancelTask={id => void run(async () => {
            setOutcome(await cancelTask(id));
            setTasks((await listTasks()).tasks);
          })}
          onHighlightTarget={([x, y]) => { setNavX(x.toFixed(2)); setNavY(y.toFixed(2)); }}
        />
      </div>
    </div>

    <EngineeringPanel
      open={activeTab === "engineering"}
      busy={busy}
      controlStopped={controlStopped}
      tasks={tasks}
      color={color}
      setColor={setColor}
      dryRun={dryRun}
      targetM3={targetM3}
      targetM4={targetM4}
      targetM5={targetM5}
      setTargetM3={setTargetM3}
      setTargetM4={setTargetM4}
      setTargetM5={setTargetM5}
      grabModeCode={grabModeCode}
      grabModeLabel={grabModeLabel}
      grabActionLabel={grabActionLabel}
      holdToJog={holdToJog}
      setHoldToJog={setHoldToJog}
      startHoldJog={startHoldJog}
      stopHoldJog={stopHoldJog}
      launchTask={req => launchTask(req, true)}
      cancelTaskById={id => void run(async () => {
        setOutcome(await cancelTask(id));
        setTasks((await listTasks()).tasks);
      })}
      sendRpc={sendRpc}
      run={run}
      setOutcome={setOutcome}
      outcome={outcome}
    />

    <SetupForm setup={setup} onUpdated={setupUpdated} />

    <footer className="app-footer">
      <span>ROBOCLAW · ROBOROCK SAROS Z70 ROBOT OPERATIONS PLATFORM</span>
      <span>SHARED ROS 2 AUTHORITY · FOXGLOVE WS :8765 · WEB :57010</span>
    </footer>
  </main>;
}
