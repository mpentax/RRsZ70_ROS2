import { useState } from "react";
import {
  listGoals, record, validateGoal,
  type GoalCatalog, type Task, type TaskRequest,
} from "../api.ts";
import { ArmControlPanel } from "./ArmControlPanel.tsx";
import { TaskList } from "./TaskList.tsx";

const COLORS = ['yellow', 'purple', 'blue', 'green', 'orange'] as const;

export interface EngineeringPanelProps {
  open: boolean;
  busy: boolean;
  controlStopped: boolean;
  tasks: Task[];
  color: string;
  setColor: (v: string) => void;
  dryRun: boolean;
  targetM3: string;
  targetM4: string;
  targetM5: string;
  setTargetM3: (v: string) => void;
  setTargetM4: (v: string) => void;
  setTargetM5: (v: string) => void;
  grabModeCode: number | null;
  grabModeLabel: string;
  grabActionLabel: string;
  holdToJog: boolean;
  setHoldToJog: (v: boolean) => void;
  startHoldJog: (command: { method: string; params: Record<string, unknown> }) => void;
  stopHoldJog: (sendStop?: boolean) => void;
  launchTask: (task: TaskRequest) => void;
  cancelTaskById: (id: string) => void;
  sendRpc: (command: { method: string; params: unknown }, transport: "" | "local" | "cloud", timeout: string) => Promise<void>;
  run: (work: () => Promise<void>) => Promise<void>;
  setOutcome: (outcome: unknown) => void;
  outcome: unknown;
}

export function EngineeringPanel({
  open, busy, controlStopped, tasks, color, setColor, dryRun,
  targetM3, targetM4, targetM5, setTargetM3, setTargetM4, setTargetM5,
  grabModeCode, grabModeLabel, grabActionLabel,
  holdToJog, setHoldToJog, startHoldJog, stopHoldJog,
  launchTask, cancelTaskById, sendRpc, run, setOutcome, outcome,
}: EngineeringPanelProps) {
  const [catalog, setCatalog] = useState<GoalCatalog | null>(null);
  const [simKind, setSimKind] = useState("pick");
  const [simGoalJson, setSimGoalJson] = useState('{"color":"yellow","dry_run":true}');
  const [simContextJson, setSimContextJson] = useState("{}");
  const [method, setMethod] = useState("get_status");
  const [params, setParams] = useState("[]");
  const [transport, setTransport] = useState<"" | "local" | "cloud">("");
  const [timeout, setTimeoutValue] = useState("12000");

  return <details className="card engineering-drawer" open={open}>
    <summary>Engineering &amp; Diagnostics <span className="muted">Arm jog, goal simulator, raw RPC, tasks</span></summary>
    <div className="engineering-grid">
      <div className="card" style={{ padding: 18 }}>
        <div className="section-heading" style={{ marginBottom: 14 }}>
          <div>
            <p className="eyebrow">MANIPULATION &amp; ARM JOG</p>
            <h3>Direct Arm &amp; Color Pick Controls</h3>
          </div>
          <label style={{ margin: 0, width: 140 }}>
            <select value={color} onChange={e => setColor(e.target.value)}>
              {COLORS.map(c => <option key={c} value={c}>{c}</option>)}
            </select>
          </label>
        </div>
        <form className="button-row" style={{ marginTop: 0 }} onSubmit={e => { e.preventDefault(); launchTask({ kind: 'pick', goal: { color, dry_run: dryRun } }); }}>
          <button disabled={busy || controlStopped}>Start Pick</button>
          <button type="button" className="quiet" disabled={busy || controlStopped} onClick={() => launchTask({ kind: 'stack', goal: { base_color: 'yellow', middle_color: 'purple', top_color: 'blue', dry_run: dryRun } })}>Stack 3</button>
        </form>
        <ArmControlPanel
          busy={busy} controlStopped={controlStopped} color={color}
          targetM3={targetM3} targetM4={targetM4} targetM5={targetM5}
          setTargetM3={setTargetM3} setTargetM4={setTargetM4} setTargetM5={setTargetM5}
          grabModeCode={grabModeCode} grabModeLabel={grabModeLabel} grabActionLabel={grabActionLabel}
          holdToJog={holdToJog} setHoldToJog={setHoldToJog}
          startHoldJog={startHoldJog} stopHoldJog={stopHoldJog}
          launchTask={launchTask} setOutcome={setOutcome}
        />
      </div>

      <div style={{ display: "grid", gap: 18, alignContent: "start" }}>
        <section className="card" style={{ padding: 18 }}>
          <div className="section-heading" style={{ marginBottom: 12 }}>
            <div>
              <p className="eyebrow">GOAL CATALOG &amp; DRY-RUN SIMULATOR</p>
              <h3>Validate &amp; Simulate Goals</h3>
            </div>
            <button type="button" className="quiet" disabled={busy} onClick={() => void run(async () => setCatalog(await listGoals()))}>Load goal catalog</button>
          </div>
          {catalog?.goals?.length ? (
            <div className="chip-row" style={{ marginBottom: 10 }}>
              {catalog.goals.map(g => (
                <button key={g.kind} type="button" className={`chip ${simKind === g.kind ? 'chip-active' : ''}`} onClick={() => {
                  setSimKind(g.kind);
                  const defaults: Record<string, unknown> = {
                    color: 'yellow', dry_run: true, base_color: 'yellow', middle_color: 'purple', top_color: 'blue',
                    target_x_m: 0, target_y_m: 0, max_duration_s: 120, category: 'any', drop_x_m: 0, drop_y_m: 0,
                    max_items: 5, allow_towing: false, settle: true, m3_deg: 190, m4_deg: 65, m5_deg: 0,
                    joint: 34, direction: 1, operation: 1, lift_steps: 2, verify_color: '',
                  };
                  const tmpl: Record<string, unknown> = {};
                  for (const f of g.fields ?? []) tmpl[f] = defaults[f] ?? (g.field_types?.[f] === 'boolean' ? false : g.field_types?.[f]?.startsWith('string') ? '' : 0);
                  setSimGoalJson(JSON.stringify(tmpl));
                }}>{g.kind}</button>
              ))}
            </div>
          ) : null}
          <div className="form-grid">
            <label>Goal kind<input value={simKind} onChange={e => setSimKind(e.target.value)} /></label>
            <label>Goal JSON<input value={simGoalJson} onChange={e => setSimGoalJson(e.target.value)} /></label>
          </div>
          <label>Simulation context overrides (JSON)<input value={simContextJson} onChange={e => setSimContextJson(e.target.value)} /></label>
          <div className="button-row" style={{ marginTop: 12, marginBottom: 0 }}>
            <button type="button" className="primary" disabled={busy} onClick={() => void run(async () => {
              const res = await validateGoal({
                kind: simKind,
                goal: record(JSON.parse(simGoalJson)),
                simulate: true,
                context: record(JSON.parse(simContextJson)),
              });
              setOutcome(res);
            })}>Simulate Goal</button>
            <button type="button" className="quiet" disabled={busy || controlStopped} onClick={() => {
              try {
                launchTask({ kind: simKind, goal: record(JSON.parse(simGoalJson)) });
              } catch (e) {
                setOutcome({ error: e instanceof Error ? e.message : "Invalid goal JSON" });
              }
            }}>Dispatch Custom Goal</button>
          </div>
        </section>

        <section className="card" style={{ padding: 18 }}>
          <p className="eyebrow">SHARED ROS TASKS ({tasks.length})</p>
          <TaskList tasks={tasks} cancel={cancelTaskById} />
        </section>

        <details className="card diagnostics" style={{ marginTop: 0, padding: 18 }}>
          <summary>Advanced vendor RPC <span className="muted">Same ROS dispatcher</span></summary>
          <div className="button-row" style={{ margin: '10px 0' }}>
            {[['get_status', '[]'], ['get_camera_status', '[]'], ['app_get_arm_status', '[]'], ['app_open_gripper', '{}'], ['app_stop_grasp', '[]']].map(([m, p]) => (
              <button key={m} type="button" className="chip" onClick={() => { setMethod(m!); setParams(p!); }}>{m}</button>
            ))}
          </div>
          <div className="form-grid">
            <label>Transport<select value={transport} onChange={e => setTransport(e.target.value as typeof transport)}><option value="">Service default</option><option>local</option><option>cloud</option></select></label>
            <label>Timeout (ms)<input value={timeout} onChange={e => setTimeoutValue(e.target.value)} /></label>
          </div>
          <form onSubmit={e => { e.preventDefault(); void run(() => sendRpc({ method, params: JSON.parse(params) }, transport, timeout)); }}>
            <label>Method<input required value={method} onChange={e => setMethod(e.target.value)} /></label>
            <label>Params (JSON)<textarea rows={3} value={params} onChange={e => setParams(e.target.value)} /></label>
            <button className="primary" style={{ marginTop: 12 }} disabled={busy || controlStopped}>Send RPC once</button>
          </form>
        </details>

        {outcome !== null && (
          <section className="card" style={{ padding: 18 }}>
            <p className="eyebrow">LATEST COMMAND OUTCOME</p>
            <pre className="readings" style={{ margin: 0 }}>{JSON.stringify(outcome, null, 2)}</pre>
          </section>
        )}
      </div>
    </div>
  </details>;
}
