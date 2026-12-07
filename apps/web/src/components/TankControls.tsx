import { useCallback, useEffect, useRef, useState, type PointerEvent } from "react";
import { robotRpc } from "../api.ts";

export interface TankControlsProps {
  enabled: boolean;
  autonomousActive: boolean;
  activeCamera: "front" | "gripper";
  controlStopped: boolean;
  onSetEnabled: (enabled: boolean) => void;
  onToggleAutonomous: () => void;
  onToggleCamera: () => void;
  onOutcome?: (outcome: unknown) => void;
}

type SpeedPreset = "precision" | "normal" | "turbo";

const SPEED_PRESETS: Record<SpeedPreset, { label: string; velocity: number; omega: number }> = {
  precision: { label: "Precision", velocity: 0.12, omega: 0.55 },
  normal: { label: "Normal", velocity: 0.25, omega: 1.4 },
  turbo: { label: "Turbo (Shift)", velocity: 0.30, omega: 2.6 },
};

const ARROW_DIRECTIONS: Record<string, { direction: 1 | 2 | 3 | 4; label: string }> = {
  ArrowUp: { direction: 1, label: "Arm Up" },
  ArrowDown: { direction: 2, label: "Arm Down" },
  ArrowRight: { direction: 3, label: "Arm Forward" },
  ArrowLeft: { direction: 4, label: "Arm Back" },
};

const WASD_KEYS = new Set(["w", "a", "s", "d"]);

function isTypingTarget(target: EventTarget | null): boolean {
  if (!target || !(target instanceof HTMLElement)) return false;
  const tag = target.tagName;
  return tag === "INPUT" || tag === "TEXTAREA" || tag === "SELECT" || target.isContentEditable;
}

function sleep(ms: number): Promise<void> {
  return new Promise(resolve => setTimeout(resolve, ms));
}

export function TankControls({
  enabled, autonomousActive, activeCamera, controlStopped, onSetEnabled, onToggleAutonomous, onToggleCamera, onOutcome,
}: TankControlsProps) {
  const [pressed, setPressed] = useState<string[]>([]);
  const [pinched, setPinched] = useState(false);
  const [preset, setPreset] = useState<SpeedPreset>("normal");
  const [shiftHeld, setShiftHeld] = useState(false);
  const [lastAction, setLastAction] = useState("Standby");

  const keysRef = useRef<Set<string>>(new Set());
  const rcReadyRef = useRef<Promise<void> | null>(null);
  const rcReadyGenRef = useRef(0);
  const rcTeardownRef = useRef<Promise<void> | null>(null);
  const rcStartedRef = useRef(false);
  const rcSessionGenRef = useRef(0);
  const seqRef = useRef(1);
  const driveLoopRunningRef = useRef(false);
  const driveGenRef = useRef(0);
  const armLoopRunningRef = useRef(false);
  const armGenRef = useRef(0);
  const qeChordFiredRef = useRef(false);
  const pinchedRef = useRef(false);
  const presetRef = useRef<SpeedPreset>(preset);
  const shiftRef = useRef(false);
  const enabledRef = useRef(enabled);
  const controlStoppedRef = useRef(controlStopped);
  const activeCameraRef = useRef(activeCamera);
  const onToggleAutonomousRef = useRef(onToggleAutonomous);
  const onToggleCameraRef = useRef(onToggleCamera);
  const onOutcomeRef = useRef(onOutcome);

  enabledRef.current = enabled;
  controlStoppedRef.current = controlStopped;
  presetRef.current = preset;
  activeCameraRef.current = activeCamera;
  onToggleAutonomousRef.current = onToggleAutonomous;
  onToggleCameraRef.current = onToggleCamera;
  onOutcomeRef.current = onOutcome;

  const syncPressed = useCallback(() => {
    setPressed(Array.from(keysRef.current));
  }, []);

  const teardownRcSession = useCallback(() => {
    const p = robotRpc({ method: "app_rc_stop", params: [], timeoutMs: 2500 })
      .catch(() => {})
      .then(() => robotRpc({ method: "app_rc_end", params: [], timeoutMs: 2500 }))
      .catch(() => {})
      .then(() => robotRpc({ method: "app_pick_up_enter_exit", params: { flag: 0 }, timeoutMs: 2500 }))
      .then(r => { onOutcomeRef.current?.(r); })
      .catch(() => {})
      .finally(() => {
        if (rcTeardownRef.current === p) rcTeardownRef.current = null;
      });
    rcTeardownRef.current = p;
    return p;
  }, []);

  const ensureRcStarted = useCallback(async () => {
    while (!rcStartedRef.current && enabledRef.current && !controlStoppedRef.current) {
      if (rcReadyRef.current) {
        const readyGen = rcReadyGenRef.current;
        await rcReadyRef.current;
        if (readyGen === rcSessionGenRef.current) return;
        continue;
      }
      if (rcTeardownRef.current) {
        await rcTeardownRef.current;
        continue;
      }
      const sessionGen = rcSessionGenRef.current;
      rcReadyGenRef.current = sessionGen;
      let startPromise: Promise<void> | null = null;
      startPromise = (async () => {
        try {
          await robotRpc({ method: "app_rc_start", params: [], timeoutMs: 4000 });
          if (rcSessionGenRef.current !== sessionGen || !enabledRef.current || controlStoppedRef.current) {
            rcStartedRef.current = false;
            if (!controlStoppedRef.current) await teardownRcSession();
            return;
          }
          rcStartedRef.current = true;
        } catch {
          rcStartedRef.current = false;
        } finally {
          if (rcReadyRef.current === startPromise) rcReadyRef.current = null;
        }
      })();
      rcReadyRef.current = startPromise;
      await startPromise;
      if (sessionGen === rcSessionGenRef.current) return;
    }
  }, [teardownRcSession]);

  const stopDrive = useCallback((endSession = false) => {
    driveGenRef.current += 1;
    driveLoopRunningRef.current = false;
    if (endSession) {
      rcSessionGenRef.current += 1;
    }
    if (rcStartedRef.current && !controlStoppedRef.current) {
      if (endSession) {
        rcStartedRef.current = false;
        teardownRcSession();
      } else {
        void robotRpc({ method: "app_rc_stop", params: [], timeoutMs: 2500 }).then(r => onOutcomeRef.current?.(r)).catch(() => {});
      }
    } else if (endSession) {
      rcStartedRef.current = false;
    }
  }, [teardownRcSession]);

  const stopArm = useCallback(() => {
    armGenRef.current += 1;
    if (armLoopRunningRef.current) {
      armLoopRunningRef.current = false;
      if (!controlStoppedRef.current) {
        void robotRpc({ method: "app_stop_grasp", params: [], timeoutMs: 2500 }).then(r => onOutcomeRef.current?.(r)).catch(() => {});
      }
    }
  }, []);

  const runDriveLoop = useCallback(async () => {
    if (driveLoopRunningRef.current) return;
    const gen = ++driveGenRef.current;
    driveLoopRunningRef.current = true;
    await ensureRcStarted();
    while (driveGenRef.current === gen && driveLoopRunningRef.current && enabledRef.current && !controlStoppedRef.current) {
      const keys = keysRef.current;
      const forward = (keys.has("w") ? 1 : 0) - (keys.has("s") ? 1 : 0);
      const turn = (keys.has("a") ? 1 : 0) - (keys.has("d") ? 1 : 0);
      if (forward === 0 && turn === 0) break;
      const activePreset = shiftRef.current ? SPEED_PRESETS.turbo : SPEED_PRESETS[presetRef.current];
      const velocity = Number((forward * activePreset.velocity).toFixed(2));
      const omega = Number((turn * activePreset.omega).toFixed(2));
      const seqnum = seqRef.current++;
      setLastAction(`Drive v=${velocity} m/s · ω=${omega} rad/s`);
      try {
        const res = await robotRpc({
          method: "app_rc_move",
          params: [{ velocity, omega, duration: 1500, seqnum }],
          timeoutMs: 2500,
        });
        onOutcomeRef.current?.(res);
      } catch {
        // Continue while key remains held; transient timeouts recover on next tick.
      }
      if (driveGenRef.current !== gen || !driveLoopRunningRef.current) break;
      await sleep(150);
    }
    if (driveGenRef.current === gen) {
      const wasRunning = driveLoopRunningRef.current;
      driveLoopRunningRef.current = false;
      if (wasRunning && rcStartedRef.current && !controlStoppedRef.current) {
        void robotRpc({ method: "app_rc_stop", params: [], timeoutMs: 2500 }).then(r => onOutcomeRef.current?.(r)).catch(() => {});
      }
    }
  }, [ensureRcStarted]);

  const runArmLoop = useCallback(async () => {
    if (armLoopRunningRef.current) return;
    const gen = ++armGenRef.current;
    armLoopRunningRef.current = true;
    while (armGenRef.current === gen && armLoopRunningRef.current && enabledRef.current && !controlStoppedRef.current) {
      const keys = keysRef.current;
      const activeArrow = Object.keys(ARROW_DIRECTIONS).find(k => keys.has(k));
      if (!activeArrow) break;
      const { direction, label } = ARROW_DIRECTIONS[activeArrow]!;
      setLastAction(label);
      try {
        const res = await robotRpc({
          method: "app_arm_direction_move",
          params: { direction },
          timeoutMs: 3000,
        });
        onOutcomeRef.current?.(res);
      } catch {
        // Continue while held.
      }
      if (armGenRef.current !== gen || !armLoopRunningRef.current) break;
      await sleep(140);
    }
    if (armGenRef.current === gen) {
      const wasRunning = armLoopRunningRef.current;
      armLoopRunningRef.current = false;
      if (wasRunning && !controlStoppedRef.current) {
        void robotRpc({ method: "app_stop_grasp", params: [], timeoutMs: 2500 }).then(r => onOutcomeRef.current?.(r)).catch(() => {});
      }
    }
  }, []);

  const togglePinch = useCallback(() => {
    if (!enabledRef.current || controlStoppedRef.current) return;
    const next = !pinchedRef.current;
    pinchedRef.current = next;
    setPinched(next);
    setLastAction(next ? "Gripper Closed (Pinch)" : "Gripper Open (Release)");
    void robotRpc(
      next
        ? { method: "app_grip", params: { flag: 0 }, timeoutMs: 4000 }
        : { method: "app_put_down", params: {}, timeoutMs: 4000 },
    ).then(r => onOutcomeRef.current?.(r)).catch(() => {});
  }, []);

  // Pre-enter RC mode when Tank Controls turns on; cleanly exit RC when off.
  useEffect(() => {
    if (enabled && !controlStopped) {
      void ensureRcStarted();
    } else {
      keysRef.current.clear();
      shiftRef.current = false;
      setShiftHeld(false);
      syncPressed();
      stopDrive(true);
      stopArm();
    }
  }, [enabled, controlStopped, ensureRcStarted, stopDrive, stopArm, syncPressed]);

  // Global keyboard listener for WASD, Arrows, Space, R, Shift, and Q+E chord.
  useEffect(() => {
    const onKeyDown = (e: KeyboardEvent) => {
      if (isTypingTarget(e.target) || controlStoppedRef.current) return;
      if (e.key === "Shift") {
        shiftRef.current = true;
        setShiftHeld(true);
        return;
      }
      const key = e.key.length === 1 ? e.key.toLowerCase() : e.key;

      // Q+E chord works globally to toggle between Tank Controls and Autonomous Mode.
      if (key === "q" || key === "e") {
        keysRef.current.add(key);
        syncPressed();
        if (keysRef.current.has("q") && keysRef.current.has("e") && !qeChordFiredRef.current) {
          qeChordFiredRef.current = true;
          e.preventDefault();
          stopDrive(true);
          stopArm();
          setLastAction(enabledRef.current ? "Switching to Autonomous Mode (Q+E)" : "Switching to Tank Controls (Q+E)");
          onToggleAutonomousRef.current();
        }
        return;
      }

      if (!enabledRef.current) return;

      if (key === "r") {
        e.preventDefault();
        if (!e.repeat) {
          keysRef.current.add("r");
          syncPressed();
          setLastAction(`Switch camera → ${activeCameraRef.current === "front" ? "gripper" : "front"}`);
          onToggleCameraRef.current();
        }
        return;
      }

      if (key === " " || e.code === "Space") {
        e.preventDefault();
        if (!e.repeat) {
          keysRef.current.add(" ");
          syncPressed();
          togglePinch();
        }
        return;
      }

      if (WASD_KEYS.has(key)) {
        e.preventDefault();
        keysRef.current.add(key);
        syncPressed();
        void runDriveLoop();
        return;
      }

      if (key in ARROW_DIRECTIONS) {
        e.preventDefault();
        keysRef.current.add(key);
        syncPressed();
        void runArmLoop();
      }
    };

    const onKeyUp = (e: KeyboardEvent) => {
      if (e.key === "Shift") {
        shiftRef.current = false;
        setShiftHeld(false);
        return;
      }
      const key = e.key.length === 1 ? e.key.toLowerCase() : e.key;
      const normKey = e.code === "Space" ? " " : key;
      if (!keysRef.current.has(normKey)) return;
      keysRef.current.delete(normKey);
      syncPressed();

      if (normKey === "q" || normKey === "e") {
        if (!keysRef.current.has("q") && !keysRef.current.has("e")) {
          qeChordFiredRef.current = false;
        }
        return;
      }
      if (WASD_KEYS.has(normKey)) {
        if (!Array.from(WASD_KEYS).some(k => keysRef.current.has(k))) stopDrive(false);
        else if (enabledRef.current && !controlStoppedRef.current) void runDriveLoop();
      }
      if (normKey in ARROW_DIRECTIONS && !Object.keys(ARROW_DIRECTIONS).some(k => keysRef.current.has(k))) {
        stopArm();
      }
    };

    const onBlur = () => {
      keysRef.current.clear();
      shiftRef.current = false;
      setShiftHeld(false);
      qeChordFiredRef.current = false;
      syncPressed();
      stopDrive(false);
      stopArm();
    };

    window.addEventListener("keydown", onKeyDown);
    window.addEventListener("keyup", onKeyUp);
    window.addEventListener("blur", onBlur);
    return () => {
      window.removeEventListener("keydown", onKeyDown);
      window.removeEventListener("keyup", onKeyUp);
      window.removeEventListener("blur", onBlur);
      stopDrive(true);
      stopArm();
    };
  }, [runArmLoop, runDriveLoop, stopArm, stopDrive, syncPressed, togglePinch]);

  const holdKey = (key: string) => ({
    onPointerDown: (e: PointerEvent<HTMLButtonElement>) => {
      e.preventDefault();
      if (!enabled || controlStopped) return;
      try { e.currentTarget.setPointerCapture(e.pointerId); } catch { /* ignore */ }
      keysRef.current.add(key);
      syncPressed();
      if (WASD_KEYS.has(key)) void runDriveLoop();
      else if (key in ARROW_DIRECTIONS) void runArmLoop();
    },
    onPointerUp: (e: PointerEvent<HTMLButtonElement>) => {
      try { e.currentTarget.releasePointerCapture(e.pointerId); } catch { /* ignore */ }
      if (!keysRef.current.has(key)) return;
      keysRef.current.delete(key);
      syncPressed();
      if (WASD_KEYS.has(key) && !Array.from(WASD_KEYS).some(k => keysRef.current.has(k))) stopDrive(false);
      if (key in ARROW_DIRECTIONS && !Object.keys(ARROW_DIRECTIONS).some(k => keysRef.current.has(k))) stopArm();
    },
    onPointerCancel: () => {
      if (!keysRef.current.has(key)) return;
      keysRef.current.delete(key);
      syncPressed();
      if (WASD_KEYS.has(key) && !Array.from(WASD_KEYS).some(k => keysRef.current.has(k))) stopDrive(false);
      if (key in ARROW_DIRECTIONS && !Object.keys(ARROW_DIRECTIONS).some(k => keysRef.current.has(k))) stopArm();
    },
    onLostPointerCapture: () => {
      if (!keysRef.current.has(key)) return;
      keysRef.current.delete(key);
      syncPressed();
      if (WASD_KEYS.has(key) && !Array.from(WASD_KEYS).some(k => keysRef.current.has(k))) stopDrive(false);
      if (key in ARROW_DIRECTIONS && !Object.keys(ARROW_DIRECTIONS).some(k => keysRef.current.has(k))) stopArm();
    },
  });

  const isDown = (k: string) => pressed.includes(k);
  const activeSpeed = shiftHeld ? SPEED_PRESETS.turbo : SPEED_PRESETS[preset];

  return <section className={`card tank-controls-card ${enabled ? "tank-active" : ""}`}>
    <div className="section-heading" style={{ marginBottom: 12 }}>
      <div>
        <p className="eyebrow">DIRECT TELEOPERATION · KEYBOARD HUD</p>
        <h2>Tank Controls Mode</h2>
      </div>
      <div className="button-row" style={{ margin: 0 }}>
        <span className={`badge ${enabled ? "warning" : autonomousActive ? "good" : ""}`}>
          <span className="dot" />{enabled ? "MANUAL · TANK" : autonomousActive ? "AUTONOMOUS" : "STANDBY"}
        </span>
        <button
          type="button"
          className={enabled ? "primary" : "quiet"}
          disabled={controlStopped}
          onClick={() => onSetEnabled(!enabled)}
        >
          {enabled ? "Exit Tank Controls" : "Enable Tank Controls"}
        </button>
      </div>
    </div>

    <div className="chip-row" style={{ marginBottom: 12 }}>
      {(["precision", "normal", "turbo"] as const).map(p => (
        <button
          key={p}
          type="button"
          className={`chip ${(shiftHeld ? "turbo" : preset) === p ? "chip-active" : ""}`}
          onClick={() => setPreset(p)}
        >
          {SPEED_PRESETS[p].label} ({SPEED_PRESETS[p].velocity} m/s · {SPEED_PRESETS[p].omega} rad/s)
        </button>
      ))}
    </div>

    <div className="tank-hud-grid">
      <div className="tank-pad-group">
        <span className="eyebrow">CHASSIS (WASD)</span>
        <div className="key-cluster">
          <div />
          <button type="button" className={`keycap ${isDown("w") ? "key-down" : ""}`} disabled={!enabled || controlStopped} {...holdKey("w")}>W</button>
          <div />
          <button type="button" className={`keycap ${isDown("a") ? "key-down" : ""}`} disabled={!enabled || controlStopped} {...holdKey("a")}>A</button>
          <button type="button" className={`keycap ${isDown("s") ? "key-down" : ""}`} disabled={!enabled || controlStopped} {...holdKey("s")}>S</button>
          <button type="button" className={`keycap ${isDown("d") ? "key-down" : ""}`} disabled={!enabled || controlStopped} {...holdKey("d")}>D</button>
        </div>
      </div>

      <div className="tank-pad-group">
        <span className="eyebrow">ARM IK (ARROWS)</span>
        <div className="key-cluster">
          <div />
          <button type="button" className={`keycap ${isDown("ArrowUp") ? "key-down" : ""}`} disabled={!enabled || controlStopped} {...holdKey("ArrowUp")}>↑</button>
          <div />
          <button type="button" className={`keycap ${isDown("ArrowLeft") ? "key-down" : ""}`} disabled={!enabled || controlStopped} {...holdKey("ArrowLeft")}>←</button>
          <button type="button" className={`keycap ${isDown("ArrowDown") ? "key-down" : ""}`} disabled={!enabled || controlStopped} {...holdKey("ArrowDown")}>↓</button>
          <button type="button" className={`keycap ${isDown("ArrowRight") ? "key-down" : ""}`} disabled={!enabled || controlStopped} {...holdKey("ArrowRight")}>→</button>
        </div>
      </div>

      <div className="tank-pad-group">
        <span className="eyebrow">ACTIONS</span>
        <div style={{ display: "grid", gap: 8 }}>
          <button
            type="button"
            className={`keycap keycap-wide ${pinched ? "key-down" : ""}`}
            disabled={!enabled || controlStopped}
            onClick={togglePinch}
          >
            SPACE · {pinched ? "PINCHED (Release)" : "OPEN (Pinch)"}
          </button>
          <button
            type="button"
            className={`keycap keycap-wide ${isDown("r") ? "key-down" : ""}`}
            disabled={!enabled || controlStopped}
            onClick={onToggleCamera}
          >
            R · Camera ({activeCamera === "front" ? "Front → Gripper" : "Gripper → Front"})
          </button>
          <button
            type="button"
            className={`keycap keycap-wide ${isDown("q") && isDown("e") ? "key-down" : ""}`}
            disabled={controlStopped}
            onClick={onToggleAutonomous}
          >
            Q + E · {enabled ? "Switch to Autonomous" : "Switch to Tank Controls"}
          </button>
        </div>
      </div>
    </div>

    <p className="caption" style={{ marginTop: 10, marginBottom: 0 }}>
      {enabled
        ? `Live (${activeSpeed.label}: ${activeSpeed.velocity} m/s, ${activeSpeed.omega} rad/s) · ${lastAction} · Hold Shift for Turbo.`
        : `Press Q+E anywhere or click Enable Tank Controls to drive with WASD, steer arm with Arrows, R to switch camera, Space to pinch.`}
    </p>
  </section>;
}
