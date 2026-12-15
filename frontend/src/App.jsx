import React, { useCallback, useEffect, useMemo, useRef, useState } from "react";

const ROVER_COLOURS = ["#38bdf8", "#fbbf24", "#a78bfa", "#34d399", "#f472b6", "#fb923c"];

const STATE_COLOURS = {
  MOVING: "#22c55e",
  IDLE: "#64748b",
  READY: "#38bdf8",
  UNARMED: "#94a3b8",
  WATCHDOG: "#f97316",
  OBSTACLE: "#eab308",
  STALL: "#ef4444",
  ESTOP: "#f43f5e",
};

const POSE_COLOURS = { VALID: "#22c55e", DEGRADED: "#f59e0b", STALE: "#ef4444", INVALID: "#b91c1c" };

const SAFETY_COLOURS = {
  NOMINAL: "#22c55e",
  HOLDING: "#f59e0b",
  FAULT: "#ef4444",
  E_STOP_LATCHED: "#f43f5e",
};

const RES_COLOURS = {
  REQUESTED: "#64748b",
  GRANTED: "#38bdf8",
  OCCUPIED: "#22c55e",
  RELEASING: "#a78bfa",
  BLOCKED: "#f43f5e",
};

function useFleetState() {
  const [state, setState] = useState(null);
  const [connection, setConnection] = useState("connecting");
  const socketRef = useRef(null);

  useEffect(() => {
    let pollTimer = null;
    let closed = false;

    const poll = async () => {
      try {
        const response = await fetch("/api/state");
        if (!response.ok) throw new Error(`HTTP ${response.status}`);
        setState(await response.json());
        setConnection((previous) => (previous === "live" ? previous : "polling"));
      } catch (error) {
        setConnection("offline");
      }
    };

    const connect = () => {
      const protocol = window.location.protocol === "https:" ? "wss" : "ws";
      const socket = new WebSocket(`${protocol}://${window.location.host}/ws`);
      socketRef.current = socket;
      socket.onopen = () => {
        setConnection("live");
        if (pollTimer) {
          clearInterval(pollTimer);
          pollTimer = null;
        }
      };
      socket.onmessage = (event) => {
        try {
          setState(JSON.parse(event.data));
        } catch (error) {
          /* ignore a malformed frame */
        }
      };
      socket.onclose = () => {
        if (closed) return;
        setConnection("reconnecting");
        if (!pollTimer) pollTimer = setInterval(poll, 1000);
        setTimeout(connect, 2000);
      };
      socket.onerror = () => socket.close();
    };

    connect();
    poll();
    return () => {
      closed = true;
      if (pollTimer) clearInterval(pollTimer);
      if (socketRef.current) socketRef.current.close();
    };
  }, []);

  return { state, connection };
}

function colourForRover(state, robotId) {
  const index = (state?.rovers || []).findIndex((rover) => rover.robot_id === robotId);
  return ROVER_COLOURS[Math.max(0, index) % ROVER_COLOURS.length];
}

function ArenaView({ state, selectedRobot, onSelect }) {
  const { arena, rovers = [], plans = {}, reservations = [] } = state || {};
  if (!arena) return <div className="panel arena-placeholder">Waiting for map data…</div>;

  const rows = arena.rows;
  const pitch = arena.cell_pitch_m || 1;
  const nodesById = Object.fromEntries(arena.nodes.map((node) => [node.node_id, node]));
  const toScreen = (node) => [node.x_m / pitch, rows - node.y_m / pitch];
  const zoneLabels = new Map();
  for (const edge of arena.edges) {
    if (!zoneLabels.has(edge.zone_id)) zoneLabels.set(edge.zone_id, edge);
  }

  return (
    <div className="panel arena-panel">
      <div className="panel-header">
        <h2>Arena</h2>
        <span className="muted">
          {arena.map_version} · {arena.cols} × {arena.rows} cells ·{" "}
          {(arena.cols * pitch).toFixed(2)} × {(arena.rows * pitch).toFixed(2)} m
        </span>
      </div>
      <svg
        className="arena"
        viewBox={`-0.8 -0.8 ${arena.cols + 1.6} ${arena.rows + 1.6}`}
        role="img"
        aria-label="Arena map with rovers and plans"
      >
        <defs>
          <pattern id="grid" width="1" height="1" patternUnits="userSpaceOnUse">
            <path d="M 1 0 L 0 0 0 1" fill="none" stroke="#1e293b" strokeWidth="0.03" />
          </pattern>
          <pattern id="stale" width="0.4" height="0.4" patternUnits="userSpaceOnUse" patternTransform="rotate(45)">
            <line x1="0" y1="0" x2="0" y2="0.4" stroke="#ef4444" strokeWidth="0.12" />
          </pattern>
        </defs>

        <rect x="0" y="0" width={arena.cols} height={arena.rows} fill="#0b1220" stroke="#334155" strokeWidth="0.06" />
        <rect x="0" y="0" width={arena.cols} height={arena.rows} fill="url(#grid)" />

        {arena.edges.map((edge) => {
          const a = toScreen(nodesById[edge.a]);
          const b = toScreen(nodesById[edge.b]);
          return (
            <line
              key={`${edge.a}-${edge.b}`}
              x1={a[0]}
              y1={a[1]}
              x2={b[0]}
              y2={b[1]}
              stroke="#1f344c"
              strokeWidth="0.55"
              strokeLinecap="round"
            />
          );
        })}

        {arena.nodes.map((node) => {
          const [x, y] = toScreen(node);
          return (
            <g key={node.node_id}>
              <circle
                cx={x}
                cy={y}
                r={node.kind === "station" ? 0.32 : 0.2}
                fill={node.kind === "station" ? "#0ea5e9" : "#334155"}
                stroke={node.kind === "station" ? "#7dd3fc" : "#475569"}
                strokeWidth="0.06"
              />
              {node.kind === "station" && (
                <text x={x + 0.45} y={y - 0.3} className="map-label">
                  {node.node_id}
                </text>
              )}
            </g>
          );
        })}

        {Object.entries(plans).map(([robotId, history]) =>
          history.map((plan) => {
            if (!plan.waypoints || plan.waypoints.length < 2) return null;
            const points = plan.waypoints
              .map((waypoint) => {
                const [x, y] = toScreen({ x_m: waypoint.x_m, y_m: waypoint.y_m });
                return `${x},${y}`;
              })
              .join(" ");
            return (
              <polyline
                key={plan.plan_id}
                points={points}
                fill="none"
                stroke={colourForRover(state, robotId)}
                strokeWidth={plan.active ? 0.16 : 0.08}
                strokeDasharray={plan.active ? "0" : "0.5 0.4"}
                opacity={plan.active ? 0.95 : 0.35}
              />
            );
          })
        )}

        {reservations.map((reservation) => {
          const edge = zoneLabels.get(reservation.zone_id);
          if (!edge) return null;
          const a = toScreen(nodesById[edge.a]);
          const b = toScreen(nodesById[edge.b]);
          const mid = [(a[0] + b[0]) / 2, (a[1] + b[1]) / 2];
          return (
            <g key={`${reservation.zone_id}-${reservation.robot_id}`}>
              <line
                x1={a[0]}
                y1={a[1]}
                x2={b[0]}
                y2={b[1]}
                stroke={RES_COLOURS[reservation.state] || "#64748b"}
                strokeWidth="0.3"
                opacity="0.5"
                strokeLinecap="round"
              />
              <text x={mid[0]} y={mid[1] - 0.25} className="zone-label">
                {reservation.state} · {reservation.robot_id}
                {reservation.blocked_by ? ` waits ${reservation.blocked_by}` : ""}
              </text>
            </g>
          );
        })}

        {rovers.map((rover) => {
          const [x, y] = toScreen({ x_m: rover.x_m, y_m: rover.y_m });
          const colour = colourForRover(state, rover.robot_id);
          const stale = rover.localization === "STALE" || rover.localization === "INVALID";
          const selected = rover.robot_id === selectedRobot;
          const labelY = y > arena.rows - 0.6 ? y - 1.05 : y + 1.25;
          return (
            <g
              key={rover.robot_id}
              onClick={() => onSelect(rover.robot_id)}
              className="rover"
              opacity={stale ? 0.55 : 1}
            >
              {stale && <circle cx={x} cy={y} r="1.1" fill="url(#stale)" opacity="0.6" />}
              <circle
                cx={x}
                cy={y}
                r="0.75"
                fill={colour}
                opacity="0.18"
                stroke={selected ? "#f8fafc" : "transparent"}
                strokeWidth="0.08"
              />
              <polygon
                points="-0.55,-0.38 0.75,0 -0.55,0.38"
                fill={colour}
                transform={`translate(${x} ${y}) rotate(${(-rover.theta_rad * 180) / Math.PI})`}
              />
              <text x={x} y={labelY} className="rover-label">
                {rover.robot_id}
                {stale ? " · stale" : ""}
              </text>
            </g>
          );
        })}
      </svg>
      <div className="legend">
        {rovers.map((rover) => (
          <span key={rover.robot_id} className="legend-item">
            <i style={{ background: colourForRover(state, rover.robot_id) }} />
            {rover.robot_id}
            <span className="muted">{rover.node_id}</span>
          </span>
        ))}
      </div>
    </div>
  );
}

function RoverTable({ state, selectedRobot, onSelect }) {
  const rovers = state?.rovers || [];
  return (
    <div className="panel">
      <div className="panel-header">
        <h2>Rovers</h2>
        <span className="muted">pose age · telemetry · fault · safety · UDP</span>
      </div>
      <div className="table-wrap">
        <table>
          <thead>
            <tr>
              <th>Rover</th>
              <th>State</th>
              <th>Velocity</th>
              <th>Safety</th>
              <th>Faults</th>
              <th>Task</th>
              <th>Pose</th>
              <th>Age</th>
              <th>Telemetry</th>
              <th>Battery</th>
              <th>Comms</th>
              <th>Source</th>
            </tr>
          </thead>
          <tbody>
            {rovers.map((rover) => (
              <tr
                key={rover.robot_id}
                className={rover.robot_id === selectedRobot ? "selected" : ""}
                onClick={() => onSelect(rover.robot_id)}
              >
                <td className="mono">{rover.robot_id}</td>
                <td>
                  <span className="pill" style={{ background: STATE_COLOURS[rover.state] || "#475569" }}>
                    {rover.state}
                  </span>
                </td>
                <td className="mono">
                  {rover.source === "LIVE_UDP"
                    ? `${rover.linear_m_s.toFixed(2)} m/s · ${rover.angular_rad_s.toFixed(2)} rad/s`
                    : "—"}
                </td>
                <td>
                  <span className="pill" style={{ background: SAFETY_COLOURS[rover.safety_state] || "#475569" }}>
                    {rover.safety_state || "—"}
                  </span>
                </td>
                <td className={rover.fault_flags ? "danger mono" : "mono"}>
                  {rover.fault_flags ? `0x${rover.fault_flags.toString(16)}` : "0"}
                </td>
                <td className="mono">{rover.task_id || "—"}</td>
                <td>
                  <span className="pill" style={{ background: POSE_COLOURS[rover.localization] || "#475569" }}>
                    {rover.localization}
                  </span>
                </td>
                <td className={rover.pose_age_s >= 1.5 ? "danger mono" : "mono"}>
                  {rover.pose_age_s.toFixed(2)} s
                </td>
                <td className={(rover.last_telemetry_s ?? 0) >= 1.5 ? "danger mono" : "mono"}>
                  {(rover.last_telemetry_s ?? 0).toFixed(2)} s
                </td>
                <td className="mono">
                  {rover.battery_mv === 0
                    ? "—"
                    : rover.battery_mv
                      ? `${rover.battery.toFixed(0)}% · ${(rover.battery_mv / 1000).toFixed(2)} V`
                      : rover.battery != null
                        ? `${rover.battery.toFixed(0)}%`
                        : "—"}
                </td>
                <td className={rover.comm === "ONLINE" ? "mono" : "mono danger"}>{rover.comm}</td>
                <td
                  className="mono"
                  title={
                    rover.session_id == null
                      ? ""
                      : `boot ${rover.session_id} · seq ${rover.sequence}`
                  }
                >
                  <span className={`pill ${rover.source === "LIVE_UDP" ? "live-on" : ""}`}>
                    {rover.source === "LIVE_UDP" ? "UDP" : "SIM"}
                  </span>
                </td>
              </tr>
            ))}
          </tbody>
        </table>
      </div>
    </div>
  );
}

function LiveFeedPanel({ state }) {
  const live = state?.live_feed || {};
  const source = live.source || "SIMULATION";
  const isLive = source === "LIVE_UDP";
  const label = isLive ? "LIVE UDP" : live.enabled ? "UDP READY" : "SIMULATION";
  return (
    <div className="panel">
      <div className="panel-header">
        <h2>Telemetry link</h2>
        <span className={`pill ${isLive ? "live-on" : ""}`}>{label}</span>
      </div>
      <div className="kv">
        <span>Source</span>
        <strong className="mono">{source}</strong>
      </div>
      <div className="kv">
        <span>UDP address</span>
        <span className="mono">{live.enabled ? `${live.host}:${live.port}` : "—"}</span>
      </div>
      <div className="kv">
        <span>Packets</span>
        <span className="mono">
          {live.packets ?? 0} valid · {live.invalid_packets ?? 0} invalid
        </span>
      </div>
      <div className="kv">
        <span>Last packet</span>
        <span className="mono">
          {live.last_packet_age_s == null ? "—" : `${live.last_packet_age_s.toFixed(2)} s`}
        </span>
      </div>
      <div className="kv">
        <span>Pose source</span>
        <span className="mono">{live.pose_source || "SIMULATION"}</span>
      </div>
      {live.error && <p className="small danger">{live.error}</p>}
    </div>
  );
}

function TaskPanel({ state }) {
  const tasks = state?.tasks || [];
  return (
    <div className="panel">
      <div className="panel-header">
        <h2>Tasks</h2>
        <span className="muted">{tasks.length} total</span>
      </div>
      <div className="table-wrap">
        <table>
          <thead>
            <tr>
              <th>ID</th>
              <th>Pickup</th>
              <th>Drop-off</th>
              <th>State</th>
              <th>Rover</th>
              <th>Cost</th>
              <th>Plan</th>
              <th>Reason</th>
              <th>Trigger</th>
            </tr>
          </thead>
          <tbody>
            {tasks.length === 0 && (
              <tr>
                <td colSpan="9" className="muted">
                  No tasks yet. Submit one below.
                </td>
              </tr>
            )}
            {tasks.map((task) => (
              <tr key={task.task_id}>
                <td className="mono">{task.task_id}</td>
                <td className="mono">{task.pickup_node}</td>
                <td className="mono">{task.dropoff_node}</td>
                <td>
                  <span className={`pill task-${task.state.toLowerCase()}`}>{task.state}</span>
                </td>
                <td className="mono">{task.robot_id || "—"}</td>
                <td className="mono">
                  {task.cost_ticks == null ? "—" : `${task.cost_ticks} ticks`}
                </td>
                <td className="mono small">{task.plan_id || "—"}</td>
                <td className="small muted wrap-cell">{task.reason || "—"}</td>
                <td className="small muted wrap-cell">{task.trigger || "—"}</td>
              </tr>
            ))}
          </tbody>
        </table>
      </div>
    </div>
  );
}

function ReservationPanel({ state }) {
  const reservations = state?.reservations || [];
  return (
    <div className="panel">
      <div className="panel-header">
        <h2>Zone reservations</h2>
        <span className="muted">{reservations.length} claims</span>
      </div>
      <ul className="reservation-list">
        {reservations.length === 0 && <li className="muted">No active reservations.</li>}
        {reservations.map((reservation) => (
          <li key={`${reservation.zone_id}-${reservation.robot_id}`}>
            <span className="pill" style={{ background: RES_COLOURS[reservation.state] }}>
              {reservation.state}
            </span>
            <span className="mono">{reservation.zone_id}</span>
            <span className="mono muted">{reservation.robot_id}</span>
            <span className="mono small">
              {reservation.start_tick}–{reservation.end_tick}
              {reservation.blocked_by ? ` · waits ${reservation.blocked_by}` : ""}
            </span>
          </li>
        ))}
      </ul>
    </div>
  );
}

function PlanPanel({ state, selectedRobot }) {
  const history = (state?.plans || {})[selectedRobot] || [];
  if (!history.length) {
    return (
      <div className="panel">
        <div className="panel-header">
          <h2>Plans · {selectedRobot}</h2>
        </div>
        <p className="muted">No plan for this rover yet.</p>
      </div>
    );
  }
  return (
    <div className="panel">
      <div className="panel-header">
        <h2>Plans · {selectedRobot}</h2>
        <span className="muted">newest last</span>
      </div>
      <ul className="plan-list">
        {history.map((plan) => (
          <li key={plan.plan_id} className={plan.active ? "active" : ""}>
            <div>
              <strong className="mono">{plan.plan_id}</strong>
              <span className={`pill ${plan.active ? "task-in_progress" : ""}`}>
                {plan.active ? "ACTIVE" : plan.completed ? "COMPLETED" : "SUPERSEDED"}
              </span>
            </div>
            <div className="small muted mono">
              {plan.task_id || "no task"} · {plan.map_version} · {plan.metadata?.planner} ·{" "}
              {plan.waypoints.length} waypoints
            </div>
            <div className="small mono">
              {plan.waypoints.length > 0 &&
                `${plan.waypoints[0].node_id} → ${plan.waypoints[plan.waypoints.length - 1].node_id}`}
            </div>
          </li>
        ))}
      </ul>
    </div>
  );
}

function TaskForm({ state, onSubmitted }) {
  const stations = useMemo(
    () => (state?.arena?.nodes || []).filter((node) => node.kind === "station"),
    [state]
  );
  const [pickup, setPickup] = useState("");
  const [dropoff, setDropoff] = useState("");
  const [error, setError] = useState("");
  const [busy, setBusy] = useState(false);

  useEffect(() => {
    if (stations.length && !pickup) {
      setPickup(stations[0].node_id);
      setDropoff(stations[stations.length - 1].node_id);
    }
  }, [stations, pickup]);

  const submit = async (event) => {
    event.preventDefault();
    setBusy(true);
    setError("");
    try {
      const response = await fetch("/api/tasks", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ pickup_node: pickup, dropoff_node: dropoff }),
      });
      const payload = await response.json();
      if (!response.ok) throw new Error(payload.detail || `HTTP ${response.status}`);
      onSubmitted(payload.state);
    } catch (submitError) {
      setError(submitError.message);
    } finally {
      setBusy(false);
    }
  };

  return (
    <form className="panel task-form" onSubmit={submit}>
      <div className="panel-header">
        <h2>Submit task</h2>
      </div>
      <label>
        Pickup station
        <select value={pickup} onChange={(event) => setPickup(event.target.value)}>
          {stations.map((node) => (
            <option key={node.node_id} value={node.node_id}>
              {node.node_id}
            </option>
          ))}
        </select>
      </label>
      <label>
        Drop-off station
        <select value={dropoff} onChange={(event) => setDropoff(event.target.value)}>
          {stations.map((node) => (
            <option key={node.node_id} value={node.node_id}>
              {node.node_id}
            </option>
          ))}
        </select>
      </label>
      <button type="submit" disabled={busy || !pickup || !dropoff}>
        {busy ? "Planning…" : "Submit and plan"}
      </button>
      {error && <p className="danger small">{error}</p>}
      <p className="muted small">
        Tasks go over HTTP. Wheel commands never come from this page.
      </p>
    </form>
  );
}

function OperatorActions({ state, selectedRobot }) {
  const rover = (state?.rovers || []).find((item) => item.robot_id === selectedRobot);
  const [error, setError] = useState("");
  const [busy, setBusy] = useState(false);

  const send = async (path) => {
    setBusy(true);
    setError("");
    try {
      const response = await fetch(path, { method: "POST" });
      const payload = await response.json().catch(() => ({}));
      if (!response.ok) throw new Error(payload.detail || `HTTP ${response.status}`);
    } catch (actionError) {
      setError(actionError.message);
    } finally {
      setBusy(false);
    }
  };

  if (!rover) return null;
  const estopped = rover.state === "E_STOP_LATCHED";
  const holding = rover.state === "HOLDING";
  return (
    <div className="panel">
      <div className="panel-header">
        <h2>Actions · {rover.robot_id}</h2>
        <span className="muted">{rover.safety_state || rover.state}</span>
      </div>
      <div className="row actions">
        <button
          type="button"
          disabled={busy || estopped || holding}
          onClick={() => send(`/api/rovers/${rover.robot_id}/hold`)}
        >
          Hold
        </button>
        <button
          type="button"
          disabled={busy || !holding}
          onClick={() => send(`/api/rovers/${rover.robot_id}/resume`)}
        >
          Resume
        </button>
        <button
          type="button"
          disabled={busy || rover.state !== "FAULT"}
          onClick={() => send(`/api/rovers/${rover.robot_id}/clear-fault`)}
        >
          Clear fault
        </button>
        <button
          type="button"
          className="danger"
          disabled={busy || estopped}
          onClick={() => send("/api/estop")}
        >
          ESTOP
        </button>
        <button
          type="button"
          disabled={busy || !estopped}
          onClick={() => send("/api/estop/reset")}
        >
          Reset ESTOP
        </button>
      </div>
      {error && <p className="danger small">{error}</p>}
      <p className="muted small">
        Hold and emergency stop change rover motion. They never send wheel commands.
      </p>
    </div>
  );
}

function ReplayPanel({ state }) {
  const [replay, setReplay] = useState(null);
  const [index, setIndex] = useState(0);
  const [error, setError] = useState("");

  const load = useCallback(async () => {
    setError("");
    try {
      const response = await fetch("/api/replay");
      if (!response.ok) throw new Error(`HTTP ${response.status}`);
      const payload = await response.json();
      setReplay(payload);
      setIndex(Math.max(0, (payload.frames || []).length - 1));
    } catch (loadError) {
      setError(loadError.message);
    }
  }, []);

  useEffect(() => {
    load();
  }, [load]);

  const arena = state?.arena;
  const pitch = arena?.cell_pitch_m || 1;
  const frames = replay?.frames || [];
  const tracks = replay?.tracks || {};
  const robotIds = Object.keys(tracks).sort();
  const frame = frames[Math.min(index, Math.max(0, frames.length - 1))];

  return (
    <div className="panel">
      <div className="panel-header">
        <h2>Replay</h2>
        <span className="muted">
          {frames.length} frames · {tracks ? robotIds.length : 0} rovers
        </span>
      </div>
      <div className="replay-controls">
        <button type="button" onClick={load}>
          Load session
        </button>
        <input
          type="range"
          min="0"
          max={Math.max(0, frames.length - 1)}
          value={Math.min(index, Math.max(0, frames.length - 1))}
          disabled={frames.length < 2}
          onChange={(event) => setIndex(Number(event.target.value))}
          aria-label="Replay position"
        />
        <span className="mono small">
          {frame ? `t=${frame.clock_s.toFixed(1)} s` : "no frames"}
        </span>
      </div>
      {error && <p className="danger small">{error}</p>}
      {arena && frame && (
        <svg
          className="arena replay-arena"
          viewBox={`-0.8 -0.8 ${arena.cols + 1.6} ${arena.rows + 1.6}`}
          role="img"
          aria-label="Recorded rover tracks"
        >
          <rect
            x="0"
            y="0"
            width={arena.cols}
            height={arena.rows}
            fill="#0b1220"
            stroke="#334155"
            strokeWidth="0.06"
          />
          {robotIds.map((robotId, slot) => {
            const points = tracks[robotId]
              .filter((point) => point.tick <= frame.tick)
              .map((point) => `${point.x_m / pitch},${arena.rows - point.y_m / pitch}`)
              .join(" ");
            if (!points) return null;
            return (
              <polyline
                key={`track-${robotId}`}
                points={points}
                fill="none"
                stroke={ROVER_COLOURS[slot % ROVER_COLOURS.length]}
                strokeWidth="0.12"
                opacity="0.7"
              />
            );
          })}
          {Object.entries(frame.rovers).map(([robotId, rover]) => {
            const slot = Math.max(0, robotIds.indexOf(robotId));
            const stale =
              rover.localization === "STALE" || rover.localization === "INVALID";
            const cy = arena.rows - rover.y_m / pitch;
            const labelY = cy > arena.rows - 0.6 ? cy - 0.95 : cy + 1.0;
            return (
              <g key={`replay-${robotId}`} opacity={stale ? 0.5 : 1}>
                <circle
                  cx={rover.x_m / pitch}
                  cy={cy}
                  r="0.5"
                  fill={ROVER_COLOURS[slot % ROVER_COLOURS.length]}
                />
                <text
                  x={rover.x_m / pitch}
                  y={labelY}
                  className="rover-label"
                >
                  {robotId}
                </text>
              </g>
            );
          })}
        </svg>
      )}
      <ul className="event-list">
        {(frame?.events || []).map((event, slot) => (
          <li key={`replay-event-${slot}`}>
            <span className="mono muted">t={event.tick}</span>
            <span className="mono">{event.kind}</span>
            <span className="small">{event.detail}</span>
          </li>
        ))}
      </ul>
      <p className="muted small">
        Recorded frames only. A stale pose stays marked stale in the replay.
      </p>
    </div>
  );
}

function EventFeed({ state }) {
  const events = state?.events || [];
  return (
    <div className="panel">
      <div className="panel-header">
        <h2>Events</h2>
        <span className="muted">last {events.length}</span>
      </div>
      <ul className="event-list">
        {events
          .slice()
          .reverse()
          .map((event, index) => (
            <li key={`${event.tick}-${event.kind}-${index}`}>
              <span className="mono muted">t={event.tick}</span>
              <span className="mono">{event.kind}</span>
              <span className="small">{event.detail}</span>
            </li>
          ))}
      </ul>
    </div>
  );
}

export default function App() {
  const { state, connection } = useFleetState();
  const [selectedRobot, setSelectedRobot] = useState("r1");

  const submitState = useCallback((next) => {
    if (next) window.dispatchEvent(new CustomEvent("ants-state"));
  }, []);

  useEffect(() => {
    const handler = () => {};
    window.addEventListener("ants-state", handler);
    return () => window.removeEventListener("ants-state", handler);
  }, []);

  const clock = state?.clock_s ?? 0;
  const planner = state?.planner || {};
  const live = state?.live_feed || {};
  const liveSource = live.source === "LIVE_UDP" ? "LIVE UDP" : live.enabled ? "UDP READY" : "SIMULATION";

  return (
    <div className="app">
      <header className="topbar">
        <div>
          <h1>ANTS Digital Twin</h1>
          <p className="muted small">
            Operator view · tasks, plans and safety actions. Wheel control stays on the rover link.
          </p>
        </div>
        <div className="topbar-right">
          <span className={`pill conn-${connection}`}>{connection}</span>
          <span className={`pill ${liveSource === "LIVE UDP" ? "live-on" : ""}`}>
            {liveSource}
          </span>
          <span className="mono">
            {clock.toFixed(1)} s {liveSource === "LIVE UDP" ? "live" : "sim"}
          </span>
          <span className="mono muted">{state?.map_version || "map ?"}</span>
          <a className="log-link" href="/api/log.csv" download>
            Save log
          </a>
        </div>
      </header>

      <main className="layout">
        <section className="column wide">
          {state ? (
            <ArenaView state={state} selectedRobot={selectedRobot} onSelect={setSelectedRobot} />
          ) : (
            <div className="panel arena-placeholder">Connecting to the backend…</div>
          )}
          <div className="row">
            <RoverTable state={state} selectedRobot={selectedRobot} onSelect={setSelectedRobot} />
            <PlanPanel state={state} selectedRobot={selectedRobot} />
          </div>
          <TaskPanel state={state} />
          <ReplayPanel state={state} />
        </section>

        <section className="column narrow">
          <LiveFeedPanel state={state} />
          <div className="panel">
            <div className="panel-header">
              <h2>Planner</h2>
            </div>
            <div className="kv">
              <span>Status</span>
              <strong>{planner.status || "—"}</strong>
            </div>
            <div className="kv">
              <span>Mode</span>
              <span className="mono">{planner.planner || "—"}</span>
            </div>
            <div className="kv">
              <span>Expansions</span>
              <span className="mono">{planner.expansions ?? "—"}</span>
            </div>
            {planner.reason && <p className="small muted">{planner.reason}</p>}
            <button
              type="button"
              onClick={async () => {
                await fetch("/api/replan", { method: "POST" });
              }}
            >
              Request replan
            </button>
            <p className="muted small">
              Replan runs boxed CBS with the prioritised fallback. A failed plan is never executed.
            </p>
          </div>

          <OperatorActions state={state} selectedRobot={selectedRobot} />
          <TaskForm state={state} onSubmitted={submitState} />
          <ReservationPanel state={state} />
          <EventFeed state={state} />
        </section>
      </main>
    </div>
  );
}
