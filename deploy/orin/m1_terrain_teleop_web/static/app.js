"use strict";

const MonitorModel = {
  finite: value => typeof value === "number" && Number.isFinite(value),
  number: (value, digits = 2, unit = "") =>
    MonitorModel.finite(value) ? value.toFixed(digits) + unit : "--",
  percent: value => MonitorModel.finite(value)
    ? `${Math.max(0, Math.min(100, value)).toFixed(1)}%` : "--",
  estopLatched: snapshot => snapshot?.safety?.emergency_stop_requested === true
    || snapshot?.strategy?.state?.software_estop_ok === false,
  navigationRunning: snapshot => snapshot?.navigation_control?.requested === true
    && snapshot?.navigation_control?.state === "RUNNING",
  navigationMode: snapshot => snapshot?.navigation_control?.mode ?? "manual_mapping"
};
if (typeof module !== "undefined") module.exports = MonitorModel;

if (typeof document !== "undefined") {
  const $ = id => document.getElementById(id);
  const MOTION_ZH = {
    UNKNOWN: "未知", STAND_UP: "起身", WALK: "行走", BALANCE_STAND: "平衡站立",
    LIE_DOWN: "卧倒", CRAWL: "匍匐", CRAWL_WALK: "匍匐行走", LOCKED: "锁定",
    CLIMB: "爬高", STAIR: "楼梯", SLIM: "窄道", GAIT: "精细步态",
    DSB: "挡鼠板", POS_CONTROL: "位控", SK_WALK: "同膝行走", SAND: "沙地",
    INVALID: "无效"
  };
  const TERRAIN_ZH = {
    FLAT: "平地", STAIR: "台阶", COBBLESTONE: "石板路",
    UNKNOWN: "未知", INVALID: "无效"
  };
  const CTRL_ZH = {0: "未知", 1: "APP", 2: "SDK", 3: "其他"};
  const SPEED_ZH = {0: "未知", 1: "低速", 2: "中速", 3: "高速"};
  const MODE_ZH = {
    manual_mapping: "手动建图",
    point_to_point: "点对点导航",
    exploration: "自主探索"
  };

  let socket = null;
  let snapshot = null;
  let lastArrival = null;
  let reconnectTimer = null;
  let reconnectAttempt = 0;
  let estopPending = false;
  let navigationPending = false;

  const send = payload => {
    if (socket?.readyState === WebSocket.OPEN) {
      socket.send(JSON.stringify(payload));
      return true;
    }
    return false;
  };
  const text = (id, value) => { $(id).textContent = value ?? "--"; };
  const setStat = (id, value, state = "na") => {
    const container = $(id);
    container.className = `stat ${state}`;
    container.querySelector("strong").textContent = value;
  };
  const yesNo = value => value === true ? "是" : value === false ? "否" : "--";
  const okState = value => value === true ? "ok" : value === false ? "bad" : "na";

  function render() {
    const webLive = socket?.readyState === WebSocket.OPEN && lastArrival !== null
      && performance.now() - lastArrival < 2000;
    const strategyLive = snapshot?.strategy?.available === true;
    const s = strategyLive ? snapshot.strategy.state : null;
    const explorationLive = snapshot?.exploration?.available === true;
    const e = explorationLive ? snapshot.exploration.state : null;
    const mapLive = snapshot?.terrain_map?.available === true;
    const map = mapLive ? snapshot.terrain_map.state : null;
    const safety = snapshot?.safety;
    const navigation = snapshot?.navigation_control;
    const navigationMode = MonitorModel.navigationMode(snapshot);
    const estopLatched = MonitorModel.estopLatched(snapshot);
    const navigationRunning = MonitorModel.navigationRunning(snapshot);

    setStat("st-web", webLive ? "已连接" : "已断开", webLive ? "ok" : "bad");
    setStat("st-robot", strategyLive ? (s.connected ? "已连接" : "未连接") : "--",
      strategyLive ? okState(s.connected) : "na");
    setStat("st-source", strategyLive ? (CTRL_ZH[s.control_source] ?? String(s.control_source)) : "--",
      strategyLive ? (s.control_source === 2 ? "ok" : "warn") : "na");
    setStat("st-motion", strategyLive ? (MOTION_ZH[s.current_motion_status] ?? s.current_motion_status) : "--", "na");
    setStat("st-terrain", strategyLive ? (TERRAIN_ZH[s.validated_terrain] ?? s.validated_terrain) : "--",
      strategyLive && s.validated_terrain !== "UNKNOWN" ? "ok" : "warn");
    setStat("st-navigation", navigationRunning
      ? (navigationMode === "point_to_point" ? "点对点待命" : "探索中")
      : navigation?.requested ? "启动中" : e?.complete ? "已完成" : "已停止",
      navigationRunning ? "ok" : navigation?.requested ? "warn" : "na");
    setStat("st-map", mapLive ? "在线" : "无数据", mapLive ? "ok" : "na");
    setStat("st-estop", estopLatched ? "已触发" : strategyLive && s.software_estop_ok && s.hardware_estop_ok ? "正常" : "异常",
      estopLatched ? "bad" : strategyLive && s.software_estop_ok && s.hardware_estop_ok ? "ok" : "warn");

    text("robot-live", strategyLive ? "LIVE" : "OFFLINE");
    $("robot-live").className = `live-dot ${strategyLive ? "live" : ""}`;
    text("m-fsm", s?.fsm_state);
    text("m-armed", s ? (s.strategy_armed ? "ARMED" : "DISARMED") : "--");
    text("m-machine", s ? String(s.machine_status) : "--");
    text("m-speed-level", s ? (SPEED_ZH[s.speed_level] ?? String(s.speed_level)) : "--");
    text("m-speed-line", MonitorModel.number(s?.speed_line_mps, 3, " m/s"));
    text("m-speed-side", MonitorModel.number(s?.speed_translation_mps, 3, " m/s"));
    text("m-speed-yaw", MonitorModel.number(s?.speed_angle_radps, 3, " rad/s"));
    text("m-scale", MonitorModel.finite(s?.current_move_scale)
      ? MonitorModel.percent(s.current_move_scale * 100) : "--");
    text("m-robot-fresh", s ? yesNo(s.robot_state_fresh) : "--");
    text("m-terrain-fresh", s ? yesNo(s.terrain_state_fresh) : "--");
    text("m-block", s?.block_reason || "无");
    text("m-move-reason", s?.move_reason || "--");

    text("explorer-live", explorationLive ? "LIVE" : "WAITING");
    $("explorer-live").className = `live-dot ${explorationLive ? "live" : ""}`;
    text("exploration-status", e?.status || snapshot?.exploration?.reason || "等待探索节点");
    const knownPercent = map?.known_percent ?? 0;
    $("map-progress-fill").style.width = `${Math.max(0, Math.min(100, knownPercent))}%`;
    text("map-known-percent", mapLive ? MonitorModel.percent(knownPercent) : "--");
    text("map-frame", map?.frame_id);
    text("map-size", map ? `${map.width} × ${map.height}` : "--");
    text("map-resolution", MonitorModel.number(map?.resolution_m, 2, " m"));
    text("map-known", map ? map.known_cells.toLocaleString() : "--");
    text("map-unknown", map ? map.unknown_cells.toLocaleString() : "--");
    text("map-lethal", map ? map.lethal_cells.toLocaleString() : "--");
    text("exploration-complete", e ? yesNo(e.complete) : "--");
    text("map-age", MonitorModel.number(snapshot?.terrain_map?.age_s, 1, " s"));
    text("navigation-mode", MODE_ZH[navigationMode] ?? navigationMode);
    text("navigation-control-state", navigation?.state);
    text("navigation-command-gate", navigation
      ? (navigation.command_gate_enabled ? "已连接实机" : "已关闭") : "--");
    text("navigation-control-result", navigation?.result);

    const startButton = $("btn-navigation-start");
    const pointButton = $("btn-p2p-start");
    const stopButton = $("btn-navigation-stop");
    const startSafe = webLive && strategyLive && mapLive
      && navigation?.services_ready === true
      && !estopLatched && s.connected && s.software_estop_ok
      && s.hardware_estop_ok && !s.fault_latched
      && s.robot_state_fresh && s.terrain_state_fresh;
    startButton.disabled = !startSafe || navigationPending
      || navigation?.requested === true;
    pointButton.disabled = !startSafe || navigationPending
      || navigation?.requested === true;
    stopButton.disabled = !webLive || navigationPending;

    text("s-software", s ? (s.software_estop_ok ? "正常" : "已触发") : "--");
    text("s-hardware", s ? (s.hardware_estop_ok ? "正常" : "已触发") : "--");
    text("s-fault", s ? (s.fault_latched ? "是" : "否") : "--");
    text("s-subscribers", Number.isInteger(safety?.publisher_subscribers)
      ? String(safety.publisher_subscribers) : "--");
    text("s-disarm", safety?.strategy_disarm_result || "未请求");

    const estopButton = $("btn-estop");
    estopButton.disabled = !webLive || estopLatched || estopPending
      || (safety?.publisher_subscribers ?? 0) < 1;
    estopButton.classList.toggle("latched", estopLatched);
    estopButton.querySelector("span").textContent = estopLatched ? "已急停" : "急停";

    const notice = $("notice");
    if (!webLive) {
      notice.className = "notice bad";
      notice.textContent = "状态链路中断";
    } else if (estopLatched) {
      notice.className = "notice bad";
      notice.textContent = "软件急停已触发，必须通过现场安全流程恢复";
    } else if (!strategyLive) {
      notice.className = "notice warn";
      notice.textContent = snapshot?.strategy?.reason || "等待机器人状态";
    } else if (s.fault_latched || !s.hardware_estop_ok || !s.software_estop_ok) {
      notice.className = "notice bad";
      notice.textContent = s.block_reason || "安全回路异常";
    } else {
      notice.className = "notice good";
      notice.textContent = navigationRunning
        ? navigationMode === "point_to_point"
          ? "点对点导航已就绪，等待 RViz Nav2 Goal"
          : "自主探索运行中，速度与角速度已连接实机"
        : mapLive ? "手动建图中，自动速度输出已关闭" : "等待2.5D地图数据";
    }
  }

  $("btn-estop").addEventListener("click", () => {
    if (estopPending || MonitorModel.estopLatched(snapshot)) return;
    estopPending = send({type: "emergency_stop", latched: true});
    render();
  });

  $("btn-navigation-start").addEventListener("click", () => {
    if (navigationPending || snapshot?.navigation_control?.requested) return;
    if (!window.confirm("开始后机器狗将获取 SDK 控制权并按自主规划运动。确认开始？")) return;
    navigationPending = send({
      type: "set_navigation", enabled: true, mode: "exploration"
    });
    render();
  });

  $("btn-p2p-start").addEventListener("click", () => {
    if (navigationPending || snapshot?.navigation_control?.requested) return;
    if (!window.confirm("启用后机器狗将获取 SDK 控制权；收到 RViz Nav2 Goal 后会运动。确认启用？")) return;
    navigationPending = send({
      type: "set_navigation", enabled: true, mode: "point_to_point"
    });
    render();
  });

  $("btn-navigation-stop").addEventListener("click", () => {
    if (navigationPending) return;
    navigationPending = send({type: "set_navigation", enabled: false});
    render();
  });

  function connect() {
    clearTimeout(reconnectTimer);
    socket = new WebSocket(`${location.protocol === "https:" ? "wss:" : "ws:"}//${location.host}/ws/status`);
    socket.onopen = () => { reconnectAttempt = 0; };
    socket.onmessage = event => {
      try {
        const next = JSON.parse(event.data);
        if (next.type === "emergency_stop_ack") {
          estopPending = false;
          return;
        }
        if (next.type === "navigation_ack") {
          navigationPending = false;
          return;
        }
        if (next.type === "error") {
          estopPending = false;
          navigationPending = false;
          console.warn("monitor error:", next.error);
          render();
          return;
        }
        if (!next.monitor || !next.safety) throw new Error("bad schema");
        snapshot = next;
        lastArrival = performance.now();
        render();
      } catch (error) {
        console.warn("invalid monitor snapshot", error);
      }
    };
    socket.onclose = () => {
      estopPending = false;
      navigationPending = false;
      render();
      const delays = [500, 1000, 2000, 5000];
      const delay = delays[Math.min(reconnectAttempt++, delays.length - 1)];
      reconnectTimer = setTimeout(connect, delay);
    };
    socket.onerror = () => socket.close();
  }

  setInterval(() => send({type: "heartbeat"}), 500);
  setInterval(render, 500);
  connect();
}
