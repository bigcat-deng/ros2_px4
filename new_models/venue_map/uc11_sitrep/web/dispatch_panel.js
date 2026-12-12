(() => {
  "use strict";

  // Dispatch panel talks ONLY to the isolated uc10_dispatch HTTP/WS
  // (default same host, port 8092). It never asks uc11_sitrep to publish.
  const panel = document.getElementById("dispatch-ops");
  if (!panel) return;

  const btn = document.getElementById("btn-self-check");
  const btnStart = document.getElementById("btn-start");
  const btnTakeoff = document.getElementById("btn-takeoff");
  const btnAbort = document.getElementById("btn-abort");
  const btnRelease = document.getElementById("btn-release");
  const connEl = document.getElementById("dispatch-conn");
  const overallCard = document.getElementById("sc-overall");
  const aCard = document.getElementById("sc-a");
  const bCard = document.getElementById("sc-b");
  const p1OverallCard = document.getElementById("p1-overall");
  const p1ACard = document.getElementById("p1-a");
  const p1RouteCard = document.getElementById("p1-route");
  const p2OverallCard = document.getElementById("p2-overall");
  const p3OverallCard = document.getElementById("p3-overall");

  function dispatchBase() {
    const params = new URLSearchParams(location.search);
    const override = params.get("dispatch");
    if (override) return override.replace(/\/$/, "");
    const meta = document.querySelector('meta[name="uc10-dispatch-url"]');
    const fromMeta = meta && meta.getAttribute("content");
    if (fromMeta) return fromMeta.replace(/\/$/, "");
    const proto = location.protocol === "https:" ? "https:" : "http:";
    return proto + "//" + location.hostname + ":8092";
  }

  function dispatchWsUrl() {
    const base = dispatchBase();
    const u = new URL(base);
    const wsProto = u.protocol === "https:" ? "wss:" : "ws:";
    return wsProto + "//" + u.host + "/ws";
  }

  let ws = null;
  let lastStateAt = 0;
  let connected = false;
  let state = null;
  let lastError = "";

  const STATUS_CLASS = ["idle", "running", "pass", "fail", "timeout", "loading", "waiting", "published", "done", "flying", "aborted", "ready", "released"];

  function setConn(ok, text) {
    connected = ok;
    connEl.textContent = text;
    connEl.className = "dispatch-conn " + (ok ? "ok" : "wait");
  }

  function cardTitle(kind) {
    if (kind === "overall") return "总体";
    if (kind === "A") return "小车 A";
    if (kind === "B") return "飞机 B";
    if (kind === "p1") return "P1 总体";
    if (kind === "p1a") return "A 装载";
    if (kind === "p1r") return "航线";
    if (kind === "p2") return "P2 总体";
    if (kind === "p3") return "P3 总体";
    return kind;
  }

  function fillCard(card, block, kind) {
    if (!card || !block) return;
    STATUS_CLASS.forEach((s) => card.classList.remove(s));
    const status = block.status || "idle";
    card.classList.add(status);
    if (block.degraded) card.classList.add("degraded");
    else card.classList.remove("degraded");
    const labelEl = card.querySelector("[data-label]");
    const reasonEl = card.querySelector("[data-reason]");
    const extraEl = card.querySelector("[data-extra]");
    if (labelEl) labelEl.textContent = cardTitle(kind) + "：" + (block.label || "未开始");
    if (reasonEl) {
      const reason = block.reason || "";
      const note = block.freshness_note || "";
      const text = [reason, note].filter(Boolean).join(" · ");
      reasonEl.textContent = text;
      reasonEl.hidden = !text;
    }
    if (extraEl) {
      const bits = [];
      if (block.event) bits.push(kind === "p1r" ? block.event : ("事件 " + block.event));
      if (block.sensors_ok === true) bits.push("sensors_ok=true");
      if (block.sensors_ok === false) bits.push("sensors_ok=false");
      if (block.elapsed_s != null) bits.push("耗时 " + Number(block.elapsed_s).toFixed(2) + " s");
      if (block.age_s !== null && block.age_s !== undefined) {
        bits.push("结果新鲜度 " + Number(block.age_s).toFixed(2) + " s");
      }
      extraEl.textContent = bits.join(" · ");
      extraEl.hidden = bits.length === 0;
    }
  }

  function applyP1(p1) {
    const block = p1 || {};
    const overall = {
      status: block.status || "idle",
      label: block.label || "未开始",
      reason: "",
      degraded: false,
    };
    if (block.status === "done") {
      overall.reason = "航线已发布且 A 已 LOAD_DONE 并等待。不自动进入 P2，也不发出起飞 START。";
    } else if (block.status === "running") {
      overall.reason = "已双发 LOAD_CMD 与临时巡航航线。进行中。";
    }
    if (block.dual_send_dt_s != null) {
      overall.reason = (overall.reason ? overall.reason + " " : "") +
        "双发间隔 " + (Number(block.dual_send_dt_s) * 1000).toFixed(1) + " ms";
    }
    fillCard(p1OverallCard, overall, "p1");
    const a = block.A || { status: "idle", label: "未开始" };
    fillCard(p1ACard, a, "p1a");
    const route = block.route || { status: "idle", label: "未发布" };
    const routeCard = {
      status: route.status || "idle",
      label: route.label || "未发布",
      reason: "",
      event: route.route_id ? ("route_id " + route.route_id) : "",
      age_s: null,
    };
    if (route.status === "published") {
      routeCard.reason = route.ack
        ? (route.ack_label || "已收到（ROUTE_ACK）")
        : "已发布，尚无回执（不推断）";
    }
    if (route.waypoint_count) {
      routeCard.reason = (routeCard.reason ? routeCard.reason + " · " : "") +
        route.waypoint_count + " 个航点";
    }
    fillCard(p1RouteCard, routeCard, "p1r");
  }

  function applyP2(p2) {
    const block = p2 || {};
    const overall = {
      status: block.status || "idle",
      label: block.label || "未开始",
      reason: block.reason || "",
      degraded: false,
    };
    const bits = [];
    if (block.reached_count != null) {
      bits.push("进度 " + block.reached_count + "/" + (block.coverage_count || 25));
    }
    if (block.current_wp_id != null) bits.push("当前 wp_id " + block.current_wp_id);
    if (block.elapsed_s != null) bits.push("耗时 " + Number(block.elapsed_s).toFixed(1) + " s");
    if (block.route_id) bits.push("route_id " + block.route_id);
    fillCard(p2OverallCard, Object.assign({}, overall, { event: bits.join(" · ") }), "p2");
  }

  function applyP3(p3) {
    const block = p3 || {};
    const overall = {
      status: block.status || "idle",
      label: block.label || "未就绪",
      reason: block.reason || "",
      degraded: false,
    };
    const bits = [];
    bits.push(block.map_frozen ? "map_frozen" : "等待 map_frozen");
    bits.push(block.ref_path_ready ? "ref_path" : "等待 ref_path");
    if (block.ref_path && block.ref_path.path_id) {
      bits.push("path_id " + block.ref_path.path_id);
    }
    if (block.ref_path && block.ref_path.n_points != null) {
      bits.push(block.ref_path.n_points + " 点");
    }
    fillCard(p3OverallCard, Object.assign({}, overall, { event: bits.join(" · ") }), "p3");
  }

  function applyState(msg) {
    state = msg;
    lastStateAt = performance.now();
    fillCard(overallCard, msg.overall, "overall");
    fillCard(aCard, msg.A, "A");
    fillCard(bCard, msg.B, "B");
    applyP1(msg.p1);
    applyP2(msg.p2);
    applyP3(msg.p3);
    const mid = document.getElementById("sc-mission");
    if (mid) {
      const parts = [];
      if (msg.mission_id) parts.push("mission_id " + msg.mission_id);
      if (msg.seq) parts.push("seq " + msg.seq);
      if (msg.elapsed_s != null) parts.push("已等待 " + Number(msg.elapsed_s).toFixed(1) + " s");
      const p1 = msg.p1;
      if (p1 && p1.mission_id) parts.push("P1 " + p1.mission_id);
      const p2 = msg.p2;
      if (p2 && p2.mission_id) parts.push("P2 " + p2.mission_id);
      if (msg.final_target && msg.final_target.content) {
        parts.push("最终 " + msg.final_target.content);
      }
      const p3 = msg.p3;
      if (p3 && p3.mission_id) parts.push("P3 " + p3.mission_id);
      mid.textContent = parts.join(" · ") || "尚未发起本轮自检";
    }
    updateButton();
  }

  function updateButton() {
    const can = !!(connected && state && state.can_start);
    btn.disabled = !can;
    btn.setAttribute("aria-disabled", can ? "false" : "true");
    if (!connected) {
      btn.title = "调度进程未连接";
    } else if (state && !state.can_start) {
      btn.title = "自检进行中，禁止连发";
    } else {
      btn.title = "由调度侧 C 发起 SELF_CHECK";
    }
    if (btnStart) {
      const canP1 = !!(connected && state && state.can_start_p1);
      btnStart.disabled = !canP1;
      btnStart.setAttribute("aria-disabled", canP1 ? "false" : "true");
      const p1s = state && state.p1 && state.p1.status;
      if (!connected) {
        btnStart.title = "调度进程未连接";
      } else if (p1s === "running") {
        btnStart.title = "启动进行中，禁止连按";
      } else if (p1s === "done") {
        btnStart.title = "本分片已完成，启动不可再按";
      } else if (state && state.overall && state.overall.status !== "pass") {
        btnStart.title = "仅当自检总体为「通过」时才可按";
      } else {
        btnStart.title = "由调度侧 C 同阶段双发 LOAD_CMD 与临时巡航航线（不起飞）";
      }
    }
    if (btnTakeoff) {
      const canP2 = !!(connected && state && state.can_start_p2);
      btnTakeoff.disabled = !canP2;
      btnTakeoff.setAttribute("aria-disabled", canP2 ? "false" : "true");
      const p2s = state && state.p2 && state.p2.status;
      if (!connected) {
        btnTakeoff.title = "调度进程未连接";
      } else if (p2s === "flying") {
        btnTakeoff.title = "起飞进行中，禁止连按";
      } else if (p2s === "done") {
        btnTakeoff.title = "本分片已完成，起飞不可再按";
      } else if (p2s === "aborted") {
        btnTakeoff.title = "本分片已中止，起飞不可再按";
      } else if (!(state && state.p1 && state.p1.status === "done")) {
        btnTakeoff.title = "仅当 P1 本分片已完成时才可按";
      } else {
        btnTakeoff.title = "由调度侧 C 下发 START，B 解锁起飞（覆盖段 1–25，不降落）";
      }
    }
    if (btnAbort) {
      const canAbort = !!(connected && state && state.can_abort_p2);
      btnAbort.disabled = !canAbort;
      btnAbort.setAttribute("aria-disabled", canAbort ? "false" : "true");
      const p2s = state && state.p2 && state.p2.status;
      if (!connected) {
        btnAbort.title = "调度进程未连接";
      } else if (p2s === "flying") {
        btnAbort.title = "中止航线并就地悬停（不回垫）";
      } else if (p2s === "done") {
        btnAbort.title = "本分片已完成，不可中止";
      } else if (p2s === "aborted") {
        btnAbort.title = "本分片已中止";
      } else {
        btnAbort.title = "仅飞行中可按";
      }
    }
    if (btnRelease) {
      const canRel = !!(connected && state && state.can_release_p3);
      btnRelease.disabled = !canRel;
      btnRelease.setAttribute("aria-disabled", canRel ? "false" : "true");
      const p3s = state && state.p3 && state.p3.status;
      if (!connected) {
        btnRelease.title = "调度进程未连接";
      } else if (p3s === "released") {
        btnRelease.title = "本分片已放行，不可再按";
      } else if (p3s === "ready") {
        btnRelease.title = "下发 RELEASE_CMD（不发 /ugv/cmd_vel）";
      } else {
        btnRelease.title = "等待冻结地图与参考路径";
      }
    }
  }

  function tickFreshness() {
    if (!connected || !lastStateAt) return;
    const dt = (performance.now() - lastStateAt) / 1000;
    if (dt > 2) {
      setConn(false, "调度通道陈旧 " + dt.toFixed(1) + " s");
      updateButton();
    }
  }

  function connect() {
    try {
      if (ws) {
        try { ws.close(); } catch (e) { /* ignore */ }
      }
      ws = new WebSocket(dispatchWsUrl());
    } catch (e) {
      setConn(false, "调度未连接");
      setTimeout(connect, 1500);
      return;
    }
    ws.onopen = () => setConn(true, "调度已连接");
    ws.onclose = () => {
      setConn(false, "调度未连接");
      updateButton();
      setTimeout(connect, 1500);
    };
    ws.onerror = () => {
      try { ws.close(); } catch (e) { /* ignore */ }
    };
    ws.onmessage = (ev) => {
      try {
        const msg = JSON.parse(ev.data);
        if (msg && (msg.type === "state" || msg.overall)) {
          setConn(true, "调度已连接");
          applyState(msg);
        }
      } catch (e) {
        console.warn("bad dispatch state", e);
      }
    };
  }

  function showError(text) {
    lastError = text || "";
    const errEl = document.getElementById("sc-error");
    if (errEl) {
      errEl.hidden = !lastError;
      errEl.textContent = lastError;
    }
  }

  async function postDispatch(path) {
    const resp = await fetch(dispatchBase() + path, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: "{}",
    });
    const data = await resp.json().catch(() => ({}));
    if (!resp.ok || !data.ok) {
      showError(data.error || ("发起失败 HTTP " + resp.status));
    }
  }

  async function startSelfCheck() {
    if (btn.disabled) return;
    btn.disabled = true;
    showError("");
    try {
      await postDispatch("/api/self_check");
    } catch (e) {
      showError("无法联系调度进程（端口 8092）");
    } finally {
      updateButton();
    }
  }

  async function startP1() {
    if (!btnStart || btnStart.disabled) return;
    btnStart.disabled = true;
    showError("");
    try {
      await postDispatch("/api/start");
    } catch (e) {
      showError("无法联系调度进程（端口 8092）");
    } finally {
      updateButton();
    }
  }

  btn.addEventListener("click", (ev) => {
    ev.preventDefault();
    startSelfCheck();
  });
  if (btnStart) {
    btnStart.addEventListener("click", (ev) => {
      ev.preventDefault();
      startP1();
    });
  }

  async function startP2() {
    if (!btnTakeoff || btnTakeoff.disabled) return;
    btnTakeoff.disabled = true;
    showError("");
    try {
      await postDispatch("/api/takeoff");
    } catch (e) {
      showError("无法联系调度进程（端口 8092）");
    } finally {
      updateButton();
    }
  }

  async function abortP2() {
    if (!btnAbort || btnAbort.disabled) return;
    btnAbort.disabled = true;
    showError("");
    try {
      await postDispatch("/api/abort");
    } catch (e) {
      showError("无法联系调度进程（端口 8092）");
    } finally {
      updateButton();
    }
  }

  if (btnTakeoff) {
    btnTakeoff.addEventListener("click", (ev) => {
      ev.preventDefault();
      startP2();
    });
  }
  if (btnAbort) {
    btnAbort.addEventListener("click", (ev) => {
      ev.preventDefault();
      abortP2();
    });
  }

  async function releaseP3() {
    if (!btnRelease || btnRelease.disabled) return;
    btnRelease.disabled = true;
    showError("");
    try {
      await postDispatch("/api/release");
    } catch (e) {
      showError("无法联系调度进程（端口 8092）");
    } finally {
      updateButton();
    }
  }

  if (btnRelease) {
    btnRelease.addEventListener("click", (ev) => {
      ev.preventDefault();
      releaseP3();
    });
  }

  // Initial idle paint so "未开始" is visible even before the first WS frame.
  // Do not auto-enter P1 when a later state becomes pass.
  applyState({
    overall: { status: "idle", label: "未开始", reason: "", degraded: false },
    A: { status: "idle", label: "未开始", reason: "", degraded: false },
    B: { status: "idle", label: "未开始", reason: "", degraded: false },
    can_start: false,
    can_start_p1: false,
    can_start_p2: false,
    can_abort_p2: false,
    can_release_p3: false,
    mission_id: "",
    seq: 0,
    p1: { status: "idle", label: "未开始" },
    p2: { status: "idle", label: "未开始" },
    p3: { status: "idle", label: "未就绪" },
  });
  setConn(false, "调度未连接");
  setInterval(tickFreshness, 250);
  connect();
})();
