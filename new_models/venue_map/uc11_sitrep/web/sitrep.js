(() => {
  "use strict";

  const canvas = document.getElementById("view");
  const ctx = canvas.getContext("2d");
  const watermark = document.getElementById("map-watermark");
  const clockEl = document.getElementById("clock");
  const connPill = document.getElementById("conn-pill");
  const refreshNote = document.getElementById("refresh-note");
  const viewRangeEl = document.getElementById("view-range");
  const thumbX = document.getElementById("thumb-x");
  const thumbY = document.getElementById("thumb-y");

  const FIELD_ORIGIN = [-16, -16];
  const FIELD_SIZE = 32;
  const TRAIL_MIN_DIST = 0.05;
  const TRAIL_MAX_POINTS = 8000;

  // Camera in map ENU: (cx, cy) is the map point at the canvas center;
  // ppm is backing-store pixels per meter (isotropic, X east, Y north).
  const cam = { cx: 0, cy: 0, ppm: 20, ready: false };
  let fieldOrigin = FIELD_ORIGIN.slice();
  let fieldSize = FIELD_SIZE;

  let snapshot = null;
  let gridImg = null;
  let gridMeta = null;
  let gridRev = -1;
  let lastWsAt = 0;
  let wsFrames = 0;
  let ws = null;
  let drawPending = false;
  let lastDpr = 1;

  let ugvTrail = [];
  let trailRev = -1;
  let trailClearedGen = -1;
  let cruiseRoute = null;
  let refPath = null;
  let followPath = null;
  let followPathFlashUntil = 0;
  let flightProgress = null;
  let finalTarget = null;
  let p5Conclusion = null;
  let qrLayer = null;
  let lastMapEventSeq = 0;
  let toastTimer = null;

  const STATE_CLASS = ["OFF", "SUBSCRIBING", "LIVE", "DEGRADED", "ARCHIVED", "STUCK"];

  function dpr() {
    return window.devicePixelRatio || 1;
  }

  function uiPx(px) {
    return px * dpr();
  }

  function uiFont(px) {
    return `${Math.round(px * dpr())}px ui-sans-serif, "Noto Sans SC", system-ui`;
  }

  function mapToCanvas(x, y) {
    return [
      canvas.width / 2 + (x - cam.cx) * cam.ppm,
      canvas.height / 2 - (y - cam.cy) * cam.ppm,
    ];
  }

  function canvasToMap(px, py) {
    return [
      cam.cx + (px - canvas.width / 2) / cam.ppm,
      cam.cy - (py - canvas.height / 2) / cam.ppm,
    ];
  }

  function metersToPx(m) {
    return m * cam.ppm;
  }

  function visibleBounds() {
    const [w, s] = canvasToMap(0, canvas.height);
    const [e, n] = canvasToMap(canvas.width, 0);
    return { west: w, south: s, east: e, north: n };
  }

  function worldBounds() {
    let west = fieldOrigin[0];
    let south = fieldOrigin[1];
    let east = fieldOrigin[0] + fieldSize;
    let north = fieldOrigin[1] + fieldSize;
    if (gridMeta) {
      const gw = gridMeta.width * gridMeta.resolution;
      const gh = gridMeta.height * gridMeta.resolution;
      west = Math.min(west, gridMeta.origin_x);
      south = Math.min(south, gridMeta.origin_y);
      east = Math.max(east, gridMeta.origin_x + gw);
      north = Math.max(north, gridMeta.origin_y + gh);
    }
    for (const p of ugvTrail) {
      west = Math.min(west, p[0]);
      south = Math.min(south, p[1]);
      east = Math.max(east, p[0]);
      north = Math.max(north, p[1]);
    }
    if (cruiseRoute && Array.isArray(cruiseRoute.waypoints)) {
      cruiseRoute.waypoints.forEach((wp) => {
        west = Math.min(west, wp.x);
        south = Math.min(south, wp.y);
        east = Math.max(east, wp.x);
        north = Math.max(north, wp.y);
      });
    }
    if (refPath && Array.isArray(refPath.points)) {
      refPath.points.forEach((p) => {
        west = Math.min(west, p[0]);
        south = Math.min(south, p[1]);
        east = Math.max(east, p[0]);
        north = Math.max(north, p[1]);
      });
    }
    const layers = (snapshot && snapshot.layers) || {};
    ["uav", "ugv"].forEach((name) => {
      const pose = layers[name] && layers[name].pose;
      if (pose) {
        west = Math.min(west, pose.x);
        south = Math.min(south, pose.y);
        east = Math.max(east, pose.x);
        north = Math.max(north, pose.y);
      }
    });
    if (east - west < fieldSize) {
      const mid = (east + west) / 2;
      west = mid - fieldSize / 2;
      east = mid + fieldSize / 2;
    }
    if (north - south < fieldSize) {
      const mid = (north + south) / 2;
      south = mid - fieldSize / 2;
      north = mid + fieldSize / 2;
    }
    return { west, south, east, north };
  }

  function clampPpm(ppm) {
    // Zoomed out: at least the full world can fit; zoomed in: 2 cm per backing pixel max-ish.
    const world = worldBounds();
    const minPpm = Math.min(
      canvas.width / Math.max(world.east - world.west, 1),
      canvas.height / Math.max(world.north - world.south, 1)
    ) * 0.6;
    const maxPpm = 400 * dpr();
    return Math.max(minPpm, Math.min(maxPpm, ppm));
  }

  function resetFieldView() {
    cam.cx = fieldOrigin[0] + fieldSize / 2;
    cam.cy = fieldOrigin[1] + fieldSize / 2;
    const pad = 1.0;
    cam.ppm = Math.min(canvas.width / (fieldSize * pad), canvas.height / (fieldSize * pad));
    cam.ready = true;
    requestDraw();
  }

  function fitOccupancy() {
    const world = worldBounds();
    cam.cx = (world.west + world.east) / 2;
    cam.cy = (world.south + world.north) / 2;
    const gw = world.east - world.west;
    const gh = world.north - world.south;
    const pad = 1.06;
    cam.ppm = Math.min(canvas.width / (gw * pad), canvas.height / (gh * pad));
    cam.ready = true;
    requestDraw();
  }

  function zoomAt(px, py, factor) {
    const [mx, my] = canvasToMap(px, py);
    cam.ppm = clampPpm(cam.ppm * factor);
    cam.cx = mx - (px - canvas.width / 2) / cam.ppm;
    cam.cy = my + (py - canvas.height / 2) / cam.ppm;
    requestDraw();
  }

  function resizeCanvas() {
    const frame = canvas.parentElement;
    if (!frame) return;
    const nextDpr = dpr();
    const cssW = Math.max(120, frame.clientWidth);
    const cssH = Math.max(120, frame.clientHeight);
    const w = Math.round(cssW * nextDpr);
    const h = Math.round(cssH * nextDpr);
    if (canvas.width === w && canvas.height === h && lastDpr === nextDpr) return;
    const cssPpm = cam.ready ? cam.ppm / lastDpr : null;
    canvas.width = w;
    canvas.height = h;
    if (cssPpm && cam.ready) {
      cam.ppm = cssPpm * nextDpr;
    } else {
      resetFieldView();
    }
    lastDpr = nextDpr;
    requestDraw();
  }

  function niceStep(visibleMeters) {
    const raw = visibleMeters / 8;
    const pow = Math.pow(10, Math.floor(Math.log10(Math.max(raw, 0.01))));
    const n = raw / pow;
    if (n < 2) return 1 * pow;
    if (n < 5) return 2 * pow;
    return 5 * pow;
  }

  function drawGridBackdrop() {
    ctx.fillStyle = "#151b25";
    ctx.fillRect(0, 0, canvas.width, canvas.height);

    const vis = visibleBounds();
    const visibleM = Math.max(vis.east - vis.west, vis.north - vis.south);
    const minor = niceStep(visibleM);
    const major = minor * 5;

    const startX = Math.floor(vis.west / minor) * minor;
    const startY = Math.floor(vis.south / minor) * minor;
    ctx.lineWidth = uiPx(1);
    for (let v = startX; v <= vis.east + 1e-9; v += minor) {
      const [x0, y0] = mapToCanvas(v, vis.south);
      const [x1, y1] = mapToCanvas(v, vis.north);
      const isMajor = Math.abs(Math.round(v / major) * major - v) < minor * 0.01;
      ctx.strokeStyle = isMajor ? "rgba(255,255,255,0.10)" : "rgba(255,255,255,0.04)";
      ctx.beginPath();
      ctx.moveTo(x0, y0);
      ctx.lineTo(x1, y1);
      ctx.stroke();
    }
    for (let v = startY; v <= vis.north + 1e-9; v += minor) {
      const [x0, y0] = mapToCanvas(vis.west, v);
      const [x1, y1] = mapToCanvas(vis.east, v);
      const isMajor = Math.abs(Math.round(v / major) * major - v) < minor * 0.01;
      ctx.strokeStyle = isMajor ? "rgba(255,255,255,0.10)" : "rgba(255,255,255,0.04)";
      ctx.beginPath();
      ctx.moveTo(x0, y0);
      ctx.lineTo(x1, y1);
      ctx.stroke();
    }

    ctx.strokeStyle = "rgba(125, 183, 255, 0.45)";
    ctx.lineWidth = uiPx(1.25);
    ctx.beginPath();
    const [zx0, zy0] = mapToCanvas(0, vis.south);
    const [zx1, zy1] = mapToCanvas(0, vis.north);
    const [yx0, yy0] = mapToCanvas(vis.west, 0);
    const [yx1, yy1] = mapToCanvas(vis.east, 0);
    ctx.moveTo(zx0, zy0); ctx.lineTo(zx1, zy1);
    ctx.moveTo(yx0, yy0); ctx.lineTo(yx1, yy1);
    ctx.stroke();

    ctx.fillStyle = "#8b95a8";
    ctx.font = uiFont(12);
    const [oxc, oyc] = mapToCanvas(0, 0);
    if (oxc > 0 && oxc < canvas.width && oyc > 0 && oyc < canvas.height) {
      ctx.fillText("(0,0)", oxc + uiPx(6), oyc - uiPx(6));
    }
    ctx.fillText("N +Y", canvas.width / 2 + uiPx(8), uiPx(18));
    ctx.fillText("E +X", canvas.width - uiPx(48), canvas.height / 2 - uiPx(8));

    const barCandidates = [0.5, 1, 2, 5, 10, 20, 50, 100];
    let barM = 5;
    const target = uiPx(80);
    for (let i = 0; i < barCandidates.length; i++) {
      if (metersToPx(barCandidates[i]) >= target * 0.6) {
        barM = barCandidates[i];
        break;
      }
      barM = barCandidates[i];
    }
    const bw = metersToPx(barM);
    const bx = uiPx(16);
    const by = canvas.height - uiPx(28);
    ctx.strokeStyle = "#e8edf5";
    ctx.fillStyle = "#e8edf5";
    ctx.lineWidth = uiPx(2);
    ctx.beginPath();
    ctx.moveTo(bx, by);
    ctx.lineTo(bx + bw, by);
    ctx.moveTo(bx, by - uiPx(5));
    ctx.lineTo(bx, by + uiPx(5));
    ctx.moveTo(bx + bw, by - uiPx(5));
    ctx.lineTo(bx + bw, by + uiPx(5));
    ctx.stroke();
    ctx.fillText(`${barM} m`, bx + bw / 2 - uiPx(10), by - uiPx(8));
  }

  function drawOccupancy() {
    if (!gridImg || !gridMeta) return;
    const m = gridMeta;
    const [x0, y1] = mapToCanvas(m.origin_x, m.origin_y + m.height * m.resolution);
    const w = metersToPx(m.width * m.resolution);
    const h = metersToPx(m.height * m.resolution);
    const mapLayer = snapshot && snapshot.layers && snapshot.layers.map;
    if (mapLayer && mapLayer.state === "DEGRADED") {
      ctx.globalAlpha = 0.45;
    }
    ctx.imageSmoothingEnabled = false;
    ctx.drawImage(gridImg, x0, y1, w, h);
    ctx.globalAlpha = 1;
  }

  function drawTrail() {
    if (ugvTrail.length < 2) return;
    ctx.save();
    ctx.strokeStyle = "rgba(62, 207, 178, 0.9)";
    ctx.lineWidth = Math.max(uiPx(2), metersToPx(0.08));
    ctx.lineJoin = "round";
    ctx.lineCap = "round";
    ctx.beginPath();
    ugvTrail.forEach((p, i) => {
      const [x, y] = mapToCanvas(p[0], p[1]);
      if (i === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    });
    ctx.stroke();
    ctx.restore();
  }

  function drawRoute() {
    if (!cruiseRoute || !Array.isArray(cruiseRoute.waypoints) || cruiseRoute.waypoints.length === 0) {
      return;
    }
    const wps = cruiseRoute.waypoints;
    ctx.save();
    ctx.strokeStyle = "rgba(90, 170, 255, 0.95)";
    ctx.lineWidth = Math.max(uiPx(2), metersToPx(0.12));
    ctx.lineJoin = "round";
    ctx.lineCap = "round";
    ctx.beginPath();
    wps.forEach((wp, i) => {
      const [x, y] = mapToCanvas(wp.x, wp.y);
      if (i === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    });
    ctx.stroke();
    const reached = new Set(
      (flightProgress && Array.isArray(flightProgress.reached_wp_ids))
        ? flightProgress.reached_wp_ids.map(Number)
        : []
    );
    const currentId = flightProgress && flightProgress.current_wp_id != null
      ? Number(flightProgress.current_wp_id)
      : null;
    wps.forEach((wp, i) => {
      const [x, y] = mapToCanvas(wp.x, wp.y);
      const wid = wp.wp_id == null ? null : Number(wp.wp_id);
      const isReached = wid != null && reached.has(wid);
      const isCurrent = wid != null && currentId != null && wid === currentId;
      const r = metersToPx((isCurrent ? 0.48 : (wp.scan ? 0.28 : 0.38)));
      ctx.beginPath();
      if (wp.scan) {
        ctx.fillStyle = isReached ? "#7CFFB2" : (isCurrent ? "#ffe08a" : "#7ad0ff");
        ctx.strokeStyle = isCurrent ? "#fff4c0" : "#0c0f14";
        ctx.lineWidth = uiPx(isCurrent ? 2.5 : 1);
        ctx.arc(x, y, r, 0, Math.PI * 2);
        ctx.fill();
        ctx.stroke();
      } else {
        ctx.fillStyle = i === 0 ? "#f0b429" : "#e07a5f";
        ctx.strokeStyle = "#0c0f14";
        ctx.lineWidth = uiPx(1.5);
        ctx.fillRect(x - r, y - r, r * 2, r * 2);
        ctx.strokeRect(x - r, y - r, r * 2, r * 2);
      }
      if (isCurrent && wp.scan) {
        drawPoseLabel(wp.x, wp.y, "当前 " + wid, "#ffe08a");
      }
    });
    const first = wps[0];
    const last = wps[wps.length - 1];
    drawPoseLabel(first.x, first.y, "起飞", "#f0b429");
    if (wps.length > 1) {
      drawPoseLabel(last.x, last.y + 0.8, "降落", "#e07a5f");
    }
    ctx.restore();
  }

  function drawRefPath() {
    if (!refPath || !Array.isArray(refPath.points) || refPath.points.length < 2) {
      return;
    }
    const pts = refPath.points;
    ctx.save();
    ctx.strokeStyle = "rgba(255, 176, 64, 0.95)";
    ctx.lineWidth = Math.max(uiPx(2.5), metersToPx(0.14));
    ctx.lineJoin = "round";
    ctx.lineCap = "round";
    ctx.setLineDash([uiPx(10), uiPx(7)]);
    ctx.beginPath();
    pts.forEach((p, i) => {
      const [x, y] = mapToCanvas(p[0], p[1]);
      if (i === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    });
    ctx.stroke();
    ctx.setLineDash([]);
    const first = pts[0];
    const last = pts[pts.length - 1];
    drawPoseLabel(first[0], first[1], "UGV起点", "#ffb040");
    drawPoseLabel(last[0], last[1], "目标", "#ffb040");
    ctx.restore();
  }

  function drawFollowPath() {
    if (!followPath || !Array.isArray(followPath.points) || followPath.points.length < 2) {
      return;
    }
    const pts = followPath.points;
    const flash = performance.now() < followPathFlashUntil;
    ctx.save();
    ctx.strokeStyle = flash ? "rgba(255, 120, 220, 1)" : "rgba(220, 90, 200, 0.95)";
    ctx.lineWidth = Math.max(uiPx(flash ? 4 : 2.5), metersToPx(flash ? 0.2 : 0.12));
    ctx.lineJoin = "round";
    ctx.lineCap = "round";
    ctx.setLineDash([]);
    ctx.beginPath();
    pts.forEach((p, i) => {
      const [x, y] = mapToCanvas(p[0], p[1]);
      if (i === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    });
    ctx.stroke();
    ctx.restore();
  }

  function showNavToast(text, kind) {
    const el = document.getElementById("nav-toast");
    if (!el) return;
    el.textContent = text;
    el.hidden = false;
    el.classList.toggle("replan", kind === "path_replanned");
    el.classList.toggle("escape", kind === "escape_attempt");
    if (toastTimer) clearTimeout(toastTimer);
    toastTimer = setTimeout(() => {
      el.hidden = true;
    }, 4500);
  }

  function handleMapEvents(events) {
    if (!Array.isArray(events) || !events.length) return;
    events.forEach((ev) => {
      const seq = Number(ev.seq || 0);
      if (seq && seq <= lastMapEventSeq) return;
      if (seq) lastMapEventSeq = Math.max(lastMapEventSeq, seq);
      const t = ev.type || (ev.detail && ev.detail.type);
      if (t === "map_fused") {
        const n = (ev.detail && ev.detail.cells_added) || "";
        showNavToast(
          n ? `地图已补全（激光融合 +${n} 格）` : "地图已补全（激光融合）",
          "map_fused"
        );
      } else if (t === "path_replanned") {
        showNavToast("路径已重规划", "path_replanned");
        followPathFlashUntil = performance.now() + 4000;
      } else if (t === "escape_attempt") {
        showNavToast("尝试脱困", "escape_attempt");
      }
    });
  }

  function drawChevron(x, y, yaw, color, sizeM, degraded) {
    const [cx, cy] = mapToCanvas(x, y);
    const len = metersToPx(sizeM);
    ctx.save();
    ctx.translate(cx, cy);
    ctx.rotate(-yaw);
    ctx.globalAlpha = degraded ? 0.45 : 1;
    ctx.fillStyle = color;
    ctx.strokeStyle = "#0c0f14";
    ctx.lineWidth = uiPx(1.5);
    ctx.beginPath();
    ctx.moveTo(len, 0);
    ctx.lineTo(-len * 0.6, len * 0.5);
    ctx.lineTo(-len * 0.3, 0);
    ctx.lineTo(-len * 0.6, -len * 0.5);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();
    ctx.restore();
  }

  function drawBox(x, y, yaw, length, width, color, degraded) {
    const [cx, cy] = mapToCanvas(x, y);
    ctx.save();
    ctx.translate(cx, cy);
    ctx.rotate(-yaw);
    ctx.globalAlpha = degraded ? 0.45 : 1;
    const l = metersToPx(length);
    const w = metersToPx(width);
    ctx.fillStyle = color;
    ctx.strokeStyle = "#0c0f14";
    ctx.lineWidth = uiPx(1.5);
    ctx.fillRect(-l / 2, -w / 2, l, w);
    ctx.strokeRect(-l / 2, -w / 2, l, w);
    ctx.beginPath();
    ctx.moveTo(0, 0);
    ctx.lineTo(l / 2 + metersToPx(0.15), 0);
    ctx.strokeStyle = "#08322b";
    ctx.stroke();
    ctx.restore();
  }

  function drawPoseLabel(x, y, text, color) {
    const [cx, cy] = mapToCanvas(x, y);
    ctx.font = uiFont(12);
    ctx.fillStyle = color;
    ctx.fillText(text, cx + uiPx(10), cy - uiPx(10));
  }

  function drawQrPresetStars(qr) {
    if (!qr || !Array.isArray(qr.known)) return;
    const GOLD = "#ffd700";
    const outerR = metersToPx(0.6);
    const innerR = outerR * 0.4;
    qr.known.forEach((k) => {
      if (k.x == null || k.y == null) return;
      const [cx, cy] = mapToCanvas(k.x, k.y);
      ctx.save();
      ctx.globalAlpha = 0.5;
      ctx.beginPath();
      for (let i = 0; i < 10; i++) {
        const r = i % 2 === 0 ? outerR : innerR;
        const a = -Math.PI / 2 + (i * Math.PI) / 5;
        const px = cx + r * Math.cos(a);
        const py = cy + r * Math.sin(a);
        if (i === 0) ctx.moveTo(px, py);
        else ctx.lineTo(px, py);
      }
      ctx.closePath();
      ctx.fillStyle = GOLD;
      ctx.fill();
      ctx.lineWidth = uiPx(1);
      ctx.strokeStyle = "#8a6d00";
      ctx.stroke();
      ctx.globalAlpha = 1.0;
      ctx.font = uiFont(11);
      ctx.textAlign = "left";
      ctx.textBaseline = "middle";
      ctx.fillStyle = "#4fa3ff";
      ctx.fillText(String(k.content || ""), cx + outerR + uiPx(4), cy);
      ctx.restore();
    });
  }


  function drawFinalTargetMarker() {
    if (!finalTarget || finalTarget.x == null || finalTarget.y == null) return;
    const [cx, cy] = mapToCanvas(Number(finalTarget.x), Number(finalTarget.y));
    const r = metersToPx(0.7);
    ctx.save();
    ctx.strokeStyle = "#ffd54f";
    ctx.fillStyle = "rgba(255, 213, 79, 0.18)";
    ctx.lineWidth = 2.5;
    ctx.beginPath();
    ctx.arc(cx, cy, r, 0, Math.PI * 2);
    ctx.fill();
    ctx.stroke();
    // crosshair
    ctx.beginPath();
    ctx.moveTo(cx - r * 1.4, cy);
    ctx.lineTo(cx + r * 1.4, cy);
    ctx.moveTo(cx, cy - r * 1.4);
    ctx.lineTo(cx, cy + r * 1.4);
    ctx.stroke();
    ctx.fillStyle = "#ffd54f";
    ctx.font = "600 12px sans-serif";
    ctx.textAlign = "center";
    ctx.fillText("最终 " + String(finalTarget.content), cx, cy - r - 6);
    ctx.restore();
  }

  function drawQrMarkers(qr) {
    if (!qr || !Array.isArray(qr.markers)) return;
    // High-visibility red: hollow = DETECTED, solid = CONFIRMED; black text on solid.
    // Centers come from recognition-time QR projection (not venue priors).
    // Circle diameter = 1 m (radius 0.5 m).
    const QR_RED = "#e53935";
    const QR_RADIUS_M = 0.5;
    const fused =
      !!(qr && qr.fused_view) ||
      (snapshot && (snapshot.map_frozen || snapshot.map_mode === "fused"));
    qr.markers.forEach((m) => {
      if (m.x == null || m.y == null) return;
      const confirmed = m.status === "CONFIRMED";
      // Skip only true placeholders; keep qr_center_project / detect poses.
      // Stale rings stay visible for this mission (dimmed); cross-mission
      // leftovers are cleared server-side on self-check / P2 start.
      if (fused && !confirmed && m.xy_source === "uav_placeholder") return;
      const [cx, cy] = mapToCanvas(m.x, m.y);
      const r = metersToPx(QR_RADIUS_M);
      ctx.save();
      ctx.globalAlpha = confirmed && fused ? 1.0 : m.stale ? 0.7 : 1.0;
      ctx.beginPath();
      ctx.arc(cx, cy, r, 0, Math.PI * 2);
      ctx.lineWidth = Math.max(uiPx(3), metersToPx(0.12));
      ctx.strokeStyle = QR_RED;
      ctx.setLineDash([]);
      if (confirmed) {
        ctx.fillStyle = QR_RED;
        ctx.fill();
        ctx.stroke();
        const text = String(m.target_id || m.label || m.detection_id || "QR");
        ctx.font = uiFont(11);
        ctx.textAlign = "center";
        ctx.textBaseline = "middle";
        ctx.fillStyle = "#111111";
        ctx.fillText(text, cx, cy);
      } else {
        // Hollow red ring for unconfirmed detection.
        ctx.stroke();
        const tip = String(m.label || m.detection_id || "QR 检出");
        ctx.font = uiFont(11);
        ctx.textAlign = "left";
        ctx.textBaseline = "alphabetic";
        ctx.fillStyle = QR_RED;
        ctx.fillText(tip, cx + r + uiPx(6), cy - uiPx(4));
      }
      ctx.restore();
    });
  }

  function updateViewRange() {
    if (!viewRangeEl) return;
    const vis = visibleBounds();
    const spanX = vis.east - vis.west;
    const spanY = vis.north - vis.south;
    const mapMode = (snapshot && snapshot.map_mode) || (gridMeta && gridMeta.map_mode) || "live";
    const frozen = !!(snapshot && snapshot.map_frozen);
    const gridKind = mapMode === "fused" ? (frozen ? "冻结图" : "融合图") : "活图";
    const gridNote = gridMeta
      ? `；${gridKind} ${gridMeta.width}×${gridMeta.height}，origin (${gridMeta.origin_x.toFixed(2)}, ${gridMeta.origin_y.toFixed(2)})`
      : "";
    viewRangeEl.textContent =
      `视窗 ${spanX.toFixed(1)}×${spanY.toFixed(1)} m，中心 (${cam.cx.toFixed(2)}, ${cam.cy.toFixed(2)})，X 东 Y 北` +
      gridNote +
      "。向下滚动可看到调度操作区。";
  }

  function updateScrollbars() {
    const world = worldBounds();
    const vis = visibleBounds();
    const worldW = world.east - world.west;
    const worldH = world.north - world.south;
    const visW = vis.east - vis.west;
    const visH = vis.north - vis.south;
    const trackW = canvas.clientWidth - 12;
    const trackH = canvas.clientHeight - 12;
    const thumbW = Math.max(16, (visW / worldW) * trackW);
    const thumbH = Math.max(16, (visH / worldH) * trackH);
    const maxX = Math.max(0, worldW - visW);
    const maxY = Math.max(0, worldH - visH);
    const ratioX = maxX <= 1e-6 ? 0 : (vis.west - world.west) / maxX;
    const ratioY = maxY <= 1e-6 ? 0 : (world.north - vis.north) / maxY;
    if (thumbX) {
      thumbX.style.width = `${thumbW}px`;
      thumbX.style.left = `${ratioX * (trackW - thumbW)}px`;
    }
    if (thumbY) {
      thumbY.style.height = `${thumbH}px`;
      thumbY.style.top = `${ratioY * (trackH - thumbH)}px`;
    }
  }

  function paint() {
    drawPending = false;
    if (!cam.ready) resizeCanvas();
    drawGridBackdrop();
    drawOccupancy();
    drawRoute();
    drawRefPath();
    drawFollowPath();
    drawTrail();
    drawQrPresetStars((snapshot && snapshot.qr) || qrLayer);
    drawQrMarkers((snapshot && snapshot.qr) || qrLayer);
    drawFinalTargetMarker();

    const layers = (snapshot && snapshot.layers) || {};
    const hasGrid = !!(gridImg && gridMeta && layers.map && layers.map.grid_rev > 0);
    watermark.textContent = hasGrid ? "" : (layers.map && layers.map.label) || "尚无地图";
    watermark.classList.toggle("hidden", hasGrid);

    const uav = layers.uav;
    if (uav && uav.pose) {
      const deg = uav.state === "DEGRADED";
      drawChevron(uav.pose.x, uav.pose.y, uav.pose.yaw || 0, "#f0b429", 0.9, deg);
      drawPoseLabel(uav.pose.x, uav.pose.y, "飞机", "#f0b429");
    }
    const ugv = layers.ugv;
    if (ugv && ugv.pose) {
      const stuck = Boolean(ugv.stuck);
      const deg = !stuck && ugv.state === "DEGRADED";
      const color = stuck ? "#e05a5a" : "#3ecfb2";
      drawBox(ugv.pose.x, ugv.pose.y, ugv.pose.yaw || 0, 1.0, 0.72, color, deg);
      drawPoseLabel(ugv.pose.x, ugv.pose.y, stuck ? "小车·卡住" : "小车", color);
    }
    updateViewRange();
    updateScrollbars();
  }

  function requestDraw() {
    if (drawPending) return;
    drawPending = true;
    requestAnimationFrame(paint);
  }

  function fmtPose(pose) {
    if (!pose) return "无数据";
    const yawDeg = ((pose.yaw || 0) * 180) / Math.PI;
    return `x ${pose.x.toFixed(3)}  y ${pose.y.toFixed(3)}  z ${pose.z.toFixed(3)}  yaw ${yawDeg.toFixed(1)}°`;
  }

  function fmtAge(age) {
    if (age === null || age === undefined) return "—";
    return `${age.toFixed(2)} s`;
  }

  function trailLabel() {
    if (ugvTrail.length === 0) return "尚未记录";
    let dist = 0;
    for (let i = 1; i < ugvTrail.length; i++) {
      const dx = ugvTrail[i][0] - ugvTrail[i - 1][0];
      const dy = ugvTrail[i][1] - ugvTrail[i - 1][1];
      dist += Math.hypot(dx, dy);
    }
    return `${ugvTrail.length} 点 · ${dist.toFixed(2)} m（实际行驶）`;
  }

  function updateCard(id, layer) {
    const card = document.getElementById(id);
    if (!card || !layer) return;
    const stuck = Boolean(layer.stuck);
    const displayState = stuck ? "STUCK" : (layer.display_state || layer.state);
    STATE_CLASS.forEach((s) => card.classList.remove(s));
    card.classList.add(displayState);
    const pill = card.querySelector("[data-state]");
    pill.textContent = stuck ? "STUCK" : layer.state;
    pill.className = "state-pill " + displayState;
    let label = layer.label || "";
    if (stuck) {
      label = "卡住（跟线位移过小）";
    } else if (id === "card-ugv" && layer.following) {
      label = (label ? label + " · " : "") + "跟线中";
    }
    card.querySelector("[data-label]").textContent = label;
    const topic = card.querySelector("[data-topic]");
    if (topic) topic.textContent = layer.topic || "—";
    const source = card.querySelector("[data-source]");
    if (source) source.textContent = layer.source || layer.topic || "—";
    const pose = card.querySelector("[data-pose]");
    if (pose) pose.textContent = fmtPose(layer.pose);
    const age = card.querySelector("[data-age]");
    if (age) age.textContent = fmtAge(layer.age_s);
    const pubs = card.querySelector("[data-pubs]");
    if (pubs) pubs.textContent = String(layer.publisher_count ?? "—");
    const dropped = card.querySelector("[data-dropped]");
    if (dropped) dropped.textContent = String(layer.dropped ?? 0);
    const trail = card.querySelector("[data-trail]");
    if (trail) trail.textContent = trailLabel();
    const warn = card.querySelector("[data-warning]");
    const warnText = stuck ? (layer.stuck_detail || layer.warning || "小车卡住") : layer.warning;
    if (warnText) {
      warn.hidden = false;
      warn.textContent = warnText;
    } else {
      warn.hidden = true;
      warn.textContent = "";
    }
  }

  function appendLocalTrail(pose) {
    if (!pose) return;
    const x = pose.x, y = pose.y;
    if (ugvTrail.length) {
      const last = ugvTrail[ugvTrail.length - 1];
      if (Math.hypot(x - last[0], y - last[1]) < TRAIL_MIN_DIST) return;
    }
    ugvTrail.push([x, y]);
    if (ugvTrail.length > TRAIL_MAX_POINTS) {
      ugvTrail = ugvTrail.slice(ugvTrail.length - TRAIL_MAX_POINTS);
    }
  }

  function updateRouteCard(route) {
    const card = document.getElementById("card-route");
    if (!card) return;
    const pill = card.querySelector("[data-state]");
    const label = card.querySelector("[data-label]");
    const topic = card.querySelector("[data-topic]");
    const rid = card.querySelector("[data-route-id]");
    const wps = card.querySelector("[data-wps]");
    const prog = card.querySelector("[data-flight-progress]");
    if (prog) {
      if (flightProgress && flightProgress.status && flightProgress.status !== "idle") {
        const n = flightProgress.reached_count != null ? flightProgress.reached_count : 0;
        const tot = flightProgress.coverage_count || 13;
        const cur = flightProgress.current_wp_id != null ? ("，当前 wp_id " + flightProgress.current_wp_id) : "";
        prog.textContent = (flightProgress.label || flightProgress.status) + " " + n + "/" + tot + cur;
      } else {
        prog.textContent = "未开始";
      }
    }
    if (route && Array.isArray(route.waypoints) && route.waypoints.length) {
      if (pill) {
        pill.textContent = "LIVE";
        pill.className = "state-pill LIVE";
      }
      const n = route.waypoints.length;
      const nscan = route.waypoints.filter((w) => w.scan).length;
      if (label) label.textContent = "已收到临时巡航航线";
      if (topic) topic.textContent = route.topic || "—";
      if (rid) rid.textContent = route.route_id || "—";
      if (wps) wps.textContent = n + " 点（扫描 " + nscan + "）";
    } else {
      if (pill) {
        pill.textContent = "SUBSCRIBING";
        pill.className = "state-pill SUBSCRIBING";
      }
      if (label) label.textContent = "尚未收到航线";
      if (topic) topic.textContent = (route && route.topic) || "—";
      if (rid) rid.textContent = "—";
      if (wps) wps.textContent = "—";
    }
  }

  function updateRefPathCard(path) {
    const card = document.getElementById("card-ref-path");
    if (!card) return;
    const pill = card.querySelector("[data-state]");
    const label = card.querySelector("[data-label]");
    const topic = card.querySelector("[data-topic]");
    const pid = card.querySelector("[data-path-id]");
    const npts = card.querySelector("[data-n-points]");
    const len = card.querySelector("[data-length]");
    if (path && Array.isArray(path.points) && path.points.length >= 2) {
      if (pill) {
        pill.textContent = "LIVE";
        pill.className = "state-pill LIVE";
      }
      if (label) label.textContent = "参考路径（虚线）";
      if (topic) topic.textContent = path.topic || "/uc09/ref_path";
      if (pid) pid.textContent = path.path_id || "—";
      if (npts) npts.textContent = String(path.n_points || path.points.length);
      if (len) {
        len.textContent = path.length_m != null
          ? Number(path.length_m).toFixed(2) + " m"
          : "—";
      }
    } else {
      if (pill) {
        pill.textContent = "SUBSCRIBING";
        pill.className = "state-pill SUBSCRIBING";
      }
      if (label) label.textContent = "尚未收到参考路径";
      if (topic) topic.textContent = (path && path.topic) || "/uc09/ref_path";
      if (pid) pid.textContent = "—";
      if (npts) npts.textContent = "—";
      if (len) len.textContent = "—";
    }
  }

  function updateP5Card(p5) {
    const card = document.getElementById("card-p5");
    if (!card) return;
    const pill = card.querySelector("[data-state]");
    const label = card.querySelector("[data-label]");
    const topic = card.querySelector("[data-topic]");
    const conclusion = card.querySelector("[data-conclusion]");
    const detail = card.querySelector("[data-detail]");
    const pose = card.querySelector("[data-pose]");
    const inZone = card.querySelector("[data-in-zone]");
    if (topic) topic.textContent = (p5 && p5.topic) || "/uc04/state";
    if (p5 && p5.status) {
      if (pill) {
        pill.textContent = "LIVE";
        pill.className = "state-pill LIVE";
      }
      if (label) label.textContent = "已落笔结论（只显示，不裁决）";
      if (conclusion) conclusion.textContent = p5.status;
      if (detail) detail.textContent = p5.detail || "—";
      if (pose) pose.textContent = fmtPose(p5.pose);
      if (inZone) {
        inZone.textContent =
          p5.in_zone == null ? "—" : p5.in_zone ? "整车在区内" : "否";
      }
    } else {
      if (pill) {
        pill.textContent = "SUBSCRIBING";
        pill.className = "state-pill SUBSCRIBING";
      }
      if (label) label.textContent = "尚无已落笔结论";
      if (conclusion) conclusion.textContent = "—";
      if (detail) detail.textContent = "—";
      if (pose) pose.textContent = "—";
      if (inZone) inZone.textContent = "—";
    }
  }

  function fmtXy(x, y) {
    if (x == null || y == null || Number.isNaN(Number(x)) || Number.isNaN(Number(y))) {
      return null;
    }
    return `(${Number(x).toFixed(3)}, ${Number(y).toFixed(3)})`;
  }

  function updateQrMatchTable(qr) {
    const body = document.getElementById("qr-match-body");
    if (!body) return;
    const rows = (qr && Array.isArray(qr.match_table) && qr.match_table.length)
      ? qr.match_table
      : ((qr && Array.isArray(qr.known)) ? qr.known.map((k) => ({
          content: k.content,
          preset_x: k.x,
          preset_y: k.y,
          detected_x: null,
          detected_y: null,
          detected_status: null,
          is_preset: true,
        })) : []);
    if (!rows.length) {
      body.innerHTML = '<tr class="empty"><td colspan="3">尚无预设二维码</td></tr>';
      return;
    }
    body.innerHTML = rows
      .map((r) => {
        const content = r.content || "—";
        const preset = fmtXy(r.preset_x, r.preset_y);
        const detected = fmtXy(r.detected_x, r.detected_y);
        const isNew = r.is_preset === false;
        const status = r.detected_status || "";
        let detClass = "miss";
        let detText = "—";
        if (detected) {
          detClass = status === "CONFIRMED" ? "hit-confirmed" : "hit-detected";
          detText = detected;
          if (status === "DETECTED") detText += " · 检出";
          else if (status === "CONFIRMED") detText += " · 确认";
        } else if (status) {
          detText = "无坐标";
        }
        const contentCell = isNew
          ? `<code title="未在预设中">${content}</code> <span class="miss">新</span>`
          : `<code>${content}</code>`;
        return `<tr class="${isNew ? "new-content" : ""}">
          <td>${contentCell}</td>
          <td class="${preset ? "" : "miss"}">${preset || (isNew ? "—" : "—")}</td>
          <td class="${detClass}">${detText}</td>
        </tr>`;
      })
      .join("");
  }


  function updateFinalTargetBanner(ft, qr) {
    const banner = document.getElementById("final-target-banner");
    const contentEl = document.getElementById("final-target-content");
    const xyEl = document.getElementById("final-target-xy");
    if (!banner) return;
    finalTarget = ft && ft.content ? Object.assign({}, ft) : null;
    if (!finalTarget) {
      banner.hidden = true;
      banner.classList.add("empty");
      if (contentEl) contentEl.textContent = "—";
      if (xyEl) xyEl.textContent = "";
      return;
    }
    // Prefer search-detected map xy for this content (not preset prior).
    let dx = finalTarget.detected_x;
    let dy = finalTarget.detected_y;
    let src = finalTarget.xy_source || "";
    const rows = (qr && qr.match_table) || [];
    for (let i = 0; i < rows.length; i++) {
      const r = rows[i];
      if (r && r.content === finalTarget.content && r.detected_x != null && r.detected_y != null) {
        dx = r.detected_x;
        dy = r.detected_y;
        src = r.xy_source || src || "qr_center_project";
        break;
      }
    }
    if (dx != null && dy != null) {
      finalTarget.x = dx;
      finalTarget.y = dy;
      finalTarget.xy_source = src;
    } else {
      finalTarget.x = null;
      finalTarget.y = null;
    }
    banner.hidden = false;
    banner.classList.remove("empty");
    if (contentEl) contentEl.textContent = String(finalTarget.content);
    if (xyEl) {
      if (finalTarget.x != null && finalTarget.y != null) {
        xyEl.textContent =
          "检出 (" + Number(finalTarget.x).toFixed(3) + ", " + Number(finalTarget.y).toFixed(3) + ")" +
          (src ? " · " + src : "");
      } else {
        xyEl.textContent = "等待巡航检出位置（不用内置先验作飞往点）";
      }
    }
  }

  function updateQrCard(qr) {
    const card = document.getElementById("card-qr");
    if (!card) return;
    const pill = card.querySelector("[data-state]");
    const label = card.querySelector("[data-label]");
    const topicDet = card.querySelector("[data-topic-det]");
    const topicCfm = card.querySelector("[data-topic-cfm]");
    const counts = card.querySelector("[data-counts]");
    const list = card.querySelector("[data-list]");
    const state = (qr && qr.state) || "SUBSCRIBING";
    if (pill) {
      pill.textContent = state;
      pill.className = "state-pill " + state;
    }
    if (label) label.textContent = (qr && qr.label) || "尚未收到 QR 检出/确认";
    if (topicDet) topicDet.textContent = (qr && qr.topic_detection) || "/uc07/detection";
    if (topicCfm) topicCfm.textContent = (qr && qr.topic_confirmed) || "/uc07/confirmed_target";
    if (counts) {
      counts.textContent = qr
        ? `${qr.detected_count || 0} / ${qr.confirmed_count || 0}`
        : "—";
    }
    if (list) {
      const markers = (qr && qr.markers) || [];
      if (!markers.length) {
        list.textContent = "—";
      } else {
        list.textContent = markers
          .slice(0, 8)
          .map((m) => {
            const tag = m.target_id || m.detection_id || "?";
            const xy =
              m.x != null && m.y != null
                ? `(${Number(m.x).toFixed(1)}, ${Number(m.y).toFixed(1)})`
                : "(无xy)";
            return `${tag}${m.status === "CONFIRMED" ? "✓" : ""} ${xy}`;
          })
          .join(" · ");
      }
    }
    updateQrMatchTable(qr);
  }

  function applySnapshot(msg) {
    snapshot = msg;
    if (msg.view && Array.isArray(msg.view.origin) && msg.view.size) {
      fieldOrigin = msg.view.origin.slice();
      fieldSize = Number(msg.view.size) || FIELD_SIZE;
    }
    if (msg.grid && msg.grid.png_b64 && msg.grid.rev > gridRev) {
      const img = new Image();
      img.onload = () => {
        gridImg = img;
        gridMeta = msg.grid.meta;
        gridRev = msg.grid.rev;
        requestDraw();
      };
      img.src = "data:image/png;base64," + msg.grid.png_b64;
    }
    if (typeof msg.trail_cleared === "number" && msg.trail_cleared > trailClearedGen) {
      trailClearedGen = msg.trail_cleared;
      ugvTrail = [];
      trailRev = msg.trail_rev != null ? msg.trail_rev : trailRev;
    }
    if (Array.isArray(msg.ugv_trail)) {
      ugvTrail = msg.ugv_trail.map((p) => [p[0], p[1]]);
      trailRev = msg.trail_rev != null ? msg.trail_rev : trailRev;
    } else if (Array.isArray(msg.trail_append) && msg.trail_append.length) {
      msg.trail_append.forEach((p) => {
        const x = p[0], y = p[1];
        if (!ugvTrail.length || Math.hypot(x - ugvTrail[ugvTrail.length - 1][0], y - ugvTrail[ugvTrail.length - 1][1]) >= TRAIL_MIN_DIST * 0.5) {
          ugvTrail.push([x, y]);
        }
      });
      if (ugvTrail.length > TRAIL_MAX_POINTS) {
        ugvTrail = ugvTrail.slice(ugvTrail.length - TRAIL_MAX_POINTS);
      }
      trailRev = msg.trail_rev != null ? msg.trail_rev : trailRev;
    } else if (msg.layers && msg.layers.ugv && msg.layers.ugv.pose) {
      appendLocalTrail(msg.layers.ugv.pose);
    }
    const layers = msg.layers || {};
    updateCard("card-map", layers.map);
    updateCard("card-uav", layers.uav);
    updateCard("card-ugv", layers.ugv);
    if (msg.route && Array.isArray(msg.route.waypoints) && msg.route.waypoints.length) {
      cruiseRoute = msg.route;
    }
    if (msg.ref_path && Array.isArray(msg.ref_path.points) && msg.ref_path.points.length >= 2) {
      refPath = msg.ref_path;
    } else if (msg.ref_path == null) {
      // Cleared after map_frozen=false / new cruise — drop dashed overlay.
      refPath = null;
    }
    if (msg.follow_path && Array.isArray(msg.follow_path.points) && msg.follow_path.points.length >= 2) {
      const prevRev = followPath && followPath.rev;
      followPath = msg.follow_path;
      if (prevRev != null && msg.follow_path.rev != null && msg.follow_path.rev !== prevRev) {
        followPathFlashUntil = performance.now() + 2500;
      }
    }
    if (Array.isArray(msg.map_events) && msg.map_events.length) {
      handleMapEvents(msg.map_events);
    }
    if (msg.flight) {
      flightProgress = msg.flight;
    }
    if (msg.final_target !== undefined) {
      updateFinalTargetBanner(msg.final_target, msg.qr || qrLayer);
    } else if (finalTarget) {
      updateFinalTargetBanner(finalTarget, msg.qr || qrLayer);
    }
    if (msg.p5) {
      p5Conclusion = msg.p5;
    }
    if (msg.qr) {
      qrLayer = msg.qr;
    }
    updateRouteCard(msg.route || cruiseRoute);
    updateRefPathCard(msg.ref_path || refPath);
    updateP5Card(msg.p5 || p5Conclusion);
    updateQrCard(msg.qr || qrLayer);
    requestDraw();
  }

  function setConn(ok, detail) {
    connPill.textContent = detail;
    connPill.className = "badge " + (ok ? "ok" : "wait");
  }

  function tickClock() {
    const now = new Date();
    const tz = "Asia/Shanghai";
    clockEl.textContent =
      now.toLocaleString("zh-CN", { hour12: false, timeZone: tz }) + "（Asia/Shanghai）";
    if (lastWsAt) {
      const dt = (performance.now() - lastWsAt) / 1000;
      if (dt > 2) setConn(false, "显示通道陈旧 " + dt.toFixed(1) + " s");
    }
  }

  let hzCount = 0;
  let hzWindowStart = performance.now();

  function noteFrame() {
    lastWsAt = performance.now();
    wsFrames += 1;
    hzCount += 1;
    const elapsed = performance.now() - hzWindowStart;
    if (elapsed >= 1000) {
      const hz = (hzCount * 1000) / elapsed;
      refreshNote.textContent = `订阅刷新 ${hz.toFixed(1)} Hz，非整页重载`;
      hzCount = 0;
      hzWindowStart = performance.now();
    }
    setConn(true, "已连接");
  }

  function connect() {
    const proto = location.protocol === "https:" ? "wss:" : "ws:";
    const url = proto + "//" + location.host + "/ws";
    ws = new WebSocket(url);
    ws.onopen = () => setConn(true, "已连接");
    ws.onclose = () => {
      setConn(false, "连接中");
      setTimeout(connect, 1000);
    };
    ws.onerror = () => {
      try { ws.close(); } catch (e) { /* ignore */ }
    };
    ws.onmessage = (ev) => {
      try {
        const msg = JSON.parse(ev.data);
        if (msg && msg.type === "snapshot") {
          noteFrame();
          applySnapshot(msg);
        }
      } catch (e) {
        console.warn("bad snapshot", e);
      }
    };
  }

  function eventToCanvas(ev) {
    const rect = canvas.getBoundingClientRect();
    const scaleX = canvas.width / Math.max(rect.width, 1);
    const scaleY = canvas.height / Math.max(rect.height, 1);
    return [(ev.clientX - rect.left) * scaleX, (ev.clientY - rect.top) * scaleY];
  }

  // Pan by dragging the canvas.
  let dragging = false;
  let lastDrag = null;
  canvas.addEventListener("pointerdown", (ev) => {
    if (ev.button !== 0) return;
    dragging = true;
    lastDrag = eventToCanvas(ev);
    canvas.classList.add("dragging");
    try { canvas.setPointerCapture(ev.pointerId); } catch (e) { /* ignore */ }
  });
  canvas.addEventListener("pointermove", (ev) => {
    if (!dragging || !lastDrag) return;
    const now = eventToCanvas(ev);
    const dx = now[0] - lastDrag[0];
    const dy = now[1] - lastDrag[1];
    cam.cx -= dx / cam.ppm;
    cam.cy += dy / cam.ppm;
    lastDrag = now;
    requestDraw();
  });
  function endDrag(ev) {
    dragging = false;
    lastDrag = null;
    canvas.classList.remove("dragging");
    if (ev) {
      try { canvas.releasePointerCapture(ev.pointerId); } catch (e) { /* ignore */ }
    }
  }
  canvas.addEventListener("pointerup", endDrag);
  canvas.addEventListener("pointercancel", endDrag);

  canvas.addEventListener("wheel", (ev) => {
    ev.preventDefault();
    const [px, py] = eventToCanvas(ev);
    const factor = ev.deltaY > 0 ? 0.9 : 1.11;
    zoomAt(px, py, factor);
  }, { passive: false });

  // Custom scrollbars pan the camera over the union of field + occupancy + trail.
  function bindThumb(thumb, axis) {
    if (!thumb) return;
    let start = null;
    thumb.addEventListener("pointerdown", (ev) => {
      ev.preventDefault();
      ev.stopPropagation();
      const world = worldBounds();
      const vis = visibleBounds();
      start = {
        x: ev.clientX,
        y: ev.clientY,
        cx: cam.cx,
        cy: cam.cy,
        world,
        vis,
      };
      thumb.classList.add("dragging");
      try { thumb.setPointerCapture(ev.pointerId); } catch (e) { /* ignore */ }
    });
    thumb.addEventListener("pointermove", (ev) => {
      if (!start) return;
      const world = start.world;
      const vis = start.vis;
      if (axis === "x") {
        const track = canvas.clientWidth - 12;
        const visW = vis.east - vis.west;
        const worldW = world.east - world.west;
        const thumbW = Math.max(16, (visW / worldW) * track);
        const maxTravel = Math.max(1, track - thumbW);
        const dCss = ev.clientX - start.x;
        cam.cx = start.cx + (dCss / maxTravel) * (worldW - visW);
      } else {
        const track = canvas.clientHeight - 12;
        const visH = vis.north - vis.south;
        const worldH = world.north - world.south;
        const thumbH = Math.max(16, (visH / worldH) * track);
        const maxTravel = Math.max(1, track - thumbH);
        const dCss = ev.clientY - start.y;
        cam.cy = start.cy - (dCss / maxTravel) * (worldH - visH);
      }
      requestDraw();
    });
    function endThumb(ev) {
      start = null;
      thumb.classList.remove("dragging");
      if (ev) {
        try { thumb.releasePointerCapture(ev.pointerId); } catch (e) { /* ignore */ }
      }
    }
    thumb.addEventListener("pointerup", endThumb);
    thumb.addEventListener("pointercancel", endThumb);
  }
  bindThumb(thumbX, "x");
  bindThumb(thumbY, "y");

  function bindBtn(id, fn) {
    const el = document.getElementById(id);
    if (el) el.addEventListener("click", fn);
  }
  bindBtn("btn-zoom-in", () => zoomAt(canvas.width / 2, canvas.height / 2, 1.25));
  bindBtn("btn-zoom-out", () => zoomAt(canvas.width / 2, canvas.height / 2, 0.8));
  bindBtn("btn-reset-view", () => resetFieldView());
  bindBtn("btn-fit-grid", () => fitOccupancy());
  bindBtn("btn-clear-trail", () => {
    ugvTrail = [];
    trailRev = -1;
    const trail = document.querySelector("#card-ugv [data-trail]");
    if (trail) trail.textContent = "尚未记录";
    requestDraw();
    fetch("/api/clear_trail", { method: "POST" }).catch(() => { /* local clear already done */ });
  });

  window.addEventListener("resize", resizeCanvas);
  if (window.ResizeObserver) {
    const frame = canvas.parentElement;
    if (frame) new ResizeObserver(resizeCanvas).observe(frame);
  }

  setInterval(tickClock, 250);
  tickClock();
  resizeCanvas();
  connect();
})();
