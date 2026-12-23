(() => {
  "use strict";

  const NODE_TYPE_NAMES = {
    0: "UNDEFINED",
    1: "ACTION",
    2: "CONDITION",
    3: "CONTROL",
    4: "DECORATOR",
    5: "SUBTREE",
  };
  const NODE_TYPE_CLASSES = {
    0: "type-action",
    1: "type-action",
    2: "type-condition",
    3: "type-control",
    4: "type-decorator",
    5: "type-subtree",
  };
  const STATUS_NAMES = {
    0: "IDLE",
    1: "RUNNING",
    2: "SUCCESS",
    3: "FAILURE",
    4: "SKIPPED",
  };
  const STATUS_CLASSES = {
    0: "status-idle",
    1: "status-running",
    2: "status-success",
    3: "status-failure",
    4: "status-skipped",
  };
  const PRIO_LABELS = {
    0: "P0 SAFETY",
    1: "P1 RUPTURA",
    2: "P2 SOCIAL",
    3: "P3 PASSIVO",
  };
  const PRIO_COLORS = {
    0: "#ef4444",
    1: "#f97316",
    2: "#06b6d4",
    3: "#8b5cf6",
  };

  const CHECKPOINT_INTERVAL = 200;
  const CARD_W = 154;
  const HEADER_H = 38;
  const PORT_ROW_H = 18;
  const MAX_CARD_PORTS = 4;
  const BASE_CARD_H = 44;
  const GAP_X = 16;
  const GAP_Y = 14;
  const LEVEL_GAP_TB = 42;
  const LEVEL_GAP_LR = 52;
  const MAX_LIVE_FLAT_ROWS = 120;
  const REPLAY_WINDOW_SIZE = 120;
  const TIMELINE_THROTTLE_MS = 250; // 4 Hz max DOM rebuild for table

  const state = {
    info: { audio_catalog: {}, led_catalog: {}, ros_available: false },
    mode: "live", // "live" | "replay"
    orientation: "TB", // "TB" | "LR"
    collapsedSubtrees: new Set(),
    selectedNodeUid: null,
    searchQuery: "",
    activeTab: "timeline",

    // Current rendered graph & state
    topology: null,
    nodeByUid: new Map(),
    childrenByUid: new Map(),
    nodeElMap: new Map(), // uid(str) -> SVGGElement
    edgeElMap: new Map(), // childUid(str) -> SVGPathElement
    statuses: {}, // uid(str) -> status(int)
    blackboard: {},
    changedKeys: new Set(),
    multimedia: defaultMultimedia(),

    // Dirty flags for rAF coalescing (keeps UI >= 30-60 Hz)
    dirtyUids: new Set(),
    dirtyAllStatuses: false,
    dirtySidebar: true,
    dirtyBlackboard: true,
    dirtyLed: true,
    dirtyInspector: false,
    dirtyTimeline: false,
    lastTimelineRenderMs: 0,
    lastLedSignature: "",

    // FPS counter
    fpsFrames: 0,
    fpsLastMs: 0,

    // Live WebSocket state
    ws: null,
    liveFlatEvents: [], // capped flat rows (latest last)
    liveTick: 0,

    // Replay state
    logs: [],
    currentLogId: null,
    replaySession: null,
    checkpoints: [],
    replayCursor: -1,
    replayTimeUs: 0,
    replayWindowStart: -1,
    replayWindowFilterKey: "",
    isPlaying: false,
    playDirection: 1, // 1 = forward, -1 = rewind
    playSpeed: 1.0,
    lastFrameMs: 0,

    // Viewport pan/zoom
    panX: 40,
    panY: 40,
    scale: 1.0,
    dragging: false,
    dragStartX: 0,
    dragStartY: 0,
    dragOriginX: 0,
    dragOriginY: 0,
    lastLayoutPositions: new Map(),
  };

  // DOM refs
  const el = {
    statusDot: document.getElementById("statusDot"),
    connBadge: document.getElementById("connBadge"),
    btnModeLive: document.getElementById("btnModeLive"),
    btnModeReplay: document.getElementById("btnModeReplay"),
    replayTopControls: document.getElementById("replayTopControls"),
    logSelect: document.getElementById("logSelect"),
    btnRefreshLogs: document.getElementById("btnRefreshLogs"),
    logUploadInput: document.getElementById("logUploadInput"),
    exportSelect: document.getElementById("exportSelect"),
    nodeSearch: document.getElementById("nodeSearch"),
    btnOrient: document.getElementById("btnOrient"),
    btnToggleSubtrees: document.getElementById("btnToggleSubtrees"),
    btnFit: document.getElementById("btnFit"),
    graphArea: document.getElementById("graphArea"),
    btSvg: document.getElementById("btSvg"),
    btViewport: document.getElementById("btViewport"),
    btEdges: document.getElementById("btEdges"),
    btNodes: document.getElementById("btNodes"),
    emptyGraphHint: document.getElementById("emptyGraphHint"),
    emptyTitle: document.getElementById("emptyTitle"),
    emptyDesc: document.getElementById("emptyDesc"),
    nodeCountLabel: document.getElementById("nodeCountLabel"),
    fpsLabel: document.getElementById("fpsLabel"),
    nodeInspector: document.getElementById("nodeInspector"),
    inspName: document.getElementById("inspName"),
    inspBody: document.getElementById("inspBody"),
    btnCloseInsp: document.getElementById("btnCloseInsp"),
    dropOverlay: document.getElementById("dropOverlay"),
    prioBadge: document.getElementById("prioBadge"),
    activeSignLabel: document.getElementById("activeSignLabel"),
    velValue: document.getElementById("velValue"),
    velBarFill: document.getElementById("velBarFill"),
    ledCanvas: document.getElementById("ledPreviewCanvas"),
    ledMeta: document.getElementById("ledMeta"),
    ledSignName: document.getElementById("ledSignName"),
    ledEcuId: document.getElementById("ledEcuId"),
    chkReplayAudio: document.getElementById("chkReplayAudio"),
    audioSignLabel: document.getElementById("audioSignLabel"),
    dispTitle: document.getElementById("dispTitle"),
    dispMsg: document.getElementById("dispMsg"),
    dispExpr: document.getElementById("dispExpr"),
    bbFilter: document.getElementById("bbFilter"),
    bbBody: document.getElementById("bbBody"),
    replayTransport: document.getElementById("replayTransport"),
    btnStart: document.getElementById("btnStart"),
    btnRewind: document.getElementById("btnRewind"),
    btnStepBack: document.getElementById("btnStepBack"),
    btnPlayPause: document.getElementById("btnPlayPause"),
    btnStepFwd: document.getElementById("btnStepFwd"),
    btnEnd: document.getElementById("btnEnd"),
    speedSelect: document.getElementById("speedSelect"),
    scrubberMarkers: document.getElementById("scrubberMarkers"),
    scrubberRange: document.getElementById("scrubberRange"),
    timeLabel: document.getElementById("timeLabel"),
    tickEventLabel: document.getElementById("tickEventLabel"),
    timelineBody: document.getElementById("timelineBody"),
    timelineFilters: document.getElementById("timelineFilters"),
    fltTrans: document.getElementById("fltTrans"),
    fltBb: document.getElementById("fltBb"),
    fltSign: document.getElementById("fltSign"),
    fltHideIdle: document.getElementById("fltHideIdle"),
    treeMetaLabel: document.getElementById("treeMetaLabel"),
    tabTimeline: document.getElementById("tabTimeline"),
    tabMetrics: document.getElementById("tabMetrics"),
    metricsContent: document.getElementById("metricsContent"),
  };

  function defaultMultimedia() {
    return {
      active_sign_id: "",
      active_priority: 3,
      active_speed_limit_mps: 0.4,
      active_audio_sign: "",
      active_led_sign: "",
      active_led_r: 0,
      active_led_g: 0,
      active_led_b: 0,
      active_led_pattern: "off",
      active_led_freq_hz: 0,
      active_led_ecu_id: 0,
      active_display_title: "",
      active_display_message: "",
      active_display_expression: "",
    };
  }

  function formatRelTime(us) {
    const ms = Math.max(0, Math.round(us / 1000));
    const minutes = Math.floor(ms / 60000);
    const seconds = Math.floor((ms % 60000) / 1000);
    const remMs = ms % 1000;
    return `${String(minutes).padStart(2, "0")}:${String(seconds).padStart(2, "0")}.${String(remMs).padStart(3, "0")}`;
  }

  function escHtml(s) {
    return String(s ?? "")
      .replace(/&/g, "&amp;")
      .replace(/</g, "&lt;")
      .replace(/>/g, "&gt;")
      .replace(/"/g, "&quot;");
  }

  function truncate(s, maxLen) {
    if (!s) return "";
    return s.length > maxLen ? s.slice(0, maxLen - 1) + "…" : s;
  }

  // --- Node Geometry (Groot2-inspired compact vertical cards) ---
  function visiblePorts(node) {
    if (!node || node.node_type === 3 || node.node_type === 5) return [];
    const entries = Object.entries(node.ports || {});
    const priorityOrder = ["key", "op", "value", "sign", "priority", "sustain", "hold_sec", "window_sec"];
    entries.sort((a, b) => {
      const ia = priorityOrder.indexOf(a[0]);
      const ib = priorityOrder.indexOf(b[0]);
      if (ia !== -1 && ib !== -1) return ia - ib;
      if (ia !== -1) return -1;
      if (ib !== -1) return 1;
      return a[0].localeCompare(b[0]);
    });
    return entries.slice(0, MAX_CARD_PORTS);
  }

  function nodeHeight(node) {
    const ports = visiblePorts(node);
    if (ports.length === 0) return BASE_CARD_H;
    return BASE_CARD_H + ports.length * PORT_ROW_H + 2;
  }

  function shortTypeLabel(node) {
    const r = node.registration_name || "";
    if (node.node_type === 3) {
      if (r === "ReactiveFallback") return "R?";
      if (r === "ReactiveSequence") return "R→";
      if (r === "Fallback") return "?";
      if (r === "Sequence") return "→";
      return "C";
    }
    if (node.node_type === 2) return "⇄";
    if (node.node_type === 5) return "⊞";
    if (node.node_type === 4) return "◇";
    return "⚡";
  }

  function headerTitleFor(node) {
    if (node.node_type === 5) return node.name;
    return node.registration_name || node.name;
  }

  function headerSubtitleFor(node) {
    if (node.node_type === 5) return state.collapsedSubtrees.has(node.uid) ? "SubTree (recolhida)" : "SubTree";
    if (node.name && node.name !== node.registration_name) return node.name;
    return "";
  }

  // --- Audio playback during Replay ---
  function maybePlayAudioForSign(signId) {
    if (!el.chkReplayAudio.checked || !signId) return;
    const spec = (state.info.audio_catalog || {})[signId];
    const filename = spec ? spec.file : `${signId}.wav`;
    if (!filename) return;
    try {
      const audio = new Audio(`/api/sounds/${encodeURIComponent(filename)}`);
      audio.volume = spec && typeof spec.volume === "number" ? Math.min(1, Math.max(0, spec.volume)) : 0.8;
      audio.play().catch(() => {});
    } catch (_) {}
  }

  // --- Topology Indexing & Contour-Based Reingold-Tilford Layout ---
  function setTopology(topo) {
    state.topology = topo;
    state.nodeByUid.clear();
    state.childrenByUid.clear();
    state.nodeElMap.clear();
    state.edgeElMap.clear();
    if (!topo || !Array.isArray(topo.nodes) || topo.nodes.length === 0) {
      el.emptyGraphHint.classList.remove("hidden");
      el.nodeCountLabel.textContent = "0 nós";
      el.treeMetaLabel.textContent = "Árvore: —";
      el.btEdges.innerHTML = "";
      el.btNodes.innerHTML = "";
      return;
    }
    el.emptyGraphHint.classList.add("hidden");
    for (const n of topo.nodes) {
      state.nodeByUid.set(n.uid, n);
      state.childrenByUid.set(n.uid, []);
    }
    for (const n of topo.nodes) {
      if (n.parent_uid && state.childrenByUid.has(n.parent_uid)) {
        state.childrenByUid.get(n.parent_uid).push(n.uid);
      }
    }
    for (const list of state.childrenByUid.values()) {
      list.sort((a, b) => {
        const na = state.nodeByUid.get(a);
        const nb = state.nodeByUid.get(b);
        return (na.child_index - nb.child_index) || (na.uid - nb.uid);
      });
    }
    el.nodeCountLabel.textContent = `${topo.nodes.length} nós`;
    el.treeMetaLabel.textContent = `Árvore: ${topo.tree_id} (${topo.nodes.length} nós)`;
    renderGraph();
    fitView();
  }

  function countDescendants(uid) {
    let total = 0;
    const kids = state.childrenByUid.get(uid) || [];
    for (const k of kids) {
      total += 1 + countDescendants(k);
    }
    return total;
  }

  /**
   * True contour-based Reingold-Tilford tidy tree layout.
   * Shallow siblings tuck neatly beside deeper subtrees, matching Groot2 spacing.
   * Handles variable node heights per global depth level so cards never collide.
   */
  function computeLayout() {
    const positions = new Map();
    if (!state.topology) return positions;
    const rootUid = state.topology.root_uid;
    if (!state.nodeByUid.has(rootUid)) return positions;

    const isTB = state.orientation === "TB";
    const gap = isTB ? GAP_X : GAP_Y;
    const maxSpanByDepth = []; // max height (TB) or width (LR) per depth

    function measureDepths(uid, depth) {
      const n = state.nodeByUid.get(uid);
      const levelSize = isTB ? nodeHeight(n) : CARD_W;
      maxSpanByDepth[depth] = Math.max(maxSpanByDepth[depth] || 0, levelSize);
      const kids = state.collapsedSubtrees.has(uid) ? [] : (state.childrenByUid.get(uid) || []);
      for (const k of kids) measureDepths(k, depth + 1);
    }
    measureDepths(rootUid, 0);

    // Compute exact global level coordinate (Y in TB, X in LR) for each depth
    const levelPos = [0];
    const levelGap = isTB ? LEVEL_GAP_TB : LEVEL_GAP_LR;
    for (let d = 1; d < maxSpanByDepth.length; d++) {
      levelPos[d] = levelPos[d - 1] + maxSpanByDepth[d - 1] + levelGap;
    }

    // Relative axis coordinate = X center (in TB) or Y center (in LR)
    function layoutSubtree(uid, depth) {
      const n = state.nodeByUid.get(uid);
      const halfSpan = (isTB ? CARD_W : nodeHeight(n)) / 2;
      const kids = state.collapsedSubtrees.has(uid) ? [] : (state.childrenByUid.get(uid) || []);

      if (kids.length === 0) {
        return {
          nodes: [{ uid, depth, rel: 0 }],
          left: [-halfSpan],
          right: [halfSpan],
        };
      }

      const childResults = kids.map((k) => layoutSubtree(k, depth + 1));
      const mergedNodes = [];
      const mergedLeft = childResults[0].left.slice();
      const mergedRight = childResults[0].right.slice();
      const childOffsets = [0];

      for (const nd of childResults[0].nodes) {
        mergedNodes.push({ uid: nd.uid, depth: nd.depth, rel: nd.rel });
      }

      for (let i = 1; i < childResults.length; i++) {
        const cur = childResults[i];
        const overlap = Math.min(mergedRight.length, cur.left.length);
        let shift = -Infinity;
        for (let d = 0; d < overlap; d++) {
          shift = Math.max(shift, mergedRight[d] + gap - cur.left[d]);
        }
        if (!Number.isFinite(shift)) shift = 0;

        childOffsets.push(shift);
        for (const nd of cur.nodes) {
          mergedNodes.push({ uid: nd.uid, depth: nd.depth, rel: nd.rel + shift });
        }
        for (let d = 0; d < cur.left.length; d++) {
          if (d >= mergedLeft.length) {
            mergedLeft.push(cur.left[d] + shift);
          } else {
            mergedLeft[d] = Math.min(mergedLeft[d], cur.left[d] + shift);
          }
        }
        for (let d = 0; d < cur.right.length; d++) {
          if (d >= mergedRight.length) {
            mergedRight.push(cur.right[d] + shift);
          } else {
            mergedRight[d] = Math.max(mergedRight[d], cur.right[d] + shift);
          }
        }
      }

      // Center parent over first & last child centers
      const mid = (childOffsets[0] + childOffsets[childOffsets.length - 1]) / 2;
      for (const nd of mergedNodes) nd.rel -= mid;
      for (let d = 0; d < mergedLeft.length; d++) mergedLeft[d] -= mid;
      for (let d = 0; d < mergedRight.length; d++) mergedRight[d] -= mid;

      mergedNodes.push({ uid, depth, rel: 0 });
      mergedLeft.unshift(-halfSpan);
      mergedRight.unshift(halfSpan);

      return { nodes: mergedNodes, left: mergedLeft, right: mergedRight };
    }

    const res = layoutSubtree(rootUid, 0);
    for (const nd of res.nodes) {
      const n = state.nodeByUid.get(nd.uid);
      const h = nodeHeight(n);
      const x = isTB ? (nd.rel - CARD_W / 2) : levelPos[nd.depth];
      const y = isTB ? levelPos[nd.depth] : (nd.rel - h / 2);
      positions.set(nd.uid, {
        x,
        y,
        w: CARD_W,
        h,
        depth: nd.depth,
        hiddenKids: state.collapsedSubtrees.has(nd.uid) ? countDescendants(nd.uid) : 0,
      });
    }
    return positions;
  }

  function renderGraph() {
    if (!state.topology) return;
    const positions = computeLayout();
    state.lastLayoutPositions = positions;
    const isTB = state.orientation === "TB";
    const q = state.searchQuery.trim().toLowerCase();

    const edgeParts = [];
    const nodeParts = [];

    for (const [uid, pos] of positions.entries()) {
      const n = state.nodeByUid.get(uid);
      const kids = state.collapsedSubtrees.has(uid) ? [] : (state.childrenByUid.get(uid) || []);
      for (const k of kids) {
        const kp = positions.get(k);
        if (!kp) continue;
        const kStatus = state.statuses[String(k)] || 0;
        let edgeCls = "bt-edge";
        if (kStatus === 1) edgeCls += " edge-running";
        else if (kStatus === 2) edgeCls += " edge-success";
        else if (kStatus === 3) edgeCls += " edge-failure";

        let d;
        if (isTB) {
          const x1 = pos.x + pos.w / 2;
          const y1 = pos.y + pos.h;
          const x2 = kp.x + kp.w / 2;
          const y2 = kp.y;
          const my = (y1 + y2) / 2;
          d = `M${x1},${y1} C${x1},${my} ${x2},${my} ${x2},${y2}`;
        } else {
          const x1 = pos.x + pos.w;
          const y1 = pos.y + pos.h / 2;
          const x2 = kp.x;
          const y2 = kp.y + kp.h / 2;
          const mx = (x1 + x2) / 2;
          d = `M${x1},${y1} C${mx},${y1} ${mx},${y2} ${x2},${y2}`;
        }
        edgeParts.push(`<path class="${edgeCls}" data-parent="${uid}" data-child="${k}" d="${d}" />`);
      }

      const st = state.statuses[String(uid)] || 0;
      const ports = visiblePorts(n);
      const title = headerTitleFor(n);
      const subtitle = headerSubtitleFor(n);
      const hit = q && (
        n.name.toLowerCase().includes(q) ||
        n.registration_name.toLowerCase().includes(q) ||
        ports.some(([pk, pv]) => pk.toLowerCase().includes(q) || String(pv).toLowerCase().includes(q))
      );
      const cls = [
        "bt-node",
        NODE_TYPE_CLASSES[n.node_type] || "type-action",
        STATUS_CLASSES[st] || "status-idle",
        state.selectedNodeUid === uid ? "selected" : "",
        hit ? "search-hit" : "",
      ].filter(Boolean).join(" ");

      let portsMarkup = "";
      for (let i = 0; i < ports.length; i++) {
        const [pk, pv] = ports[i];
        const py = HEADER_H + 5 + i * PORT_ROW_H;
        const keyTxt = truncate(pk, 9);
        const valTxt = truncate(String(pv), 15);
        portsMarkup += `
          <text class="node-port-key" x="7" y="${py + 10}">${escHtml(keyTxt)}</text>
          <rect class="node-port-box" x="56" y="${py}" width="${CARD_W - 63}" height="14"></rect>
          <text class="node-port-val" x="60" y="${py + 10}">${escHtml(valTxt)}</text>
        `;
      }

      const hasKids = (state.childrenByUid.get(uid) || []).length > 0;
      const collapseMarkup = (n.node_type === 5 && hasKids)
        ? `<g class="collapse-btn" data-collapse-uid="${uid}" transform="translate(${pos.w - 20}, ${pos.h - 20})">
             <rect width="14" height="14"></rect>
             <text x="7" y="11" text-anchor="middle">${state.collapsedSubtrees.has(uid) ? "+" : "−"}</text>
           </g>`
        : "";
      const hiddenBadge = pos.hiddenKids > 0
        ? `<text class="node-subtitle" x="${pos.w - 24}" y="${pos.h - 9}" text-anchor="end">+${pos.hiddenKids}</text>`
        : "";

      const titleY = subtitle ? 16 : 23;
      const subMarkup = subtitle
        ? `<text class="node-subtitle" x="30" y="30">${escHtml(truncate(subtitle, 20))}</text>`
        : "";

      nodeParts.push(`
        <g class="${cls}" data-uid="${uid}" transform="translate(${pos.x}, ${pos.y})">
          <rect class="node-halo" x="-2" y="-2" width="${pos.w + 4}" height="${pos.h + 4}"></rect>
          <rect class="node-rect" width="${pos.w}" height="${pos.h}"></rect>
          <rect class="node-header-bg" x="1" y="1" width="${pos.w - 2}" height="${Math.min(HEADER_H, pos.h - 2)}" rx="6" ry="6"></rect>
          <rect class="node-band" x="6" y="7" width="19" height="19" rx="4" ry="4"></rect>
          <text class="node-icon" x="15.5" y="20" text-anchor="middle">${escHtml(shortTypeLabel(n))}</text>
          <text class="node-title" x="30" y="${titleY}">${escHtml(truncate(title, 18))}</text>
          ${subMarkup}
          ${ports.length ? `<line class="node-header-sep" x1="1" y1="${HEADER_H}" x2="${pos.w - 1}" y2="${HEADER_H}"></line>` : ""}
          ${portsMarkup}
          ${hiddenBadge}
          ${collapseMarkup}
        </g>
      `);
    }

    el.btEdges.innerHTML = edgeParts.join("");
    el.btNodes.innerHTML = nodeParts.join("");

    // Cache DOM elements for O(delta) live status updates
    state.nodeElMap.clear();
    for (const g of el.btNodes.children) {
      const uid = g.getAttribute("data-uid");
      if (uid) state.nodeElMap.set(uid, g);
    }
    state.edgeElMap.clear();
    for (const p of el.btEdges.children) {
      const childUid = p.getAttribute("data-child");
      if (childUid) state.edgeElMap.set(childUid, p);
    }

    applyTransform();
  }

  function applyStatusToElement(uidStr) {
    const st = state.statuses[uidStr] || 0;
    const g = state.nodeElMap.get(uidStr);
    if (g) {
      g.classList.remove("status-idle", "status-running", "status-success", "status-failure", "status-skipped");
      g.classList.add(STATUS_CLASSES[st] || "status-idle");
    }
    const edge = state.edgeElMap.get(uidStr);
    if (edge) {
      edge.classList.remove("edge-running", "edge-success", "edge-failure");
      if (st === 1) edge.classList.add("edge-running");
      else if (st === 2) edge.classList.add("edge-success");
      else if (st === 3) edge.classList.add("edge-failure");
    }
  }

  function flushGraphStatuses() {
    if (state.dirtyAllStatuses) {
      for (const uidStr of state.nodeElMap.keys()) {
        applyStatusToElement(uidStr);
      }
      state.dirtyAllStatuses = false;
      state.dirtyUids.clear();
      return;
    }
    if (state.dirtyUids.size === 0) return;
    for (const uidStr of state.dirtyUids) {
      applyStatusToElement(uidStr);
    }
    state.dirtyUids.clear();
  }

  function applyTransform() {
    el.btViewport.setAttribute("transform", `translate(${state.panX}, ${state.panY}) scale(${state.scale})`);
  }

  function fitView() {
    if (!state.lastLayoutPositions.size) return;
    let minX = Infinity, minY = Infinity, maxX = -Infinity, maxY = -Infinity;
    for (const p of state.lastLayoutPositions.values()) {
      minX = Math.min(minX, p.x);
      minY = Math.min(minY, p.y);
      maxX = Math.max(maxX, p.x + p.w);
      maxY = Math.max(maxY, p.y + p.h);
    }
    const rect = el.btSvg.getBoundingClientRect();
    const w = Math.max(100, rect.width - 48);
    const h = Math.max(100, rect.height - 48);
    const bw = Math.max(1, maxX - minX);
    const bh = Math.max(1, maxY - minY);
    state.scale = Math.min(1.2, Math.max(0.22, Math.min(w / bw, h / bh)));
    state.panX = (rect.width - bw * state.scale) / 2 - minX * state.scale;
    state.panY = (rect.height - bh * state.scale) / 2 - minY * state.scale;
    applyTransform();
  }

  // --- Sidebars & Inspector ---
  function renderSidebar() {
    const mm = state.multimedia;
    const prio = Math.min(3, Math.max(0, Number(mm.active_priority ?? 3)));
    el.prioBadge.className = `prio-badge prio-${prio}`;
    el.prioBadge.textContent = PRIO_LABELS[prio] || `P${prio}`;
    el.activeSignLabel.textContent = mm.active_sign_id || "—";

    const vel = Number(mm.active_speed_limit_mps ?? 0);
    el.velValue.textContent = `${vel.toFixed(2)} m/s`;
    el.velBarFill.style.width = `${Math.min(100, Math.max(0, (vel / 0.40) * 100))}%`;

    el.ledMeta.textContent = `${mm.active_led_pattern || "off"}${mm.active_led_freq_hz ? ` · ${mm.active_led_freq_hz.toFixed(1)}Hz` : ""}`;
    el.ledSignName.textContent = mm.active_led_sign || "—";
    el.ledEcuId.textContent = `ECU ID ${mm.active_led_ecu_id || 0}`;

    el.audioSignLabel.textContent = mm.active_audio_sign || "—";
    el.dispTitle.textContent = mm.active_display_title || 'Display 7" (aguardando)';
    el.dispMsg.textContent = mm.active_display_message || "—";
    el.dispExpr.textContent = mm.active_display_expression ? `avatar: ${mm.active_display_expression}` : "";
  }

  function renderBlackboard() {
    const flt = el.bbFilter.value.trim().toLowerCase();
    const keys = Object.keys(state.blackboard).sort();
    if (keys.length === 0) {
      el.bbBody.innerHTML = '<p class="muted tiny">Sem dados ainda.</p>';
      return;
    }
    const groups = { "es:": [], "precond": [], "perloc": [], "sim": [] };
    for (const k of keys) {
      if (flt && !k.toLowerCase().includes(flt) && !String(state.blackboard[k]).toLowerCase().includes(flt)) {
        continue;
      }
      if (k.startsWith("es:")) groups["es:"].push(k);
      else if (k.startsWith("perloc")) groups["perloc"].push(k);
      else if (k.startsWith("precond") || k === "local" || k.includes("width") || k.includes("infraction_level")) {
        groups["precond"].push(k);
      } else {
        groups["sim"].push(k);
      }
    }
    const parts = [];
    for (const [gname, gkeys] of Object.entries(groups)) {
      if (!gkeys.length) continue;
      parts.push(`<div class="bb-group-title">${escHtml(gname)}</div>`);
      for (const k of gkeys) {
        const cls = state.changedKeys.has(k) ? "bb-row changed" : "bb-row";
        parts.push(
          `<div class="${cls}" title="${escHtml(k)} = ${escHtml(state.blackboard[k])}">
             <span class="bb-key">${escHtml(k)}</span>
             <span class="bb-val">${escHtml(state.blackboard[k])}</span>
           </div>`
        );
      }
    }
    el.bbBody.innerHTML = parts.length ? parts.join("") : '<p class="muted tiny">Nenhuma chave corresponde ao filtro.</p>';
  }

  function renderInspector() {
    const uid = state.selectedNodeUid;
    if (uid === null || !state.nodeByUid.has(uid)) {
      el.nodeInspector.classList.add("hidden");
      return;
    }
    const n = state.nodeByUid.get(uid);
    const st = state.statuses[String(uid)] || 0;
    const ports = Object.entries(n.ports || {});
    const stats = state.mode === "replay" && state.replaySession
      ? (state.replaySession.metrics.node_stats || {})[String(uid)]
      : null;

    el.inspName.textContent = n.name;
    let html = `
      <div class="insp-kv"><span class="muted">UID</span><span>${n.uid}</span></div>
      <div class="insp-kv"><span class="muted">Tipo</span><span>${NODE_TYPE_NAMES[n.node_type]} (${escHtml(n.registration_name)})</span></div>
      <div class="insp-kv"><span class="muted">Status</span><span><strong>${STATUS_NAMES[st]}</strong></span></div>
      <div class="insp-kv"><span class="muted">Full Path</span><span>${escHtml(n.full_path)}</span></div>
    `;
    if (ports.length) {
      html += `<div class="bb-group-title">Portas</div>`;
      for (const [pk, pv] of ports) {
        html += `<div class="insp-kv"><span class="muted">${escHtml(pk)}</span><code>${escHtml(pv)}</code></div>`;
      }
    }
    if (stats) {
      html += `
        <div class="bb-group-title">Estatísticas (Replay)</div>
        <div class="insp-kv"><span class="muted">Execuções</span><span>${stats.executions} (S:${stats.success} F:${stats.failure} R:${stats.running})</span></div>
        <div class="insp-kv"><span class="muted">Duração Total</span><span>${(stats.total_duration_us / 1000).toFixed(2)} ms</span></div>
        <div class="insp-kv"><span class="muted">Duração Média</span><span>${(stats.avg_duration_us / 1000).toFixed(2)} ms</span></div>
      `;
    }
    el.inspBody.innerHTML = html;
    el.nodeInspector.classList.remove("hidden");
  }

  // --- 90-LED Ring Preview Canvas ---
  const ledCoords = (() => {
    const pts = [];
    const cx = 130;
    const cy = 74;
    for (let i = 0; i < 90; i++) {
      const angle = ((i - 45) / 90) * Math.PI * 2 - Math.PI / 2;
      const ca = Math.cos(angle);
      const sa = Math.sin(angle);
      pts.push({
        x: cx + Math.sign(ca) * Math.pow(Math.abs(ca), 0.65) * 90,
        y: cy + Math.sign(sa) * Math.pow(Math.abs(sa), 0.65) * 48,
      });
    }
    return pts;
  })();

  function drawLedPreview(nowMs) {
    const mm = state.multimedia;
    const pat = (mm.active_led_pattern || "off").toLowerCase();
    const isAnimated = pat !== "off" && pat !== "solid" && (mm.active_led_r || mm.active_led_g || mm.active_led_b);
    const sig = `${pat}|${mm.active_led_r}|${mm.active_led_g}|${mm.active_led_b}|${mm.active_led_freq_hz}`;
    if (!isAnimated && !state.dirtyLed && sig === state.lastLedSignature) {
      return;
    }
    state.dirtyLed = false;
    state.lastLedSignature = sig;

    const ctx = el.ledCanvas.getContext("2d");
    const w = el.ledCanvas.width;
    const h = el.ledCanvas.height;
    ctx.clearRect(0, 0, w, h);

    ctx.fillStyle = "#141923";
    ctx.strokeStyle = "#2b3548";
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.roundRect(44, 30, 172, 88, 22);
    ctx.fill();
    ctx.stroke();

    ctx.fillStyle = "#64748b";
    ctx.font = "9px ui-monospace, monospace";
    ctx.textAlign = "center";
    ctx.fillText("FRONT", 130, 13);
    ctx.fillText("REAR", 130, 141);
    ctx.fillText("L", 18, 77);
    ctx.fillText("R", 242, 77);

    const r = Number(mm.active_led_r || 0);
    const g = Number(mm.active_led_g || 0);
    const b = Number(mm.active_led_b || 0);
    const freq = Math.max(0.5, Number(mm.active_led_freq_hz || 1.5));
    const t = nowMs / 1000;

    for (let i = 0; i < 90; i++) {
      let bright = 0;
      if (pat === "off" || (r === 0 && g === 0 && b === 0)) {
        bright = 0;
      } else if (pat === "solid") {
        bright = 1;
      } else if (pat === "blink") {
        bright = Math.sin(2 * Math.PI * freq * t) >= 0 ? 1 : 0.08;
      } else if (pat === "pulse") {
        bright = 0.15 + 0.85 * (0.5 + 0.5 * Math.sin(2 * Math.PI * freq * t));
      } else if (pat === "rotate") {
        const head = ((t * freq * 90) % 90 + 90) % 90;
        const d = Math.min(Math.abs(i - head), 90 - Math.abs(i - head));
        bright = d < 14 ? 1 - d / 14 : 0.08;
      } else if (pat === "side_blink") {
        const isSide = (i >= 15 && i <= 29) || (i >= 61 && i <= 75);
        bright = isSide ? (Math.sin(2 * Math.PI * freq * t) >= 0 ? 1 : 0.1) : 0.06;
      } else if (pat === "progressive_bar") {
        const phase = (t * freq) % 1;
        const dFront = Math.min(Math.abs(i - 45), 90 - Math.abs(i - 45));
        bright = dFront <= phase * 45 ? 1 : 0.1;
      } else if (pat === "directional_left") {
        const onLeft = i >= 12 && i <= 42;
        bright = onLeft ? (Math.sin(2 * Math.PI * freq * t) >= 0 ? 1 : 0.15) : 0.06;
      } else if (pat === "directional_right") {
        const onRight = i >= 48 && i <= 78;
        bright = onRight ? (Math.sin(2 * Math.PI * freq * t) >= 0 ? 1 : 0.15) : 0.06;
      } else {
        bright = 1;
      }

      const pt = ledCoords[i];
      ctx.beginPath();
      ctx.arc(pt.x, pt.y, 2.7, 0, Math.PI * 2);
      if (bright > 0) {
        ctx.fillStyle = `rgb(${Math.round(r * bright)}, ${Math.round(g * bright)}, ${Math.round(b * bright)})`;
      } else {
        ctx.fillStyle = "#1f2937";
      }
      ctx.fill();
    }
  }

  // --- Replay Engine (O(1) checkpoints + forward/rewind) ---
  function applyTimelineEvent(ev, targetState, changedSet, dirtyUidsSet, triggerAudio) {
    if (ev.kind === "transition") {
      const key = String(ev.uid);
      if (targetState.statuses[key] !== ev.status) {
        targetState.statuses[key] = ev.status;
        if (dirtyUidsSet) dirtyUidsSet.add(key);
      }
    } else if (ev.kind === "blackboard") {
      if (ev.is_full) {
        targetState.blackboard = { ...ev.changes };
      } else {
        Object.assign(targetState.blackboard, ev.changes);
      }
      if (changedSet) {
        for (const k of Object.keys(ev.changes)) changedSet.add(k);
      }
    } else if (ev.kind === "sign") {
      const mm = targetState.multimedia;
      mm.active_speed_limit_mps = ev.speed_limit_mps;
      if (ev.event_type === "acquire") {
        mm.active_priority = ev.priority;
        mm.active_sign_id = ev.sign_id;
        if (ev.audio_sign) {
          mm.active_audio_sign = ev.audio_sign;
          if (triggerAudio) maybePlayAudioForSign(ev.audio_sign);
        }
        if (ev.led_sign) {
          mm.active_led_sign = ev.led_sign;
          mm.active_led_r = ev.led_r;
          mm.active_led_g = ev.led_g;
          mm.active_led_b = ev.led_b;
          mm.active_led_pattern = ev.led_pattern || "off";
          mm.active_led_freq_hz = ev.led_freq_hz || 0;
          mm.active_led_ecu_id = ev.led_ecu_id || 0;
        }
        if (ev.display_title || ev.display_message) {
          mm.active_display_title = ev.display_title;
          mm.active_display_message = ev.display_message;
          mm.active_display_expression = ev.display_expression;
        }
      } else if (ev.event_type === "release") {
        if (ev.audio_sign && mm.active_audio_sign === ev.audio_sign) {
          mm.active_audio_sign = "";
        }
        if (ev.led_sign && mm.active_led_sign === ev.led_sign) {
          mm.active_led_sign = "";
          mm.active_led_r = 0;
          mm.active_led_g = 0;
          mm.active_led_b = 0;
          mm.active_led_pattern = "off";
          mm.active_led_freq_hz = 0;
          mm.active_led_ecu_id = 0;
        }
        if (ev.channel === "display" || ev.channel === "multimodal") {
          mm.active_display_title = "";
          mm.active_display_message = "";
          mm.active_display_expression = "";
        }
        if (ev.priority === mm.active_priority) {
          mm.active_priority = 3;
          mm.active_sign_id = "";
        }
      }
    }
  }

  function buildCheckpoints(session) {
    const cps = [];
    const cur = {
      statuses: {},
      blackboard: {},
      multimedia: defaultMultimedia(),
    };
    for (const n of session.topology.nodes) {
      cur.statuses[String(n.uid)] = 0;
    }
    cps.push({ idx: -1, state: JSON.parse(JSON.stringify(cur)) });
    const tl = session.timeline;
    for (let i = 0; i < tl.length; i++) {
      applyTimelineEvent(tl[i], cur, null, null, false);
      if ((i + 1) % CHECKPOINT_INTERVAL === 0) {
        cps.push({ idx: i, state: JSON.parse(JSON.stringify(cur)) });
      }
    }
    return cps;
  }

  function seekToEvent(targetIdx, triggerAudio = false) {
    if (!state.replaySession) return;
    const tl = state.replaySession.timeline;
    const clamped = Math.max(-1, Math.min(tl.length - 1, targetIdx));
    const prevCursor = state.replayCursor;

    const changed = new Set();
    let anyBbChange = false;
    let anySignChange = false;

    if (clamped > prevCursor && clamped - prevCursor <= 64) {
      for (let i = prevCursor + 1; i <= clamped; i++) {
        const ev = tl[i];
        if (ev.kind === "blackboard") anyBbChange = true;
        if (ev.kind === "sign") anySignChange = true;
        applyTimelineEvent(ev, state, changed, state.dirtyUids, triggerAudio);
      }
    } else {
      let cp = state.checkpoints[0];
      for (const c of state.checkpoints) {
        if (c.idx <= clamped) cp = c;
        else break;
      }
      state.statuses = { ...cp.state.statuses };
      state.blackboard = { ...cp.state.blackboard };
      state.multimedia = { ...cp.state.multimedia };
      for (let i = cp.idx + 1; i <= clamped; i++) {
        applyTimelineEvent(tl[i], state, i === clamped ? changed : null, null, false);
      }
      state.dirtyAllStatuses = true;
      anyBbChange = true;
      anySignChange = true;
    }

    state.replayCursor = clamped;
    if (anyBbChange) {
      state.changedKeys = changed;
      state.dirtyBlackboard = true;
    }
    if (anySignChange) {
      state.dirtySidebar = true;
      state.dirtyLed = true;
    }
    if (state.selectedNodeUid !== null) {
      state.dirtyInspector = true;
    }
    state.dirtyTimeline = true;

    const startUs = state.replaySession.metrics.start_t_us;
    state.replayTimeUs = clamped >= 0 ? tl[clamped].t_us : startUs;
    el.scrubberRange.value = String(Math.max(0, clamped));
    updateTransportLabels();
  }

  function updateTransportLabels() {
    if (!state.replaySession) return;
    const m = state.replaySession.metrics;
    const tl = state.replaySession.timeline;
    const relUs = Math.max(0, state.replayTimeUs - m.start_t_us);
    const totalUs = Math.max(0, m.end_t_us - m.start_t_us);
    el.timeLabel.textContent = `${formatRelTime(relUs)} / ${formatRelTime(totalUs)}`;
    const curTick = state.replayCursor >= 0 ? (tl[state.replayCursor].tick || 0) : 0;
    el.tickEventLabel.textContent = `Tick ${curTick} | Evento ${state.replayCursor + 1} / ${tl.length}`;
  }

  function drawScrubberMarkers() {
    const canvas = el.scrubberMarkers;
    const rect = canvas.getBoundingClientRect();
    const w = Math.max(100, Math.floor(rect.width));
    canvas.width = w;
    canvas.height = 16;
    const ctx = canvas.getContext("2d");
    ctx.clearRect(0, 0, w, 16);
    if (!state.replaySession || !state.replaySession.timeline.length) return;
    const tl = state.replaySession.timeline;
    const denom = Math.max(1, tl.length - 1);
    for (let i = 0; i < tl.length; i++) {
      const ev = tl[i];
      if (ev.kind !== "sign" || ev.event_type !== "acquire") continue;
      const x = Math.round((i / denom) * (w - 4)) + 2;
      ctx.fillStyle = PRIO_COLORS[ev.priority] || "#94a3b8";
      ctx.fillRect(x, 0, 2, 16);
    }
  }

  function timelineFilterKey() {
    return `${el.fltTrans.checked ? 1 : 0}${el.fltBb.checked ? 1 : 0}${el.fltSign.checked ? 1 : 0}${el.fltHideIdle.checked ? 1 : 0}`;
  }

  function renderTimelineTable(force = false) {
    if (state.activeTab !== "timeline") return;
    const showT = el.fltTrans.checked;
    const showB = el.fltBb.checked;
    const showS = el.fltSign.checked;
    const hideIdle = el.fltHideIdle.checked;
    const fkey = timelineFilterKey();

    if (state.mode === "replay" && state.replaySession) {
      const tl = state.replaySession.timeline;
      const startUs = state.replaySession.metrics.start_t_us;
      const half = Math.floor(REPLAY_WINDOW_SIZE / 2);
      const desiredStart = Math.max(0, Math.min(Math.max(0, tl.length - REPLAY_WINDOW_SIZE), state.replayCursor - half));
      const inCurrentWindow = (
        !force &&
        fkey === state.replayWindowFilterKey &&
        state.replayWindowStart >= 0 &&
        state.replayCursor >= state.replayWindowStart + 10 &&
        state.replayCursor <= state.replayWindowStart + REPLAY_WINDOW_SIZE - 10
      );

      if (inCurrentWindow) {
        highlightActiveTimelineRow();
        return;
      }

      state.replayWindowStart = desiredStart;
      state.replayWindowFilterKey = fkey;
      const rows = [];
      let rendered = 0;
      for (let i = desiredStart; i < tl.length && rendered < REPLAY_WINDOW_SIZE; i++) {
        const ev = tl[i];
        if (ev.kind === "transition") {
          if (!showT || (hideIdle && ev.status === 0)) continue;
        } else if (ev.kind === "blackboard" && !showB) {
          continue;
        } else if (ev.kind === "sign" && !showS) {
          continue;
        }
        const rel = formatRelTime(ev.t_us - startUs);
        let detail = "";
        if (ev.kind === "transition") {
          const n = state.nodeByUid.get(ev.uid);
          const nm = n ? n.name : `uid=${ev.uid}`;
          detail = `${escHtml(nm)}: ${STATUS_NAMES[ev.prev]} → <strong>${STATUS_NAMES[ev.status]}</strong>`;
        } else if (ev.kind === "blackboard") {
          const pairs = Object.entries(ev.changes).slice(0, 6).map(([k, v]) => `${k}=${v}`).join(", ");
          detail = `${ev.is_full ? "[FULL] " : ""}${escHtml(pairs)}`;
        } else {
          detail = `<strong>${escHtml(ev.event_type.toUpperCase())}</strong> P${ev.priority} ${escHtml(ev.sign_id)} (${escHtml(ev.channel)}) v=${ev.speed_limit_mps.toFixed(2)}`;
        }
        rows.push(
          `<tr data-idx="${i}"${i === state.replayCursor ? ' class="active-row"' : ""}>
             <td>${rel}</td>
             <td>${ev.tick || 0}</td>
             <td><span class="kind-pill kind-${ev.kind}">${ev.kind.toUpperCase()}</span></td>
             <td>${detail}</td>
           </tr>`
        );
        rendered++;
      }
      el.timelineBody.innerHTML = rows.join("");
    } else {
      // Live mode: render flat capped ring buffer (latest first)
      const rows = [];
      for (let i = state.liveFlatEvents.length - 1; i >= 0; i--) {
        const ev = state.liveFlatEvents[i];
        if (ev.kind === "transition") {
          if (!showT || (hideIdle && ev.status === 0)) continue;
        } else if (ev.kind === "blackboard" && !showB) {
          continue;
        } else if (ev.kind === "sign" && !showS) {
          continue;
        }
        rows.push(
          `<tr>
             <td>live</td>
             <td>${ev.tick}</td>
             <td><span class="kind-pill kind-${ev.kind}">${ev.label}</span></td>
             <td>${ev.detail}</td>
           </tr>`
        );
        if (rows.length >= MAX_LIVE_FLAT_ROWS) break;
      }
      el.timelineBody.innerHTML = rows.join("");
    }
  }

  function highlightActiveTimelineRow() {
    if (state.mode !== "replay") return;
    const prev = el.timelineBody.querySelector("tr.active-row");
    if (prev) prev.classList.remove("active-row");
    const row = el.timelineBody.querySelector(`tr[data-idx="${state.replayCursor}"]`);
    if (row) row.classList.add("active-row");
  }

  function renderMetrics() {
    if (!state.replaySession) {
      el.metricsContent.innerHTML = '<p class="muted tiny">Carregue um log .db3 no modo REPLAY para visualizar as métricas da sessão.</p>';
      return;
    }
    const m = state.replaySession.metrics;
    const prioTotal = Math.max(0.001, Object.values(m.priority_duration_sec || {}).reduce((a, b) => a + b, 0));
    const prioRows = ["P0", "P1", "P2", "P3"].map((pk, idx) => {
      const sec = (m.priority_duration_sec || {})[pk] || 0;
      const pct = (sec / prioTotal) * 100;
      return `
        <div class="prio-stat-row">
          <span style="width:24px;">${pk}</span>
          <div class="prio-stat-bar"><div style="width:${pct.toFixed(1)}%; background:${PRIO_COLORS[idx]};"></div></div>
          <span style="width:52px; text-align:right;">${sec.toFixed(2)}s</span>
        </div>
      `;
    }).join("");

    const signRows = Object.entries(m.sign_counts || {})
      .slice(0, 10)
      .map(([sid, cnt]) => `<div class="insp-kv"><span>${escHtml(sid)}</span><strong>${cnt}×</strong></div>`)
      .join("") || '<span class="muted tiny">Nenhum signo acionado.</span>';

    const topNodes = Object.values(m.node_stats || {})
      .sort((a, b) => b.executions - a.executions)
      .slice(0, 10)
      .map((n) => `<tr><td>${escHtml(n.name)}</td><td>${n.executions}</td><td>${n.success}</td><td>${n.failure}</td><td>${(n.avg_duration_us / 1000).toFixed(2)}</td></tr>`)
      .join("");

    el.metricsContent.innerHTML = `
      <div class="metric-card">
        <h4>Resumo da Sessão</h4>
        <div class="insp-kv"><span class="muted">Duração</span><span>${m.duration_sec.toFixed(3)} s</span></div>
        <div class="insp-kv"><span class="muted">Ticks</span><span>${m.total_ticks}</span></div>
        <div class="insp-kv"><span class="muted">Transições</span><span>${m.transition_count}</span></div>
        <div class="insp-kv"><span class="muted">Blackboard Δ</span><span>${m.blackboard_change_count}</span></div>
        <div class="insp-kv"><span class="muted">Sign Events</span><span>${m.sign_event_count}</span></div>
      </div>
      <div class="metric-card">
        <h4>Tempo por Prioridade</h4>
        ${prioRows}
      </div>
      <div class="metric-card">
        <h4>Signos CARE Acionados</h4>
        ${signRows}
      </div>
      <div class="metric-card">
        <h4>Nós Mais Ativos (ms médio)</h4>
        <table class="ev-table">
          <thead><tr><th>Nó</th><th>Exec</th><th>OK</th><th>Fail</th><th>Avg</th></tr></thead>
          <tbody>${topNodes}</tbody>
        </table>
      </div>
    `;
  }

  // --- API & WebSocket (strictly decoupled from DOM) ---
  async function loadInfo() {
    try {
      const resp = await fetch("/api/info");
      state.info = await resp.json();
    } catch (_) {}
  }

  async function refreshLogs(autoSelectId = null) {
    try {
      const resp = await fetch("/api/logs");
      const data = await resp.json();
      state.logs = data.logs || [];
      el.logSelect.innerHTML = state.logs.map((l) => {
        const tag = l.session_tag ? ` [${l.session_tag}]` : "";
        const info = l.enriched ? `${l.transition_count} tr · ${l.sign_event_count} sig` : `${l.transition_count} tr (BT.CPP puro)`;
        return `<option value="${l.id}">${escHtml(l.filename)}${escHtml(tag)} — ${info}</option>`;
      }).join("") || '<option value="">Nenhum .db3 encontrado</option>';

      const targetId = autoSelectId || state.info.preselected_log_id || (state.logs[0] ? state.logs[0].id : null);
      if (targetId && state.logs.some((l) => l.id === targetId)) {
        el.logSelect.value = targetId;
        if (state.mode === "replay") {
          await loadReplaySession(targetId);
        }
      }
    } catch (err) {
      console.error("Failed to load logs:", err);
    }
  }

  async function loadReplaySession(logId) {
    if (!logId) return;
    stopPlayback();
    el.connBadge.textContent = "Carregando .db3…";
    try {
      const resp = await fetch(`/api/logs/${encodeURIComponent(logId)}/session`);
      if (!resp.ok) throw new Error(await resp.text());
      const session = await resp.json();
      state.currentLogId = logId;
      state.replaySession = session;
      state.checkpoints = buildCheckpoints(session);
      state.replayCursor = -1;
      state.replayWindowStart = -1;
      state.statuses = {};
      state.blackboard = {};
      state.multimedia = defaultMultimedia();
      state.changedKeys = new Set();

      el.scrubberRange.min = "0";
      el.scrubberRange.max = String(Math.max(0, session.timeline.length - 1));
      el.scrubberRange.value = "0";

      setTopology(session.topology);
      seekToEvent(session.timeline.length ? 0 : -1, false);
      drawScrubberMarkers();
      renderTimelineTable(true);
      renderMetrics();
      el.connBadge.textContent = `REPLAY: ${session.filename}`;
    } catch (err) {
      el.connBadge.textContent = "Erro ao abrir log";
      console.error(err);
    }
  }

  function pushLiveFlatEvent(item) {
    state.liveFlatEvents.push(item);
    if (state.liveFlatEvents.length > MAX_LIVE_FLAT_ROWS * 2) {
      state.liveFlatEvents.splice(0, state.liveFlatEvents.length - MAX_LIVE_FLAT_ROWS);
    }
  }

  function connectLiveWs() {
    if (state.ws) {
      try { state.ws.close(); } catch (_) {}
      state.ws = null;
    }
    const proto = location.protocol === "https:" ? "wss:" : "ws:";
    const ws = new WebSocket(`${proto}//${location.host}/ws/live`);
    state.ws = ws;

    ws.onmessage = (evt) => {
      let msg;
      try { msg = JSON.parse(evt.data); } catch (_) { return; }
      if (state.mode !== "live") return;

      if (msg.type === "status") {
        el.connBadge.textContent = msg.ros_available ? "Aguardando SIM…" : "ROS 2 off (use REPLAY)";
        return;
      }
      if (msg.type === "init") {
        if (msg.topology) {
          setTopology(msg.topology);
          el.connBadge.textContent = `LIVE: ${msg.topology.tree_id}`;
          el.statusDot.className = "brand-dot live";
        } else {
          el.connBadge.textContent = msg.ros_available ? "Aguardando SIM…" : "ROS 2 off (use REPLAY)";
        }
        if (msg.state) {
          state.statuses = msg.state.statuses || {};
          state.blackboard = msg.state.blackboard || {};
          state.multimedia = msg.state.multimedia || defaultMultimedia();
          state.liveTick = msg.state.tick_index || 0;
          state.liveFlatEvents = [];
          const rec = (msg.state.recent_events || []).slice(-30);
          for (const ev of rec) {
            if (ev.transitions) {
              for (const tr of ev.transitions) {
                const n = state.nodeByUid.get(tr.uid);
                pushLiveFlatEvent({
                  kind: "transition",
                  tick: ev.tick_index,
                  label: "TRANS",
                  status: tr.status,
                  detail: `${escHtml(n ? n.name : `uid=${tr.uid}`)}: ${STATUS_NAMES[tr.prev]} → <strong>${STATUS_NAMES[tr.status]}</strong>`,
                });
              }
            }
          }
          state.dirtyAllStatuses = true;
          state.dirtySidebar = true;
          state.dirtyBlackboard = true;
          state.dirtyLed = true;
          state.dirtyTimeline = true;
        }
      } else if (msg.type === "topology") {
        state.statuses = {};
        state.blackboard = {};
        state.liveFlatEvents = [];
        setTopology(msg.topology);
        el.connBadge.textContent = `LIVE: ${msg.topology.tree_id}`;
        el.statusDot.className = "brand-dot live";
        state.dirtyAllStatuses = true;
        state.dirtySidebar = true;
        state.dirtyBlackboard = true;
        state.dirtyLed = true;
        state.dirtyTimeline = true;
      } else if (msg.type === "event") {
        const ev = msg.event;
        state.liveTick = ev.tick_index;

        if (ev.blackboard_deltas) {
          let bbChanged = false;
          const changed = new Set();
          for (const [k, v] of Object.entries(ev.blackboard_deltas)) {
            if (state.blackboard[k] !== v) {
              changed.add(k);
              state.blackboard[k] = v;
              bbChanged = true;
            }
          }
          if (bbChanged) {
            state.changedKeys = changed;
            state.dirtyBlackboard = true;
            const pairs = Object.entries(ev.blackboard_deltas).slice(0, 5).map(([k, v]) => `${k}=${v}`).join(", ");
            pushLiveFlatEvent({
              kind: "blackboard",
              tick: ev.tick_index,
              label: "BB",
              status: -1,
              detail: escHtml(pairs),
            });
            state.dirtyTimeline = true;
          }
        }

        if (ev.transitions) {
          for (const tr of ev.transitions) {
            const key = String(tr.uid);
            if (state.statuses[key] !== tr.status) {
              state.statuses[key] = tr.status;
              state.dirtyUids.add(key);
              if (state.selectedNodeUid === tr.uid) {
                state.dirtyInspector = true;
              }
            }
            if (tr.status !== 0 || !el.fltHideIdle.checked) {
              const n = state.nodeByUid.get(tr.uid);
              pushLiveFlatEvent({
                kind: "transition",
                tick: ev.tick_index,
                label: "TRANS",
                status: tr.status,
                detail: `${escHtml(n ? n.name : `uid=${tr.uid}`)}: ${STATUS_NAMES[tr.prev]} → <strong>${STATUS_NAMES[tr.status]}</strong>`,
              });
              state.dirtyTimeline = true;
            }
          }
        }

        if (ev.multimedia) {
          const prev = state.multimedia;
          const next = ev.multimedia;
          if (
            prev.active_sign_id !== next.active_sign_id ||
            prev.active_priority !== next.active_priority ||
            prev.active_speed_limit_mps !== next.active_speed_limit_mps ||
            prev.active_audio_sign !== next.active_audio_sign ||
            prev.active_led_sign !== next.active_led_sign ||
            prev.active_led_pattern !== next.active_led_pattern ||
            prev.active_led_r !== next.active_led_r ||
            prev.active_led_g !== next.active_led_g ||
            prev.active_led_b !== next.active_led_b ||
            prev.active_display_title !== next.active_display_title ||
            prev.active_display_message !== next.active_display_message
          ) {
            state.multimedia = next;
            state.dirtySidebar = true;
            state.dirtyLed = true;
          }
        }
      }
    };

    ws.onclose = () => {
      if (state.mode === "live") {
        el.statusDot.className = "brand-dot";
        el.connBadge.textContent = "Desconectado — reconectando…";
      }
      setTimeout(() => {
        if (state.mode === "live") connectLiveWs();
      }, 2000);
    };
  }

  // --- Mode switching & playback ---
  async function setMode(newMode) {
    stopPlayback();
    state.mode = newMode;
    el.btnModeLive.classList.toggle("active", newMode === "live");
    el.btnModeReplay.classList.toggle("active", newMode === "replay");
    el.replayTransport.classList.toggle("hidden", newMode !== "replay");
    el.statusDot.className = `brand-dot ${newMode}`;

    if (newMode === "replay") {
      el.emptyTitle.textContent = "Selecione um arquivo .db3";
      el.emptyDesc.innerHTML = "Escolha um log no seletor acima ou arraste um arquivo <code>.db3</code> para esta janela.";
      await refreshLogs(state.currentLogId || state.info.preselected_log_id);
      if (el.logSelect.value) {
        await loadReplaySession(el.logSelect.value);
      }
    } else {
      el.emptyTitle.textContent = "Aguardando Behavior Tree…";
      el.emptyDesc.innerHTML = "Inicie o <code>social_interface_manager_node</code> para monitorar em tempo real ou alterne para <strong>REPLAY</strong>.";
      connectLiveWs();
    }
  }

  function startPlayback(dir) {
    if (!state.replaySession || !state.replaySession.timeline.length) return;
    if (dir < 0 && state.isPlaying && state.playDirection < 0) {
      state.playSpeed = state.playSpeed >= 2 ? 1 : 2;
      el.speedSelect.value = String(state.playSpeed);
    } else {
      state.playSpeed = Number(el.speedSelect.value) || 1;
    }
    state.playDirection = dir;
    state.isPlaying = true;
    state.lastFrameMs = performance.now();
    el.btnPlayPause.textContent = "⏸";
    el.btnRewind.textContent = dir < 0 ? `⏪ -${state.playSpeed}×` : "⏪";
  }

  function stopPlayback() {
    state.isPlaying = false;
    el.btnPlayPause.textContent = "▶";
    el.btnRewind.textContent = "⏪";
  }

  async function uploadLogFile(file) {
    if (!file) return;
    el.connBadge.textContent = `Enviando ${file.name}…`;
    const buf = await file.arrayBuffer();
    const resp = await fetch(`/api/logs/upload?filename=${encodeURIComponent(file.name)}`, {
      method: "POST",
      headers: { "Content-Type": "application/octet-stream" },
      body: buf,
    });
    if (!resp.ok) {
      const err = await resp.json().catch(() => ({ detail: "Falha no upload" }));
      alert(err.detail || "Falha no upload do .db3");
      return;
    }
    const created = await resp.json();
    state.currentLogId = created.id;
    await setMode("replay");
    await refreshLogs(created.id);
    await loadReplaySession(created.id);
  }

  // --- Main rAF loop (60 Hz coalesced flushes + FPS counter) ---
  function animationFrame(nowMs) {
    // Smoothed FPS label (updated every 500 ms)
    state.fpsFrames++;
    if (state.fpsLastMs === 0) state.fpsLastMs = nowMs;
    const fpsElapsed = nowMs - state.fpsLastMs;
    if (fpsElapsed >= 500) {
      const fps = Math.round((state.fpsFrames * 1000) / fpsElapsed);
      el.fpsLabel.textContent = `${fps} FPS`;
      state.fpsFrames = 0;
      state.fpsLastMs = nowMs;
    }

    // Advance replay clock if playing
    if (state.mode === "replay" && state.isPlaying && state.replaySession) {
      const dtSec = Math.min(0.1, (nowMs - state.lastFrameMs) / 1000);
      state.lastFrameMs = nowMs;
      const tl = state.replaySession.timeline;
      const m = state.replaySession.metrics;
      state.replayTimeUs += state.playDirection * dtSec * state.playSpeed * 1e6;

      if (state.playDirection > 0) {
        let nextIdx = state.replayCursor;
        while (nextIdx + 1 < tl.length && tl[nextIdx + 1].t_us <= state.replayTimeUs) {
          nextIdx++;
        }
        if (nextIdx !== state.replayCursor) {
          seekToEvent(nextIdx, true);
        } else {
          updateTransportLabels();
        }
        if (state.replayCursor >= tl.length - 1 || state.replayTimeUs >= m.end_t_us) {
          stopPlayback();
        }
      } else {
        let prevIdx = state.replayCursor;
        while (prevIdx >= 0 && tl[prevIdx].t_us > state.replayTimeUs) {
          prevIdx--;
        }
        if (prevIdx !== state.replayCursor) {
          seekToEvent(prevIdx, false);
        } else {
          updateTransportLabels();
        }
        if (state.replayCursor <= -1 || state.replayTimeUs <= m.start_t_us) {
          stopPlayback();
        }
      }
    }

    // Differential graph status update (up to 60 Hz, O(delta))
    flushGraphStatuses();

    // Sidebar text only on multimedia change
    if (state.dirtySidebar) {
      state.dirtySidebar = false;
      renderSidebar();
    }

    // Blackboard only on actual key/value change
    if (state.dirtyBlackboard) {
      state.dirtyBlackboard = false;
      renderBlackboard();
    }

    // Inspector only when selected node changed
    if (state.dirtyInspector) {
      state.dirtyInspector = false;
      renderInspector();
    }

    // LED Canvas only when animated or dirty
    drawLedPreview(nowMs);

    // Timeline table throttled to <= 4 Hz
    if (state.dirtyTimeline && (nowMs - state.lastTimelineRenderMs >= TIMELINE_THROTTLE_MS)) {
      state.dirtyTimeline = false;
      state.lastTimelineRenderMs = nowMs;
      renderTimelineTable(false);
    }

    requestAnimationFrame(animationFrame);
  }

  // --- Wire Event Handlers ---
  el.btnModeLive.addEventListener("click", () => setMode("live"));
  el.btnModeReplay.addEventListener("click", () => setMode("replay"));
  el.btnRefreshLogs.addEventListener("click", () => refreshLogs(el.logSelect.value));
  el.logSelect.addEventListener("change", () => {
    if (el.logSelect.value) {
      if (state.mode !== "replay") setMode("replay");
      else loadReplaySession(el.logSelect.value);
    }
  });
  el.logUploadInput.addEventListener("change", (e) => uploadLogFile(e.target.files[0]));
  el.exportSelect.addEventListener("change", () => {
    const kind = el.exportSelect.value;
    if (!kind) return;
    if (!state.currentLogId) {
      alert("Abra um log .db3 no modo REPLAY para exportar CSV.");
    } else {
      window.open(`/api/logs/${encodeURIComponent(state.currentLogId)}/export.csv?kind=${encodeURIComponent(kind)}`, "_blank");
    }
    el.exportSelect.value = "";
  });

  el.btnOrient.addEventListener("click", () => {
    state.orientation = state.orientation === "TB" ? "LR" : "TB";
    el.btnOrient.textContent = state.orientation === "TB" ? "⇅ TB" : "⇄ LR";
    renderGraph();
    fitView();
  });
  el.btnFit.addEventListener("click", fitView);
  el.btnToggleSubtrees.addEventListener("click", () => {
    if (!state.topology) return;
    const subUids = state.topology.nodes.filter((n) => n.node_type === 5).map((n) => n.uid);
    if (state.collapsedSubtrees.size === 0) {
      for (const u of subUids) state.collapsedSubtrees.add(u);
    } else {
      state.collapsedSubtrees.clear();
    }
    renderGraph();
    fitView();
  });
  el.nodeSearch.addEventListener("input", () => {
    state.searchQuery = el.nodeSearch.value;
    renderGraph();
  });
  el.bbFilter.addEventListener("input", () => {
    state.dirtyBlackboard = true;
  });
  el.btnCloseInsp.addEventListener("click", () => {
    state.selectedNodeUid = null;
    el.nodeInspector.classList.add("hidden");
    renderGraph();
  });

  // SVG clicks & pan/zoom
  el.btSvg.addEventListener("click", (e) => {
    const colBtn = e.target.closest("[data-collapse-uid]");
    if (colBtn) {
      const uid = Number(colBtn.getAttribute("data-collapse-uid"));
      if (state.collapsedSubtrees.has(uid)) state.collapsedSubtrees.delete(uid);
      else state.collapsedSubtrees.add(uid);
      renderGraph();
      return;
    }
    const nodeG = e.target.closest(".bt-node");
    if (nodeG) {
      state.selectedNodeUid = Number(nodeG.getAttribute("data-uid"));
      renderGraph();
      renderInspector();
    }
  });

  el.btSvg.addEventListener("mousedown", (e) => {
    if (e.button !== 0 && e.button !== 1) return;
    if (e.target.closest(".bt-node")) return;
    state.dragging = true;
    state.dragStartX = e.clientX;
    state.dragStartY = e.clientY;
    state.dragOriginX = state.panX;
    state.dragOriginY = state.panY;
    el.btSvg.classList.add("dragging");
  });
  window.addEventListener("mousemove", (e) => {
    if (!state.dragging) return;
    state.panX = state.dragOriginX + (e.clientX - state.dragStartX);
    state.panY = state.dragOriginY + (e.clientY - state.dragStartY);
    applyTransform();
  });
  window.addEventListener("mouseup", () => {
    state.dragging = false;
    el.btSvg.classList.remove("dragging");
  });
  el.btSvg.addEventListener("wheel", (e) => {
    e.preventDefault();
    const rect = el.btSvg.getBoundingClientRect();
    const mx = e.clientX - rect.left;
    const my = e.clientY - rect.top;
    const factor = e.deltaY < 0 ? 1.12 : 0.89;
    const nextScale = Math.min(2.5, Math.max(0.18, state.scale * factor));
    state.panX = mx - (mx - state.panX) * (nextScale / state.scale);
    state.panY = my - (my - state.panY) * (nextScale / state.scale);
    state.scale = nextScale;
    applyTransform();
  }, { passive: false });

  // Replay transport controls
  el.btnStart.addEventListener("click", () => { stopPlayback(); seekToEvent(0, false); });
  el.btnEnd.addEventListener("click", () => {
    stopPlayback();
    if (state.replaySession) seekToEvent(state.replaySession.timeline.length - 1, false);
  });
  el.btnStepBack.addEventListener("click", () => { stopPlayback(); seekToEvent(state.replayCursor - 1, false); });
  el.btnStepFwd.addEventListener("click", () => { stopPlayback(); seekToEvent(state.replayCursor + 1, true); });
  el.btnPlayPause.addEventListener("click", () => {
    if (state.isPlaying && state.playDirection > 0) stopPlayback();
    else startPlayback(1);
  });
  el.btnRewind.addEventListener("click", () => startPlayback(-1));
  el.speedSelect.addEventListener("change", () => {
    state.playSpeed = Number(el.speedSelect.value) || 1;
  });
  el.scrubberRange.addEventListener("input", () => {
    stopPlayback();
    seekToEvent(Number(el.scrubberRange.value), false);
  });

  // Timeline click-to-seek
  el.timelineBody.addEventListener("click", (e) => {
    const tr = e.target.closest("tr[data-idx]");
    if (!tr || state.mode !== "replay") return;
    stopPlayback();
    seekToEvent(Number(tr.getAttribute("data-idx")), false);
  });
  [el.fltTrans, el.fltBb, el.fltSign, el.fltHideIdle].forEach((chk) => {
    chk.addEventListener("change", () => renderTimelineTable(true));
  });

  // Drawer tabs
  document.querySelectorAll(".tab-btn").forEach((btn) => {
    btn.addEventListener("click", () => {
      document.querySelectorAll(".tab-btn").forEach((b) => b.classList.remove("active"));
      btn.classList.add("active");
      const tab = btn.getAttribute("data-tab");
      state.activeTab = tab;
      el.tabTimeline.classList.toggle("hidden", tab !== "timeline");
      el.tabMetrics.classList.toggle("hidden", tab !== "metrics");
      el.timelineFilters.classList.toggle("hidden", tab !== "timeline");
      if (tab === "timeline") renderTimelineTable(true);
    });
  });

  // Keyboard shortcuts
  window.addEventListener("keydown", (e) => {
    if (e.target.tagName === "INPUT" || e.target.tagName === "SELECT") return;
    if (state.mode === "replay") {
      if (e.code === "Space") {
        e.preventDefault();
        el.btnPlayPause.click();
      } else if (e.code === "ArrowRight") {
        el.btnStepFwd.click();
      } else if (e.code === "ArrowLeft") {
        el.btnStepBack.click();
      }
    }
  });

  // Drag & drop .db3
  el.graphArea.addEventListener("dragover", (e) => {
    e.preventDefault();
    el.dropOverlay.classList.remove("hidden");
  });
  el.graphArea.addEventListener("dragleave", (e) => {
    if (e.target === el.dropOverlay) el.dropOverlay.classList.add("hidden");
  });
  el.graphArea.addEventListener("drop", async (e) => {
    e.preventDefault();
    el.dropOverlay.classList.add("hidden");
    const file = e.dataTransfer.files[0];
    if (file && file.name.endsWith(".db3")) {
      await uploadLogFile(file);
    }
  });

  window.addEventListener("resize", () => {
    if (state.mode === "replay") drawScrubberMarkers();
  });

  // Boot
  (async function init() {
    await loadInfo();
    await refreshLogs();
    if (state.info.mode === "replay" || state.info.preselected_log_id || !state.info.ros_available) {
      await setMode("replay");
    } else {
      await setMode("live");
    }
    requestAnimationFrame(animationFrame);
  })();
})();
