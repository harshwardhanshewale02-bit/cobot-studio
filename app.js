(function () {
  "use strict";

  const K = window.NovaKinematics;
  const SR = window.NovaScriptRunner;
  const NB = window.NovaBlockly;
  const NC = window.NovaChess;
  const canvas = document.getElementById("simCanvas");
  let blocklyWs = null;
  const renderer = new window.NovaRenderer(canvas);

  // --- Simulation State ---
  let modelId = "nova2";
  let model = K.MODELS[modelId];
  let jointsDeg = model.presetsDeg.home.slice();
  let targetJointsDeg = jointsDeg.slice();
  let jointVelDeg = [0, 0, 0, 0, 0, 0];
  let prevTcpPos = null;
  let tcpSpeedMs = 0;

  let gripperOpen = 1.0;       // 0 = closed, 1 = open
  let gripperTarget = 1.0;
  let playbackSpeed = 0.75;    // 0.15 .. 1.0

  let ctrlMode = "fk";         // "fk" | "ik"
  let eStop = false;
  let robotEnabled = true;
  let jogStep = 0;             // 0 = continuous hold-to-jog, >0 = step size (mm or deg)
  let continuousJog = null;    // { axisType: "joint"|"ik", index: number|string, dir: 1|-1 }
  let program = null;          // null | "pickplace" | "circle" | "coffee" | "waypoints" | "script"
  let programTime = 0;
  let cycleCount = 0;
  let toastTimer = null;

  // Motion interpolation state
  let activeMove = null;       // { mode: "joint"|"cartesian"|"arc", ... }
  let taskQueue = [];          // sequenced steps for pick & place

  // Uploaded Script Execution State
  const scriptState = {
    filename: "example.py",
    commands: [],
    index: 0,
    paused: false,
    singleStep: false,
    previewPoints: [],
    activeLine: 0,
  };

  // Pick-and-place cubes & trays
  let cubes = [];
  let trays = [];
  let heldCube = null;

  // Waypoints
  let waypoints = [];
  let wpIndex = 0;

  // TCP trail
  let trail = [];
  const MAX_TRAIL = 140;

  // IK Target
  let ikTarget = { pos: [0.35, 0.0, 0.25], eulerDeg: [180, 0, 0] };

  // HRC Safety / Virtual Obstacle
  const obstacle = {
    enabled: false,
    pos: [0.42, 0.18, 0.32],
    warnDistM: 0.28,
    stopDistM: 0.12,
  };
  let safetyInfo = { distanceM: Infinity, closestLinkIdx: -1, level: "ok", scale: 1.0 };
  let collisionEnabled = true;
  let collisionState = { collided: false, type: "none", collidingLinks: [], contactPoint: null, minClearanceM: Infinity, message: "Clear" };
  let lastCollided = false;
  let blockedCollision = null;

  /**
   * Attempt to apply candidate joint angles while stopping flush at any surface
   * (worktable, self-links, base, or enabled obstacles) without penetrating.
   */
  function tryApplyJoints(candidateQ, stopOnHit = true) {
    const clamped = K.clampJointsDeg(model, candidateQ);
    if (!collisionEnabled) {
      jointsDeg = clamped;
      targetJointsDeg = clamped.slice();
      blockedCollision = null;
      return true;
    }

    const candCol = K.detectCollisions(model, K.forwardKinematics(model, clamped, true), { obstacle });
    if (!candCol.collided) {
      jointsDeg = clamped;
      targetJointsDeg = clamped.slice();
      if (candCol.minClearanceM > 0.004) {
        blockedCollision = null;
      }
      return true;
    }

    const curCol = K.detectCollisions(model, K.forwardKinematics(model, jointsDeg, true), { obstacle });
    // If already in collision, allow moving toward greater clearance
    if (curCol.collided && candCol.minClearanceM > curCol.minClearanceM) {
      jointsDeg = clamped;
      targetJointsDeg = clamped.slice();
      return true;
    }

    // Binary search from safe jointsDeg to candidateQ to stop flush at the surface
    if (!curCol.collided) {
      let lo = 0, hi = 1;
      for (let k = 0; k < 10; k++) {
        const mid = (lo + hi) * 0.5;
        const probe = jointsDeg.map((v, idx) => v + (clamped[idx] - v) * mid);
        const pCol = K.detectCollisions(model, K.forwardKinematics(model, probe, true), { obstacle });
        if (pCol.collided) hi = mid;
        else lo = mid;
      }
      jointsDeg = jointsDeg.map((v, idx) => v + (clamped[idx] - v) * lo);
      targetJointsDeg = jointsDeg.slice();
    }

    if (!blockedCollision || blockedCollision.message !== candCol.message) {
      logEvent(`CONTACT STOP — ${candCol.message}`, "err");
      showToast(`Stopped at surface: ${candCol.message}`, 2400);
    }
    blockedCollision = candCol;

    if (stopOnHit) {
      activeMove = null;
      continuousJog = null;
      if (program) stopProgram(false);
    }
    syncJointSlidersUI();
    return false;
  }

  // Orbit drag state
  let dragging = false;
  let panMode = false;
  let dragMoved = false;
  let dragTeachMode = false;
  let dragTeachPlaneZ = 0.25;
  let lastPtr = { x: 0, y: 0 };

  // --- DOM refs ---
  const $ = (id) => document.getElementById(id);
  const jointSlidersEl = $("jointSliders");
  const ikSlidersEl = $("ikSliders");
  const velMetersEl = $("velMeters");
  const eventLogEl = $("eventLog");
  const scriptConsoleEl = $("scriptConsole");

  // Chess vs Cobot State
  const chessState = {
    active: false,
    game: NC ? new NC.ChessGame() : null,
    selected: null,
    legalTargets: [],
    lastMove: null,
    thinking: false,
    cobotBusy: false,
    heldPiece: null,
    heldPiecePos: null,
    hiddenSquare: null,
    pendingCapturedWhite: false,
    center: [0.29, 0.0],
    sqSizeM: 0.044,
    queue: [],
    endMood: null,      // null | "win" | "lose" | "draw"
    particles: [],
  };

  function spawnBlasterWave(count = 70) {
    const palette = ["#10b981", "#f59e0b", "#1d6ff2", "#ec4899", "#06b6d4", "#facc15", "#a855f7"];
    for (let i = 0; i < count; i++) {
      const fromLeft = i % 2 === 0;
      const angle = fromLeft
        ? (-Math.PI * 0.42 + (Math.random() - 0.5) * 0.45)
        : (-Math.PI * 0.58 + (Math.random() - 0.5) * 0.45);
      const speed = 0.65 + Math.random() * 0.95;
      chessState.particles.push({
        x: fromLeft ? 0.06 : 0.94,
        y: 0.94,
        vx: Math.cos(angle) * speed * (fromLeft ? 0.75 : -0.75) + (fromLeft ? 0.22 : -0.22),
        vy: -Math.abs(Math.sin(angle) * speed) - 0.35,
        g: 0.85,
        rot: Math.random() * Math.PI * 2,
        vrot: (Math.random() - 0.5) * 12,
        wobble: Math.random() * Math.PI * 2,
        size: 7 + Math.random() * 8,
        color: palette[Math.floor(Math.random() * palette.length)],
      });
    }
  }

  function triggerChessEndEffect(st) {
    if (!st || !st.over) return;
    if (st.result.includes("You win")) {
      chessState.endMood = "win";
      chessState.particles = [];
      spawnBlasterWave(90);
      if (NC.playMarbleSound) NC.playMarbleSound("win");
      setTimeout(() => {
        if (chessState.active && chessState.endMood === "win") {
          spawnBlasterWave(70);
          if (NC.playMarbleSound) NC.playMarbleSound("pick");
        }
      }, 750);
      // Joyful victory wave pose
      moveJointsTo([0, -5, -20, -45, -90, 0], 0.7);
    } else if (st.result.includes("Cobot")) {
      chessState.endMood = "lose";
      if (NC.playMarbleSound) NC.playMarbleSound("lose");
      chessState.particles = Array.from({ length: 75 }, () => ({
        x: Math.random(),
        y: Math.random(),
        vx: -0.02,
        vy: 0.55 + Math.random() * 0.35,
        rot: 0,
        vrot: 0,
        size: 8 + Math.random() * 6,
        color: "#60a5fa",
      }));
      // Sad droop pose
      moveJointsTo([0, 12, -135, 123, 90, 0], 1.1);
    } else {
      chessState.endMood = "draw";
      chessState.particles = [];
    }
    showToast(st.result, 5000);
  }

  function getChessBoardMetrics() {
    // Centered well away from the base (0.72 * reach -> 450mm for Nova 2, 612mm for Nova 5)
    // spanning 338..562mm (Nova 2) / 465..759mm (Nova 5) so the arm extends naturally forward.
    const sqSizeM = model.id === "nova2" ? 0.032 : 0.042;
    const center = [model.reachM * 0.72, 0.0];
    chessState.sqSizeM = sqSizeM;
    chessState.center = center;
    return { sqSizeM, center };
  }

  function chessSquareToWorld(r, c) {
    const { sqSizeM, center } = getChessBoardMetrics();
    return [
      center[0] + (r - 3.5) * sqSizeM,
      center[1] + (c - 3.5) * sqSizeM,
      0.004,
    ];
  }

  function renderChess2D() {
    const boardEl = $("chessBoard2D");
    if (!boardEl || !chessState.game) return;
    boardEl.innerHTML = "";
    const g = chessState.game;
    const legalSet = new Set(chessState.legalTargets.map(([r, c]) => `${r},${c}`));

    for (let r = 0; r < 8; r++) {
      for (let c = 0; c < 8; c++) {
        const btn = document.createElement("button");
        btn.type = "button";
        const isLight = (r + c) % 2 === 0;
        const isSel = chessState.selected && chessState.selected[0] === r && chessState.selected[1] === c;
        const isLast = chessState.lastMove && (
          (chessState.lastMove.from[0] === r && chessState.lastMove.from[1] === c) ||
          (chessState.lastMove.to[0] === r && chessState.lastMove.to[1] === c)
        );
        const p = g.board[r][c];
        let cls = `chess-sq ${isLight ? "light" : "dark"}`;
        if (isSel) cls += " sel";
        else if (isLast) cls += " last";
        if (legalSet.has(`${r},${c}`)) cls += " legal";
        if (p) cls += p === p.toUpperCase() ? " piece-w" : " piece-b";
        btn.className = cls;
        btn.textContent = p ? NC.UNICODE[p] : "";
        btn.addEventListener("click", () => handleChessSquareClick(r, c));
        boardEl.appendChild(btn);
      }
    }

    const status = g.getStatus();
    if (status.over) {
      $("chessTurnBadge").textContent = "OVER";
      $("chessStatus").textContent = status.result;
    } else if (!chessState.active) {
      $("chessTurnBadge").textContent = "OFF";
      $("chessStatus").textContent = 'Click "Start Chess" to place the 3D chessboard on the table.';
    } else if (chessState.cobotBusy || chessState.thinking) {
      $("chessTurnBadge").textContent = "COBOT";
      $("chessStatus").textContent = "Cobot (Black) is moving its piece...";
    } else {
      $("chessTurnBadge").textContent = g.turn === "w" ? "YOUR TURN" : "BLACK";
      $("chessStatus").textContent = status.check ? "Check! Your move (White)." : "Your move (White) — click a piece & destination.";
    }

    const capYouEl = $("chessCapByYou");
    const capCobotEl = $("chessCapByCobot");
    if (capYouEl) {
      capYouEl.innerHTML = g.capturedBlack.length
        ? g.capturedBlack.map((p) => `<span class="cap-piece cap-b">${NC.UNICODE[p] || p}</span>`).join("")
        : '<span class="cap-empty">—</span>';
    }
    if (capCobotEl) {
      const capW = chessState.pendingCapturedWhite ? g.capturedWhite.slice(0, -1) : g.capturedWhite;
      capCobotEl.innerHTML = capW.length
        ? capW.map((p) => `<span class="cap-piece cap-w">${NC.UNICODE[p] || p}</span>`).join("")
        : '<span class="cap-empty">—</span>';
    }

    const histEl = $("chessHistory");
    if (histEl) {
      const items = g.history.slice().reverse().slice(0, 24);
      histEl.innerHTML = items.map((h, i) => {
        const num = g.history.length - i;
        return `<div class="log-entry"><span class="ts">#${num}</span>${h.notation}</div>`;
      }).join("");
    }
  }

  function startChessGame() {
    if (!chessState.game) return;
    if (NC.unlockAudio) NC.unlockAudio();
    stopProgram(false);
    chessState.active = true;
    chessState.game.reset();
    chessState.selected = null;
    chessState.legalTargets = [];
    chessState.lastMove = null;
    chessState.thinking = false;
    chessState.cobotBusy = false;
    chessState.heldPiece = null;
    chessState.heldPiecePos = null;
    chessState.hiddenSquare = null;
    chessState.pendingCapturedWhite = false;
    chessState.queue = [];
    chessState.endMood = null;
    chessState.particles = [];
    getChessBoardMetrics();
    moveJointsTo(model.presetsDeg.home);
    renderChess2D();
    logEvent("Started 3D Chess match (You = White, Nova Cobot = Black).", "ok");
    showToast("Chess started! Click any White piece on the 2D or 3D board.");
  }

  function applyPlayerChessMove(move, sourceLabel = "You") {
    const g = chessState.game;
    if (!g || g.turn !== "w" || g.getStatus().over) return false;
    const notation = g.makeMove(move);
    chessState.selected = null;
    chessState.legalTargets = [];
    chessState.lastMove = move;
    if (NC.playMarbleSound) NC.playMarbleSound(move.capture ? "capture" : "place");
    logEvent(`${sourceLabel} played ${notation}`);
    renderChess2D();

    const st = g.getStatus();
    if (st.over) {
      triggerChessEndEffect(st);
      return true;
    }
    chessState.thinking = true;
    renderChess2D();
    setTimeout(() => runCobotChessReply(), 90);
    return true;
  }

  function handleChessSquareClick(r, c) {
    if (!chessState.active || !chessState.game) return;
    if (NC.unlockAudio) NC.unlockAudio();
    if (chessState.thinking || chessState.cobotBusy) return;
    if (eStop || !robotEnabled) { showToast("Robot disabled or E-Stop active."); return; }

    const g = chessState.game;
    if (g.turn !== "w" || g.getStatus().over) return;

    const legalMoves = g.getLegalMoves("w");
    // Check if clicking a legal target for currently selected piece
    if (chessState.selected) {
      const move = legalMoves.find((m) =>
        m.from[0] === chessState.selected[0] &&
        m.from[1] === chessState.selected[1] &&
        m.to[0] === r && m.to[1] === c
      );
      if (move) {
        applyPlayerChessMove(move, "You");
        return;
      }
    }

    // Select a White piece
    const p = g.board[r][c];
    if (p && p === p.toUpperCase()) {
      chessState.selected = [r, c];
      chessState.legalTargets = legalMoves
        .filter((m) => m.from[0] === r && m.from[1] === c)
        .map((m) => m.to);
      renderChess2D();
    } else {
      chessState.selected = null;
      chessState.legalTargets = [];
      renderChess2D();
    }
  }

  function runCobotChessReply() {
    if (!chessState.active || !chessState.game) return;
    const g = chessState.game;
    const depth = parseInt($("selChessDepth").value, 10) || 2;
    const aiMove = g.chooseBestMove(depth);
    chessState.thinking = false;
    if (!aiMove) {
      renderChess2D();
      return;
    }

    const movingPiece = g.board[aiMove.from[0]][aiMove.from[1]];
    const capturedPiece = aiMove.capture || null;
    const fromWorld = chessSquareToWorld(aiMove.from[0], aiMove.from[1]);
    const toWorld = chessSquareToWorld(aiMove.to[0], aiMove.to[1]);
    const slotIdx = g.capturedWhite.length;
    const slotRow = slotIdx % 8;
    const slotCol = Math.floor(slotIdx / 8);
    const gravePos = [
      chessState.center[0] + (slotRow - 3.5) * (chessState.sqSizeM * 0.86),
      chessState.center[1] - chessState.sqSizeM * 5.45 + (slotCol === 0 ? -chessState.sqSizeM * 0.40 : chessState.sqSizeM * 0.40),
      0.045,
    ];
    const hoverZ = 0.175;
    const pickZ = 0.045;
    const downEul = [180, 0, 0];

    // Always use a consistent elbow-up, wrist-down seed aligned to target azimuth
    // so the cobot never flips 180° or self-collides between squares.
    const ikQ = (xyz) => {
      const az = Math.atan2(xyz[1], xyz[0]) * K.RAD2DEG;
      const seed = [az, -24, -84, 108, 90, 0];
      return K.inverseKinematics(model, xyz, downEul, seed).qDeg;
    };
    const q = [];

    // 1) If capturing, physically remove White's piece first
    if (capturedPiece) {
      const qCapHi = ikQ([toWorld[0], toWorld[1], hoverZ]);
      const qCapLo = ikQ([toWorld[0], toWorld[1], pickZ]);
      const qGrvHi = ikQ([gravePos[0], gravePos[1], hoverZ]);
      const qGrvLo = ikQ([gravePos[0], gravePos[1], pickZ]);
      q.push(
        { type: "grip", val: 1.0, wait: 0.06 },
        { type: "move", q: qCapHi, dur: 0.45 },
        { type: "move", q: qCapLo, dur: 0.25 },
        { type: "grab", piece: capturedPiece, hideSq: aiMove.to, sound: "capture", wait: 0.12 },
        { type: "move", q: qCapHi, dur: 0.25 },
        { type: "move", q: qGrvHi, dur: 0.45 },
        { type: "move", q: qGrvLo, dur: 0.22 },
        { type: "drop", clearPendingCap: true, sound: "place", wait: 0.10 },
        { type: "move", q: qGrvHi, dur: 0.22 }
      );
    }

    // 2) Pick Black's piece from `from` and place at `to`
    const qSrcHi = ikQ([fromWorld[0], fromWorld[1], hoverZ]);
    const qSrcLo = ikQ([fromWorld[0], fromWorld[1], pickZ]);
    const qDstHi = ikQ([toWorld[0], toWorld[1], hoverZ]);
    const qDstLo = ikQ([toWorld[0], toWorld[1], pickZ]);

    // Apply move to game logic immediately while hiding source square until dropped
    const notation = g.makeMove(aiMove);
    chessState.lastMove = aiMove;
    chessState.hiddenSquare = aiMove.to; // hide at destination until cobot drops it there
    chessState.pendingCapturedWhite = Boolean(capturedPiece);
    chessState.cobotBusy = true;
    program = "chess";
    renderChess2D();

    q.push(
      { type: "grip", val: 1.0, wait: 0.06 },
      { type: "move", q: qSrcHi, dur: 0.45 },
      { type: "move", q: qSrcLo, dur: 0.25 },
      { type: "grab", piece: movingPiece, sound: "pick", wait: 0.12 },
      { type: "move", q: qSrcHi, dur: 0.25 },
      { type: "move", q: qDstHi, dur: 0.48 },
      { type: "move", q: qDstLo, dur: 0.25 },
      { type: "drop", reveal: true, sound: capturedPiece ? "capture" : "place", wait: 0.12 },
      { type: "move", q: qDstHi, dur: 0.25 },
      { type: "move", q: model.presetsDeg.home, dur: 0.45 },
      { type: "done", notation }
    );

    chessState.queue = q;
    stepChessQueue();
  }

  function stepChessQueue() {
    if (program !== "chess") return;
    if (chessState.queue.length === 0) {
      chessState.cobotBusy = false;
      program = null;
      renderChess2D();
      return;
    }
    const step = chessState.queue.shift();
    if (step.type === "grip") {
      gripperTarget = step.val;
      waitTimer = step.wait || 0.08;
    } else if (step.type === "move") {
      moveJointsTo(step.q, step.dur, () => stepChessQueue());
    } else if (step.type === "grab") {
      gripperTarget = 0.25;
      chessState.heldPiece = step.piece;
      if (step.hideSq) chessState.hiddenSquare = step.hideSq;
      if (NC.playMarbleSound) NC.playMarbleSound(step.sound || "pick");
      waitTimer = step.wait || 0.12;
    } else if (step.type === "drop") {
      gripperTarget = 1.0;
      chessState.heldPiece = null;
      chessState.heldPiecePos = null;
      if (step.clearPendingCap) {
        chessState.pendingCapturedWhite = false;
        renderChess2D();
      }
      if (step.reveal) chessState.hiddenSquare = null;
      if (NC.playMarbleSound) NC.playMarbleSound(step.sound || "place");
      waitTimer = step.wait || 0.12;
    } else if (step.type === "done") {
      chessState.cobotBusy = false;
      chessState.hiddenSquare = null;
      chessState.pendingCapturedWhite = false;
      program = null;
      logEvent(`Cobot played ${step.notation}`, "ok");
      renderChess2D();
      if (camVisionStream && $("camVisionStatus")) {
        $("camVisionStatus").textContent = `Cobot played ${step.notation}. Mirror it on your real board & click 🎯 Lock Board.`;
      }
      const st = chessState.game.getStatus();
      if (st.over) triggerChessEndEffect(st);
    }
  }

  // --- Camera Vision Board Input ---
  const chessVision = NC && NC.ChessVision ? new NC.ChessVision() : null;
  let camVisionStream = null;
  let camVisionTimer = null;
  let camLastDetectedMove = null;

  function stopCamVision() {
    if (camVisionTimer) { clearInterval(camVisionTimer); camVisionTimer = null; }
    if (camVisionStream) {
      camVisionStream.getTracks().forEach((t) => t.stop());
      camVisionStream = null;
    }
    const vid = $("camVisionVideo");
    if (vid) vid.srcObject = null;
    if ($("camVisionWrap")) $("camVisionWrap").hidden = true;
    if ($("btnCamVision")) $("btnCamVision").classList.remove("active");
    if ($("btnLockBoard")) $("btnLockBoard").disabled = true;
    if ($("btnRotateCam")) $("btnRotateCam").disabled = true;
    if ($("camVisionBadge")) $("camVisionBadge").textContent = "OFF";
  }

  async function toggleCamVision() {
    if (camVisionStream) {
      stopCamVision();
      showToast("Camera Board Input OFF");
      return;
    }
    if (!chessVision || !navigator.mediaDevices || !navigator.mediaDevices.getUserMedia) {
      showToast("Camera API unavailable (use HTTPS or localhost).", "err");
      return;
    }
    try {
      try {
        camVisionStream = await navigator.mediaDevices.getUserMedia({
          video: { facingMode: { ideal: "environment" }, width: { ideal: 640 }, height: { ideal: 480 } },
          audio: false,
        });
      } catch (_) {
        camVisionStream = await navigator.mediaDevices.getUserMedia({ video: true, audio: false });
      }
      const vid = $("camVisionVideo");
      if (vid) {
        vid.srcObject = camVisionStream;
        await vid.play().catch(() => {});
      }
      if ($("camVisionWrap")) $("camVisionWrap").hidden = false;
      if ($("btnCamVision")) $("btnCamVision").classList.add("active");
      if ($("btnLockBoard")) $("btnLockBoard").disabled = false;
      if ($("btnRotateCam")) $("btnRotateCam").disabled = false;
      if ($("camVisionBadge")) $("camVisionBadge").textContent = "ALIGN";
      if ($("camVisionStatus")) $("camVisionStatus").textContent = "Align physical board inside 8×8 grid, then click 🎯 Lock Board.";
      logEvent("Camera Board Input started. Align board and click Lock Board.", "ok");

      camVisionTimer = setInterval(() => {
        const video = $("camVisionVideo");
        const preview = $("camVisionPreview");
        if (!video || !preview || !chessVision) return;
        const sens = parseInt(($("rngCamSens") && $("rngCamSens").value) || "22", 10);

        if (chessState.active && chessState.game && chessState.game.turn === "w" &&
            !chessState.thinking && !chessState.cobotBusy && !eStop && robotEnabled &&
            !chessState.game.getStatus().over) {
          const res = chessVision.analyze(video, chessState.game, sens);
          chessVision.renderPreview(preview, video, res.diffs, camLastDetectedMove, sens);
          if (res.state === "hand") {
            if ($("camVisionBadge")) $("camVisionBadge").textContent = "HAND";
            if ($("camVisionStatus")) $("camVisionStatus").textContent = "Hand detected over board — waiting to settle...";
          } else if (res.state === "settling") {
            if ($("camVisionBadge")) $("camVisionBadge").textContent = "WAIT";
          } else if (res.state === "unlocked") {
            if ($("camVisionBadge")) $("camVisionBadge").textContent = "ALIGN";
          } else if (res.state === "move" && res.move) {
            camLastDetectedMove = res.move;
            const fromSq = NC.squareName(res.move.from[0], res.move.from[1]);
            const toSq = NC.squareName(res.move.to[0], res.move.to[1]);
            if ($("camVisionBadge")) $("camVisionBadge").textContent = `${fromSq}→${toSq}`;
            if ($("camVisionStatus")) $("camVisionStatus").textContent = `Detected ${fromSq}→${toSq}! Cobot is reacting...`;
            chessVision.lockBaseline(video);
            applyPlayerChessMove(res.move, "Camera");
          } else {
            if ($("camVisionBadge")) $("camVisionBadge").textContent = "WATCH";
            if ($("camVisionStatus")) $("camVisionStatus").textContent = "Watching physical board for your move...";
          }
        } else {
          chessVision.renderPreview(preview, video, chessVision.lastDiffs, null, sens);
        }
      }, 240);
    } catch (err) {
      stopCamVision();
      showToast(`Camera error: ${err.message || err}`, "err");
      logEvent(`Camera vision error: ${err.message || err}`, "warn");
    }
  }

  function lockCamVisionBoard() {
    const vid = $("camVisionVideo");
    if (!chessVision || !vid) return;
    if (!chessState.active) startChessGame();
    if (chessVision.lockBaseline(vid)) {
      camLastDetectedMove = null;
      if ($("camVisionBadge")) $("camVisionBadge").textContent = "WATCH";
      if ($("camVisionStatus")) $("camVisionStatus").textContent = "Board locked! Make your White move on the physical board.";
      showToast("Physical chessboard locked — make your move!");
      logEvent("Camera baseline locked for physical board.", "ok");
    }
  }

  // --- Utilities ---
  function logEvent(msg, level = "info") {
    const now = new Date();
    const ts = now.toTimeString().slice(0, 8);
    const div = document.createElement("div");
    div.className = `log-entry ${level}`;
    div.innerHTML = `<span class="ts">[${ts}]</span>${msg}`;
    eventLogEl.prepend(div);
    while (eventLogEl.children.length > 60) eventLogEl.removeChild(eventLogEl.lastChild);
  }

  function showToast(msg, ms = 2400) {
    const el = $("toast");
    el.textContent = msg;
    el.hidden = false;
    clearTimeout(toastTimer);
    toastTimer = setTimeout(() => { el.hidden = true; }, ms);
  }

  function getTrayLayout(m) {
    const s = m.reachM;
    return [
      {
        id: "feeder",
        label: "FEEDER TRAY",
        x: s * 0.50,
        y: -s * 0.36,
        w: s * 0.34,
        d: s * 0.24,
        fill: "rgba(14, 165, 233, 0.08)",
        stroke: "rgba(56, 189, 248, 0.48)",
        labelColor: "#7dd3fc",
      },
      {
        id: "output",
        label: "OUTPUT TRAY",
        x: s * 0.50,
        y: s * 0.36,
        w: s * 0.34,
        d: s * 0.24,
        fill: "rgba(16, 185, 129, 0.08)",
        stroke: "rgba(52, 211, 153, 0.48)",
        labelColor: "#6ee7b7",
      },
    ];
  }

  function resetCubes() {
    heldCube = null;
    trays = getTrayLayout(model);
    const feeder = trays[0];
    const size = model.id === "nova2" ? 0.042 : 0.054;
    const spacing = size * 1.55;
    const palette = ["#00c2d1", "#f59e0b", "#ec4899"];
    cubes = palette.map((color, i) => {
      const x = feeder.x + (i - 1) * spacing;
      const y = feeder.y;
      return {
        id: i,
        color,
        size,
        slotIndex: i,
        homeSlot: [x, y, size * 0.5],
        dropSlot: [trays[1].x + (i - 1) * spacing, trays[1].y, size * 0.5],
        pos: [x, y, size * 0.5],
        yaw: 0,
        held: false,
        atOutput: false,
      };
    });
    logEvent(`Workspace cubes reset (${model.shortName}).`);
  }

  // --- Build Dynamic Sliders ---
  let jointInputEls = [];
  let jointValEls = [];

  function attachJogHold(btn, axisType, index, dir) {
    const start = (e) => {
      e.preventDefault();
      if (eStop || !robotEnabled) { showToast("Robot disabled or E-Stop active."); return; }
      stopProgram(false);
      if (jogStep > 0) {
        if (axisType === "joint") {
          const [lo, hi] = model.limitsDeg[index];
          const cand = jointsDeg.slice();
          cand[index] = Math.max(lo, Math.min(hi, cand[index] + dir * jogStep));
          activeMove = null;
          tryApplyJoints(cand, true);
        } else {
          const cur = parseFloat(ikInputEls[index].value);
          const min = parseFloat(ikInputEls[index].min);
          const max = parseFloat(ikInputEls[index].max);
          ikInputEls[index].value = Math.max(min, Math.min(max, cur + dir * jogStep));
          readIkTargetFromUI();
          commandIkMove(false);
        }
      } else {
        continuousJog = { axisType, index, dir };
      }
    };
    const stop = () => { continuousJog = null; };
    btn.addEventListener("pointerdown", start);
    btn.addEventListener("pointerup", stop);
    btn.addEventListener("pointerleave", stop);
    btn.addEventListener("pointercancel", stop);
  }

  function buildJointSliders() {
    jointSlidersEl.innerHTML = "";
    jointInputEls = [];
    jointValEls = [];
    for (let i = 0; i < 6; i++) {
      const [lo, hi] = model.limitsDeg[i];
      const row = document.createElement("div");
      row.className = "slider-row";
      row.innerHTML = `
        <div class="slider-label">
          <span>J${i + 1} <span class="lim">(${lo}°..${hi}°)</span></span>
          <span class="val" id="valJ${i}">${jointsDeg[i].toFixed(1)}°</span>
        </div>
        <div class="jog-control-line">
          <button type="button" class="jog-btn" data-jog="j-${i}">−</button>
          <input type="range" id="rngJ${i}" min="${lo}" max="${hi}" step="0.5" value="${jointsDeg[i]}" />
          <button type="button" class="jog-btn" data-jog="j+${i}">+</button>
        </div>
      `;
      jointSlidersEl.appendChild(row);
      const input = row.querySelector("input");
      const valEl = row.querySelector(".val");
      const [btnMinus, btnPlus] = row.querySelectorAll(".jog-btn");
      attachJogHold(btnMinus, "joint", i, -1);
      attachJogHold(btnPlus, "joint", i, 1);
      input.addEventListener("input", () => {
        if (eStop || !robotEnabled) { showToast("Robot disabled or E-Stop active."); input.value = jointsDeg[i]; return; }
        stopProgram(false);
        const cand = jointsDeg.slice();
        cand[i] = parseFloat(input.value);
        activeMove = null;
        tryApplyJoints(cand, true);
      });
      jointInputEls.push(input);
      jointValEls.push(valEl);
    }
  }

  const ikDefs = [
    { key: "x", label: "X (Forward)", unit: "mm", min: -750, max: 850, step: 5 },
    { key: "y", label: "Y (Lateral)", unit: "mm", min: -750, max: 750, step: 5 },
    { key: "z", label: "Z (Height)",  unit: "mm", min: 40,   max: 880, step: 5 },
    { key: "rx", label: "Rx (Roll)",  unit: "°",  min: -180, max: 180, step: 1 },
    { key: "ry", label: "Ry (Pitch)", unit: "°",  min: -180, max: 180, step: 1 },
    { key: "rz", label: "Rz (Yaw)",   unit: "°",  min: -180, max: 180, step: 1 },
  ];
  let ikInputEls = {};
  let ikValEls = {};

  function buildIkSliders() {
    ikSlidersEl.innerHTML = "";
    ikInputEls = {};
    ikValEls = {};
    const limMm = Math.round(model.reachM * 1050);
    for (const def of ikDefs) {
      const min = def.key === "x" || def.key === "y" ? -limMm : def.key === "z" ? 35 : def.min;
      const max = def.key === "x" || def.key === "y" ? limMm : def.key === "z" ? Math.round(model.reachM * 1150) : def.max;
      const row = document.createElement("div");
      row.className = "slider-row";
      row.innerHTML = `
        <div class="slider-label">
          <span>${def.label}</span>
          <span class="val" id="valIK_${def.key}">0${def.unit}</span>
        </div>
        <div class="jog-control-line">
          <button type="button" class="jog-btn">−</button>
          <input type="range" id="rngIK_${def.key}" min="${min}" max="${max}" step="${def.step}" value="0" />
          <button type="button" class="jog-btn">+</button>
        </div>
      `;
      ikSlidersEl.appendChild(row);
      const input = row.querySelector("input");
      const valEl = row.querySelector(".val");
      const [btnMinus, btnPlus] = row.querySelectorAll(".jog-btn");
      attachJogHold(btnMinus, "ik", def.key, -1);
      attachJogHold(btnPlus, "ik", def.key, 1);
      input.addEventListener("input", () => {
        readIkTargetFromUI();
        if ($("chkAutoIK").checked && !eStop) commandIkMove(false);
      });
      ikInputEls[def.key] = input;
      ikValEls[def.key] = valEl;
    }
  }

  function syncIkFromCurrentTcp() {
    const fk = K.forwardKinematics(model, jointsDeg, true);
    const p = K.mat4Pos(fk.tcp);
    const e = K.mat4ToEulerDeg(fk.tcp);
    ikTarget.pos = p.slice();
    ikTarget.eulerDeg = e.slice();
    updateIkUI();
  }

  function updateIkUI() {
    const map = {
      x: Math.round(ikTarget.pos[0] * 1000),
      y: Math.round(ikTarget.pos[1] * 1000),
      z: Math.round(ikTarget.pos[2] * 1000),
      rx: Math.round(ikTarget.eulerDeg[0]),
      ry: Math.round(ikTarget.eulerDeg[1]),
      rz: Math.round(ikTarget.eulerDeg[2]),
    };
    for (const def of ikDefs) {
      ikInputEls[def.key].value = map[def.key];
      ikValEls[def.key].textContent = `${map[def.key]} ${def.unit}`;
    }
  }

  function readIkTargetFromUI() {
    ikTarget.pos = [
      parseFloat(ikInputEls.x.value) / 1000,
      parseFloat(ikInputEls.y.value) / 1000,
      parseFloat(ikInputEls.z.value) / 1000,
    ];
    ikTarget.eulerDeg = [
      parseFloat(ikInputEls.rx.value),
      parseFloat(ikInputEls.ry.value),
      parseFloat(ikInputEls.rz.value),
    ];
    for (const def of ikDefs) {
      ikValEls[def.key].textContent = `${ikInputEls[def.key].value} ${def.unit}`;
    }
  }

  function commandIkMove(logResult = true) {
    if (eStop) {
      showToast("E-Stop active — release before commanding IK move.");
      return;
    }
    stopProgram(false);
    const res = K.inverseKinematics(model, ikTarget.pos, ikTarget.eulerDeg, jointsDeg);
    const statusEl = $("ikStatus");
    if (res.success) {
      statusEl.className = "ik-status ok";
      statusEl.textContent = `IK converged · err ${res.posErrMm.toFixed(1)} mm · ${res.rotErrDeg.toFixed(1)}° (${res.iterations} it)`;
      moveJointsTo(res.qDeg, 0.9);
      if (logResult) logEvent(`IK move queued (err ${res.posErrMm.toFixed(1)} mm).`, "ok");
    } else {
      statusEl.className = "ik-status warn";
      statusEl.textContent = `Out of reach / near limit · closest ${res.posErrMm.toFixed(1)} mm`;
      moveJointsTo(res.qDeg, 1.0);
      if (logResult) logEvent(`IK partial solution (${res.posErrMm.toFixed(1)} mm off target).`, "warn");
    }
  }

  // --- Velocity Meters & DH Table ---
  let velFillEls = [];
  let velValEls = [];

  function buildVelMeters() {
    velMetersEl.innerHTML = "";
    velFillEls = [];
    velValEls = [];
    for (let i = 0; i < 6; i++) {
      const row = document.createElement("div");
      row.className = "vel-row";
      row.innerHTML = `
        <span>J${i + 1}</span>
        <div class="vel-track"><div class="vel-fill"></div></div>
        <span class="vel-val">0°/s</span>
      `;
      velMetersEl.appendChild(row);
      velFillEls.push(row.querySelector(".vel-fill"));
      velValEls.push(row.querySelector(".vel-val"));
    }
  }

  function renderDhTable() {
    $("dhModelLabel").textContent = model.shortName;
    const tbody = document.querySelector("#dhTable tbody");
    tbody.innerHTML = model.dh.map((d, i) => `
      <tr>
        <td>J${i + 1}</td>
        <td>${Math.round(d.a * 1000)}</td>
        <td>${Math.round(d.d * 1000)}</td>
        <td>${Math.round(d.alpha * K.RAD2DEG)}°</td>
        <td>${model.limitsDeg[i][0]}..${model.limitsDeg[i][1]}</td>
      </tr>
    `).join("");
  }

  function syncJointSlidersUI() {
    for (let i = 0; i < 6; i++) {
      jointInputEls[i].value = jointsDeg[i];
      jointValEls[i].textContent = `${jointsDeg[i].toFixed(1)}°`;
    }
  }

  // --- Smooth Joint Motion ---
  function smoothstep(t) {
    return t * t * (3 - 2 * t);
  }

  function moveJointsTo(goalDeg, durationOverride = null, onDone = null) {
    const startQ = jointsDeg.slice();
    const endQ = K.clampJointsDeg(model, goalDeg);
    let maxDelta = 0;
    for (let i = 0; i < 6; i++) {
      maxDelta = Math.max(maxDelta, Math.abs(endQ[i] - startQ[i]));
    }
    const maxRate = model.maxJointSpeedDeg * playbackSpeed;
    const dur = durationOverride != null
      ? Math.max(0.18, durationOverride / Math.max(0.2, playbackSpeed))
      : Math.max(0.22, (maxDelta / Math.max(10, maxRate)) * 1.45);
    activeMove = { mode: "joint", startQ, endQ, t: 0, dur, onDone };
    targetJointsDeg = endQ.slice();
  }

  /**
   * True Cartesian straight-line interpolation (MovL) in 3D space + geodesic SO(3) orientation.
   */
  function moveCartesianTo(endPosM, endEulerDeg, onDone = null) {
    const fkNow = K.forwardKinematics(model, jointsDeg, true);
    const startPos = K.mat4Pos(fkNow.tcp);
    const startRot = K.mat4Rot3(fkNow.tcp);
    const endRot = K.eulerDegToRot(endEulerDeg[0], endEulerDeg[1], endEulerDeg[2]);
    const dist = K.vecLen(K.vecSub(endPosM, startPos));
    const linSpeed = Math.max(0.12, model.maxTcpSpeedMs * 0.45 * playbackSpeed);
    const dur = Math.max(0.22, (dist / linSpeed) * 1.25);
    activeMove = {
      mode: "cartesian",
      startPos,
      endPos: endPosM.slice(),
      startRot,
      endRot,
      t: 0,
      dur,
      onDone,
    };
  }

  /**
   * 3-point Cartesian circular arc (Arc) from current TCP through midPosM to endPosM.
   */
  function moveArcTo(midPosM, endPosM, endEulerDeg, onDone = null) {
    const fkNow = K.forwardKinematics(model, jointsDeg, true);
    const p0 = K.mat4Pos(fkNow.tcp);
    const p1 = midPosM.slice();
    const p2 = endPosM.slice();
    const startRot = K.mat4Rot3(fkNow.tcp);
    const endRot = K.eulerDegToRot(endEulerDeg[0], endEulerDeg[1], endEulerDeg[2]);

    // Compute circumcircle in 3D plane of (p0, p1, p2)
    const uVec = K.vecSub(p1, p0);
    const vVec = K.vecSub(p2, p0);
    const normal = K.vecCross(uVec, vVec);
    const nLen = K.vecLen(normal);
    if (nLen < 1e-5) {
      moveCartesianTo(endPosM, endEulerDeg, onDone);
      return;
    }
    const nHat = K.vecScale(normal, 1 / nLen);
    const e1 = K.vecNorm(uVec);
    const e2 = K.vecNorm(K.vecCross(nHat, e1));

    const bx = K.vecDot(uVec, e1);
    const by = 0;
    const cx = K.vecDot(vVec, e1);
    const cy = K.vecDot(vVec, e2);
    const d = 2 * (bx * cy - by * cx);
    if (Math.abs(d) < 1e-6) {
      moveCartesianTo(endPosM, endEulerDeg, onDone);
      return;
    }
    const b2 = bx * bx + by * by;
    const c2 = cx * cx + cy * cy;
    const ux = (cy * b2 - by * c2) / d;
    const uy = (bx * c2 - cx * b2) / d;
    const center = K.vecAdd(p0, K.vecAdd(K.vecScale(e1, ux), K.vecScale(e2, uy)));
    const radius = Math.hypot(ux, uy);

    let a0 = Math.atan2(-uy, -ux);
    let a1 = Math.atan2(by - uy, bx - ux);
    let a2 = Math.atan2(cy - uy, cx - ux);
    // Unwrap angles so a0 -> a1 -> a2 goes in consistent direction
    const wrapDelta = (a, ref) => {
      let x = a - ref;
      while (x <= -Math.PI) x += Math.PI * 2;
      while (x > Math.PI) x -= Math.PI * 2;
      return ref + x;
    };
    a1 = wrapDelta(a1, a0);
    a2 = wrapDelta(a2, a1);
    const arcLen = Math.abs(a2 - a0) * radius;
    const linSpeed = Math.max(0.12, model.maxTcpSpeedMs * 0.4 * playbackSpeed);
    const dur = Math.max(0.35, (arcLen / linSpeed) * 1.25);

    activeMove = {
      mode: "arc",
      center,
      radius,
      e1,
      e2,
      a0,
      a2,
      startRot,
      endRot,
      t: 0,
      dur,
      onDone,
    };
  }

  /**
   * Apply gripper opening/closing with automatic physical cube pickup & drop/stacking.
   */
  function applyGripperCommand(openVal) {
    const prevTarget = gripperTarget;
    gripperTarget = Math.max(0, Math.min(1, openVal));
    $("rngGripper").value = Math.round(gripperTarget * 100);
    $("valGripper").textContent = `${Math.round(gripperTarget * 100)}%`;
    $("btnToggleGripper").textContent = gripperTarget > 0.5 ? "Close Gripper" : "Open Gripper";

    const fkNow = K.forwardKinematics(model, jointsDeg, true);
    const tcp = K.mat4Pos(fkNow.tcp);

    if (gripperTarget < 0.45 && !heldCube) {
      // Grab closest cube within generous TCP capture envelope
      let bestCube = null;
      let bestD = Infinity;
      for (const cube of cubes) {
        if (cube.held) continue;
        const d = K.vecLen(K.vecSub(cube.pos, tcp));
        if (d < cube.size * 1.85 && d < bestD) {
          bestD = d;
          bestCube = cube;
        }
      }
      if (bestCube) {
        heldCube = bestCube;
        bestCube.held = true;
        gripperTarget = Math.min(gripperTarget, 0.22);
        logEvent(`Gripper grabbed cube #${bestCube.id + 1}.`, "ok");
      }
    } else if (gripperTarget >= 0.45 && heldCube) {
      // Release cube onto worktable or stack atop another cube directly beneath
      const c = heldCube;
      c.held = false;
      const dropX = c.pos[0];
      const dropY = c.pos[1];
      let supportZ = 0;
      for (const other of cubes) {
        if (other === c || other.held) continue;
        const horiz = Math.hypot(other.pos[0] - dropX, other.pos[1] - dropY);
        if (horiz < other.size * 0.85) {
          supportZ = Math.max(supportZ, other.pos[2] + other.size * 0.5);
        }
      }
      c.pos = [dropX, dropY, supportZ + c.size * 0.5];
      c.yaw = 0;
      const outTray = trays[1];
      c.atOutput = outTray && Math.abs(dropX - outTray.x) < outTray.w * 0.65 && Math.abs(dropY - outTray.y) < outTray.d * 0.65;
      heldCube = null;
      if (prevTarget < 0.45) cycleCount++;
      logEvent(`Gripper released cube #${c.id + 1} at (${Math.round(dropX * 1000)}, ${Math.round(dropY * 1000)}, ${Math.round(c.pos[2] * 1000)} mm).`);
    }
  }

  // --- Automated Programs ---
  function setDemoButtonsUI() {
    $("btnDemoPickPlace").classList.toggle("running", program === "pickplace");
    $("btnDemoCircle").classList.toggle("running", program === "circle");
    $("btnDemoWave").classList.toggle("running", program === "coffee");
  }

  function stopProgram(log = true) {
    if (program && log) logEvent(`Stopped program: ${program}.`);
    program = null;
    taskQueue = [];
    activeMove = null;
    waitTimer = 0;
    scriptState.paused = false;
    scriptState.singleStep = false;
    if ($("btnPauseScript")) $("btnPauseScript").textContent = "⏸ Pause";
    setDemoButtonsUI();
  }

  // --- Uploaded Code / Script Execution ---
  function logScript(msg, level = "info") {
    if (!scriptConsoleEl) return;
    const div = document.createElement("div");
    div.className = `log-entry ${level}`;
    div.textContent = msg;
    scriptConsoleEl.prepend(div);
    while (scriptConsoleEl.children.length > 80) scriptConsoleEl.removeChild(scriptConsoleEl.lastChild);
  }

  function updateScriptUI() {
    const total = scriptState.commands.length;
    const idx = Math.min(scriptState.index, total);
    $("scriptStepCounter").textContent = `${idx} / ${total}`;
    if (program === "script") {
      $("scriptExecStatus").textContent = scriptState.paused
        ? `Paused at line ${scriptState.activeLine || "-"}`
        : `Running line ${scriptState.activeLine || "-"}...`;
    }
  }

  function getNamedPointsMap() {
    const map = {};
    waypoints.forEach((wp) => {
      if (wp.name && /^[A-Za-z_]\w*$/.test(wp.name)) {
        map[wp.name] = {
          coordinate: wp.poseMm.slice(),
          joint: wp.q.slice(),
        };
      }
    });
    return map;
  }

  function compileCurrentScript(quiet = false) {
    const source = $("codeEditor").value;
    const format = $("selCodeFormat").value;
    const units = $("selCodeUnits").value;
    const res = SR.compileScript(source, {
      model,
      startJointsDeg: jointsDeg,
      format,
      units,
      filename: scriptState.filename,
      namedPoints: getNamedPointsMap(),
    });
    $("scriptFormatBadge").textContent = res.format.toUpperCase();
    scriptState.previewPoints = res.previewPoints || [];

    if (!quiet) {
      scriptConsoleEl.innerHTML = "";
    }
    res.warnings.forEach((w) => logScript(`WARN: ${w}`, "warn"));
    if (!res.ok) {
      res.errors.forEach((e) => logScript(`ERROR: ${e}`, "err"));
      $("scriptExecStatus").textContent = `Compile error: ${res.errors[0] || "syntax error"}`;
      $("scriptStepCounter").textContent = `0 / 0`;
      showToast("Script error — check console.");
      return null;
    }

    scriptState.commands = res.commands;
    scriptState.index = 0;
    scriptState.activeLine = 0;
    $("scriptExecStatus").textContent = `Compiled ${res.commands.length} steps (${res.format.toUpperCase()})`;
    $("scriptStepCounter").textContent = `0 / ${res.commands.length}`;
    if (!quiet) {
      logScript(`Compiled ${res.commands.length} instructions (${res.format.toUpperCase()}, ${units}).`, "ok");
    }
    return res;
  }

  function runCompiledScript() {
    if (eStop) { showToast("Release E-Stop first."); return; }
    stopProgram(false);
    const res = compileCurrentScript(false);
    if (!res || res.commands.length === 0) {
      if (res && res.commands.length === 0) showToast("No motion commands found in script.");
      return;
    }
    program = "script";
    scriptState.paused = false;
    scriptState.singleStep = false;
    $("btnPauseScript").textContent = "⏸ Pause";
    trail = [];
    logEvent(`Running uploaded ${res.format.toUpperCase()} script (${res.commands.length} steps).`, "ok");
    stepNextScriptCmd();
  }

  function stepNextScriptCmd() {
    if (program !== "script") return;
    if (scriptState.paused && !scriptState.singleStep) {
      updateScriptUI();
      return;
    }
    if (scriptState.index >= scriptState.commands.length) {
      if ($("chkLoopScript").checked) {
        scriptState.index = 0;
      } else {
        $("scriptExecStatus").textContent = `Finished (${scriptState.commands.length} steps)`;
        updateScriptUI();
        logScript("Program execution complete.", "ok");
        logEvent("Uploaded script completed.", "ok");
        stopProgram(false);
        return;
      }
    }

    const cmd = scriptState.commands[scriptState.index++];
    scriptState.activeLine = cmd.line || 0;
    const wasSingleStep = scriptState.singleStep;
    scriptState.singleStep = false;
    updateScriptUI();

    const afterCmd = () => {
      if (wasSingleStep) {
        scriptState.paused = true;
        $("btnPauseScript").textContent = "▶ Resume";
        updateScriptUI();
        return;
      }
      stepNextScriptCmd();
    };

    if (cmd.type === "movj" || cmd.type === "joint") {
      moveJointsTo(cmd.qDeg, null, afterCmd);
    } else if (cmd.type === "movl") {
      moveCartesianTo(cmd.posM, cmd.eulerDeg, afterCmd);
    } else if (cmd.type === "arc") {
      moveArcTo(cmd.midPosM, cmd.posM, cmd.eulerDeg, afterCmd);
    } else if (cmd.type === "wait") {
      waitTimer = Math.max(0.02, cmd.ms / 1000);
      scriptState.pendingAfterWait = afterCmd;
    } else if (cmd.type === "gripper") {
      applyGripperCommand(cmd.open);
      waitTimer = 0.22;
      scriptState.pendingAfterWait = afterCmd;
    } else if (cmd.type === "speed") {
      playbackSpeed = Math.max(0.15, Math.min(1.0, cmd.pct / 100));
      $("rngSpeed").value = Math.round(playbackSpeed * 100);
      $("valSpeed").textContent = `${Math.round(playbackSpeed * 100)}%`;
      afterCmd();
    } else if (cmd.type === "log") {
      logScript(`[L${cmd.line}] ${cmd.text}`, "info");
      afterCmd();
    } else {
      afterCmd();
    }
  }

  function handleUploadedFile(file) {
    if (!file) return;
    const reader = new FileReader();
    reader.onload = () => {
      const content = String(reader.result || "");
      scriptState.filename = file.name;
      $("uploadedFileName").textContent = file.name;
      $("selCodeFormat").value = "auto";
      $("codeEditor").value = content;
      // Switch to Script tab & Text/Upload mode automatically
      document.querySelectorAll(".rail-btn").forEach((b) => b.classList.toggle("active", b.dataset.tab === "script"));
      document.querySelectorAll(".tab-pane").forEach((p) => p.classList.toggle("active", p.id === "tab-script"));
      const panelEl = document.querySelector(".panel");
      if (panelEl) { panelEl.classList.add("wide-programming"); setTimeout(() => renderer.resize(), 200); }
      $("btnModeScript").click();
      const res = compileCurrentScript(false);
      if (res && res.ok) {
        showToast(`Loaded ${file.name} (${res.commands.length} steps). Click Compile & Run!`);
        logEvent(`Uploaded script "${file.name}" (${res.format.toUpperCase()}, ${res.commands.length} steps).`, "ok");
      }
    };
    reader.readAsText(file);
  }

  function startPickAndPlace() {
    if (eStop) { showToast("Release E-Stop first."); return; }
    stopProgram(false);
    program = "pickplace";
    setDemoButtonsUI();
    logEvent(`Started Pick & Place demo on ${model.shortName}.`, "ok");
    scheduleNextCubeTransfer();
  }

  function scheduleNextCubeTransfer() {
    if (program !== "pickplace") return;
    // Choose a cube; if all are at output, reverse direction back to feeder!
    const toOutput = cubes.some((c) => !c.atOutput);
    const candidate = cubes.find((c) => (toOutput ? !c.atOutput : c.atOutput));
    if (!candidate) return;

    const src = toOutput ? candidate.homeSlot : candidate.dropSlot;
    const dst = toOutput ? candidate.dropSlot : candidate.homeSlot;
    const hoverZ = candidate.size + 0.14;
    const pickZ = candidate.size * 0.55;
    const downEuler = [180, 0, 0];

    const seedBase = [Math.atan2(src[1], src[0]) * K.RAD2DEG, -26, -86, 112, 90, 0];
    const seedDst  = [Math.atan2(dst[1], dst[0]) * K.RAD2DEG, -26, -86, 112, 90, 0];

    const qSrcHover = K.inverseKinematics(model, [src[0], src[1], hoverZ], downEuler, seedBase).qDeg;
    const qSrcPick  = K.inverseKinematics(model, [src[0], src[1], pickZ],  downEuler, qSrcHover).qDeg;
    const qDstHover = K.inverseKinematics(model, [dst[0], dst[1], hoverZ], downEuler, seedDst).qDeg;
    const qDstDrop  = K.inverseKinematics(model, [dst[0], dst[1], pickZ],  downEuler, qDstHover).qDeg;

    taskQueue = [
      { type: "grip", val: 1.0, wait: 0.12 },
      { type: "move", q: qSrcHover, dur: 0.85 },
      { type: "move", q: qSrcPick,  dur: 0.45 },
      { type: "attach", cube: candidate, wait: 0.22 },
      { type: "move", q: qSrcHover, dur: 0.45 },
      { type: "move", q: qDstHover, dur: 0.95 },
      { type: "move", q: qDstDrop,  dur: 0.45 },
      { type: "release", cube: candidate, pos: dst.slice(), atOutput: toOutput, wait: 0.22 },
      { type: "move", q: qDstHover, dur: 0.45 },
      { type: "loop" },
    ];
    runNextTask();
  }

  let waitTimer = 0;
  function runNextTask() {
    if (program !== "pickplace") return;
    if (taskQueue.length === 0) {
      scheduleNextCubeTransfer();
      return;
    }
    const step = taskQueue.shift();
    if (step.type === "grip") {
      gripperTarget = step.val;
      waitTimer = step.wait || 0.1;
    } else if (step.type === "move") {
      moveJointsTo(step.q, step.dur, () => runNextTask());
    } else if (step.type === "attach") {
      gripperTarget = 0.22;
      heldCube = step.cube;
      step.cube.held = true;
      waitTimer = step.wait || 0.2;
    } else if (step.type === "release") {
      gripperTarget = 1.0;
      step.cube.held = false;
      step.cube.pos = step.pos.slice();
      step.cube.atOutput = step.atOutput;
      step.cube.yaw = 0;
      heldCube = null;
      cycleCount++;
      waitTimer = step.wait || 0.2;
    } else if (step.type === "loop") {
      scheduleNextCubeTransfer();
    }
  }

  function startCircleDemo() {
    if (eStop) { showToast("Release E-Stop first."); return; }
    stopProgram(false);
    program = "circle";
    programTime = 0;
    setDemoButtonsUI();
    trail = [];
    logEvent("Started Circular TCP Path (continuous IK).", "ok");
  }

  function startCoffeeDemo() {
    if (eStop) { showToast("Release E-Stop first."); return; }
    stopProgram(false);
    program = "coffee";
    programTime = 0;
    setDemoButtonsUI();
    trail = [];
    logEvent("Started Retail Coffee Pour motion demo.", "ok");
  }

  // --- Point List (Teach Points) ---
  function renderWaypoints() {
    $("wpCount").textContent = waypoints.length;
    const list = $("waypointList");
    if (waypoints.length === 0) {
      list.innerHTML = `<div class="empty-msg">No taught points yet.</div>`;
      return;
    }
    list.innerHTML = "";
    waypoints.forEach((wp, idx) => {
      const div = document.createElement("div");
      div.className = "wp-item";
      const coords = wp.posMm.map((v) => Math.round(v)).join(",");
      div.innerHTML = `
        <span class="wp-meta"><strong>${wp.name}</strong> [${coords}] mm</span>
        <span class="wp-actions">
          <button title="MovJ to point" data-goj="${idx}">MovJ</button>
          <button title="MovL to point" data-gol="${idx}">MovL</button>
          <button class="del" title="Delete" data-del="${idx}">✕</button>
        </span>
      `;
      list.appendChild(div);
    });
    list.querySelectorAll("[data-del]").forEach((btn) => {
      btn.addEventListener("click", () => {
        waypoints.splice(parseInt(btn.dataset.del, 10), 1);
        renderWaypoints();
      });
    });
    list.querySelectorAll("[data-goj]").forEach((btn) => {
      btn.addEventListener("click", () => {
        if (eStop || !robotEnabled) return;
        stopProgram(false);
        const wp = waypoints[parseInt(btn.dataset.goj, 10)];
        gripperTarget = wp.grip;
        moveJointsTo(wp.q);
      });
    });
    list.querySelectorAll("[data-gol]").forEach((btn) => {
      btn.addEventListener("click", () => {
        if (eStop || !robotEnabled) return;
        stopProgram(false);
        const wp = waypoints[parseInt(btn.dataset.gol, 10)];
        gripperTarget = wp.grip;
        moveCartesianTo(wp.poseMm.slice(0, 3).map((v) => v / 1000), wp.poseMm.slice(3));
      });
    });
  }

  function playWaypoints() {
    if (eStop) { showToast("Release E-Stop first."); return; }
    if (waypoints.length < 2) {
      showToast("Record at least 2 waypoints first.");
      return;
    }
    stopProgram(false);
    program = "waypoints";
    wpIndex = 0;
    logEvent(`Playing ${waypoints.length} waypoints.`, "ok");
    stepWaypoint();
  }

  function stepWaypoint() {
    if (program !== "waypoints") return;
    if (wpIndex >= waypoints.length) {
      if ($("chkLoopWp").checked) wpIndex = 0;
      else { stopProgram(true); return; }
    }
    const wp = waypoints[wpIndex++];
    gripperTarget = wp.grip;
    moveJointsTo(wp.q, null, () => stepWaypoint());
  }

  // --- Model Switch ---
  function switchModel(newId) {
    if (newId === modelId) return;
    stopProgram(false);
    modelId = newId;
    model = K.MODELS[modelId];
    jointsDeg = model.presetsDeg.home.slice();
    targetJointsDeg = jointsDeg.slice();
    trail = [];
    heldCube = null;
    cycleCount = 0;
    waypoints = [];
    renderWaypoints();
    buildJointSliders();
    buildIkSliders();
    renderDhTable();
    resetCubes();
    renderChess2D();
    syncIkFromCurrentTcp();
    renderer.setPresetView("iso", model.reachM);

    // Update UI badges & buttons
    document.querySelectorAll(".seg-btn").forEach((b) => {
      b.classList.toggle("active", b.dataset.model === modelId);
    });
    $("tcpMaxSpeed").textContent = model.maxTcpSpeedMs.toFixed(2);
    logEvent(`Switched to ${model.name} (${model.reachM * 1000} mm reach, ${model.payloadKg} kg payload).`, "ok");
    showToast(`Loaded ${model.name}`);
  }

  // --- E-Stop Toggle ---
  function toggleEstop() {
    eStop = !eStop;
    const btn = $("btnEstop");
    if (eStop) {
      btn.textContent = "RESET";
      btn.classList.add("engaged");
      jointVelDeg = [0, 0, 0, 0, 0, 0];
      logEvent("E-STOP engaged! Motion halted.", "err");
      showToast("Emergency Stop engaged — click RESET or press Space.");
    } else {
      btn.textContent = "E-STOP";
      btn.classList.remove("engaged");
      logEvent("E-Stop reset. Ready.", "ok");
      showToast("E-Stop released.");
    }
  }

  // --- Event Wiring ---
  function wireUI() {
    // Model switch
    $("btnNova2").addEventListener("click", () => switchModel("nova2"));
    $("btnNova5").addEventListener("click", () => switchModel("nova5"));

    // Offline App Download
    if ($("btnDownloadOffline")) {
      $("btnDownloadOffline").addEventListener("click", async () => {
        try {
          const resp = await fetch("dobot-studio-nova-offline.html");
          if (!resp.ok) throw new Error("HTTP " + resp.status);
          const text = await resp.text();
          const blob = new Blob([text], { type: "application/octet-stream" });
          const url = URL.createObjectURL(blob);
          const a = document.createElement("a");
          a.href = url;
          a.download = "Cobot-Studio-Nova-Offline.html";
          document.body.appendChild(a);
          a.click();
          a.remove();
          setTimeout(() => URL.revokeObjectURL(url), 1000);
          showToast("Downloaded Cobot-Studio-Nova-Offline.html");
        } catch (err) {
          showToast("Open http://localhost:8765/dobot-studio-nova-offline.html or double-click dobot-studio-nova-offline.html on disk.", 4000);
        }
      });
    }

    // E-Stop, Home & Robot Enable
    $("btnEstop").addEventListener("click", toggleEstop);
    $("btnClearCollision").addEventListener("click", () => {
      if (eStop) toggleEstop();
      stopProgram(false);
      blockedCollision = null;
      jointsDeg = model.presetsDeg.home.slice();
      targetJointsDeg = jointsDeg.slice();
      syncJointSlidersUI();
      logEvent("Moved to Home and cleared faults.", "ok");
    });
    $("btnEnableRobot").addEventListener("click", () => {
      robotEnabled = !robotEnabled;
      const btn = $("btnEnableRobot");
      btn.classList.toggle("enabled", robotEnabled);
      $("enableBtnText").textContent = robotEnabled ? "Robot Enabled" : "Robot Disabled";
      $("robotEnableLabel").textContent = robotEnabled ? "Enabled" : "Disabled";
      if (!robotEnabled) {
        stopProgram(false);
        continuousJog = null;
        logEvent("Robot servo disabled.", "warn");
      } else {
        logEvent("Robot servo enabled.", "ok");
      }
    });

    // Top Module Navigation
    const panelEl = document.querySelector(".panel");
    document.querySelectorAll(".rail-btn").forEach((btn) => {
      btn.addEventListener("click", () => {
        document.querySelectorAll(".rail-btn").forEach((b) => b.classList.remove("active"));
        document.querySelectorAll(".tab-pane").forEach((p) => p.classList.remove("active"));
        btn.classList.add("active");
        $(`tab-${btn.dataset.tab}`).classList.add("active");
        if (panelEl) {
          panelEl.classList.toggle("wide-programming", btn.dataset.tab === "script");
          setTimeout(() => renderer.resize(), 200);
        }
      });
    });

    // Step / Continuous Jog Selector
    document.querySelectorAll(".step-btn").forEach((btn) => {
      btn.addEventListener("click", () => {
        document.querySelectorAll(".step-btn").forEach((b) => b.classList.remove("active"));
        btn.classList.add("active");
        jogStep = parseFloat(btn.dataset.step) || 0;
        $("jogStepBadge").textContent = jogStep === 0 ? "Continuous" : `Step ${jogStep}`;
      });
    });

    // Control mode FK/IK
    document.querySelectorAll(".mode-btn").forEach((btn) => {
      btn.addEventListener("click", () => {
        ctrlMode = btn.dataset.ctrl;
        document.querySelectorAll(".mode-btn").forEach((b) => b.classList.remove("active"));
        btn.classList.add("active");
        $("fkControls").classList.toggle("hidden", ctrlMode !== "fk");
        $("ikControls").classList.toggle("hidden", ctrlMode !== "ik");
        canvas.classList.toggle("ik-pick-cursor", ctrlMode === "ik");
        if (ctrlMode === "ik") syncIkFromCurrentTcp();
      });
    });

    $("btnZeroJoints").addEventListener("click", () => {
      if (eStop) return;
      stopProgram(false);
      moveJointsTo([0, 0, 0, 0, 0, 0]);
      logEvent("Moving to zero candle pose.");
    });

    $("btnSyncIK").addEventListener("click", syncIkFromCurrentTcp);
    $("btnSolveIK").addEventListener("click", () => commandIkMove(true));

    // Gripper & Speed
    $("rngGripper").addEventListener("input", (e) => {
      applyGripperCommand(parseFloat(e.target.value) / 100);
    });
    $("btnToggleGripper").addEventListener("click", () => {
      applyGripperCommand(gripperTarget > 0.5 ? 0.0 : 1.0);
    });

    // Blockly vs Script Programming Mode Switch
    const setProgMode = (mode) => {
      $("btnModeBlockly").classList.toggle("active", mode === "blockly");
      $("btnModeScript").classList.toggle("active", mode === "script");
      $("blocklyPane").classList.toggle("hidden", mode !== "blockly");
      $("scriptPane").classList.toggle("hidden", mode !== "script");
      $("scriptFormatBadge").textContent = mode === "blockly" ? "BLOCKLY" : SR.detectFormat($("codeEditor").value, scriptState.filename).toUpperCase();
      if (mode === "blockly" && blocklyWs) {
        blocklyWs.renderWorkspace();
      }
    };
    $("btnModeBlockly").addEventListener("click", () => setProgMode("blockly"));
    $("btnModeScript").addEventListener("click", () => setProgMode("script"));

    // Blockly Controls
    document.querySelectorAll(".blk-cat").forEach((btn) => {
      btn.addEventListener("click", () => {
        document.querySelectorAll(".blk-cat").forEach((b) => b.classList.remove("active"));
        btn.classList.add("active");
        if (blocklyWs) blocklyWs.setCategory(btn.dataset.cat);
      });
    });
    $("selBlocklyTemplate").addEventListener("change", (e) => {
      if (blocklyWs) blocklyWs.loadTemplate(e.target.value);
    });
    $("btnBlocklyClear").addEventListener("click", () => {
      if (blocklyWs) blocklyWs.clear();
    });
    $("btnSaveLua").addEventListener("click", () => {
      const code = (!$("blocklyPane").classList.contains("hidden") && blocklyWs)
        ? blocklyWs.getCode()
        : $("codeEditor").value;
      const blob = new Blob([code], { type: "text/plain;charset=utf-8" });
      const a = document.createElement("a");
      a.href = URL.createObjectURL(blob);
      a.download = scriptState.filename || "scr0.lua";
      a.click();
      URL.revokeObjectURL(a.href);
      showToast(`Saved ${a.download}`);
    });
    $("btnBlocklyToScript").addEventListener("click", () => {
      if (!blocklyWs) return;
      $("codeEditor").value = blocklyWs.getCode();
      scriptState.filename = "scr0.lua";
      $("uploadedFileName").textContent = "scr0.lua";
      $("selCodeFormat").value = "lua";
      setProgMode("script");
      compileCurrentScript(false);
      showToast("Exported Blockly program to scr0.lua editor.");
    });
    $("btnRunBlockly").addEventListener("click", () => {
      if (!blocklyWs) return;
      $("codeEditor").value = blocklyWs.getCode();
      $("selCodeFormat").value = "lua";
      $("chkLoopScript").checked = $("chkLoopBlockly").checked;
      $("blocklyStatus").textContent = "Running...";
      runCompiledScript();
    });
    $("btnPauseBlockly").addEventListener("click", () => {
      $("btnPauseScript").click();
      $("blocklyStatus").textContent = scriptState.paused ? "Paused" : "Running...";
    });
    $("btnStopBlockly").addEventListener("click", () => {
      $("btnStopScript").click();
      $("blocklyStatus").textContent = "Stopped";
    });

    // Code Upload & Script Runner
    const dropzone = $("codeDropzone");
    const fileInput = $("fileCodeInput");
    $("btnUploadCode").addEventListener("click", () => fileInput.click());
    fileInput.addEventListener("change", (e) => {
      if (e.target.files && e.target.files[0]) handleUploadedFile(e.target.files[0]);
      fileInput.value = "";
    });

    [dropzone, canvas].forEach((el) => {
      el.addEventListener("dragover", (e) => {
        e.preventDefault();
        dropzone.classList.add("dragover");
      });
      el.addEventListener("dragleave", () => dropzone.classList.remove("dragover"));
      el.addEventListener("drop", (e) => {
        e.preventDefault();
        dropzone.classList.remove("dragover");
        if (e.dataTransfer && e.dataTransfer.files && e.dataTransfer.files[0]) {
          handleUploadedFile(e.dataTransfer.files[0]);
        }
      });
    });

    $("selCodeExample").addEventListener("change", (e) => {
      const key = e.target.value;
      if (SR.EXAMPLES[key]) {
        $("codeEditor").value = SR.EXAMPLES[key];
        scriptState.filename = key.includes("lua") ? "example.lua" : key.includes("gcode") ? "example.gcode" : key.includes("json") ? "example.json" : key.includes("dsl") ? "example.txt" : "example.py";
        $("uploadedFileName").textContent = scriptState.filename;
        $("selCodeFormat").value = "auto";
        compileCurrentScript(false);
      }
    });

    $("selCodeFormat").addEventListener("change", () => compileCurrentScript(true));
    $("selCodeUnits").addEventListener("change", () => compileCurrentScript(true));

    $("codeEditor").addEventListener("keydown", (e) => {
      if (e.key === "Tab") {
        e.preventDefault();
        const el = e.target;
        const start = el.selectionStart;
        const end = el.selectionEnd;
        el.value = el.value.slice(0, start) + "    " + el.value.slice(end);
        el.selectionStart = el.selectionEnd = start + 4;
      }
    });

    $("btnCompileOnly").addEventListener("click", () => compileCurrentScript(false));
    $("btnRunScript").addEventListener("click", runCompiledScript);
    $("btnPauseScript").addEventListener("click", () => {
      if (program !== "script") return;
      scriptState.paused = !scriptState.paused;
      $("btnPauseScript").textContent = scriptState.paused ? "▶ Resume" : "⏸ Pause";
      updateScriptUI();
      if (!scriptState.paused && !activeMove && waitTimer <= 0) {
        stepNextScriptCmd();
      }
    });
    $("btnStepScript").addEventListener("click", () => {
      if (eStop) { showToast("Release E-Stop first."); return; }
      if (program !== "script") {
        const res = compileCurrentScript(false);
        if (!res || res.commands.length === 0) return;
        program = "script";
      }
      if (activeMove || waitTimer > 0) return;
      scriptState.paused = true;
      scriptState.singleStep = true;
      stepNextScriptCmd();
    });
    $("btnStopScript").addEventListener("click", () => {
      stopProgram(true);
      $("scriptExecStatus").textContent = "Stopped";
    });
    $("btnClearScriptConsole").addEventListener("click", () => { scriptConsoleEl.innerHTML = ""; });

    $("rngSpeed").addEventListener("input", (e) => {
      playbackSpeed = parseFloat(e.target.value) / 100;
      $("valSpeed").textContent = `${e.target.value}%`;
      $("topSpeedVal").textContent = `${e.target.value}%`;
    });

    // Quick Poses
    document.querySelectorAll("[data-pose]").forEach((btn) => {
      btn.addEventListener("click", () => {
        if (eStop || !robotEnabled) { showToast("Robot disabled or E-Stop active."); return; }
        stopProgram(false);
        const pose = model.presetsDeg[btn.dataset.pose];
        if (pose) {
          moveJointsTo(pose);
          logEvent(`Moving to preset: ${btn.textContent}.`);
        }
      });
    });

    // Chess vs Cobot Controls
    if ($("btnStartChess")) {
      $("btnStartChess").addEventListener("click", startChessGame);
    }
    if ($("btnResetChess")) {
      $("btnResetChess").addEventListener("click", startChessGame);
    }
    if ($("btnCamVision")) {
      $("btnCamVision").addEventListener("click", toggleCamVision);
    }
    if ($("btnLockBoard")) {
      $("btnLockBoard").addEventListener("click", lockCamVisionBoard);
    }
    if ($("btnRotateCam")) {
      $("btnRotateCam").addEventListener("click", () => {
        if (!chessVision) return;
        const deg = chessVision.rotate();
        if ($("camVisionBadge")) $("camVisionBadge").textContent = "ALIGN";
        if ($("camVisionStatus")) $("camVisionStatus").textContent = `Rotated ${deg}°. Align a8–h1 & click 🎯 Lock Board.`;
      });
    }

    // Programs
    $("btnDemoPickPlace").addEventListener("click", startPickAndPlace);
    $("btnDemoCircle").addEventListener("click", startCircleDemo);
    $("btnDemoWave").addEventListener("click", startCoffeeDemo);
    $("btnStopProgram").addEventListener("click", () => stopProgram(true));
    $("btnResetCubes").addEventListener("click", resetCubes);

    $("btnRecordWp").addEventListener("click", () => {
      const fk = K.forwardKinematics(model, jointsDeg, true);
      const posMm = K.mat4Pos(fk.tcp).map((v) => v * 1000);
      const eulDeg = K.mat4ToEulerDeg(fk.tcp);
      const rawName = ($("txtPointName").value || "").trim().replace(/\s+/g, "_");
      const name = rawName || `P${waypoints.length + 1}`;
      $("txtPointName").value = "";
      waypoints.push({ name, q: jointsDeg.slice(), posMm, poseMm: [...posMm, ...eulDeg], grip: gripperTarget });
      renderWaypoints();
      logEvent(`Obtained point ${name} [${posMm.map((v) => Math.round(v)).join(", ")}] mm.`, "ok");
    });
    $("btnClearWp").addEventListener("click", () => {
      waypoints = [];
      renderWaypoints();
    });
    $("btnPlayWp").addEventListener("click", playWaypoints);

    // HRC Safety controls
    $("chkCollision").addEventListener("change", (e) => {
      collisionEnabled = e.target.checked;
      logEvent(`3D collision detection ${collisionEnabled ? "enabled" : "disabled"}.`);
    });
    $("chkSafetyZones").addEventListener("change", (e) => { renderer.options.showSafetyZones = e.target.checked; });
    $("chkObstacle").addEventListener("change", (e) => {
      obstacle.enabled = e.target.checked;
      logEvent(`Virtual obstacle proxy ${obstacle.enabled ? "enabled" : "disabled"}.`);
    });
    $("rngObsX").addEventListener("input", (e) => {
      obstacle.pos[0] = parseFloat(e.target.value) / 1000;
      $("valObsX").textContent = `${e.target.value} mm`;
    });
    $("rngObsY").addEventListener("input", (e) => {
      obstacle.pos[1] = parseFloat(e.target.value) / 1000;
      $("valObsY").textContent = `${e.target.value} mm`;
    });
    $("rngObsZ").addEventListener("input", (e) => {
      obstacle.pos[2] = parseFloat(e.target.value) / 1000;
      $("valObsZ").textContent = `${e.target.value} mm`;
    });
    $("rngWarnDist").addEventListener("input", (e) => {
      obstacle.warnDistM = parseFloat(e.target.value) / 1000;
      $("valWarnDist").textContent = `${e.target.value} mm`;
    });
    $("rngStopDist").addEventListener("input", (e) => {
      obstacle.stopDistM = parseFloat(e.target.value) / 1000;
      $("valStopDist").textContent = `${e.target.value} mm`;
    });

    // Drag-to-Teach toggle
    $("btnDragTeach").addEventListener("click", () => {
      dragTeachMode = !dragTeachMode;
      $("btnDragTeach").classList.toggle("active", dragTeachMode);
      canvas.classList.toggle("ik-pick-cursor", dragTeachMode || ctrlMode === "ik");
      showToast(dragTeachMode ? "Drag Teach ON — drag on 3D view to move cobot TCP" : "Drag Teach OFF (Orbit camera)");
    });

    // Stereoscopic VR 3D, Live AR Camera & Fullscreen toggles
    $("btnVrMode").addEventListener("click", () => {
      renderer.options.vrMode = !renderer.options.vrMode;
      $("btnVrMode").classList.toggle("active", renderer.options.vrMode);
      showToast(renderer.options.vrMode ? "Stereoscopic VR 3D ON (Side-by-Side, 64mm IPD)" : "Standard 3D View");
    });

    let arCamStream = null;
    async function toggleArCamera() {
      const btn = $("btnArCam");
      const video = $("camFeed");
      const vp = document.querySelector(".viewport-wrap");
      if (arCamStream) {
        arCamStream.getTracks().forEach((t) => t.stop());
        arCamStream = null;
        if (video) { video.srcObject = null; video.hidden = true; }
        if (vp) vp.classList.remove("ar-cam");
        if (btn) btn.classList.remove("active");
        showToast("Camera OFF");
        return;
      }
      if (!navigator.mediaDevices || !navigator.mediaDevices.getUserMedia) {
        showToast("Camera API unavailable (use HTTPS or localhost).", "err");
        return;
      }
      try {
        try {
          arCamStream = await navigator.mediaDevices.getUserMedia({
            video: { facingMode: { ideal: "environment" } },
            audio: false,
          });
        } catch (_) {
          arCamStream = await navigator.mediaDevices.getUserMedia({ video: true, audio: false });
        }
        if (video) {
          video.srcObject = arCamStream;
          video.hidden = false;
          await video.play().catch(() => {});
        }
        if (vp) vp.classList.add("ar-cam");
        if (btn) btn.classList.add("active");
        logEvent("Live AR Camera passthrough enabled.", "ok");
        showToast("Camera ON (AR Passthrough)");
      } catch (err) {
        showToast(`Camera permission denied or unavailable: ${err.message || err}`, "err");
        logEvent(`Camera error: ${err.message || err}`, "warn");
      }
    }
    if ($("btnArCam")) {
      $("btnArCam").addEventListener("click", toggleArCamera);
    }

    $("btnFullscreen").addEventListener("click", () => {
      const vp = document.querySelector(".viewport-wrap");
      if (!document.fullscreenElement && vp && vp.requestFullscreen) {
        vp.requestFullscreen().catch(() => {});
      } else if (document.fullscreenElement && document.exitFullscreen) {
        document.exitFullscreen().catch(() => {});
      }
    });
    window.addEventListener("deviceorientation", (e) => {
      if (!renderer.options.vrMode || e.alpha == null || e.beta == null) return;
      renderer.camera.az = -e.alpha * K.DEG2RAD;
      renderer.camera.el = Math.max(0.08, Math.min(1.45, (e.beta - 20) * K.DEG2RAD));
    });

    // Camera bar
    document.querySelectorAll(".cam-btn").forEach((btn) => {
      btn.addEventListener("click", () => {
        document.querySelectorAll(".cam-btn").forEach((b) => b.classList.remove("active"));
        btn.classList.add("active");
        renderer.setPresetView(btn.dataset.cam, model.reachM);
      });
    });
    $("chkGrid").addEventListener("change", (e) => { renderer.options.showGrid = e.target.checked; });
    $("chkTrail").addEventListener("change", (e) => { renderer.options.showTrail = e.target.checked; });
    $("chkFrames").addEventListener("change", (e) => { renderer.options.showFrames = e.target.checked; });
    $("chkDome").addEventListener("change", (e) => { renderer.options.showDome = e.target.checked; });
    $("btnClearLog").addEventListener("click", () => { eventLogEl.innerHTML = ""; });

    // Canvas pointer controls (Orbit / Pan / Zoom / Click table in IK mode)
    canvas.addEventListener("contextmenu", (e) => e.preventDefault());
    canvas.addEventListener("pointerdown", (e) => {
      dragging = true;
      dragMoved = false;
      panMode = e.button === 2 || e.shiftKey;
      lastPtr = { x: e.clientX, y: e.clientY };
      if (dragTeachMode && e.button === 0 && !e.shiftKey) {
        const fkNow = K.forwardKinematics(model, jointsDeg, true);
        dragTeachPlaneZ = Math.max(0.03, K.mat4Pos(fkNow.tcp)[2]);
        stopProgram(false);
        activeMove = null;
      }
      canvas.setPointerCapture(e.pointerId);
    });
    canvas.addEventListener("pointermove", (e) => {
      if (!dragging) return;
      const dx = e.clientX - lastPtr.x;
      const dy = e.clientY - lastPtr.y;
      if (Math.hypot(dx, dy) > 2) dragMoved = true;
      lastPtr = { x: e.clientX, y: e.clientY };
      if (dragTeachMode && !panMode) {
        if (eStop || !robotEnabled) return;
        const rect = canvas.getBoundingClientRect();
        const hit = renderer.screenToPlane(e.clientX - rect.left, e.clientY - rect.top, dragTeachPlaneZ);
        if (hit && Math.hypot(hit[0], hit[1]) < model.reachM * 1.1) {
          const fkNow = K.forwardKinematics(model, jointsDeg, true);
          const curEul = K.mat4ToEulerDeg(fkNow.tcp);
          const res = K.inverseKinematics(model, [hit[0], hit[1], dragTeachPlaneZ], curEul, jointsDeg, { maxIter: 40 });
          tryApplyJoints(res.qDeg, true);
          syncJointSlidersUI();
        }
      } else if (panMode) {
        const basis = renderer.getCameraBasis();
        const scale = renderer.camera.dist * 0.0012;
        renderer.camera.target = [
          renderer.camera.target[0] - (basis.right[0] * dx - basis.up[0] * dy) * scale,
          renderer.camera.target[1] - (basis.right[1] * dx - basis.up[1] * dy) * scale,
          renderer.camera.target[2] - (basis.right[2] * dx - basis.up[2] * dy) * scale,
        ];
      } else {
        renderer.camera.az -= dx * 0.007;
        renderer.camera.el = Math.max(0.05, Math.min(1.52, renderer.camera.el + dy * 0.007));
      }
    });
    canvas.addEventListener("pointerup", (e) => {
      dragging = false;
      canvas.releasePointerCapture(e.pointerId);
      if (!dragMoved && !dragTeachMode && e.button === 0) {
        if (chessState.active) {
          const rect = canvas.getBoundingClientRect();
          const hit = renderer.screenToPlane(e.clientX - rect.left, e.clientY - rect.top, 0.004);
          if (hit) {
            const { sqSizeM, center } = getChessBoardMetrics();
            const r = Math.floor((hit[0] - center[0]) / sqSizeM + 4);
            const c = Math.floor((hit[1] - center[1]) / sqSizeM + 4);
            if (r >= 0 && r < 8 && c >= 0 && c < 8) {
              handleChessSquareClick(r, c);
              return;
            }
          }
        }
        if (ctrlMode === "ik") {
          const rect = canvas.getBoundingClientRect();
          const hit = renderer.screenToPlane(e.clientX - rect.left, e.clientY - rect.top, 0.14);
          if (hit && Math.hypot(hit[0], hit[1]) < model.reachM * 1.15) {
            ikTarget.pos = [hit[0], hit[1], Math.max(0.08, parseFloat(ikInputEls.z.value) / 1000)];
            ikTarget.eulerDeg = [180, 0, 0];
            updateIkUI();
            commandIkMove(true);
          }
        }
      }
    });
    canvas.addEventListener("wheel", (e) => {
      e.preventDefault();
      renderer.camera.dist = Math.max(0.45, Math.min(4.2, renderer.camera.dist * (1 + e.deltaY * 0.001)));
    }, { passive: false });

    // Keyboard shortcuts
    window.addEventListener("keydown", (e) => {
      if (e.target.tagName === "INPUT" || e.target.tagName === "TEXTAREA" || e.target.tagName === "SELECT") return;
      if (e.code === "Space") { e.preventDefault(); toggleEstop(); }
      else if (e.key.toLowerCase() === "h") { stopProgram(false); moveJointsTo(model.presetsDeg.home); }
      else if (e.key.toLowerCase() === "r") { renderer.setPresetView("iso", model.reachM); }
      else if (e.key.toLowerCase() === "p") { startPickAndPlace(); }
    });

    window.addEventListener("resize", () => renderer.resize());
  }

  // --- Main Loop ---
  let lastTime = performance.now();
  let lastSafetyLevel = "ok";

  function tick(now) {
    const dt = Math.min(0.05, (now - lastTime) / 1000);
    lastTime = now;

    // 1. Evaluate current FK, 3D collisions & HRC obstacle safety distance
    let fk = K.forwardKinematics(model, jointsDeg, true);
    const liveCol = collisionEnabled
      ? K.detectCollisions(model, fk, { obstacle })
      : { collided: false, type: "none", collidingLinks: [], contactPoint: null, minClearanceM: Infinity, message: "Disabled" };
    if (blockedCollision && (!collisionEnabled || liveCol.minClearanceM > 0.004)) {
      blockedCollision = null;
    }
    collisionState = liveCol.collided ? liveCol : (blockedCollision || liveCol);

    if (liveCol.collided && !lastCollided) {
      logEvent(liveCol.message, "err");
      showToast(liveCol.message, 3200);
      activeMove = null;
      continuousJog = null;
      if (program) stopProgram(false);
    } else if (!liveCol.collided && lastCollided) {
      logEvent("Collision cleared.", "ok");
    }
    lastCollided = liveCol.collided;

    if (obstacle.enabled) {
      const dInfo = K.computeMinObstacleDistance(model, fk, obstacle.pos);
      let level = "ok";
      let scale = 1.0;
      if (dInfo.distanceM <= obstacle.stopDistM) {
        level = "stop";
        scale = 0.0;
      } else if (dInfo.distanceM <= obstacle.warnDistM) {
        level = "warn";
        scale = 0.25;
      }
      safetyInfo = { distanceM: dInfo.distanceM, closestLinkIdx: dInfo.closestLinkIdx, level, scale };
    } else {
      safetyInfo = { distanceM: Infinity, closestLinkIdx: -1, level: "ok", scale: 1.0 };
    }

    if (safetyInfo.level !== lastSafetyLevel) {
      if (safetyInfo.level === "stop") {
        logEvent(`HRC PROTECTIVE STOP: obstacle at ${Math.round(safetyInfo.distanceM * 1000)} mm!`, "err");
      } else if (safetyInfo.level === "warn") {
        logEvent(`HRC REDUCED SPEED (25%): obstacle at ${Math.round(safetyInfo.distanceM * 1000)} mm.`, "warn");
      } else {
        logEvent("HRC zone cleared — full speed restored.", "ok");
      }
      lastSafetyLevel = safetyInfo.level;
    }

    const effScale = (eStop || !robotEnabled) ? 0 : safetyInfo.scale;
    const effDt = dt * effScale;
    const prevQ = jointsDeg.slice();

    // Continuous hold-to-jog handling
    if (effDt > 0 && continuousJog && !activeMove && !program) {
      if (continuousJog.axisType === "joint") {
        const i = continuousJog.index;
        const [lo, hi] = model.limitsDeg[i];
        const rate = model.maxJointSpeedDeg * 0.45 * playbackSpeed;
        const cand = jointsDeg.slice();
        cand[i] = Math.max(lo, Math.min(hi, cand[i] + continuousJog.dir * rate * effDt));
        tryApplyJoints(cand, true);
      } else {
        const key = continuousJog.index;
        const isRot = key.startsWith("r");
        const rate = (isRot ? 45 : 140) * playbackSpeed;
        const cur = parseFloat(ikInputEls[key].value);
        const min = parseFloat(ikInputEls[key].min);
        const max = parseFloat(ikInputEls[key].max);
        ikInputEls[key].value = Math.max(min, Math.min(max, cur + continuousJog.dir * rate * effDt));
        readIkTargetFromUI();
        const res = K.inverseKinematics(model, ikTarget.pos, ikTarget.eulerDeg, jointsDeg, { maxIter: 40 });
        tryApplyJoints(res.qDeg, true);
      }
    }

    // 2. Step motion controller
    const scriptHeldPaused = program === "script" && scriptState.paused && !scriptState.singleStep;
    if (effDt > 0 && !scriptHeldPaused) {
      if (waitTimer > 0) {
        waitTimer -= effDt;
        if (waitTimer <= 0) {
          if (program === "pickplace") runNextTask();
          else if (program === "chess") stepChessQueue();
          else if (program === "script" && scriptState.pendingAfterWait) {
            const fn = scriptState.pendingAfterWait;
            scriptState.pendingAfterWait = null;
            fn();
          }
        }
      } else if (activeMove) {
        activeMove.t += effDt;
        const u = Math.min(1, activeMove.t / activeMove.dur);
        const s = smoothstep(u);

        let nextQ = null;
        if (activeMove.mode === "cartesian") {
          const p = [
            activeMove.startPos[0] + (activeMove.endPos[0] - activeMove.startPos[0]) * s,
            activeMove.startPos[1] + (activeMove.endPos[1] - activeMove.startPos[1]) * s,
            activeMove.startPos[2] + (activeMove.endPos[2] - activeMove.startPos[2]) * s,
          ];
          const R = K.interpolateRot3(activeMove.startRot, activeMove.endRot, s);
          const eul = K.rot3ToEulerDeg(R);
          const res = K.inverseKinematics(model, p, eul, jointsDeg, { maxIter: 45 });
          nextQ = res.qDeg;
        } else if (activeMove.mode === "arc") {
          const ang = activeMove.a0 + (activeMove.a2 - activeMove.a0) * s;
          const p = K.vecAdd(
            activeMove.center,
            K.vecAdd(
              K.vecScale(activeMove.e1, activeMove.radius * Math.cos(ang)),
              K.vecScale(activeMove.e2, activeMove.radius * Math.sin(ang))
            )
          );
          const R = K.interpolateRot3(activeMove.startRot, activeMove.endRot, s);
          const eul = K.rot3ToEulerDeg(R);
          const res = K.inverseKinematics(model, p, eul, jointsDeg, { maxIter: 45 });
          nextQ = res.qDeg;
        } else {
          nextQ = activeMove.startQ.map((v, i) => v + (activeMove.endQ[i] - v) * s);
        }

        const applied = tryApplyJoints(nextQ, true);
        if (applied && u >= 1) {
          const doneCb = activeMove.onDone;
          activeMove = null;
          if (doneCb) doneCb();
        }
      } else if (program === "circle") {
        programTime += effDt * playbackSpeed;
        const cx = model.reachM * 0.44;
        const r = model.reachM * 0.19;
        const cz = model.id === "nova2" ? 0.24 : 0.34;
        const ang = programTime * 1.15;
        const target = [cx + Math.cos(ang) * r, Math.sin(ang) * r, cz + Math.sin(ang * 2) * 0.025];
        const res = K.inverseKinematics(model, target, [180, 0, 0], jointsDeg, { maxIter: 45 });
        const cand = jointsDeg.map((v, i) => v + (res.qDeg[i] - v) * 0.45);
        tryApplyJoints(cand, true);
      } else if (program === "coffee") {
        programTime += effDt * playbackSpeed;
        const ph = programTime * 0.9;
        const cx = model.reachM * 0.46;
        const cy = Math.sin(ph) * model.reachM * 0.24;
        const cz = (model.id === "nova2" ? 0.28 : 0.38) + Math.cos(ph * 2) * 0.06;
        const tilt = Math.sin(ph * 1.5) * 28;
        const res = K.inverseKinematics(model, [cx, cy, cz], [180 - tilt, 10, Math.sin(ph) * 20], jointsDeg, { maxIter: 50 });
        const cand = jointsDeg.map((v, i) => v + (res.qDeg[i] - v) * 0.38);
        tryApplyJoints(cand, true);
      }

      // Smooth gripper opening
      gripperOpen += (gripperTarget - gripperOpen) * Math.min(1, dt * 8);
    }

    // Recompute FK after step
    fk = K.forwardKinematics(model, jointsDeg, true);
    const tcpPos = K.mat4Pos(fk.tcp);
    const tcpEuler = K.mat4ToEulerDeg(fk.tcp);

    // Update held cube or chess piece position in TCP frame
    if (heldCube) {
      heldCube.pos = K.transformPoint(fk.tcp, [0, 0, 0.008]);
      heldCube.yaw = Math.atan2(fk.tcp[4], fk.tcp[0]);
    }
    if (chessState.heldPiece) {
      chessState.heldPiecePos = K.transformPoint(fk.tcp, [0, 0, 0.006]);
    }
    if (chessState.active && chessState.endMood && chessState.particles.length > 0) {
      for (const p of chessState.particles) {
        if (p.g) {
          // Blaster paper confetti with gravity & air flutter
          p.vy += p.g * dt;
          p.vx *= (1 - 0.65 * dt);
          p.x += p.vx * dt;
          p.y += p.vy * dt;
          p.rot += p.vrot * dt;
          p.wobble = (p.wobble || 0) + dt * 8;
          if (p.y > 1.08) {
            p.y = -0.04;
            p.x = Math.random();
            p.vy = 0.18 + Math.random() * 0.18;
            p.vx = (Math.random() - 0.5) * 0.12;
            p.g = 0.04;
          }
        } else {
          p.x += p.vx * dt;
          p.y += p.vy * dt;
          p.rot += p.vrot * dt;
          if (p.y > 1.05) { p.y = -0.05; p.x = Math.random(); }
          if (p.x < 0) p.x += 1;
          if (p.x > 1) p.x -= 1;
        }
      }
    }

    // Joint velocities & TCP speed
    if (dt > 1e-4) {
      for (let i = 0; i < 6; i++) {
        const inst = Math.abs(jointsDeg[i] - prevQ[i]) / dt;
        jointVelDeg[i] = jointVelDeg[i] * 0.72 + inst * 0.28;
      }
      if (prevTcpPos) {
        const spd = K.vecLen(K.vecSub(tcpPos, prevTcpPos)) / dt;
        tcpSpeedMs = tcpSpeedMs * 0.75 + spd * 0.25;
      }
    }
    prevTcpPos = tcpPos.slice();

    // Update trail when moving noticeably
    if (trail.length === 0 || K.vecLen(K.vecSub(tcpPos, trail[trail.length - 1])) > 0.006) {
      trail.push(tcpPos.slice());
      if (trail.length > MAX_TRAIL) trail.shift();
    }

    // 3. Determine LED Halo Ring Color & Status Pill
    let ledColor = "#00c2d1"; // Nova Cyan (idle/ready)
    let pillClass = "status-idle";
    let pillLabel = "READY";
    if (eStop) {
      ledColor = "#ef4444"; pillClass = "status-stop"; pillLabel = "E-STOP";
    } else if (collisionState.collided) {
      ledColor = "#ef4444"; pillClass = "status-stop"; pillLabel = "COLLISION";
    } else if (!robotEnabled) {
      ledColor = "#64748b"; pillClass = "status-idle"; pillLabel = "DISABLED";
    } else if (safetyInfo.level === "stop") {
      ledColor = "#ef4444"; pillClass = "status-stop"; pillLabel = "HRC STOP";
    } else if (safetyInfo.level === "warn") {
      ledColor = "#f59e0b"; pillClass = "status-warn"; pillLabel = "REDUCED";
    } else if (program || activeMove) {
      ledColor = "#10b981"; pillClass = "status-run"; pillLabel = program ? program.toUpperCase() : "MOVING";
    }

    const statusPill = $("statusPill");
    if (statusPill.className !== `status-pill ${pillClass}`) {
      statusPill.className = `status-pill ${pillClass}`;
    }
    $("statusText").textContent = pillLabel;
    $("headerLedDot").style.background = ledColor;
    $("headerLedDot").style.boxShadow = `0 0 14px ${ledColor}`;

    // 4. Update HUD Telemetry & Sliders
    $("tcpX").textContent = (tcpPos[0] * 1000).toFixed(1);
    $("tcpY").textContent = (tcpPos[1] * 1000).toFixed(1);
    $("tcpZ").textContent = (tcpPos[2] * 1000).toFixed(1);
    $("tcpRx").textContent = tcpEuler[0].toFixed(1);
    $("tcpRy").textContent = tcpEuler[1].toFixed(1);
    $("tcpRz").textContent = tcpEuler[2].toFixed(1);
    $("tcpSpeed").textContent = tcpSpeedMs.toFixed(2);
    $("speedScalePct").textContent = `${Math.round(effScale * 100)}%`;
    $("minObstacleDist").textContent = obstacle.enabled ? `${Math.round(safetyInfo.distanceM * 1000)} mm` : "—";
    const colBadge = $("collisionBadge");
    if (colBadge) {
      colBadge.textContent = collisionState.collided ? collisionState.type.toUpperCase() : "OK";
      colBadge.style.color = collisionState.collided ? "#fca5a5" : "#6ee7b7";
    }
    $("cycleCount").textContent = cycleCount;

    if (activeMove || program) syncJointSlidersUI();

    for (let i = 0; i < 6; i++) {
      const barJ = $(`barJ${i}`);
      if (barJ) barJ.textContent = jointsDeg[i].toFixed(1);
      const pct = Math.min(100, (jointVelDeg[i] / model.maxJointSpeedDeg) * 100);
      velFillEls[i].style.width = `${pct.toFixed(1)}%`;
      velValEls[i].textContent = `${Math.round(jointVelDeg[i])}°/s`;
    }

    // 5. Render 3D scene
    renderer.render({
      model,
      fk,
      cubes,
      trays,
      trail,
      previewPoints: scriptState.previewPoints,
      showPreviewPath: $("chkPreviewPath") ? $("chkPreviewPath").checked : true,
      ledColor,
      gripperOpen,
      ikTarget,
      showIkTarget: ctrlMode === "ik",
      obstacle,
      safetyInfo,
      collision: collisionState,
      chess: chessState,
    });

    requestAnimationFrame(tick);
  }

  // --- Boot ---
  function init() {
    buildJointSliders();
    buildIkSliders();
    buildVelMeters();
    renderDhTable();
    resetCubes();
    renderChess2D();
    syncIkFromCurrentTcp();
    renderer.setPresetView("iso", model.reachM);
    wireUI();
    blocklyWs = new NB.BlocklyWorkspace({
      paletteEl: $("blocklyPalette"),
      canvasEl: $("blocklyWorkspace"),
      codePreviewEl: $("blocklyCodePreview"),
      getPoints: () => waypoints,
      getCurrentPose: () => {
        const fk = K.forwardKinematics(model, jointsDeg, true);
        return {
          xyz: K.mat4Pos(fk.tcp).map((v) => v * 1000),
          euler: K.mat4ToEulerDeg(fk.tcp),
          joints: jointsDeg.slice(),
        };
      },
      onChange: (code) => {
        if (!$("blocklyPane").classList.contains("hidden")) {
          const res = SR.compileScript(code, {
            model,
            startJointsDeg: jointsDeg,
            format: "lua",
            units: "mm",
            namedPoints: getNamedPointsMap(),
          });
          scriptState.previewPoints = res.previewPoints || [];
          $("blocklyStatus").textContent = res.ok ? `Ready (${res.commands.length} steps)` : `Error`;
        }
      },
    });
    scriptState.filename = "scr0.lua";
    $("codeEditor").value = SR.EXAMPLES.lua_dobot;
    compileCurrentScript(true);
    logEvent(`Initialized ${model.name} simulation (${model.reachM * 1000} mm reach, ${model.payloadKg} kg).`, "ok");
    requestAnimationFrame(tick);
  }

  init();
})();
