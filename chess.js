(function (global) {
  "use strict";

  // Piece encoding: uppercase = White ('P','N','B','R','Q','K'), lowercase = Black ('p','n','b','r','q','k'), null = empty
  const PIECE_VALUES = { p: 100, n: 320, b: 330, r: 500, q: 900, k: 20000 };
  const UNICODE = {
    K: "♔", Q: "♕", R: "♖", B: "♗", N: "♘", P: "♙",
    k: "♚", q: "♛", r: "♜", b: "♝", n: "♞", p: "♟",
  };

  // Positional bonuses (from White's perspective, row 0 = rank 8, row 7 = rank 1)
  const PST_PAWN = [
    [0,  0,  0,  0,  0,  0,  0,  0],
    [50, 50, 50, 50, 50, 50, 50, 50],
    [10, 10, 20, 30, 30, 20, 10, 10],
    [5,  5, 10, 25, 25, 10,  5,  5],
    [0,  0,  0, 20, 20,  0,  0,  0],
    [5, -5,-10,  0,  0,-10, -5,  5],
    [5, 10, 10,-20,-20, 10, 10,  5],
    [0,  0,  0,  0,  0,  0,  0,  0],
  ];
  const PST_KNIGHT = [
    [-50,-40,-30,-30,-30,-30,-40,-50],
    [-40,-20,  0,  0,  0,  0,-20,-40],
    [-30,  0, 10, 15, 15, 10,  0,-30],
    [-30,  5, 15, 20, 20, 15,  5,-30],
    [-30,  0, 15, 20, 20, 15,  0,-30],
    [-30,  5, 10, 15, 15, 10,  5,-30],
    [-40,-20,  0,  5,  5,  0,-20,-40],
    [-50,-40,-30,-30,-30,-30,-40,-50],
  ];
  const PST_CENTER = [
    [-20,-10,-10,-10,-10,-10,-10,-20],
    [-10,  0,  0,  0,  0,  0,  0,-10],
    [-10,  0,  5, 10, 10,  5,  0,-10],
    [-10,  5,  5, 10, 10,  5,  5,-10],
    [-10,  0, 10, 10, 10, 10,  0,-10],
    [-10, 10, 10, 10, 10, 10, 10,-10],
    [-10,  5,  0,  0,  0,  0,  5,-10],
    [-20,-10,-10,-10,-10,-10,-10,-20],
  ];

  function isWhite(p) { return p !== null && p === p.toUpperCase(); }
  function isBlack(p) { return p !== null && p === p.toLowerCase(); }
  function pieceColor(p) { return p === null ? null : (isWhite(p) ? "w" : "b"); }

  function squareName(r, c) {
    return "abcdefgh"[c] + (8 - r);
  }

  class ChessGame {
    constructor() {
      this.reset();
    }

    reset() {
      this.board = [
        ["r", "n", "b", "q", "k", "b", "n", "r"],
        ["p", "p", "p", "p", "p", "p", "p", "p"],
        [null, null, null, null, null, null, null, null],
        [null, null, null, null, null, null, null, null],
        [null, null, null, null, null, null, null, null],
        [null, null, null, null, null, null, null, null],
        ["P", "P", "P", "P", "P", "P", "P", "P"],
        ["R", "N", "B", "Q", "K", "B", "N", "R"],
      ];
      this.turn = "w";
      this.castling = { K: true, Q: true, k: true, q: true };
      this.ep = null; // [r, c]
      this.history = [];
      this.capturedWhite = [];
      this.capturedBlack = [];
    }

    cloneState() {
      return {
        board: this.board.map((row) => row.slice()),
        turn: this.turn,
        castling: Object.assign({}, this.castling),
        ep: this.ep ? this.ep.slice() : null,
      };
    }

    restoreState(st) {
      this.board = st.board.map((row) => row.slice());
      this.turn = st.turn;
      this.castling = Object.assign({}, st.castling);
      this.ep = st.ep ? st.ep.slice() : null;
    }

    inBounds(r, c) {
      return r >= 0 && r < 8 && c >= 0 && c < 8;
    }

    findKing(color) {
      const target = color === "w" ? "K" : "k";
      for (let r = 0; r < 8; r++) {
        for (let c = 0; c < 8; c++) {
          if (this.board[r][c] === target) return [r, c];
        }
      }
      return null;
    }

    isSquareAttacked(r, c, byColor) {
      const b = this.board;
      // Pawns
      const pawnDir = byColor === "w" ? 1 : -1;
      const pawnChar = byColor === "w" ? "P" : "p";
      for (const dc of [-1, 1]) {
        const pr = r + pawnDir, pc = c + dc;
        if (this.inBounds(pr, pc) && b[pr][pc] === pawnChar) return true;
      }
      // Knights
      const nChar = byColor === "w" ? "N" : "n";
      for (const [dr, dc] of [[-2,-1],[-2,1],[-1,-2],[-1,2],[1,-2],[1,2],[2,-1],[2,1]]) {
        const nr = r + dr, nc = c + dc;
        if (this.inBounds(nr, nc) && b[nr][nc] === nChar) return true;
      }
      // Kings
      const kChar = byColor === "w" ? "K" : "k";
      for (let dr = -1; dr <= 1; dr++) {
        for (let dc = -1; dc <= 1; dc++) {
          if (dr === 0 && dc === 0) continue;
          const kr = r + dr, kc = c + dc;
          if (this.inBounds(kr, kc) && b[kr][kc] === kChar) return true;
        }
      }
      // Orthogonals (R, Q)
      const rChar = byColor === "w" ? "R" : "r";
      const qChar = byColor === "w" ? "Q" : "q";
      for (const [dr, dc] of [[-1,0],[1,0],[0,-1],[0,1]]) {
        let nr = r + dr, nc = c + dc;
        while (this.inBounds(nr, nc)) {
          const p = b[nr][nc];
          if (p) {
            if (p === rChar || p === qChar) return true;
            break;
          }
          nr += dr; nc += dc;
        }
      }
      // Diagonals (B, Q)
      const bChar = byColor === "w" ? "B" : "b";
      for (const [dr, dc] of [[-1,-1],[-1,1],[1,-1],[1,1]]) {
        let nr = r + dr, nc = c + dc;
        while (this.inBounds(nr, nc)) {
          const p = b[nr][nc];
          if (p) {
            if (p === bChar || p === qChar) return true;
            break;
          }
          nr += dr; nc += dc;
        }
      }
      return false;
    }

    inCheck(color) {
      const k = this.findKing(color);
      if (!k) return false;
      return this.isSquareAttacked(k[0], k[1], color === "w" ? "b" : "w");
    }

    generatePseudoMoves(color) {
      const b = this.board;
      const moves = [];
      for (let r = 0; r < 8; r++) {
        for (let c = 0; c < 8; c++) {
          const p = b[r][c];
          if (!p || pieceColor(p) !== color) continue;
          const type = p.toLowerCase();

          if (type === "p") {
            const dir = color === "w" ? -1 : 1;
            const startRow = color === "w" ? 6 : 1;
            const promoRow = color === "w" ? 0 : 7;
            if (this.inBounds(r + dir, c) && !b[r + dir][c]) {
              moves.push({ from: [r, c], to: [r + dir, c], promo: (r + dir === promoRow) ? (color === "w" ? "Q" : "q") : null });
              if (r === startRow && !b[r + 2 * dir][c]) {
                moves.push({ from: [r, c], to: [r + 2 * dir, c], doublePawn: true });
              }
            }
            for (const dc of [-1, 1]) {
              const nr = r + dir, nc = c + dc;
              if (!this.inBounds(nr, nc)) continue;
              const target = b[nr][nc];
              if (target && pieceColor(target) !== color) {
                moves.push({ from: [r, c], to: [nr, nc], capture: target, promo: (nr === promoRow) ? (color === "w" ? "Q" : "q") : null });
              } else if (this.ep && this.ep[0] === nr && this.ep[1] === nc) {
                moves.push({ from: [r, c], to: [nr, nc], enPassant: true, capture: b[r][nc] });
              }
            }
          } else if (type === "n") {
            for (const [dr, dc] of [[-2,-1],[-2,1],[-1,-2],[-1,2],[1,-2],[1,2],[2,-1],[2,1]]) {
              const nr = r + dr, nc = c + dc;
              if (!this.inBounds(nr, nc)) continue;
              const t = b[nr][nc];
              if (!t || pieceColor(t) !== color) moves.push({ from: [r, c], to: [nr, nc], capture: t || null });
            }
          } else if (type === "b" || type === "r" || type === "q") {
            const dirs = type === "b"
              ? [[-1,-1],[-1,1],[1,-1],[1,1]]
              : type === "r"
                ? [[-1,0],[1,0],[0,-1],[0,1]]
                : [[-1,-1],[-1,1],[1,-1],[1,1],[-1,0],[1,0],[0,-1],[0,1]];
            for (const [dr, dc] of dirs) {
              let nr = r + dr, nc = c + dc;
              while (this.inBounds(nr, nc)) {
                const t = b[nr][nc];
                if (!t) {
                  moves.push({ from: [r, c], to: [nr, nc] });
                } else {
                  if (pieceColor(t) !== color) moves.push({ from: [r, c], to: [nr, nc], capture: t });
                  break;
                }
                nr += dr; nc += dc;
              }
            }
          } else if (type === "k") {
            for (let dr = -1; dr <= 1; dr++) {
              for (let dc = -1; dc <= 1; dc++) {
                if (dr === 0 && dc === 0) continue;
                const nr = r + dr, nc = c + dc;
                if (!this.inBounds(nr, nc)) continue;
                const t = b[nr][nc];
                if (!t || pieceColor(t) !== color) moves.push({ from: [r, c], to: [nr, nc], capture: t || null });
              }
            }
            // Castling
            const opp = color === "w" ? "b" : "w";
            const row = color === "w" ? 7 : 0;
            if (r === row && c === 4 && !this.isSquareAttacked(row, 4, opp)) {
              const kFlag = color === "w" ? "K" : "k";
              const qFlag = color === "w" ? "Q" : "q";
              if (this.castling[kFlag] && !b[row][5] && !b[row][6] &&
                  !this.isSquareAttacked(row, 5, opp) && !this.isSquareAttacked(row, 6, opp)) {
                moves.push({ from: [row, 4], to: [row, 6], castle: "K" });
              }
              if (this.castling[qFlag] && !b[row][3] && !b[row][2] && !b[row][1] &&
                  !this.isSquareAttacked(row, 3, opp) && !this.isSquareAttacked(row, 2, opp)) {
                moves.push({ from: [row, 4], to: [row, 2], castle: "Q" });
              }
            }
          }
        }
      }
      return moves;
    }

    applyRawMove(m) {
      const b = this.board;
      const [fr, fc] = m.from;
      const [tr, tc] = m.to;
      const piece = b[fr][fc];
      const color = pieceColor(piece);

      b[tr][tc] = m.promo || piece;
      b[fr][fc] = null;

      if (m.enPassant) {
        b[fr][tc] = null;
      }
      if (m.castle === "K") {
        b[tr][5] = b[tr][7];
        b[tr][7] = null;
      } else if (m.castle === "Q") {
        b[tr][3] = b[tr][0];
        b[tr][0] = null;
      }

      // Update castling rights
      if (piece === "K") { this.castling.K = false; this.castling.Q = false; }
      if (piece === "k") { this.castling.k = false; this.castling.q = false; }
      if (fr === 7 && fc === 0 || tr === 7 && tc === 0) this.castling.Q = false;
      if (fr === 7 && fc === 7 || tr === 7 && tc === 7) this.castling.K = false;
      if (fr === 0 && fc === 0 || tr === 0 && tc === 0) this.castling.q = false;
      if (fr === 0 && fc === 7 || tr === 0 && tc === 7) this.castling.k = false;

      this.ep = m.doublePawn ? [(fr + tr) / 2, fc] : null;
      this.turn = color === "w" ? "b" : "w";
    }

    getLegalMoves(color = this.turn) {
      const pseudo = this.generatePseudoMoves(color);
      const legal = [];
      for (const m of pseudo) {
        const snap = this.cloneState();
        this.applyRawMove(m);
        if (!this.inCheck(color)) {
          legal.push(m);
        }
        this.restoreState(snap);
      }
      return legal;
    }

    makeMove(m) {
      const piece = this.board[m.from[0]][m.from[1]];
      if (m.capture) {
        if (isWhite(m.capture)) this.capturedWhite.push(m.capture);
        else this.capturedBlack.push(m.capture);
      }
      this.applyRawMove(m);
      const notation = `${UNICODE[piece] || ""} ${squareName(m.from[0], m.from[1])}${m.capture ? "×" : "→"}${squareName(m.to[0], m.to[1])}${m.promo ? "=" + m.promo.toUpperCase() : ""}`;
      this.history.push({ move: m, notation, piece });
      return notation;
    }

    getStatus() {
      const legal = this.getLegalMoves(this.turn);
      const check = this.inCheck(this.turn);
      if (legal.length === 0) {
        if (check) {
          return { over: true, result: this.turn === "w" ? "Black (Cobot) wins by Checkmate!" : "You win by Checkmate!", check: true };
        }
        return { over: true, result: "Draw by Stalemate!", check: false };
      }
      return { over: false, result: check ? "Check!" : "", check };
    }

    evaluate() {
      let score = 0;
      const b = this.board;
      for (let r = 0; r < 8; r++) {
        for (let c = 0; c < 8; c++) {
          const p = b[r][c];
          if (!p) continue;
          const w = isWhite(p);
          const t = p.toLowerCase();
          let val = PIECE_VALUES[t] || 0;
          const pr = w ? r : 7 - r;
          if (t === "p") val += PST_PAWN[pr][c];
          else if (t === "n") val += PST_KNIGHT[pr][c];
          else if (t === "b" || t === "q") val += PST_CENTER[pr][c];
          score += w ? -val : val; // Positive favors Black (Cobot AI)
        }
      }
      return score;
    }

    chooseBestMove(depth = 2) {
      const moves = this.getLegalMoves(this.turn);
      if (moves.length === 0) return null;
      // Order captures first for better alpha-beta pruning
      moves.sort((a, b) => (b.capture ? PIECE_VALUES[b.capture.toLowerCase()] : 0) - (a.capture ? PIECE_VALUES[a.capture.toLowerCase()] : 0));

      const maximizing = this.turn === "b";
      let bestMove = moves[0];
      let bestScore = maximizing ? -Infinity : Infinity;

      const alphabeta = (d, alpha, beta, isMax) => {
        const legal = this.getLegalMoves(this.turn);
        if (legal.length === 0) {
          if (this.inCheck(this.turn)) return isMax ? -100000 - d : 100000 + d;
          return 0;
        }
        if (d === 0) return this.evaluate();

        legal.sort((a, b) => (b.capture ? PIECE_VALUES[b.capture.toLowerCase()] : 0) - (a.capture ? PIECE_VALUES[a.capture.toLowerCase()] : 0));
        if (isMax) {
          let v = -Infinity;
          for (const m of legal) {
            const snap = this.cloneState();
            this.applyRawMove(m);
            v = Math.max(v, alphabeta(d - 1, alpha, beta, false));
            this.restoreState(snap);
            alpha = Math.max(alpha, v);
            if (beta <= alpha) break;
          }
          return v;
        } else {
          let v = Infinity;
          for (const m of legal) {
            const snap = this.cloneState();
            this.applyRawMove(m);
            v = Math.min(v, alphabeta(d - 1, alpha, beta, true));
            this.restoreState(snap);
            beta = Math.min(beta, v);
            if (beta <= alpha) break;
          }
          return v;
        }
      };

      for (const m of moves) {
        const snap = this.cloneState();
        this.applyRawMove(m);
        const val = alphabeta(depth - 1, -Infinity, Infinity, !maximizing);
        this.restoreState(snap);
        if (maximizing ? val > bestScore : val < bestScore) {
          bestScore = val;
          bestMove = m;
        }
      }
      return bestMove;
    }
  }

  let audioCtx = null;

  function unlockAudio() {
    if (!audioCtx && typeof window !== "undefined") {
      const AC = window.AudioContext || window.webkitAudioContext;
      if (AC) audioCtx = new AC();
    }
    if (audioCtx && audioCtx.state === "suspended") {
      audioCtx.resume().catch(() => {});
    }
    return audioCtx;
  }

  /**
   * Synthesize crisp glassy marble "tick-tick" sounds offline via Web Audio API.
   * type: "pick" | "place" | "capture"
   */
  function playMarbleSound(type = "place") {
    const ctx = unlockAudio();
    if (!ctx) return;

    const marbleTick = (delaySec, baseFreq, gainAmt) => {
      const t0 = ctx.currentTime + delaySec;

      // 1) Sharp percussive transient burst (gives the crisp "tick" attack)
      const bufLen = Math.floor(ctx.sampleRate * 0.012);
      const buf = ctx.createBuffer(1, bufLen, ctx.sampleRate);
      const data = buf.getChannelData(0);
      for (let i = 0; i < bufLen; i++) {
        data[i] = (Math.random() * 2 - 1) * Math.exp(-i / (bufLen * 0.22));
      }
      const noise = ctx.createBufferSource();
      noise.buffer = buf;
      const bp = ctx.createBiquadFilter();
      bp.type = "bandpass";
      bp.frequency.setValueAtTime(baseFreq * 1.15, t0);
      bp.Q.setValueAtTime(4.5, t0);
      const nGain = ctx.createGain();
      nGain.gain.setValueAtTime(gainAmt * 0.9, t0);
      nGain.gain.exponentialRampToValueAtTime(0.001, t0 + 0.014);
      noise.connect(bp);
      bp.connect(nGain);
      nGain.connect(ctx.destination);
      noise.start(t0);

      // 2) Glassy marble modal ring (two high-pitched damped partials)
      [baseFreq, baseFreq * 1.68].forEach((freq, idx) => {
        const osc = ctx.createOscillator();
        const g = ctx.createGain();
        osc.type = "sine";
        osc.frequency.setValueAtTime(freq, t0);
        osc.frequency.exponentialRampToValueAtTime(freq * 0.94, t0 + 0.036);
        g.gain.setValueAtTime(gainAmt * (idx === 0 ? 0.65 : 0.35), t0);
        g.gain.exponentialRampToValueAtTime(0.001, t0 + 0.036);
        osc.connect(g);
        g.connect(ctx.destination);
        osc.start(t0);
        osc.stop(t0 + 0.04);
      });
    };

    if (type === "pick") {
      // Single crisp marble pickup tick
      marbleTick(0, 2900, 0.32);
    } else if (type === "capture") {
      // Rapid triple marble clack-tick-tick on capture
      marbleTick(0,     3200, 0.55);
      marbleTick(0.042, 2450, 0.45);
      marbleTick(0.095, 2850, 0.25);
    } else if (type === "win") {
      // Party popper "POP!" burst + celebratory fanfare arpeggio (C5 -> E5 -> G5 -> C6)
      marbleTick(0, 1400, 0.70);
      marbleTick(0.06, 2100, 0.50);
      const notes = [523.25, 659.25, 783.99, 1046.5];
      notes.forEach((freq, i) => {
        const t0 = ctx.currentTime + 0.08 + i * 0.11;
        const dur = i === notes.length - 1 ? 0.60 : 0.22;
        const osc = ctx.createOscillator();
        const g = ctx.createGain();
        osc.type = "triangle";
        osc.frequency.setValueAtTime(freq, t0);
        g.gain.setValueAtTime(0.24, t0);
        g.gain.exponentialRampToValueAtTime(0.001, t0 + dur);
        osc.connect(g);
        g.connect(ctx.destination);
        osc.start(t0);
        osc.stop(t0 + dur + 0.02);
      });
    } else if (type === "lose") {
      // Descending sad trombone / minor sigh (G4 -> F#4 -> F4 -> E4 droop)
      const notes = [392.0, 369.99, 349.23, 329.63];
      notes.forEach((freq, i) => {
        const t0 = ctx.currentTime + i * 0.24;
        const dur = i === notes.length - 1 ? 0.72 : 0.22;
        const osc = ctx.createOscillator();
        const g = ctx.createGain();
        osc.type = "sawtooth";
        osc.frequency.setValueAtTime(freq, t0);
        if (i === notes.length - 1) {
          osc.frequency.exponentialRampToValueAtTime(freq * 0.88, t0 + dur);
        }
        const lp = ctx.createBiquadFilter();
        lp.type = "lowpass";
        lp.frequency.setValueAtTime(950, t0);
        g.gain.setValueAtTime(0.14, t0);
        g.gain.exponentialRampToValueAtTime(0.001, t0 + dur);
        osc.connect(lp);
        lp.connect(g);
        g.connect(ctx.destination);
        osc.start(t0);
        osc.stop(t0 + dur + 0.02);
      });
    } else {
      // Classic marble-on-board "tick-tick" double bounce when placing a piece
      marbleTick(0,     2650, 0.50);
      marbleTick(0.055, 2950, 0.26);
    }
  }

  /**
   * Optical 8x8 chessboard move detector from a live <video> camera stream.
   * Compares stabilized 64-square snapshots against a locked baseline and matches
   * the strongest legal White move.
   */
  class ChessVision {
    constructor() {
      this.size = 160;
      this.canvas = typeof document !== "undefined" ? document.createElement("canvas") : null;
      if (this.canvas) {
        this.canvas.width = this.size;
        this.canvas.height = this.size;
      }
      this.ctx = this.canvas ? this.canvas.getContext("2d", { willReadFrequently: true }) : null;
      this.rotationDeg = 0;
      this.baseline = null;
      this.prevSquares = null;
      this.stableCount = 0;
      this.lastDiffs = new Array(64).fill(0);
    }

    rotate() {
      this.rotationDeg = (this.rotationDeg + 90) % 360;
      this.baseline = null;
      this.prevSquares = null;
      this.stableCount = 0;
      return this.rotationDeg;
    }

    drawCropped(ctx, w, h, video) {
      const vw = video.videoWidth || 640;
      const vh = video.videoHeight || 480;
      const roi = Math.min(vw, vh) * 0.88;
      const sx = (vw - roi) * 0.5;
      const sy = (vh - roi) * 0.5;
      ctx.save();
      ctx.translate(w * 0.5, h * 0.5);
      ctx.rotate((this.rotationDeg * Math.PI) / 180);
      ctx.drawImage(video, sx, sy, roi, roi, -w * 0.5, -h * 0.5, w, h);
      ctx.restore();
    }

    captureSquares(video) {
      if (!this.ctx || !video || video.readyState < 2) return null;
      this.drawCropped(this.ctx, this.size, this.size, video);
      const data = this.ctx.getImageData(0, 0, this.size, this.size).data;
      const sqPx = this.size / 8; // 20 px
      const out = new Array(64);
      for (let r = 0; r < 8; r++) {
        for (let c = 0; c < 8; c++) {
          let sr = 0, sg = 0, sb = 0, edge = 0, n = 0;
          const x0 = Math.floor(c * sqPx + 4);
          const y0 = Math.floor(r * sqPx + 4);
          const x1 = Math.floor((c + 1) * sqPx - 4);
          const y1 = Math.floor((r + 1) * sqPx - 4);
          for (let y = y0; y < y1; y++) {
            for (let x = x0; x < x1; x++) {
              const i = (y * this.size + x) * 4;
              const pr = data[i], pg = data[i + 1], pb = data[i + 2];
              sr += pr;
              sg += pg;
              sb += pb;
              if (x > x0) {
                const j = i - 4;
                edge += Math.abs(pr - data[j]) + Math.abs(pg - data[j + 1]) + Math.abs(pb - data[j + 2]);
              }
              n++;
            }
          }
          out[r * 8 + c] = {
            r: sr / n,
            g: sg / n,
            b: sb / n,
            e: edge / (n * 3),
          };
        }
      }
      return out;
    }

    squareDiff(a, b) {
      const dr = Math.abs(a.r - b.r);
      const dg = Math.abs(a.g - b.g);
      const db = Math.abs(a.b - b.b);
      const de = Math.abs(a.e - b.e) * 1.4;
      return (dr + dg + db) / 3 + de;
    }

    lockBaseline(video) {
      const sq = this.captureSquares(video);
      if (!sq) return false;
      this.baseline = sq;
      this.prevSquares = sq;
      this.stableCount = 0;
      this.lastDiffs.fill(0);
      return true;
    }

    analyze(video, game, sensitivity = 22) {
      const cur = this.captureSquares(video);
      if (!cur) return { state: "idle", diffs: this.lastDiffs };

      if (this.prevSquares) {
        let motionSum = 0;
        for (let i = 0; i < 64; i++) motionSum += this.squareDiff(cur[i], this.prevSquares[i]);
        const motion = motionSum / 64;
        if (motion > 9.5) {
          this.stableCount = 0;
          this.prevSquares = cur;
          return { state: "hand", motion, diffs: this.lastDiffs };
        }
      }
      this.prevSquares = cur;
      this.stableCount++;

      if (!this.baseline) {
        return { state: "unlocked", diffs: this.lastDiffs };
      }

      const diffs = new Array(64);
      for (let i = 0; i < 64; i++) diffs[i] = this.squareDiff(cur[i], this.baseline[i]);
      this.lastDiffs = diffs;

      if (this.stableCount < 2) {
        return { state: "settling", diffs };
      }

      // Median background noise rejection (handles slight ambient light shifts)
      const sorted = diffs.slice().sort((a, b) => a - b);
      const bg = sorted[24];

      const legal = game.getLegalMoves("w");
      let bestMove = null;
      let bestScore = -1;
      let secondScore = -1;

      for (const m of legal) {
        const fi = m.from[0] * 8 + m.from[1];
        const ti = m.to[0] * 8 + m.to[1];
        let score = Math.max(0, diffs[fi] - bg) + Math.max(0, diffs[ti] - bg);
        const piece = game.board[m.from[0]][m.from[1]];
        if (piece && piece.toLowerCase() === "k" && Math.abs(m.to[1] - m.from[1]) === 2) {
          const rRow = m.from[0];
          const rFrom = m.to[1] === 6 ? 7 : 0;
          const rTo = m.to[1] === 6 ? 5 : 3;
          score = (score + Math.max(0, diffs[rRow * 8 + rFrom] - bg) + Math.max(0, diffs[rRow * 8 + rTo] - bg)) * 0.55;
        }
        if (score > bestScore) {
          secondScore = bestScore;
          bestScore = score;
          bestMove = m;
        } else if (score > secondScore) {
          secondScore = score;
        }
      }

      const threshold = sensitivity * 2.0;
      if (bestMove && bestScore > threshold && (secondScore <= 1 || bestScore > secondScore * 1.18)) {
        return { state: "move", move: bestMove, score: bestScore, diffs };
      }
      return { state: "watching", diffs };
    }

    renderPreview(previewCanvas, video, diffs, highlightMove = null, sens = 22) {
      if (!previewCanvas || !video || video.readyState < 2) return;
      const ctx = previewCanvas.getContext("2d");
      const w = previewCanvas.width;
      const h = previewCanvas.height;
      this.drawCropped(ctx, w, h, video);

      const sqW = w / 8;
      const sqH = h / 8;
      const hiSet = new Set();
      if (highlightMove) {
        hiSet.add(highlightMove.from[0] * 8 + highlightMove.from[1]);
        hiSet.add(highlightMove.to[0] * 8 + highlightMove.to[1]);
      }

      for (let r = 0; r < 8; r++) {
        for (let c = 0; c < 8; c++) {
          const idx = r * 8 + c;
          const d = diffs ? diffs[idx] : 0;
          if (hiSet.has(idx)) {
            ctx.fillStyle = "rgba(16, 185, 129, 0.42)";
            ctx.fillRect(c * sqW, r * sqH, sqW, sqH);
          } else if (d > sens) {
            ctx.fillStyle = "rgba(250, 204, 21, 0.34)";
            ctx.fillRect(c * sqW, r * sqH, sqW, sqH);
          }
        }
      }

      // 8x8 alignment grid
      ctx.strokeStyle = "rgba(255, 255, 255, 0.55)";
      ctx.lineWidth = 1;
      for (let i = 0; i <= 8; i++) {
        ctx.beginPath();
        ctx.moveTo(i * sqW, 0);
        ctx.lineTo(i * sqW, h);
        ctx.stroke();
        ctx.beginPath();
        ctx.moveTo(0, i * sqH);
        ctx.lineTo(w, i * sqH);
        ctx.stroke();
      }

      // Corner orientation markers so user aligns a1..h8 properly
      ctx.fillStyle = "rgba(15, 23, 42, 0.72)";
      ctx.fillRect(2, 2, 22, 13);
      ctx.fillRect(w - 24, 2, 22, 13);
      ctx.fillRect(2, h - 15, 22, 13);
      ctx.fillRect(w - 24, h - 15, 22, 13);
      ctx.fillStyle = "#fde68a";
      ctx.font = "700 9px JetBrains Mono, monospace";
      ctx.fillText("a8", 5, 11);
      ctx.fillText("h8", w - 20, 11);
      ctx.fillText("a1", 5, h - 5);
      ctx.fillText("h1", w - 20, h - 5);
    }
  }

  global.NovaChess = {
    UNICODE,
    squareName,
    ChessGame,
    ChessVision,
    unlockAudio,
    playMarbleSound,
  };
})(typeof window !== "undefined" ? window : globalThis);
