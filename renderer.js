(function (global) {
  "use strict";

  const K = global.NovaKinematics;

  class NovaRenderer {
    constructor(canvas) {
      this.canvas = canvas;
      this.ctx = canvas.getContext("2d");
      this.width = 800;
      this.height = 600;
      this.dpr = 1;

      // Orbit camera in Z-up world space (meters)
      this.camera = {
        az: -0.78,      // radians around Z
        el: 0.46,       // elevation above XY plane
        dist: 1.62,     // distance from target (m)
        target: [0.16, 0.0, 0.24],
        fov: 46 * K.DEG2RAD,
      };

      // Key light direction (normalized)
      this.lightDir = K.vecNorm([0.55, -0.52, 0.85]);

      this.options = {
        showGrid: true,
        showTrail: true,
        showFrames: true,
        showDome: false,
        showSafetyZones: true,
        vrMode: false,
      };

      this.resize();
    }

    resize() {
      const rect = this.canvas.getBoundingClientRect();
      this.dpr = Math.min(window.devicePixelRatio || 1, 1.5);
      this.width = Math.max(100, Math.floor(rect.width));
      this.height = Math.max(100, Math.floor(rect.height));
      this.canvas.width = Math.floor(this.width * this.dpr);
      this.canvas.height = Math.floor(this.height * this.dpr);
      this.ctx.setTransform(this.dpr, 0, 0, this.dpr, 0, 0);
    }

    setPresetView(preset, reachM) {
      const d = reachM * 2.55;
      if (preset === "iso") {
        this.camera.az = -0.78;
        this.camera.el = 0.46;
        this.camera.dist = d;
        this.camera.target = [reachM * 0.24, 0, reachM * 0.36];
      } else if (preset === "front") {
        this.camera.az = -Math.PI / 2;
        this.camera.el = 0.16;
        this.camera.dist = d * 0.98;
        this.camera.target = [reachM * 0.15, 0, reachM * 0.38];
      } else if (preset === "side") {
        this.camera.az = 0;
        this.camera.el = 0.14;
        this.camera.dist = d * 0.98;
        this.camera.target = [0, 0, reachM * 0.38];
      } else if (preset === "top") {
        this.camera.az = -Math.PI / 2;
        this.camera.el = 1.48;
        this.camera.dist = d * 1.05;
        this.camera.target = [reachM * 0.22, 0, 0];
      }
    }

    getCameraBasis(eyeShiftM = 0, cx = this.width * 0.5, cy = this.height * 0.5, viewH = this.height) {
      const { az, el, dist, target } = this.camera;
      const cosE = Math.cos(el);
      const baseEye = [
        target[0] + dist * cosE * Math.cos(az),
        target[1] + dist * cosE * Math.sin(az),
        target[2] + dist * Math.sin(el),
      ];
      const baseFwd = K.vecNorm(K.vecSub(target, baseEye));
      const worldUp = [0, 0, 1];
      let right = K.vecCross(baseFwd, worldUp);
      if (K.vecLen(right) < 1e-4) {
        right = [Math.cos(az + Math.PI / 2), Math.sin(az + Math.PI / 2), 0];
      } else {
        right = K.vecNorm(right);
      }
      const eye = eyeShiftM !== 0 ? K.vecAdd(baseEye, K.vecScale(right, eyeShiftM)) : baseEye;
      const fwd = eyeShiftM !== 0 ? K.vecNorm(K.vecSub(target, eye)) : baseFwd;
      const up = K.vecNorm(K.vecCross(right, fwd));
      const focal = (viewH * 0.5) / Math.tan(this.camera.fov * 0.5);
      return { eye, fwd, right, up, focal, cx, cy };
    }

    project(p, basis) {
      const d = K.vecSub(p, basis.eye);
      const z = K.vecDot(d, basis.fwd);
      if (z < 0.01) return null;
      const x = K.vecDot(d, basis.right);
      const y = K.vecDot(d, basis.up);
      const s = basis.focal / z;
      return {
        x: basis.cx + x * s,
        y: basis.cy - y * s,
        z,
        s,
      };
    }

    /**
     * Intersect screen pixel (sx, sy) with horizontal plane z = planeZ.
     * Returns [x, y, planeZ] or null.
     */
    screenToPlane(sx, sy, planeZ = 0) {
      const basis = this.getCameraBasis();
      const nx = (sx - this.width * 0.5) / basis.focal;
      const ny = -(sy - this.height * 0.5) / basis.focal;
      const dir = K.vecNorm([
        basis.fwd[0] + basis.right[0] * nx + basis.up[0] * ny,
        basis.fwd[1] + basis.right[1] * nx + basis.up[1] * ny,
        basis.fwd[2] + basis.right[2] * nx + basis.up[2] * ny,
      ]);
      if (Math.abs(dir[2]) < 1e-4) return null;
      const t = (planeZ - basis.eye[2]) / dir[2];
      if (t < 0 || t > 10) return null;
      return [
        basis.eye[0] + dir[0] * t,
        basis.eye[1] + dir[1] * t,
        planeZ,
      ];
    }

    drawLine3D(a, b, basis, color, width = 1, dash = null) {
      const pa = this.project(a, basis);
      const pb = this.project(b, basis);
      if (!pa || !pb) return;
      const ctx = this.ctx;
      ctx.save();
      ctx.strokeStyle = color;
      ctx.lineWidth = width;
      if (dash) ctx.setLineDash(dash);
      ctx.beginPath();
      ctx.moveTo(pa.x, pa.y);
      ctx.lineTo(pb.x, pb.y);
      ctx.stroke();
      ctx.restore();
    }

    drawRing3D(center, radius, basis, stroke, fill = null, lineWidth = 1.2, dash = null, segs = 64) {
      const ctx = this.ctx;
      ctx.save();
      ctx.beginPath();
      let started = false;
      for (let i = 0; i <= segs; i++) {
        const ang = (i / segs) * Math.PI * 2;
        const p = [
          center[0] + Math.cos(ang) * radius,
          center[1] + Math.sin(ang) * radius,
          center[2],
        ];
        const pp = this.project(p, basis);
        if (!pp) continue;
        if (!started) { ctx.moveTo(pp.x, pp.y); started = true; }
        else ctx.lineTo(pp.x, pp.y);
      }
      if (!started) { ctx.restore(); return; }
      ctx.closePath();
      if (fill) { ctx.fillStyle = fill; ctx.fill(); }
      if (stroke) {
        ctx.strokeStyle = stroke;
        ctx.lineWidth = lineWidth;
        if (dash) ctx.setLineDash(dash);
        ctx.stroke();
      }
      ctx.restore();
    }

    drawBox(center, size, basis, colors, alpha = 1.0, yawRad = 0) {
      const [sx, sy, sz] = size.map((v) => v * 0.5);
      const cy = Math.cos(yawRad), siny = Math.sin(yawRad);
      const localVerts = [
        [-sx, -sy, -sz], [sx, -sy, -sz], [sx, sy, -sz], [-sx, sy, -sz],
        [-sx, -sy,  sz], [sx, -sy,  sz], [sx, sy,  sz], [-sx, sy,  sz],
      ];
      const worldVerts = localVerts.map((v) => [
        center[0] + v[0] * cy - v[1] * siny,
        center[1] + v[0] * siny + v[1] * cy,
        center[2] + v[2],
      ]);
      const proj = worldVerts.map((v) => this.project(v, basis));
      if (proj.some((p) => !p)) return;

      const faces = [
        { idx: [4, 5, 6, 7], n: [0, 0, 1], color: colors.top },
        { idx: [0, 1, 5, 4], n: [siny, -cy, 0], color: colors.sideA },
        { idx: [1, 2, 6, 5], n: [cy, siny, 0], color: colors.sideB },
        { idx: [2, 3, 7, 6], n: [-siny, cy, 0], color: colors.sideA },
        { idx: [3, 0, 4, 7], n: [-cy, -siny, 0], color: colors.sideB },
      ];

      const ctx = this.ctx;
      // Sort faces back-to-front by average depth
      faces.forEach((f) => {
        f.depth = f.idx.reduce((acc, k) => acc + proj[k].z, 0) / 4;
      });
      faces.sort((a, b) => b.depth - a.depth);

      ctx.save();
      ctx.globalAlpha = alpha;
      for (const f of faces) {
        const dot = Math.max(0.2, K.vecDot(f.n, this.lightDir) * 0.55 + 0.55);
        ctx.beginPath();
        ctx.moveTo(proj[f.idx[0]].x, proj[f.idx[0]].y);
        for (let i = 1; i < 4; i++) ctx.lineTo(proj[f.idx[i]].x, proj[f.idx[i]].y);
        ctx.closePath();
        ctx.fillStyle = shadeHex(f.color, dot);
        ctx.fill();
        ctx.strokeStyle = "rgba(15, 23, 42, 0.35)";
        ctx.lineWidth = 0.8;
        ctx.stroke();
      }
      ctx.restore();
    }

    drawChessOrb(pos, radiusM, basis, isW) {
      const p = this.project(pos, basis);
      if (!p) return;
      const r = Math.max(2, radiusM * p.s);
      const ctx = this.ctx;
      ctx.save();
      const g = ctx.createRadialGradient(p.x - r * 0.32, p.y - r * 0.32, r * 0.08, p.x, p.y, r);
      if (isW) {
        g.addColorStop(0, "#fffdf8");
        g.addColorStop(0.55, "#ebe2cf");
        g.addColorStop(1, "#a89b82");
      } else {
        g.addColorStop(0, "#64748b");
        g.addColorStop(0.45, "#232934");
        g.addColorStop(1, "#090d14");
      }
      ctx.fillStyle = g;
      ctx.beginPath();
      ctx.arc(p.x, p.y, r, 0, Math.PI * 2);
      ctx.fill();
      ctx.strokeStyle = isW ? "rgba(120, 102, 78, 0.45)" : "rgba(148, 163, 184, 0.28)";
      ctx.lineWidth = 0.8;
      ctx.stroke();
      ctx.restore();
    }

    drawChessPiece3D(pos, piece, sq, basis, scale = 1.0) {
      const isW = piece === piece.toUpperCase();
      const t = piece.toLowerCase();
      const s = sq * scale;
      const [px, py, pz] = pos;

      const feltMat = { base: [24, 74, 48], cap: [20, 62, 40], ambient: 0.48, diffuse: 0.45, shininess: 12, specStrength: 0.1 };
      const bodyMat = isW
        ? { base: [245, 239, 224], cap: [228, 218, 198], ambient: 0.56, diffuse: 0.46, shininess: 52, specStrength: 0.55 }
        : { base: [34, 39, 48], cap: [20, 24, 31], ambient: 0.40, diffuse: 0.58, shininess: 48, specStrength: 0.52 };
      const trimMat = isW
        ? { base: [222, 208, 182], cap: [206, 190, 162], ambient: 0.52, diffuse: 0.48, shininess: 40, specStrength: 0.42 }
        : { base: [52, 60, 74], cap: [34, 40, 50], ambient: 0.44, diffuse: 0.54, shininess: 44, specStrength: 0.48 };

      const segs = 12;
      const z0 = pz;
      const zFelt = z0 + s * 0.04;
      const zBase = zFelt + s * 0.11;
      const zStep = zBase + s * 0.08;

      // Green baize felt pad + Staunton turned base + stepped collar
      this.drawCylinder3D([px, py, z0], [px, py, zFelt], s * 0.35, s * 0.35, basis, feltMat, segs, false, true);
      this.drawCylinder3D([px, py, zFelt], [px, py, zBase], s * 0.35, s * 0.30, basis, bodyMat, segs, true, true);
      this.drawCylinder3D([px, py, zBase], [px, py, zStep], s * 0.27, s * 0.18, basis, trimMat, segs, true, true);

      if (t === "p") {
        // Pawn: tapered stem + collar + spherical head
        const zNeck = zStep + s * 0.26;
        this.drawCylinder3D([px, py, zStep], [px, py, zNeck], s * 0.17, s * 0.10, basis, bodyMat, segs, true, true);
        this.drawCylinder3D([px, py, zNeck], [px, py, zNeck + s * 0.05], s * 0.15, s * 0.14, basis, trimMat, segs, true, true);
        this.drawChessOrb([px, py, zNeck + s * 0.17], s * 0.16, basis, isW);
      } else if (t === "r") {
        // Rook: sturdy tower + flared parapet + 4 crenellations
        const zWall = zStep + s * 0.38;
        const zTop = zWall + s * 0.14;
        this.drawCylinder3D([px, py, zStep], [px, py, zWall], s * 0.20, s * 0.17, basis, bodyMat, segs, true, true);
        this.drawCylinder3D([px, py, zWall], [px, py, zTop], s * 0.20, s * 0.25, basis, trimMat, segs, true, true);
        const cr = s * 0.19;
        for (let a = 0; a < 4; a++) {
          const ang = (a * Math.PI) / 2 + Math.PI / 4;
          const cx = px + Math.cos(ang) * cr;
          const cy = py + Math.sin(ang) * cr;
          this.drawCylinder3D([cx, cy, zTop], [cx, cy, zTop + s * 0.09], s * 0.055, s * 0.055, basis, bodyMat, 6, true, true);
        }
      } else if (t === "n") {
        // Knight: pedestal + arched horse neck + sculpted snout + ear crest
        const dir = isW ? -1 : 1; // face opponent
        const zNeck = zStep + s * 0.26;
        const hx = px + dir * s * 0.05;
        this.drawCylinder3D([px, py, zStep], [hx, py, zNeck], s * 0.19, s * 0.14, basis, bodyMat, segs, true, true);
        const zHead = zNeck + s * 0.22;
        const mx = hx + dir * s * 0.17;
        this.drawCylinder3D([hx, py, zNeck], [hx - dir * s * 0.03, py, zHead], s * 0.14, s * 0.10, basis, bodyMat, 10, true, true);
        this.drawCylinder3D([hx, py, zHead - s * 0.03], [mx, py, zHead - s * 0.10], s * 0.10, s * 0.06, basis, trimMat, 10, true, true);
        this.drawChessOrb([hx - dir * s * 0.04, py, zHead + s * 0.05], s * 0.06, basis, isW);
      } else if (t === "b") {
        // Bishop: tall stem + collar + tapered mitre + orb finial
        const zNeck = zStep + s * 0.36;
        const zCollar = zNeck + s * 0.06;
        const zMitre = zCollar + s * 0.24;
        this.drawCylinder3D([px, py, zStep], [px, py, zNeck], s * 0.18, s * 0.11, basis, bodyMat, segs, true, true);
        this.drawCylinder3D([px, py, zNeck], [px, py, zCollar], s * 0.17, s * 0.15, basis, trimMat, segs, true, true);
        this.drawCylinder3D([px, py, zCollar], [px, py, zMitre], s * 0.16, s * 0.05, basis, bodyMat, segs, true, true);
        this.drawChessOrb([px, py, zMitre + s * 0.05], s * 0.065, basis, isW);
      } else if (t === "q") {
        // Queen: tall regal stem + flared coronet + crown pearls + orb
        const zNeck = zStep + s * 0.44;
        const zCollar = zNeck + s * 0.06;
        const zCrown = zCollar + s * 0.18;
        this.drawCylinder3D([px, py, zStep], [px, py, zNeck], s * 0.20, s * 0.12, basis, bodyMat, segs, true, true);
        this.drawCylinder3D([px, py, zNeck], [px, py, zCollar], s * 0.19, s * 0.17, basis, trimMat, segs, true, true);
        this.drawCylinder3D([px, py, zCollar], [px, py, zCrown], s * 0.14, s * 0.21, basis, bodyMat, segs, true, true);
        for (let a = 0; a < 5; a++) {
          const ang = (a * Math.PI * 2) / 5;
          this.drawChessOrb([px + Math.cos(ang) * s * 0.17, py + Math.sin(ang) * s * 0.17, zCrown + s * 0.03], s * 0.035, basis, isW);
        }
        this.drawChessOrb([px, py, zCrown + s * 0.09], s * 0.08, basis, isW);
      } else if (t === "k") {
        // King: tallest stem + double collar + crown + 3D cross finial
        const zNeck = zStep + s * 0.50;
        const zCollar = zNeck + s * 0.07;
        const zCrown = zCollar + s * 0.18;
        this.drawCylinder3D([px, py, zStep], [px, py, zNeck], s * 0.21, s * 0.13, basis, bodyMat, segs, true, true);
        this.drawCylinder3D([px, py, zNeck], [px, py, zCollar], s * 0.20, s * 0.18, basis, trimMat, segs, true, true);
        this.drawCylinder3D([px, py, zCollar], [px, py, zCrown], s * 0.15, s * 0.21, basis, bodyMat, segs, true, true);
        this.drawCylinder3D([px, py, zCrown], [px, py, zCrown + s * 0.16], s * 0.04, s * 0.04, basis, trimMat, 8, true, true);
        this.drawBox([px, py, zCrown + s * 0.11], [s * 0.05, s * 0.14, s * 0.045], basis, {
          top: isW ? "#efe6d3" : "#475569",
          sideA: isW ? "#d8cbb2" : "#334155",
          sideB: isW ? "#bfb094" : "#1e293b",
        }, 1.0);
      }
    }

    drawChessBoard3D(model, basis, chess) {
      const ctx = this.ctx;
      const sq = chess.sqSizeM;
      const cx = chess.center[0];
      const cy = chess.center[1];
      const z = 0.003;

      // Mahogany outer plinth & beveled inner walnut frame
      this.drawBox(
        [cx, cy, -0.004],
        [sq * 9.0, sq * 9.0, 0.012],
        basis,
        { top: "#4a2e19", sideA: "#311d0f", sideB: "#221308" },
        1.0
      );
      this.drawBox(
        [cx, cy, 0.0005],
        [sq * 8.35, sq * 8.35, 0.004],
        basis,
        { top: "#6b472a", sideA: "#4a2e19", sideB: "#362010" },
        1.0
      );

      // Left & Right Wooden Captured-Piece Trays outside the board
      const leftTrayY = cy - sq * 5.45;
      const rightTrayY = cy + sq * 5.45;
      const traySpecs = [
        { y: leftTrayY, label: "COBOT CAPTURED" },
        { y: rightTrayY, label: "YOU CAPTURED" },
      ];
      for (const tr of traySpecs) {
        this.drawBox(
          [cx, tr.y, -0.003],
          [sq * 7.8, sq * 2.05, 0.010],
          basis,
          { top: "#4a2e19", sideA: "#311d0f", sideB: "#221308" },
          1.0
        );
        this.drawBox(
          [cx, tr.y, 0.001],
          [sq * 7.35, sq * 1.68, 0.004],
          basis,
          { top: "#1a3d2c", sideA: "#132d20", sideB: "#0e2218" },
          1.0
        );
        const lp = this.project([cx + sq * 4.05, tr.y, 0.004], basis);
        if (lp) {
          ctx.save();
          ctx.font = `700 ${Math.max(8, Math.round(sq * 0.25 * lp.s))}px Inter, sans-serif`;
          ctx.textAlign = "center";
          ctx.textBaseline = "middle";
          ctx.fillStyle = "rgba(245, 222, 179, 0.82)";
          ctx.fillText(tr.label, lp.x, lp.y);
          ctx.restore();
        }
      }

      // Gold brass inlay around the 8x8 playing grid
      const inlayCorners = [
        [cx - sq * 4.03, cy - sq * 4.03, z + 0.0005],
        [cx + sq * 4.03, cy - sq * 4.03, z + 0.0005],
        [cx + sq * 4.03, cy + sq * 4.03, z + 0.0005],
        [cx - sq * 4.03, cy + sq * 4.03, z + 0.0005],
      ].map((p) => this.project(p, basis));
      if (inlayCorners.every(Boolean)) {
        ctx.save();
        ctx.beginPath();
        ctx.moveTo(inlayCorners[0].x, inlayCorners[0].y);
        for (let k = 1; k < 4; k++) ctx.lineTo(inlayCorners[k].x, inlayCorners[k].y);
        ctx.closePath();
        ctx.strokeStyle = "rgba(212, 175, 55, 0.65)";
        ctx.lineWidth = 1.6;
        ctx.stroke();
        ctx.restore();
      }

      // Algebraic coordinates along wooden rim (a-h, 1-8)
      const files = ["a", "b", "c", "d", "e", "f", "g", "h"];
      for (let i = 0; i < 8; i++) {
        const fp = this.project([cx + 4.24 * sq, cy + (i - 3.5) * sq, z + 0.001], basis);
        if (fp) {
          ctx.save();
          ctx.font = `600 ${Math.max(8, Math.round(sq * 0.25 * fp.s))}px Inter, sans-serif`;
          ctx.textAlign = "center";
          ctx.textBaseline = "middle";
          ctx.fillStyle = "rgba(245, 222, 179, 0.78)";
          ctx.fillText(files[i], fp.x, fp.y);
          ctx.restore();
        }
        const rp = this.project([cx + (i - 3.5) * sq, cy - 4.24 * sq, z + 0.001], basis);
        if (rp) {
          ctx.save();
          ctx.font = `600 ${Math.max(8, Math.round(sq * 0.25 * rp.s))}px Inter, sans-serif`;
          ctx.textAlign = "center";
          ctx.textBaseline = "middle";
          ctx.fillStyle = "rgba(245, 222, 179, 0.78)";
          ctx.fillText(String(8 - i), rp.x, rp.y);
          ctx.restore();
        }
      }

      const legalSet = new Set((chess.legalTargets || []).map(([r, c]) => `${r},${c}`));
      const piecesToDraw = [];

      for (let r = 0; r < 8; r++) {
        for (let c = 0; c < 8; c++) {
          const sx = cx + (r - 3.5) * sq;
          const sy = cy + (c - 3.5) * sq;
          const hx = sq * 0.5;
          const corners = [
            [sx - hx, sy - hx, z],
            [sx + hx, sy - hx, z],
            [sx + hx, sy + hx, z],
            [sx - hx, sy + hx, z],
          ].map((p) => this.project(p, basis));
          if (!corners.every(Boolean)) continue;

          const isLight = (r + c) % 2 === 0;
          const isSel = chess.selected && chess.selected[0] === r && chess.selected[1] === c;
          const isLast = chess.lastMove && (
            (chess.lastMove.from[0] === r && chess.lastMove.from[1] === c) ||
            (chess.lastMove.to[0] === r && chess.lastMove.to[1] === c)
          );

          ctx.save();
          ctx.beginPath();
          ctx.moveTo(corners[0].x, corners[0].y);
          for (let k = 1; k < 4; k++) ctx.lineTo(corners[k].x, corners[k].y);
          ctx.closePath();
          ctx.fillStyle = isSel ? "#60a5fa" : isLast ? (isLight ? "#fde68a" : "#d97706") : (isLight ? "#f0dfc2" : "#7b5236");
          ctx.fill();
          ctx.strokeStyle = "rgba(0, 0, 0, 0.14)";
          ctx.lineWidth = 0.7;
          ctx.stroke();

          if (legalSet.has(`${r},${c}`)) {
            const mp = this.project([sx, sy, z + 0.001], basis);
            if (mp) {
              ctx.fillStyle = "rgba(29, 111, 242, 0.78)";
              ctx.beginPath();
              ctx.arc(mp.x, mp.y, Math.max(3, sq * 0.16 * mp.s), 0, Math.PI * 2);
              ctx.fill();
            }
          }
          ctx.restore();

          const piece = chess.game.board[r][c];
          if (piece && !(chess.hiddenSquare && chess.hiddenSquare[0] === r && chess.hiddenSquare[1] === c)) {
            const dp = this.project([sx, sy, z + 0.02], basis);
            piecesToDraw.push({
              depth: dp ? dp.z : 10,
              pos: [sx, sy, z],
              piece,
              scale: 1.0,
            });
          }
        }
      }

      // Add captured White pieces (captured by Cobot) to left tray
      const capW = chess.game.capturedWhite || [];
      const showCapWCount = chess.pendingCapturedWhite ? Math.max(0, capW.length - 1) : capW.length;
      for (let i = 0; i < showCapWCount; i++) {
        const row = i % 8;
        const col = Math.floor(i / 8);
        const px = cx + (row - 3.5) * (sq * 0.86);
        const py = leftTrayY + (col === 0 ? -sq * 0.40 : sq * 0.40);
        const dp = this.project([px, py, z + 0.015], basis);
        piecesToDraw.push({
          depth: dp ? dp.z : 10,
          pos: [px, py, z],
          piece: capW[i],
          scale: 0.78,
        });
      }

      // Add captured Black pieces (captured by You) to right tray
      const capB = chess.game.capturedBlack || [];
      for (let i = 0; i < capB.length; i++) {
        const row = i % 8;
        const col = Math.floor(i / 8);
        const px = cx + (row - 3.5) * (sq * 0.86);
        const py = rightTrayY + (col === 0 ? -sq * 0.40 : sq * 0.40);
        const dp = this.project([px, py, z + 0.015], basis);
        piecesToDraw.push({
          depth: dp ? dp.z : 10,
          pos: [px, py, z],
          piece: capB[i],
          scale: 0.78,
        });
      }

      // Draw all 3D Staunton chess pieces sorted back-to-front
      piecesToDraw.sort((a, b) => b.depth - a.depth);
      for (const item of piecesToDraw) {
        this.drawChessPiece3D(item.pos, item.piece, sq, basis, item.scale);
      }
    }

    drawWorktable(model, basis, trays) {
      const ctx = this.ctx;
      const w = model.tableSize.w * 0.5;
      const d = model.tableSize.d * 0.5;
      // Place cobot near the rear edge of the table (0.14 m from back) so the whole table is in front
      const xOffset = w - (model.id === "nova2" ? 0.14 : 0.18);

      // 4 Clean Table Legs supporting the worktable down to room floor (z=-0.26)
      const legZ0 = -0.26;
      const legZ1 = -0.044;
      const legInset = 0.05;
      const legCoords = [
        [xOffset - w + legInset, -d + legInset],
        [xOffset + w - legInset, -d + legInset],
        [xOffset + w - legInset,  d - legInset],
        [xOffset - w + legInset,  d - legInset],
      ];
      for (const [lx, ly] of legCoords) {
        this.drawCylinder3D(
          [lx, ly, legZ0], [lx, ly, legZ1], 0.017, 0.017, basis,
          { base: [51, 65, 85], cap: [30, 41, 59], ambient: 0.45, diffuse: 0.55, shininess: 30, specStrength: 0.35 },
          10, true, false
        );
      }

      // Tabletop slab (slightly recessed below z=0 surface so robot mounts flush at z=0)
      this.drawBox(
        [xOffset, 0, -0.022],
        [w * 2, d * 2, 0.044],
        basis,
        { top: "#3b475c", sideA: "#2a3344", sideB: "#202836" },
        1.0
      );

      // Batched optical breadboard mounting hole pattern on worktable (1 draw call)
      ctx.save();
      ctx.fillStyle = "rgba(9, 13, 20, 0.42)";
      ctx.beginPath();
      const holeStep = model.id === "nova2" ? 0.08 : 0.10;
      for (let hx = xOffset - w + holeStep * 0.75; hx <= xOffset + w - holeStep * 0.5; hx += holeStep) {
        for (let hy = -d + holeStep * 0.75; hy <= d - holeStep * 0.5; hy += holeStep) {
          const hp = this.project([hx, hy, 0.001], basis);
          if (hp && hp.z > 0.2) {
            const r = Math.max(1, 0.003 * hp.s);
            ctx.moveTo(hp.x + r, hp.y);
            ctx.arc(hp.x, hp.y, r, 0, Math.PI * 2);
          }
        }
      }
      ctx.fill();
      ctx.restore();

      // Subtle glowing tabletop rim
      const corners = [
        [xOffset - w, -d, 0.001],
        [xOffset + w, -d, 0.001],
        [xOffset + w,  d, 0.001],
        [xOffset - w,  d, 0.001],
      ];
      for (let i = 0; i < 4; i++) {
        this.drawLine3D(corners[i], corners[(i + 1) % 4], basis, "rgba(0, 194, 209, 0.25)", 1.3);
      }

      // Draw trays
      for (const tray of trays) {
        const hw = tray.w * 0.5;
        const hd = tray.d * 0.5;
        const c = [
          [tray.x - hw, tray.y - hd, 0.002],
          [tray.x + hw, tray.y - hd, 0.002],
          [tray.x + hw, tray.y + hd, 0.002],
          [tray.x - hw, tray.y + hd, 0.002],
        ];
        const pp = c.map((p) => this.project(p, basis));
        if (pp.every(Boolean)) {
          ctx.save();
          ctx.beginPath();
          ctx.moveTo(pp[0].x, pp[0].y);
          for (let i = 1; i < 4; i++) ctx.lineTo(pp[i].x, pp[i].y);
          ctx.closePath();
          ctx.fillStyle = tray.fill;
          ctx.fill();
          ctx.strokeStyle = tray.stroke;
          ctx.lineWidth = 1.4;
          ctx.stroke();

          // Tray label
          const lp = this.project([tray.x, tray.y + hd + 0.036, 0.002], basis);
          if (lp) {
            ctx.fillStyle = tray.labelColor;
            ctx.font = "700 10px Inter, Segoe UI, sans-serif";
            ctx.textAlign = "center";
            ctx.fillText(tray.label, lp.x, lp.y);
          }
          ctx.restore();
        }
      }
    }

    drawGrid(model, basis) {
      const ctx = this.ctx;
      const extent = Math.ceil(model.reachM * 2.2 * 10) / 10;
      const step = 0.1;
      const buckets = {
        minor: { col: "rgba(51, 65, 85, 0.07)", w: 0.7, lines: [] },
        major: { col: "rgba(51, 65, 85, 0.18)", w: 1.0, lines: [] },
        axis:  { col: "rgba(29, 111, 242, 0.25)", w: 1.1, lines: [] },
      };
      for (let v = -extent; v <= extent + 1e-4; v += step) {
        const r = Math.round(v * 10);
        const key = r === 0 ? "axis" : (r % 5 === 0 ? "major" : "minor");
        const p1 = this.project([v, -extent, -0.045], basis);
        const p2 = this.project([v, extent, -0.045], basis);
        if (p1 && p2) buckets[key].lines.push(p1.x, p1.y, p2.x, p2.y);
        const p3 = this.project([-extent, v, -0.045], basis);
        const p4 = this.project([extent, v, -0.045], basis);
        if (p3 && p4) buckets[key].lines.push(p3.x, p3.y, p4.x, p4.y);
      }
      ctx.save();
      for (const b of Object.values(buckets)) {
        if (b.lines.length === 0) continue;
        ctx.strokeStyle = b.col;
        ctx.lineWidth = b.w;
        ctx.beginPath();
        for (let i = 0; i < b.lines.length; i += 4) {
          ctx.moveTo(b.lines[i], b.lines[i + 1]);
          ctx.lineTo(b.lines[i + 2], b.lines[i + 3]);
        }
        ctx.stroke();
      }
      ctx.restore();
    }

    drawReachDome(model, basis) {
      const R = model.reachM;
      const baseZ = model.dh[0].d;
      // Floor reach circle
      this.drawRing3D([0, 0, 0.003], R, basis, "rgba(0, 194, 209, 0.42)", "rgba(0, 194, 209, 0.04)", 1.3, [6, 6]);
      // Meridian arcs
      const arcs = 6;
      for (let k = 0; k < arcs; k++) {
        const phi = (k / arcs) * Math.PI * 2;
        const cx = Math.cos(phi), sy = Math.sin(phi);
        for (let i = 0; i < 20; i++) {
          const t0 = (i / 20) * Math.PI * 0.52;
          const t1 = ((i + 1) / 20) * Math.PI * 0.52;
          const a = [cx * R * Math.cos(t0), sy * R * Math.cos(t0), baseZ + R * Math.sin(t0)];
          const b = [cx * R * Math.cos(t1), sy * R * Math.cos(t1), baseZ + R * Math.sin(t1)];
          this.drawLine3D(a, b, basis, "rgba(0, 194, 209, 0.16)", 1);
        }
      }
      // Latitude rings
      for (const el of [0.35, 0.78, 1.15]) {
        this.drawRing3D(
          [0, 0, baseZ + R * Math.sin(el)],
          R * Math.cos(el),
          basis,
          "rgba(0, 194, 209, 0.14)",
          null,
          0.9
        );
      }
    }

    /**
     * Draw a true 3D perspective-projected tapered cylinder with Blinn-Phong lighting
     * (diffuse key light + specular highlight + cool rim bounce) and optional 3D end-caps.
     */
    drawCylinder3D(a, b, rA, rB, basis, mat, segs = 18, capStart = true, capEnd = true) {
      const axis = K.vecSub(b, a);
      const len = K.vecLen(axis);
      if (len < 1e-5) return;
      const dir = K.vecScale(axis, 1 / len);

      // Build orthonormal basis (u, v, dir) around cylinder axis
      const ref = Math.abs(dir[2]) < 0.9 ? [0, 0, 1] : [1, 0, 0];
      const u = K.vecNorm(K.vecCross(ref, dir));
      const v = K.vecNorm(K.vecCross(dir, u));

      const ringA = [];
      const ringB = [];
      const normals = [];
      for (let i = 0; i < segs; i++) {
        const th = (i / segs) * Math.PI * 2;
        const ct = Math.cos(th), st = Math.sin(th);
        const n = [u[0] * ct + v[0] * st, u[1] * ct + v[1] * st, u[2] * ct + v[2] * st];
        normals.push(n);
        ringA.push([a[0] + n[0] * rA, a[1] + n[1] * rA, a[2] + n[2] * rA]);
        ringB.push([b[0] + n[0] * rB, b[1] + n[1] * rB, b[2] + n[2] * rB]);
      }

      const pA = ringA.map((p) => this.project(p, basis));
      const pB = ringB.map((p) => this.project(p, basis));
      const cA = this.project(a, basis);
      const cB = this.project(b, basis);
      if (!cA || !cB || pA.some((p) => !p) || pB.some((p) => !p)) return;

      const quads = [];
      const rimDir = K.vecNorm([-0.6, 0.5, 0.4]);

      for (let i = 0; i < segs; i++) {
        const j = (i + 1) % segs;
        const nMid = K.vecNorm([
          (normals[i][0] + normals[j][0]) * 0.5,
          (normals[i][1] + normals[j][1]) * 0.5,
          (normals[i][2] + normals[j][2]) * 0.5,
        ]);
        const midWorld = [
          (ringA[i][0] + ringA[j][0] + ringB[i][0] + ringB[j][0]) * 0.25,
          (ringA[i][1] + ringA[j][1] + ringB[i][1] + ringB[j][1]) * 0.25,
          (ringA[i][2] + ringA[j][2] + ringB[i][2] + ringB[j][2]) * 0.25,
        ];
        const toCam = K.vecNorm(K.vecSub(basis.eye, midWorld));
        // Backface cull
        if (K.vecDot(nMid, toCam) < -0.08) continue;

        const diff = Math.max(0, K.vecDot(nMid, this.lightDir));
        const halfVec = K.vecNorm(K.vecAdd(this.lightDir, toCam));
        const spec = Math.pow(Math.max(0, K.vecDot(nMid, halfVec)), mat.shininess || 28) * (mat.specStrength ?? 0.45);
        const rim = Math.max(0, K.vecDot(nMid, rimDir)) * 0.16;
        const depth = (pA[i].z + pA[j].z + pB[i].z + pB[j].z) * 0.25;

        quads.push({
          depth,
          pts: [pA[i], pA[j], pB[j], pB[i]],
          color: shadeRgb(mat.base, mat.ambient + diff * mat.diffuse + rim, spec),
        });
      }

      // End caps when facing camera
      if (capStart) {
        const nStart = K.vecScale(dir, -1);
        const toCam = K.vecNorm(K.vecSub(basis.eye, a));
        if (K.vecDot(nStart, toCam) > 0) {
          const diff = Math.max(0, K.vecDot(nStart, this.lightDir));
          quads.push({
            depth: cA.z,
            pts: pA,
            color: shadeRgb(mat.cap || mat.base, mat.ambient + diff * mat.diffuse, 0.08),
          });
        }
      }
      if (capEnd) {
        const toCam = K.vecNorm(K.vecSub(basis.eye, b));
        if (K.vecDot(dir, toCam) > 0) {
          const diff = Math.max(0, K.vecDot(dir, this.lightDir));
          quads.push({
            depth: cB.z,
            pts: pB,
            color: shadeRgb(mat.cap || mat.base, mat.ambient + diff * mat.diffuse, 0.08),
          });
        }
      }

      quads.sort((q1, q2) => q2.depth - q1.depth);
      const ctx = this.ctx;
      ctx.save();
      for (const q of quads) {
        ctx.beginPath();
        ctx.moveTo(q.pts[0].x, q.pts[0].y);
        for (let k = 1; k < q.pts.length; k++) ctx.lineTo(q.pts[k].x, q.pts[k].y);
        ctx.closePath();
        ctx.fillStyle = q.color;
        ctx.fill();
        ctx.strokeStyle = q.color;
        ctx.lineWidth = 0.6;
        ctx.stroke();
      }
      ctx.restore();
    }

    /**
     * Draw a 3D servo motor joint housing oriented along the joint rotation axis `zAxis`.
     */
    drawServoJoint3D(center, zAxis, radiusM, widthM, basis, accentRing = null, boltRing = true) {
      const half = K.vecScale(K.vecNorm(zAxis), widthM * 0.5);
      const p0 = K.vecSub(center, half);
      const p1 = K.vecAdd(center, half);
      this.drawCylinder3D(
        p0, p1, radiusM, radiusM, basis,
        { base: [86, 128, 184], cap: [70, 108, 160], ambient: 0.48, diffuse: 0.52, shininess: 42, specStrength: 0.45 },
        22, true, true
      );

      // Subtle white-to-blue bevel & recessed cap detail
      const toCam = K.vecNorm(K.vecSub(basis.eye, center));
      const facing = K.vecDot(zAxis, toCam) >= 0 ? p1 : p0;
      const ref = Math.abs(zAxis[2]) < 0.9 ? [0, 0, 1] : [1, 0, 0];
      const u = K.vecNorm(K.vecCross(ref, zAxis));
      const v = K.vecNorm(K.vecCross(zAxis, u));

      const ctx = this.ctx;
      if (boltRing) {
        const br = radiusM * 0.68;
        for (let i = 0; i < 6; i++) {
          const th = (i / 6) * Math.PI * 2;
          const bp = [
            facing[0] + (u[0] * Math.cos(th) + v[0] * Math.sin(th)) * br,
            facing[1] + (u[1] * Math.cos(th) + v[1] * Math.sin(th)) * br,
            facing[2] + (u[2] * Math.cos(th) + v[2] * Math.sin(th)) * br,
          ];
          const pp = this.project(bp, basis);
          if (pp) {
            ctx.fillStyle = "rgba(226, 232, 240, 0.55)";
            ctx.beginPath();
            ctx.arc(pp.x, pp.y, Math.max(1.1, 0.0024 * pp.s), 0, Math.PI * 2);
            ctx.fill();
          }
        }
      }

      if (accentRing) {
        // Fast 2-pass concentric LED halo ring (avoids slow shadowBlur during zoom)
        ctx.save();
        ctx.beginPath();
        let started = false;
        const rr = radiusM * 1.03;
        for (let i = 0; i <= 24; i++) {
          const th = (i / 24) * Math.PI * 2;
          const wp = [
            center[0] + (u[0] * Math.cos(th) + v[0] * Math.sin(th)) * rr,
            center[1] + (u[1] * Math.cos(th) + v[1] * Math.sin(th)) * rr,
            center[2] + (u[2] * Math.cos(th) + v[2] * Math.sin(th)) * rr,
          ];
          const pp = this.project(wp, basis);
          if (!pp) continue;
          if (!started) { ctx.moveTo(pp.x, pp.y); started = true; }
          else ctx.lineTo(pp.x, pp.y);
        }
        ctx.closePath();
        ctx.globalAlpha = 0.28;
        ctx.strokeStyle = accentRing;
        ctx.lineWidth = 6.5;
        ctx.stroke();
        ctx.globalAlpha = 1.0;
        ctx.lineWidth = 2.6;
        ctx.stroke();
        ctx.restore();
      }
    }

    drawCapsule3D(a, b, radiusM, basis, style) {
      const mat = style.hi === "#ffffff"
        ? { base: [232, 238, 245], cap: [203, 213, 225], ambient: 0.50, diffuse: 0.52, shininess: 48, specStrength: 0.55 }
        : { base: [38, 49, 66], cap: [24, 32, 46], ambient: 0.36, diffuse: 0.60, shininess: 32, specStrength: 0.38 };
      this.drawCylinder3D(a, b, radiusM, radiusM, basis, mat, 16, true, true);
    }

    drawJointCap(pos, radiusM, basis, colorDark, accentRing = null) {
      const p = this.project(pos, basis);
      if (!p) return;
      const r = Math.max(2.5, radiusM * p.s);
      const ctx = this.ctx;
      ctx.save();
      const g = ctx.createRadialGradient(p.x - r * 0.3, p.y - r * 0.3, r * 0.1, p.x, p.y, r);
      g.addColorStop(0, "#4b5b73");
      g.addColorStop(0.55, colorDark);
      g.addColorStop(1, "#0b111a");
      ctx.fillStyle = g;
      ctx.beginPath();
      ctx.arc(p.x, p.y, r, 0, Math.PI * 2);
      ctx.fill();
      ctx.strokeStyle = "rgba(148, 163, 184, 0.25)";
      ctx.lineWidth = 0.9;
      ctx.stroke();

      if (accentRing) {
        ctx.strokeStyle = accentRing;
        ctx.lineWidth = Math.max(1.5, r * 0.18);
        ctx.shadowColor = accentRing;
        ctx.shadowBlur = 12;
        ctx.beginPath();
        ctx.arc(p.x, p.y, r * 0.78, 0, Math.PI * 2);
        ctx.stroke();
      }
      ctx.restore();
    }

    drawTriad(T, lengthM, basis, alpha = 1.0, label = null) {
      const o = K.mat4Pos(T);
      const ex = [o[0] + T[0] * lengthM, o[1] + T[4] * lengthM, o[2] + T[8] * lengthM];
      const ey = [o[0] + T[1] * lengthM, o[1] + T[5] * lengthM, o[2] + T[9] * lengthM];
      const ez = [o[0] + T[2] * lengthM, o[1] + T[6] * lengthM, o[2] + T[10] * lengthM];
      this.ctx.save();
      this.ctx.globalAlpha = alpha;
      this.drawLine3D(o, ex, basis, "#ef4444", 2);
      this.drawLine3D(o, ey, basis, "#22c55e", 2);
      this.drawLine3D(o, ez, basis, "#38bdf8", 2);
      if (label) {
        const p = this.project(o, basis);
        if (p) {
          this.ctx.fillStyle = "#1e293b";
          this.ctx.font = "700 9.5px JetBrains Mono, monospace";
          this.ctx.fillText(label, p.x + 8, p.y - 6);
        }
      }
      this.ctx.restore();
    }

    render(state) {
      const ctx = this.ctx;
      ctx.clearRect(0, 0, this.width, this.height);

      if (this.options.vrMode) {
        const halfW = this.width * 0.5;
        const ipdHalf = 0.032; // 64 mm human IPD

        // Left Eye
        ctx.save();
        ctx.beginPath();
        ctx.rect(0, 0, halfW, this.height);
        ctx.clip();
        this.renderScene(state, this.getCameraBasis(-ipdHalf, halfW * 0.5, this.height * 0.5, this.height * 0.92));
        ctx.restore();

        // Right Eye
        ctx.save();
        ctx.beginPath();
        ctx.rect(halfW, 0, halfW, this.height);
        ctx.clip();
        this.renderScene(state, this.getCameraBasis(ipdHalf, halfW * 1.5, this.height * 0.5, this.height * 0.92));
        ctx.restore();

        // Center Stereoscopic Divider
        ctx.save();
        ctx.strokeStyle = "rgba(15, 23, 42, 0.35)";
        ctx.lineWidth = 2;
        ctx.beginPath();
        ctx.moveTo(halfW, 0);
        ctx.lineTo(halfW, this.height);
        ctx.stroke();
        ctx.fillStyle = "rgba(15, 23, 42, 0.65)";
        ctx.font = "700 10px JetBrains Mono, monospace";
        ctx.fillText("VR LEFT EYE", 14, this.height - 54);
        ctx.fillText("VR RIGHT EYE", halfW + 14, this.height - 54);
        ctx.restore();
      } else {
        this.renderScene(state, this.getCameraBasis(0, this.width * 0.5, this.height * 0.5, this.height));
      }
    }

    renderScene(state, basis) {
      const { model, fk, cubes, trays, trail, previewPoints, showPreviewPath, ledColor, gripperOpen, ikTarget, showIkTarget, obstacle, safetyInfo, collision, chess } = state;
      const ctx = this.ctx;

      if (this.options.showGrid) this.drawGrid(model, basis);
      this.drawWorktable(model, basis, chess && chess.active ? [] : trays);
      if (chess && chess.active) {
        this.drawChessBoard3D(model, basis, chess);
      }

      // HRC Safety Zone Rings on floor
      if (this.options.showSafetyZones) {
        this.drawRing3D([0, 0, 0.002], model.reachM, basis, "rgba(245, 158, 11, 0.25)", null, 1.2, [5, 5]);
        this.drawRing3D([0, 0, 0.002], model.reachM * 0.62, basis, "rgba(16, 185, 129, 0.25)", null, 1.0);
        if (obstacle.enabled) {
          this.drawRing3D([obstacle.pos[0], obstacle.pos[1], 0.004], obstacle.warnDistM, basis, "rgba(245, 158, 11, 0.55)", "rgba(245, 158, 11, 0.06)", 1.4, [6, 4]);
          this.drawRing3D([obstacle.pos[0], obstacle.pos[1], 0.005], obstacle.stopDistM, basis, "rgba(239, 68, 68, 0.72)", "rgba(239, 68, 68, 0.12)", 1.6);
        }
      }

      if (this.options.showDome) this.drawReachDome(model, basis);

      // Soft directional cast shadows of robot arm on table z=0.002
      ctx.save();
      ctx.lineCap = "round";
      const shK = 0.22;
      for (let i = 0; i < fk.origins.length - 1; i++) {
        const a = fk.origins[i];
        const b = fk.origins[i + 1];
        const sa = [a[0] - this.lightDir[0] * a[2] * shK, a[1] - this.lightDir[1] * a[2] * shK, 0.002];
        const sb = [b[0] - this.lightDir[0] * b[2] * shK, b[1] - this.lightDir[1] * b[2] * shK, 0.002];
        const pa = this.project(sa, basis);
        const pb = this.project(sb, basis);
        if (!pa || !pb) continue;
        const r = Math.max(4, model.linkRadii[Math.min(i, model.linkRadii.length - 1)] * pa.s * 1.1);
        ctx.strokeStyle = "rgba(0, 0, 0, 0.30)";
        ctx.lineWidth = r * 2;
        ctx.beginPath();
        ctx.moveTo(pa.x, pa.y);
        ctx.lineTo(pb.x, pb.y);
        ctx.stroke();
      }
      ctx.restore();

      // Planned Script Path Preview
      if (showPreviewPath && previewPoints && previewPoints.length > 1) {
        for (let i = 1; i < previewPoints.length; i++) {
          this.drawLine3D(previewPoints[i - 1], previewPoints[i], basis, "rgba(245, 158, 11, 0.55)", 1.3, [4, 4]);
          const pt = this.project(previewPoints[i], basis);
          if (pt) {
            ctx.save();
            ctx.fillStyle = "#f59e0b";
            ctx.beginPath();
            ctx.arc(pt.x, pt.y, 2.5, 0, Math.PI * 2);
            ctx.fill();
            ctx.restore();
          }
        }
      }

      // TCP Trail
      if (this.options.showTrail && trail.length > 1) {
        ctx.save();
        for (let i = 1; i < trail.length; i++) {
          const t = i / trail.length;
          this.drawLine3D(
            trail[i - 1], trail[i], basis,
            `rgba(0, 210, 224, ${(t * 0.65).toFixed(3)})`,
            1.4 + t * 1.1
          );
        }
        ctx.restore();
      }

      // Flared pearl-white base pedestal + Nova blue J1 ring + 4 mounting bolts
      const novaBlueMat = { base: [86, 128, 184], cap: [70, 108, 160], ambient: 0.48, diffuse: 0.52, shininess: 42, specStrength: 0.45 };
      const pedestalWhite = { base: [240, 244, 249], cap: [215, 223, 234], ambient: 0.55, diffuse: 0.48, shininess: 52, specStrength: 0.55 };
      this.drawCylinder3D(
        [0, 0, 0.0], [0, 0, 0.125], model.baseRadius * 1.44, model.baseRadius * 0.98, basis,
        pedestalWhite, 24, false, true
      );
      this.drawCylinder3D(
        [0, 0, 0.125], [0, 0, 0.138], model.baseRadius * 1.00, model.baseRadius * 1.00, basis,
        novaBlueMat, 24, false, false
      );
      for (let b = 0; b < 4; b++) {
        const ang = (b * Math.PI) / 2 + Math.PI / 4;
        const bx = Math.cos(ang) * model.baseRadius * 1.24;
        const by = Math.sin(ang) * model.baseRadius * 1.24;
        const bp = this.project([bx, by, 0.008], basis);
        if (bp) {
          ctx.fillStyle = "#64748b";
          ctx.beginPath();
          ctx.arc(bp.x, bp.y, Math.max(1.6, 0.0048 * bp.s), 0, Math.PI * 2);
          ctx.fill();
        }
      }

      // Collect depth-sorted drawables (robot links, joint caps, gripper, cubes, obstacle)
      const drawables = [];

      // Cubes (hidden when Chess mode is active so board is clear)
      if (!chess || !chess.active) {
        for (const cube of cubes) {
          const depthProj = this.project(cube.pos, basis);
          if (!cube.held) {
            const sp = this.project([cube.pos[0], cube.pos[1], 0.003], basis);
            if (sp) {
              ctx.save();
              ctx.fillStyle = "rgba(0,0,0,0.34)";
              ctx.beginPath();
              ctx.ellipse(sp.x, sp.y, cube.size * 0.65 * sp.s, cube.size * 0.42 * sp.s, 0, 0, Math.PI * 2);
              ctx.fill();
              ctx.restore();
            }
          }
          drawables.push({
            depth: depthProj ? depthProj.z : 10,
            draw: () => this.drawBox(
              cube.pos,
              [cube.size, cube.size, cube.size],
              basis,
              { top: cube.color, sideA: cube.color, sideB: cube.color },
              1.0,
              cube.yaw || 0
            ),
          });
        }
      }

      // Held chess piece in gripper during cobot's physical move
      if (chess && chess.active && chess.heldPiecePos && chess.heldPiece) {
        const hp = this.project(chess.heldPiecePos, basis);
        drawables.push({
          depth: hp ? hp.z : 10,
          draw: () => this.drawChessPiece3D(chess.heldPiecePos, chess.heldPiece, chess.sqSizeM, basis, 0.92),
        });
      }

      // Dobot Nova signature glossy white shell style
      const novaWhite = (label = null) => ({
        hi: "#ffffff",
        spec: "#f1f5f9",
        mid: "#cbd5e1",
        lo: "#64748b",
        edge: "rgba(15, 23, 42, 0.55)",
        label,
      });
      const darkAnodized = {
        hi: "#475569",
        spec: "#334155",
        mid: "#1e293b",
        lo: "#0f172a",
        edge: "rgba(15, 23, 42, 0.8)",
      };

      const pts = fk.origins;
      const hitSet = new Set(collision && collision.collided ? collision.collidingLinks : []);
      const pearlWhite = { base: [242, 246, 250], cap: [215, 223, 234], ambient: 0.55, diffuse: 0.48, shininess: 54, specStrength: 0.58 };
      const novaBlue = { base: [86, 128, 184], cap: [70, 108, 160], ambient: 0.48, diffuse: 0.52, shininess: 42, specStrength: 0.45 };
      const chromeFlange = { base: [195, 204, 216], cap: [148, 163, 184], ambient: 0.52, diffuse: 0.55, shininess: 68, specStrength: 0.72 };
      const collisionRed = { base: [239, 68, 68], cap: [185, 28, 28], ambient: 0.55, diffuse: 0.55, shininess: 48, specStrength: 0.60 };

      for (let i = 0; i < 6; i++) {
        const a = pts[i];
        const b = pts[i + 1];
        const mid = [(a[0] + b[0]) * 0.5, (a[1] + b[1]) * 0.5, (a[2] + b[2]) * 0.5];
        const mp = this.project(mid, basis);
        const rad = model.linkRadii[i];
        const rA = i === 1 || i === 2 ? rad * 1.06 : rad;
        const rB = i === 1 || i === 2 ? rad * 0.92 : rad * 0.96;
        const linkMat = hitSet.has(i) ? collisionRed : (i === 1 ? novaBlue : pearlWhite);
        drawables.push({
          depth: mp ? mp.z : 10,
          draw: () => {
            if (i === 1) {
              // Nova signature blue fluted upper arm shell + longitudinal rib highlights
              this.drawCylinder3D(a, b, rA, rB, basis, linkMat, 18, true, true);
              const dir = K.vecNorm(K.vecSub(b, a));
              const ref = Math.abs(dir[2]) < 0.9 ? [0, 0, 1] : [1, 0, 0];
              const u = K.vecNorm(K.vecCross(ref, dir));
              for (const sgn of [-0.45, 0, 0.45]) {
                const off = K.vecScale(u, rA * sgn);
                this.drawLine3D(K.vecAdd(a, off), K.vecAdd(b, off), basis, "rgba(219, 234, 254, 0.45)", 1.3);
              }
            } else if (i === 5) {
              // Wrist barrel (pearl white) + thin blue collar + brushed stainless steel J6 flange
              const split = [a[0] + (b[0] - a[0]) * 0.55, a[1] + (b[1] - a[1]) * 0.55, a[2] + (b[2] - a[2]) * 0.55];
              const collarEnd = [a[0] + (b[0] - a[0]) * 0.63, a[1] + (b[1] - a[1]) * 0.63, a[2] + (b[2] - a[2]) * 0.63];
              this.drawCylinder3D(a, split, rA, rA, basis, hitSet.has(i) ? collisionRed : pearlWhite, 18, true, false);
              this.drawCylinder3D(split, collarEnd, rA * 1.03, rA * 1.03, basis, novaBlue, 18, false, false);
              this.drawCylinder3D(collarEnd, b, rB * 1.02, rB * 1.02, basis, hitSet.has(i) ? collisionRed : chromeFlange, 18, false, true);
            } else {
              this.drawCylinder3D(a, b, rA, rB, basis, linkMat, 18, true, true);
            }
          },
        });
      }

      // True 3D Joint Servo Housings & Wrist LED Halo Ring
      for (let i = 1; i <= 5; i++) {
        const jp = this.project(pts[i], basis);
        const r = model.linkRadii[Math.min(i, 5)] * 1.15;
        const w = r * 1.55;
        const isWristLed = i === 5;
        drawables.push({
          depth: jp ? jp.z - 0.004 : 10,
          draw: () => this.drawServoJoint3D(
            pts[i],
            fk.zAxes[i],
            isWristLed ? r * 1.12 : r,
            isWristLed ? w * 1.05 : w,
            basis,
            isWristLed ? ledColor : null,
            true
          ),
        });
      }

      // Parallel-jaw electric gripper on flange -> TCP
      const flangeT = fk.flange;
      const gripperMid = K.transformPoint(flangeT, [0, 0, model.gripperLen * 0.34]);
      const gp = this.project(gripperMid, basis);
        drawables.push({
          depth: gp ? gp.z - 0.005 : 10,
          draw: () => {
            const flangePos = K.mat4Pos(flangeT);
            const housingEnd = K.transformPoint(flangeT, [0, 0, model.gripperLen * 0.42]);
            const gripStyle = hitSet.has(6)
              ? { hi: "#ef4444", spec: "#fca5a5", mid: "#dc2626", lo: "#991b1b", edge: "rgba(127,29,29,0.9)" }
              : darkAnodized;
            this.drawCapsule3D(flangePos, housingEnd, model.linkRadii[5] * 0.98, basis, gripStyle);

          // Left & right 3D fingers + machined rail + cyan gripping pads
          const spread = 0.014 + gripperOpen * 0.026;
          const barL = K.transformPoint(flangeT, [-spread, 0, model.gripperLen * 0.40]);
          const barR = K.transformPoint(flangeT, [ spread, 0, model.gripperLen * 0.40]);
          const railL = K.transformPoint(flangeT, [-0.042, 0, model.gripperLen * 0.36]);
          const railR = K.transformPoint(flangeT, [ 0.042, 0, model.gripperLen * 0.36]);
          const tipL = K.transformPoint(flangeT, [-spread, 0, model.gripperLen * 0.96]);
          const tipR = K.transformPoint(flangeT, [ spread, 0, model.gripperLen * 0.96]);
          this.drawCylinder3D(railL, railR, 0.008, 0.008, basis, { base: [71, 85, 105], cap: [51, 65, 85], ambient: 0.45, diffuse: 0.55, shininess: 40, specStrength: 0.4 }, 10, true, true);
          this.drawCapsule3D(barL, tipL, 0.007, basis, darkAnodized);
          this.drawCapsule3D(barR, tipR, 0.007, basis, darkAnodized);

          // 3D Cyan fingertip contact pads
          const padMat = { base: [0, 194, 209], cap: [0, 150, 165], ambient: 0.55, diffuse: 0.50, shininess: 45, specStrength: 0.55 };
          const padL0 = K.transformPoint(flangeT, [-spread + 0.004, 0, model.gripperLen * 0.84]);
          const padL1 = K.transformPoint(flangeT, [-spread + 0.004, 0, model.gripperLen * 1.03]);
          const padR0 = K.transformPoint(flangeT, [ spread - 0.004, 0, model.gripperLen * 0.84]);
          const padR1 = K.transformPoint(flangeT, [ spread - 0.004, 0, model.gripperLen * 1.03]);
          this.drawCylinder3D(padL0, padL1, 0.005, 0.004, basis, padMat, 10, true, true);
          this.drawCylinder3D(padR0, padR1, 0.005, 0.004, basis, padMat, 10, true, true);
        },
      });

      // Virtual human/obstacle proximity beacon
      if (obstacle.enabled) {
        const op = this.project(obstacle.pos, basis);
        const obsColor = safetyInfo.level === "stop"
          ? "#ef4444"
          : safetyInfo.level === "warn"
            ? "#f59e0b"
            : "#38bdf8";
        drawables.push({
          depth: op ? op.z : 10,
          draw: () => {
            // Drop pole to table
            this.drawLine3D([obstacle.pos[0], obstacle.pos[1], 0.004], obstacle.pos, basis, `${obsColor}88`, 1.4, [4, 4]);
            if (op) {
              const r = Math.max(8, 0.036 * op.s);
              ctx.save();
              ctx.shadowColor = obsColor;
              ctx.shadowBlur = 18;
              const g = ctx.createRadialGradient(op.x - r * 0.3, op.y - r * 0.3, 2, op.x, op.y, r);
              g.addColorStop(0, "#ffffff");
              g.addColorStop(0.45, obsColor);
              g.addColorStop(1, "rgba(15, 23, 42, 0.85)");
              ctx.fillStyle = g;
              ctx.beginPath();
              ctx.arc(op.x, op.y, r, 0, Math.PI * 2);
              ctx.fill();
              ctx.restore();

              ctx.save();
              ctx.fillStyle = "#f8fafc";
              ctx.font = "700 10px JetBrains Mono, monospace";
              ctx.textAlign = "center";
              ctx.fillText(`OBS ${Math.round(safetyInfo.distanceM * 1000)}mm`, op.x, op.y - r - 8);
              ctx.restore();
            }
          },
        });
      }

      // Render back-to-front
      drawables.sort((a, b) => b.depth - a.depth);
      for (const d of drawables) d.draw();

      // Shortest safety vector dashed line from closest link to obstacle
      if (obstacle.enabled && safetyInfo.closestLinkIdx >= 0) {
        const li = safetyInfo.closestLinkIdx;
        const linkMid = li < 6
          ? [
              (pts[li][0] + pts[li + 1][0]) * 0.5,
              (pts[li][1] + pts[li + 1][1]) * 0.5,
              (pts[li][2] + pts[li + 1][2]) * 0.5,
            ]
          : K.mat4Pos(fk.tcp);
        const lineCol = safetyInfo.level === "stop"
          ? "#ef4444"
          : safetyInfo.level === "warn"
            ? "#f59e0b"
            : "rgba(148, 163, 184, 0.55)";
        this.drawLine3D(linkMid, obstacle.pos, basis, lineCol, 1.5, [4, 4]);
      }

      // Coordinate Frames
      if (this.options.showFrames) {
        this.drawTriad(K.mat4Identity(), 0.10, basis, 0.9, "BASE");
        this.drawTriad(fk.tcp, 0.08, basis, 0.95, "TCP");
      }

      // 3D Collision Contact Marker
      if (collision && collision.collided && collision.contactPoint) {
        const cp = this.project(collision.contactPoint, basis);
        if (cp) {
          ctx.save();
          ctx.strokeStyle = "#ef4444";
          ctx.fillStyle = "rgba(239, 68, 68, 0.25)";
          ctx.shadowColor = "#ef4444";
          ctx.shadowBlur = 16;
          ctx.lineWidth = 2.2;
          ctx.beginPath();
          ctx.arc(cp.x, cp.y, 14, 0, Math.PI * 2);
          ctx.fill();
          ctx.stroke();

          ctx.beginPath();
          ctx.moveTo(cp.x - 18, cp.y - 18); ctx.lineTo(cp.x + 18, cp.y + 18);
          ctx.moveTo(cp.x + 18, cp.y - 18); ctx.lineTo(cp.x - 18, cp.y + 18);
          ctx.stroke();

          ctx.fillStyle = "#b91c1c";
          ctx.font = "800 10.5px JetBrains Mono, monospace";
          ctx.textAlign = "center";
          ctx.fillText(`COLLISION (${collision.type.toUpperCase()})`, cp.x, cp.y - 20);
          ctx.restore();
        }
      }

      // Chess Win Celebration (Confetti) or Loss (Sad Rain) Overlay
      if (chess && chess.active && chess.endMood && chess.particles) {
        ctx.save();
        if (chess.endMood === "lose") {
          ctx.fillStyle = "rgba(15, 23, 42, 0.22)";
          ctx.fillRect(0, 0, this.width, this.height);
        }
        for (const p of chess.particles) {
          if (chess.endMood === "win") {
            ctx.save();
            ctx.translate(p.x * this.width, p.y * this.height);
            ctx.rotate(p.rot);
            ctx.fillStyle = p.color;
            ctx.fillRect(-p.size * 0.5, -p.size * 0.28, p.size, p.size * 0.56);
            ctx.restore();
          } else {
            ctx.strokeStyle = "rgba(96, 165, 250, 0.65)";
            ctx.lineWidth = 1.6;
            ctx.beginPath();
            const rx = p.x * this.width;
            const ry = p.y * this.height;
            ctx.moveTo(rx, ry);
            ctx.lineTo(rx - 2, ry + p.size * 1.8);
            ctx.stroke();
          }
        }

        // Result Banner
        const msg = chess.endMood === "win"
          ? "VICTORY! YOU WIN BY CHECKMATE"
          : chess.endMood === "lose"
            ? "CHECKMATE — COBOT WINS"
            : "DRAW BY STALEMATE";
        const bg = chess.endMood === "win"
          ? "rgba(5, 150, 105, 0.92)"
          : chess.endMood === "lose"
            ? "rgba(30, 41, 59, 0.92)"
            : "rgba(71, 85, 105, 0.92)";
        ctx.font = "800 15px Inter, Segoe UI, sans-serif";
        const tw = ctx.measureText(msg).width + 38;
        const bx = (this.width - tw) * 0.5;
        const by = 58;
        ctx.fillStyle = bg;
        ctx.beginPath();
        ctx.roundRect(bx, by, tw, 36, 18);
        ctx.fill();
        ctx.fillStyle = "#ffffff";
        ctx.textAlign = "center";
        ctx.textBaseline = "middle";
        ctx.fillText(msg, this.width * 0.5, by + 18);
        ctx.restore();
      }

      // IK Target Marker
      if (showIkTarget && ikTarget) {
        const tp = this.project(ikTarget.pos, basis);
        this.drawRing3D([ikTarget.pos[0], ikTarget.pos[1], 0.003], 0.036, basis, "rgba(0, 194, 209, 0.65)", "rgba(0, 194, 209, 0.10)", 1.3, [3, 3]);
        this.drawLine3D([ikTarget.pos[0], ikTarget.pos[1], 0.003], ikTarget.pos, basis, "rgba(0, 194, 209, 0.4)", 1, [3, 3]);
        if (tp) {
          ctx.save();
          ctx.strokeStyle = "#00c2d1";
          ctx.lineWidth = 1.6;
          ctx.beginPath();
          ctx.arc(tp.x, tp.y, 9, 0, Math.PI * 2);
          ctx.stroke();
          ctx.beginPath();
          ctx.moveTo(tp.x - 13, tp.y); ctx.lineTo(tp.x + 13, tp.y);
          ctx.moveTo(tp.x, tp.y - 13); ctx.lineTo(tp.x, tp.y + 13);
          ctx.stroke();
          ctx.restore();
        }
      }
    }
  }

  function shadeRgb(rgb, factor, spec = 0) {
    const r = Math.min(255, Math.max(0, Math.round(rgb[0] * factor + spec * 255)));
    const g = Math.min(255, Math.max(0, Math.round(rgb[1] * factor + spec * 255)));
    const b = Math.min(255, Math.max(0, Math.round(rgb[2] * factor + spec * 255)));
    return `rgb(${r},${g},${b})`;
  }

  function shadeHex(hex, factor) {
    const clean = hex.replace("#", "");
    const r = Math.min(255, Math.max(0, Math.round(parseInt(clean.slice(0, 2), 16) * factor)));
    const g = Math.min(255, Math.max(0, Math.round(parseInt(clean.slice(2, 4), 16) * factor)));
    const b = Math.min(255, Math.max(0, Math.round(parseInt(clean.slice(4, 6), 16) * factor)));
    return `rgb(${r},${g},${b})`;
  }

  global.NovaRenderer = NovaRenderer;
})(typeof window !== "undefined" ? window : globalThis);
