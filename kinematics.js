(function (global) {
  "use strict";

  const DEG2RAD = Math.PI / 180;
  const RAD2DEG = 180 / Math.PI;

  /**
   * Dobot Nova 2 & Nova 5 model definitions.
   * Working radius, payload, weight, repeatability, max TCP speed, max joint speed,
   * and joint limits follow published Dobot specifications.
   * Standard DH link lengths (a, d, alpha) use UR-class 6-DOF proportions scaled to
   * match the published 625 mm (Nova 2) and 850 mm (Nova 5) working radius.
   */
  const MODELS = {
    nova2: {
      id: "nova2",
      name: "Dobot Nova 2",
      shortName: "Nova 2",
      payloadKg: 2.0,
      reachM: 0.625,
      weightKg: 11,
      repeatabilityMm: 0.05,
      maxTcpSpeedMs: 1.6,
      maxJointSpeedDeg: 135,
      baseRadius: 0.074, // bigger, stable pedestal base
      linkRadii: [0.048, 0.042, 0.036, 0.030, 0.028, 0.025],
      gripperLen: 0.095,
      // Standard DH: [a (m), d (m), alpha (rad), thetaOffset (rad)]
      // Frame Z is vertical up at base (world +Z).
      dh: [
        { a: 0.0,    d: 0.245, alpha:  Math.PI / 2, offset: 0 },
        { a: -0.280, d: 0.0,   alpha:  0,           offset: -Math.PI / 2 },
        { a: -0.245, d: 0.0,   alpha:  0,           offset: 0 },
        { a: 0.0,    d: 0.105, alpha:  Math.PI / 2, offset: Math.PI },
        { a: 0.0,    d: 0.092, alpha: -Math.PI / 2, offset: 0 },
        { a: 0.0,    d: 0.075, alpha:  0,           offset: 0 },
      ],
      limitsDeg: [
        [-180, 180],
        [-180, 180],
        [-180, 180],
        [-180, 180],
        [-180, 180],
        [-180, 180],
      ],
      presetsDeg: {
        home:       [0,   -18, -76,  94,  90,  0],
        ready:      [0,   -24, -84, 108,  90,  0],
        pickLeft:   [-35, -30, -82, 112,  90, -35],
        placeRight: [35,  -30, -82, 112,  90,  35],
        inspect:    [18,  -38, -52,  90,  90,  15],
        park:       [0,    12, -135, 123, 90,  0],
      },
      tableSize: { w: 1.28, d: 0.90, z: 0.0 },
    },

    nova5: {
      id: "nova5",
      name: "Dobot Nova 5",
      shortName: "Nova 5",
      payloadKg: 5.0,
      reachM: 0.850,
      weightKg: 14,
      repeatabilityMm: 0.05,
      maxTcpSpeedMs: 2.0,
      maxJointSpeedDeg: 100,
      baseRadius: 0.092, // bigger, stable pedestal base
      linkRadii: [0.058, 0.050, 0.042, 0.035, 0.032, 0.028],
      gripperLen: 0.110,
      dh: [
        { a: 0.0,    d: 0.295, alpha:  Math.PI / 2, offset: 0 },
        { a: -0.390, d: 0.0,   alpha:  0,           offset: -Math.PI / 2 },
        { a: -0.350, d: 0.0,   alpha:  0,           offset: 0 },
        { a: 0.0,    d: 0.128, alpha:  Math.PI / 2, offset: Math.PI },
        { a: 0.0,    d: 0.110, alpha: -Math.PI / 2, offset: 0 },
        { a: 0.0,    d: 0.090, alpha:  0,           offset: 0 },
      ],
      limitsDeg: [
        [-180, 180],
        [-180, 180],
        [-180, 180],
        [-180, 180],
        [-180, 180],
        [-180, 180],
      ],
      presetsDeg: {
        home:       [0,   -18, -76,  94,  90,  0],
        ready:      [0,   -24, -84, 108,  90,  0],
        pickLeft:   [-35, -30, -82, 112,  90, -35],
        placeRight: [35,  -30, -82, 112,  90,  35],
        inspect:    [18,  -38, -52,  90,  90,  15],
        park:       [0,    12, -135, 123, 90,  0],
      },
      tableSize: { w: 1.66, d: 1.12, z: 0.0 },
    },
  };

  // --- 4x4 row-major matrix helpers (Float64Array[16]) ---
  function mat4Identity() {
    const m = new Float64Array(16);
    m[0] = m[5] = m[10] = m[15] = 1;
    return m;
  }

  function mat4Mul(A, B, out) {
    const r = out || new Float64Array(16);
    for (let i = 0; i < 4; i++) {
      const a0 = A[i * 4], a1 = A[i * 4 + 1], a2 = A[i * 4 + 2], a3 = A[i * 4 + 3];
      r[i * 4]     = a0 * B[0] + a1 * B[4] + a2 * B[8]  + a3 * B[12];
      r[i * 4 + 1] = a0 * B[1] + a1 * B[5] + a2 * B[9]  + a3 * B[13];
      r[i * 4 + 2] = a0 * B[2] + a1 * B[6] + a2 * B[10] + a3 * B[14];
      r[i * 4 + 3] = a0 * B[3] + a1 * B[7] + a2 * B[11] + a3 * B[15];
    }
    return r;
  }

  function mat4DH(a, d, alpha, theta) {
    const ct = Math.cos(theta), st = Math.sin(theta);
    const ca = Math.cos(alpha), sa = Math.sin(alpha);
    return Float64Array.from([
      ct, -st * ca,  st * sa, a * ct,
      st,  ct * ca, -ct * sa, a * st,
      0,   sa,       ca,      d,
      0,   0,        0,       1,
    ]);
  }

  function mat4Pos(T) {
    return [T[3], T[7], T[11]];
  }

  function mat4ZAxis(T) {
    return [T[2], T[6], T[10]];
  }

  function vecSub(a, b) {
    return [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
  }

  function vecAdd(a, b) {
    return [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
  }

  function vecScale(a, s) {
    return [a[0] * s, a[1] * s, a[2] * s];
  }

  function vecDot(a, b) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  }

  function vecCross(a, b) {
    return [
      a[1] * b[2] - a[2] * b[1],
      a[2] * b[0] - a[0] * b[2],
      a[0] * b[1] - a[1] * b[0],
    ];
  }

  function vecLen(a) {
    return Math.hypot(a[0], a[1], a[2]);
  }

  function vecNorm(a) {
    const l = Math.hypot(a[0], a[1], a[2]) || 1;
    return [a[0] / l, a[1] / l, a[2] / l];
  }

  function transformPoint(T, p) {
    return [
      T[0] * p[0] + T[1] * p[1] + T[2] * p[2] + T[3],
      T[4] * p[0] + T[5] * p[1] + T[6] * p[2] + T[7],
      T[8] * p[0] + T[9] * p[1] + T[10] * p[2] + T[11],
    ];
  }

  function clampJointsDeg(model, qDeg) {
    return qDeg.map((v, i) => {
      const [lo, hi] = model.limitsDeg[i];
      return Math.max(lo, Math.min(hi, v));
    });
  }

  function wrapAngleDeg(a) {
    let x = ((a + 180) % 360 + 360) % 360 - 180;
    return x;
  }

  /**
   * Forward Kinematics for Dobot Nova model.
   * qDeg: array of 6 joint angles in degrees.
   * includeGripper: if true, appends TCP frame offset along flange +Z by model.gripperLen.
   * Returns { frames, origins, zAxes, flange, tcp }.
   */
  function forwardKinematics(model, qDeg, includeGripper = true) {
    const frames = [mat4Identity()];
    let T = frames[0];
    for (let i = 0; i < 6; i++) {
      const dh = model.dh[i];
      const theta = qDeg[i] * DEG2RAD + dh.offset;
      T = mat4Mul(T, mat4DH(dh.a, dh.d, dh.alpha, theta));
      frames.push(T);
    }
    const flange = T;
    const tcpShift = mat4Identity();
    tcpShift[11] = includeGripper ? model.gripperLen : 0;
    const tcp = mat4Mul(flange, tcpShift);
    const origins = frames.map(mat4Pos);
    const zAxes = frames.map(mat4ZAxis);
    return { frames, origins, zAxes, flange, tcp };
  }

  /**
   * Build 3x3 rotation matrix from ZYX Euler angles (rx, ry, rz in deg).
   * R = Rz(rz) * Ry(ry) * Rx(rx)
   */
  function eulerDegToRot(rxDeg, ryDeg, rzDeg) {
    const rx = rxDeg * DEG2RAD, ry = ryDeg * DEG2RAD, rz = rzDeg * DEG2RAD;
    const cx = Math.cos(rx), sx = Math.sin(rx);
    const cy = Math.cos(ry), sy = Math.sin(ry);
    const cz = Math.cos(rz), sz = Math.sin(rz);
    return [
      cz * cy, cz * sy * sx - sz * cx, cz * sy * cx + sz * sx,
      sz * cy, sz * sy * sx + cz * cx, sz * sy * cx - cz * sx,
      -sy,     cy * sx,                cy * cx,
    ];
  }

  /**
   * Extract ZYX Euler angles (rx, ry, rz in deg) from a 4x4 transform or 3x3 row-major matrix.
   */
  function mat4ToEulerDeg(T) {
    const r00 = T[0], r10 = T[4], r20 = T[8];
    const r21 = T[9], r22 = T[10];
    const r01 = T[1], r11 = T[5];
    const sy = Math.sqrt(r00 * r00 + r10 * r10);
    let rx, ry, rz;
    if (sy > 1e-6) {
      rx = Math.atan2(r21, r22);
      ry = Math.atan2(-r20, sy);
      rz = Math.atan2(r10, r00);
    } else {
      rx = Math.atan2(-r01, r11);
      ry = Math.atan2(-r20, sy);
      rz = 0;
    }
    return [rx * RAD2DEG, ry * RAD2DEG, rz * RAD2DEG];
  }

  function mat4Rot3(T) {
    return [T[0], T[1], T[2], T[4], T[5], T[6], T[8], T[9], T[10]];
  }

  function rot3Mul(A, B) {
    return [
      A[0]*B[0] + A[1]*B[3] + A[2]*B[6], A[0]*B[1] + A[1]*B[4] + A[2]*B[7], A[0]*B[2] + A[1]*B[5] + A[2]*B[8],
      A[3]*B[0] + A[4]*B[3] + A[5]*B[6], A[3]*B[1] + A[4]*B[4] + A[5]*B[7], A[3]*B[2] + A[4]*B[5] + A[5]*B[8],
      A[6]*B[0] + A[7]*B[3] + A[8]*B[6], A[6]*B[1] + A[7]*B[4] + A[8]*B[7], A[6]*B[2] + A[7]*B[5] + A[8]*B[8],
    ];
  }

  function rot3Transpose(R) {
    return [R[0], R[3], R[6], R[1], R[4], R[7], R[2], R[5], R[8]];
  }

  function axisAngleToRot3(axis, angle) {
    const c = Math.cos(angle), s = Math.sin(angle), t = 1 - c;
    const [x, y, z] = axis;
    return [
      t*x*x + c,   t*x*y - s*z, t*x*z + s*y,
      t*x*y + s*z, t*y*y + c,   t*y*z - s*x,
      t*x*z - s*y, t*y*z + s*x, t*z*z + c,
    ];
  }

  /**
   * Shortest-path geodesic interpolation on SO(3) between 3x3 rotation matrices R0 and R1.
   */
  function interpolateRot3(R0, R1, u) {
    const Rrel = rot3Mul(rot3Transpose(R0), R1);
    const trace = Math.max(-1, Math.min(3, Rrel[0] + Rrel[4] + Rrel[8]));
    const angle = Math.acos(Math.max(-1, Math.min(1, (trace - 1) * 0.5)));
    if (angle < 1e-5) return R0.slice();
    let axis;
    if (Math.PI - angle < 1e-3) {
      // Near 180 deg: pick dominant diagonal column
      const xx = Math.max(0, (Rrel[0] + 1) * 0.5);
      const yy = Math.max(0, (Rrel[4] + 1) * 0.5);
      const zz = Math.max(0, (Rrel[8] + 1) * 0.5);
      if (xx >= yy && xx >= zz) {
        const x = Math.sqrt(xx);
        axis = [x, Rrel[1] / (2 * x || 1), Rrel[2] / (2 * x || 1)];
      } else if (yy >= zz) {
        const y = Math.sqrt(yy);
        axis = [Rrel[1] / (2 * y || 1), y, Rrel[5] / (2 * y || 1)];
      } else {
        const z = Math.sqrt(zz);
        axis = [Rrel[2] / (2 * z || 1), Rrel[5] / (2 * z || 1), z];
      }
      axis = vecNorm(axis);
    } else {
      const denom = 2 * Math.sin(angle);
      axis = vecNorm([
        (Rrel[7] - Rrel[5]) / denom,
        (Rrel[2] - Rrel[6]) / denom,
        (Rrel[3] - Rrel[1]) / denom,
      ]);
    }
    return rot3Mul(R0, axisAngleToRot3(axis, angle * u));
  }

  function rot3ToEulerDeg(R) {
    const T = [
      R[0], R[1], R[2], 0,
      R[3], R[4], R[5], 0,
      R[6], R[7], R[8], 0,
      0, 0, 0, 1,
    ];
    return mat4ToEulerDeg(T);
  }

  /**
   * Orientation error vector (axis-angle in world frame, rad) between current T and target 3x3 R.
   */
  function orientationError(T, Rtarget) {
    const ex = [T[0], T[4], T[8]];
    const ey = [T[1], T[5], T[9]];
    const ez = [T[2], T[6], T[10]];
    const dx = [Rtarget[0], Rtarget[3], Rtarget[6]];
    const dy = [Rtarget[1], Rtarget[4], Rtarget[7]];
    const dz = [Rtarget[2], Rtarget[5], Rtarget[8]];
    const c1 = vecCross(ex, dx);
    const c2 = vecCross(ey, dy);
    const c3 = vecCross(ez, dz);
    return [
      0.5 * (c1[0] + c2[0] + c3[0]),
      0.5 * (c1[1] + c2[1] + c3[1]),
      0.5 * (c1[2] + c2[2] + c3[2]),
    ];
  }

  /**
   * Solve small linear system (n x n) via Gaussian elimination with partial pivoting.
   */
  function solveLinear(A, b) {
    const n = b.length;
    const M = new Float64Array(n * n);
    const x = new Float64Array(b);
    M.set(A);
    for (let col = 0; col < n; col++) {
      let pivot = col;
      let maxAbs = Math.abs(M[col * n + col]);
      for (let row = col + 1; row < n; row++) {
        const v = Math.abs(M[row * n + col]);
        if (v > maxAbs) { maxAbs = v; pivot = row; }
      }
      if (maxAbs < 1e-12) return null;
      if (pivot !== col) {
        for (let k = col; k < n; k++) {
          const tmp = M[col * n + k];
          M[col * n + k] = M[pivot * n + k];
          M[pivot * n + k] = tmp;
        }
        const tv = x[col]; x[col] = x[pivot]; x[pivot] = tv;
      }
      const diag = M[col * n + col];
      for (let row = col + 1; row < n; row++) {
        const f = M[row * n + col] / diag;
        for (let k = col; k < n; k++) M[row * n + k] -= f * M[col * n + k];
        x[row] -= f * x[col];
      }
    }
    for (let i = n - 1; i >= 0; i--) {
      let sum = x[i];
      for (let k = i + 1; k < n; k++) sum -= M[i * n + k] * x[k];
      x[i] = sum / M[i * n + i];
    }
    return x;
  }

  /**
   * Compute 6x6 geometric Jacobian J (row-major 6x6) at TCP position.
   */
  function computeJacobian(fk) {
    const pTcp = mat4Pos(fk.tcp);
    const J = new Float64Array(36);
    for (let j = 0; j < 6; j++) {
      const z = fk.zAxes[j];
      const o = fk.origins[j];
      const r = vecSub(pTcp, o);
      const lin = vecCross(z, r);
      J[0 * 6 + j] = lin[0];
      J[1 * 6 + j] = lin[1];
      J[2 * 6 + j] = lin[2];
      J[3 * 6 + j] = z[0];
      J[4 * 6 + j] = z[1];
      J[5 * 6 + j] = z[2];
    }
    return J;
  }

  /**
   * Damped Least Squares 6-DOF Inverse Kinematics solver.
   * targetPos: [x, y, z] in meters.
   * targetEulerDeg: [rx, ry, rz] in degrees (optional if positionOnly=true).
   * seedDeg: starting 6 joint angles in degrees.
   * Returns { qDeg, success, posErrMm, rotErrDeg, iterations }.
   */
  function inverseKinematics(model, targetPos, targetEulerDeg, seedDeg, opts = {}) {
    const positionOnly = !!opts.positionOnly;
    const maxIter = opts.maxIter || 140;
    const posTol = opts.posTol || 0.0012; // 1.2 mm
    const rotTol = opts.rotTol || 0.025;  // ~1.4 deg
    const Rtarget = targetEulerDeg ? eulerDegToRot(targetEulerDeg[0], targetEulerDeg[1], targetEulerDeg[2]) : null;
    const wRot = positionOnly ? 0.0 : 0.35;

    function runFromSeed(initDeg) {
      const q = initDeg.map((v) => v * DEG2RAD);
      let posErr = Infinity;
      let rotErr = 0;
      let iter = 0;
      let lambda = 0.06;

      for (iter = 0; iter < maxIter; iter++) {
        const qDeg = q.map((v) => v * RAD2DEG);
        const fk = forwardKinematics(model, qDeg, true);
        const pCur = mat4Pos(fk.tcp);
        const dp = vecSub(targetPos, pCur);
        posErr = vecLen(dp);

        const dw = (!positionOnly && Rtarget) ? orientationError(fk.tcp, Rtarget) : [0, 0, 0];
        rotErr = vecLen(dw);

        if (posErr < posTol && (positionOnly || rotErr < rotTol)) {
          return { qDeg: clampJointsDeg(model, qDeg), posErr, rotErr, iter, ok: true };
        }

        const errVec = [dp[0], dp[1], dp[2], dw[0] * wRot, dw[1] * wRot, dw[2] * wRot];
        const J = computeJacobian(fk);
        // Scale angular rows by wRot
        for (let r = 3; r < 6; r++) {
          for (let c = 0; c < 6; c++) J[r * 6 + c] *= wRot;
        }

        // Compute J^T J + lambda^2 I and J^T e
        const A = new Float64Array(36);
        const b = new Float64Array(6);
        for (let i = 0; i < 6; i++) {
          let s = 0;
          for (let k = 0; k < 6; k++) s += J[k * 6 + i] * errVec[k];
          b[i] = s;
          for (let j = 0; j < 6; j++) {
            let sum = 0;
            for (let k = 0; k < 6; k++) sum += J[k * 6 + i] * J[k * 6 + j];
            A[i * 6 + j] = sum + (i === j ? lambda * lambda : 0);
          }
        }

        const dq = solveLinear(A, b);
        if (!dq) {
          lambda *= 2.0;
          continue;
        }

        // Limit step magnitude for stability
        let maxStep = 0;
        for (let i = 0; i < 6; i++) maxStep = Math.max(maxStep, Math.abs(dq[i]));
        const scale = maxStep > 0.25 ? 0.25 / maxStep : 1.0;

        for (let i = 0; i < 6; i++) {
          const [lo, hi] = model.limitsDeg[i];
          q[i] = Math.max(lo * DEG2RAD, Math.min(hi * DEG2RAD, q[i] + dq[i] * scale));
        }

        // Keep damping gentle when close
        lambda = posErr < 0.04 ? 0.025 : 0.055;
      }

      const finalDeg = clampJointsDeg(model, q.map((v) => v * RAD2DEG));
      return {
        qDeg: finalDeg,
        posErr,
        rotErr,
        iter,
        ok: posErr < 0.006 && (positionOnly || rotErr < 0.09),
      };
    }

    let best = runFromSeed(seedDeg);
    if (best.ok) {
      return {
        qDeg: best.qDeg,
        success: true,
        posErrMm: best.posErr * 1000,
        rotErrDeg: best.rotErr * RAD2DEG,
        iterations: best.iter,
      };
    }

    // Multi-start seeds biased toward target azimuth to escape singularities
    const azDeg = Math.atan2(targetPos[1], targetPos[0]) * RAD2DEG;
    const altSeeds = [
      [azDeg, -24, -84, 108, 90, 0],
      [azDeg, -42, -55,  97, 90, 0],
      [azDeg,  10, -120, 110, 90, 0],
      [azDeg + 180, 24, 84, -108, -90, 0],
      model.presetsDeg.ready,
    ];
    for (const seed of altSeeds) {
      const res = runFromSeed(seed);
      const bestScore = best.posErr + 0.1 * best.rotErr;
      const resScore = res.posErr + 0.1 * res.rotErr;
      if (resScore < bestScore) best = res;
      if (best.ok) break;
    }

    return {
      qDeg: best.qDeg,
      success: best.ok,
      posErrMm: best.posErr * 1000,
      rotErrDeg: best.rotErr * RAD2DEG,
      iterations: best.iter,
    };
  }

  /**
   * Shortest distance from 3D point p to line segment [a, b].
   */
  function pointToSegmentDistance(p, a, b) {
    const ab = vecSub(b, a);
    const ap = vecSub(p, a);
    const lenSq = vecDot(ab, ab);
    if (lenSq < 1e-10) return vecLen(ap);
    const t = Math.max(0, Math.min(1, vecDot(ap, ab) / lenSq));
    const proj = [a[0] + ab[0] * t, a[1] + ab[1] * t, a[2] + ab[2] * t];
    return vecLen(vecSub(p, proj));
  }

  /**
   * Shortest distance between obstacle sphere center and all physical cobot link segments.
   * Returns { distanceM, closestLinkIdx }.
   */
  function computeMinObstacleDistance(model, fk, obstaclePos) {
    let minD = Infinity;
    let closestLinkIdx = -1;
    const pts = fk.origins;
    for (let i = 0; i < pts.length - 1; i++) {
      const dRaw = pointToSegmentDistance(obstaclePos, pts[i], pts[i + 1]);
      const r = model.linkRadii[Math.min(i, model.linkRadii.length - 1)] || 0.03;
      const d = Math.max(0, dRaw - r);
      if (d < minD) {
        minD = d;
        closestLinkIdx = i;
      }
    }
    // Also check gripper segment
    const dGrip = Math.max(0, pointToSegmentDistance(obstaclePos, mat4Pos(fk.flange), mat4Pos(fk.tcp)) - 0.025);
    if (dGrip < minD) {
      minD = dGrip;
      closestLinkIdx = 6;
    }
    return { distanceM: minD, closestLinkIdx };
  }

  /**
   * Shortest distance and closest points between two 3D line segments [p1, q1] and [p2, q2].
   */
  function segmentToSegmentDistance(p1, q1, p2, q2) {
    const d1 = vecSub(q1, p1);
    const d2 = vecSub(q2, p2);
    const r = vecSub(p1, p2);
    const a = vecDot(d1, d1);
    const e = vecDot(d2, d2);
    const f = vecDot(d2, r);
    const EPS = 1e-10;
    let s, t;

    if (a <= EPS && e <= EPS) {
      return { dist: vecLen(r), c1: p1.slice(), c2: p2.slice() };
    }
    if (a <= EPS) {
      s = 0;
      t = Math.max(0, Math.min(1, f / e));
    } else {
      const c = vecDot(d1, r);
      if (e <= EPS) {
        t = 0;
        s = Math.max(0, Math.min(1, -c / a));
      } else {
        const b = vecDot(d1, d2);
        const denom = a * e - b * b;
        s = denom !== 0 ? Math.max(0, Math.min(1, (b * f - c * e) / denom)) : 0;
        t = (b * s + f) / e;
        if (t < 0) {
          t = 0;
          s = Math.max(0, Math.min(1, -c / a));
        } else if (t > 1) {
          t = 1;
          s = Math.max(0, Math.min(1, (b - c) / a));
        }
      }
    }
    const c1 = vecAdd(p1, vecScale(d1, s));
    const c2 = vecAdd(p2, vecScale(d2, t));
    return { dist: vecLen(vecSub(c1, c2)), c1, c2 };
  }

  /**
   * Comprehensive 3D cobot collision detector:
   * 1. Worktable / floor collision (z < 0)
   * 2. Self-collision between non-adjacent arm links & gripper
   * 3. Virtual obstacle / human proxy physical contact
   */
  function detectCollisions(model, fk, opts = {}) {
    const pts = fk.origins;
    const flange = mat4Pos(fk.flange);
    const tcp = mat4Pos(fk.tcp);

    // Physical segments: 0..5 are arm links, 6 is gripper
    const segs = [];
    for (let i = 0; i < 6; i++) {
      segs.push({ idx: i, a: pts[i], b: pts[i + 1], r: model.linkRadii[i] });
    }
    segs.push({ idx: 6, a: flange, b: tcp, r: 0.024 });

    let best = {
      collided: false,
      type: "none",
      collidingLinks: [],
      contactPoint: null,
      minClearanceM: Infinity,
      message: "Clear",
    };

    // 1. Worktable / Floor collision (skip base column seg 0 which mounts at z=0)
    for (let i = 1; i < segs.length; i++) {
      const s = segs[i];
      const clearanceA = s.a[2] - (i === 1 ? s.r * 0.6 : s.r);
      const clearanceB = s.b[2] - (i === 6 ? 0.002 : s.r);
      const minZ = Math.min(clearanceA, clearanceB);
      if (minZ < best.minClearanceM) best.minClearanceM = minZ;
      if (minZ < 0) {
        const pt = clearanceB <= clearanceA ? s.b : s.a;
        best = {
          collided: true,
          type: "table",
          collidingLinks: [s.idx],
          contactPoint: [pt[0], pt[1], 0.004],
          minClearanceM: minZ,
          message: `TABLE COLLISION: ${s.idx === 6 ? "Gripper/TCP" : "Link " + (s.idx + 1)} hit worktable`,
        };
        return best;
      }
    }

    // 2. Self-collision between non-adjacent segments (including base column vs forearm [0, 2] and wrist/gripper vs wrist1 [3, 5], [3, 6])
    const pairs = [
      [0, 2], [0, 3], [0, 4], [0, 5], [0, 6],
      [1, 3], [1, 4], [1, 5], [1, 6],
      [2, 4], [2, 5], [2, 6],
      [3, 5], [3, 6],
    ];
    for (const [i, j] of pairs) {
      const sA = segs[i], sB = segs[j];
      if (vecLen(vecSub(sA.b, sA.a)) < 1e-4 || vecLen(vecSub(sB.b, sB.a)) < 1e-4) continue;
      const res = segmentToSegmentDistance(sA.a, sA.b, sB.a, sB.b);
      const clearance = res.dist - (sA.r + sB.r) * 1.04;
      if (clearance < best.minClearanceM) best.minClearanceM = clearance;
      if (clearance < 0) {
        const mid = vecScale(vecAdd(res.c1, res.c2), 0.5);
        return {
          collided: true,
          type: "self",
          collidingLinks: [i, j],
          contactPoint: mid,
          minClearanceM: clearance,
          message: `SELF-COLLISION: Link ${i + 1} ↔ ${j === 6 ? "Gripper" : "Link " + (j + 1)}`,
        };
      }
    }

    // Check adjacent-joint physical fold-back (shoulder-base, elbow, and wrist housings touching)
    const dir0 = vecNorm(vecSub(segs[0].b, segs[0].a));
    const dir1 = vecNorm(vecSub(segs[1].b, segs[1].a));
    const dir2 = vecNorm(vecSub(segs[2].b, segs[2].a));
    const dir3 = vecNorm(vecSub(segs[3].b, segs[3].a));
    const dir4 = vecNorm(vecSub(segs[4].b, segs[4].a));
    const dir5 = vecNorm(vecSub(segs[5].b, segs[5].a));

    const foldChecks = [
      { a: 0, b: 1, dot: vecDot(dir0, dir1), limit: -0.45, msg: "SELF-COLLISION: Upper arm hit Base column" },
      { a: 1, b: 2, dot: vecDot(dir1, dir2), limit: -0.78, msg: "SELF-COLLISION: Forearm touched Upper arm" },
      { a: 2, b: 3, dot: vecDot(dir2, dir3), limit: -0.75, msg: "SELF-COLLISION: Wrist 1 touched Forearm" },
      { a: 3, b: 4, dot: vecDot(dir3, dir4), limit: -0.75, msg: "SELF-COLLISION: Wrist 2 touched Wrist 1" },
      { a: 4, b: 5, dot: vecDot(dir4, dir5), limit: -0.75, msg: "SELF-COLLISION: Flange/Gripper touched Wrist 2" },
    ];
    for (const fc of foldChecks) {
      const margin = fc.dot - fc.limit;
      if (margin < best.minClearanceM) best.minClearanceM = margin;
      if (fc.dot < fc.limit) {
        return {
          collided: true,
          type: "self",
          collidingLinks: [fc.a, fc.b],
          contactPoint: segs[fc.b].a.slice(),
          minClearanceM: margin,
          message: fc.msg,
        };
      }
    }

    // 3. Physical obstacle collision (when obstacle proxy is enabled)
    if (opts.obstacle && opts.obstacle.enabled) {
      const obsPos = opts.obstacle.pos;
      const obsRadius = 0.036;
      for (const s of segs) {
        const dRaw = pointToSegmentDistance(obsPos, s.a, s.b);
        const clearance = dRaw - (s.r + obsRadius);
        if (clearance < best.minClearanceM) best.minClearanceM = clearance;
        if (clearance < 0) {
          return {
            collided: true,
            type: "obstacle",
            collidingLinks: [s.idx],
            contactPoint: obsPos.slice(),
            minClearanceM: clearance,
            message: `OBSTACLE COLLISION: ${s.idx === 6 ? "Gripper" : "Link " + (s.idx + 1)} hit obstacle`,
          };
        }
      }
    }

    return best;
  }

  const NovaKinematics = {
    DEG2RAD,
    RAD2DEG,
    MODELS,
    mat4Identity,
    mat4Mul,
    mat4DH,
    mat4Pos,
    mat4ZAxis,
    mat4ToEulerDeg,
    mat4Rot3,
    rot3ToEulerDeg,
    interpolateRot3,
    eulerDegToRot,
    transformPoint,
    vecSub,
    vecAdd,
    vecScale,
    vecDot,
    vecCross,
    vecLen,
    vecNorm,
    clampJointsDeg,
    wrapAngleDeg,
    forwardKinematics,
    inverseKinematics,
    pointToSegmentDistance,
    segmentToSegmentDistance,
    computeMinObstacleDistance,
    detectCollisions,
  };

  if (typeof module !== "undefined" && module.exports) {
    module.exports = NovaKinematics;
  } else {
    global.NovaKinematics = NovaKinematics;
  }
})(typeof window !== "undefined" ? window : globalThis);
