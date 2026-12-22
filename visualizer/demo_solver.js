(() => {
  'use strict';

  function mulberry32(seed) {
    let a = seed >>> 0;
    return function () {
      let t = (a += 0x6D2B79F5);
      t = Math.imul(t ^ (t >>> 15), t | 1);
      t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
      return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    };
  }

  function randn(rng) {
    let u = 0, v = 0;
    while (u === 0) u = rng();
    while (v === 0) v = rng();
    return Math.sqrt(-2.0 * Math.log(u)) * Math.cos(2.0 * Math.PI * v);
  }

  // Safe expression evaluator for custom_equation x(t), y(t), z(t)
  function compileExpr(expr) {
    const clean = (expr || '0').trim();
    if (!clean || clean.length > 160) throw new Error('Biểu thức quá dài hoặc rỗng.');
    // Allow only safe math tokens
    const stripped = clean.replace(/\b(sin|cos|tan|abs|sqrt|exp|pi|t)\b/g, '');
    if (/[^0-9+\-*/^().\s]/.test(stripped)) {
      throw new Error(`Ký tự không hợp lệ trong biểu thức: "${clean}"`);
    }
    const jsExpr = clean
      .replace(/\^/g, '**')
      .replace(/\bpi\b/g, 'Math.PI')
      .replace(/\b(sin|cos|tan|abs|sqrt|exp)\b/g, 'Math.$1');
    // eslint-disable-next-line no-new-func
    const fn = new Function('t', `"use strict"; return Number(${jsExpr});`);
    const testVal = fn(0);
    if (!Number.isFinite(testVal)) throw new Error(`Biểu thức không cho số hữu hạn tại t=0: "${clean}"`);
    return fn;
  }

  function rotZ(yawDeg) {
    const r = (yawDeg * Math.PI) / 180;
    const c = Math.cos(r), s = Math.sin(r);
    return [c, -s, 0, s, c, 0, 0, 0, 1];
  }

  function eulerZYXToMat(rollDeg, pitchDeg, yawDeg) {
    const r = (rollDeg * Math.PI) / 180;
    const p = (pitchDeg * Math.PI) / 180;
    const y = (yawDeg * Math.PI) / 180;
    const cr = Math.cos(r), sr = Math.sin(r);
    const cp = Math.cos(p), sp = Math.sin(p);
    const cy = Math.cos(y), sy = Math.sin(y);
    return [
      cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr,
      sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr,
      -sp, cp * sr, cp * cr,
    ];
  }

  function matVec(R, v) {
    return [
      R[0] * v[0] + R[1] * v[1] + R[2] * v[2],
      R[3] * v[0] + R[4] * v[1] + R[5] * v[2],
      R[6] * v[0] + R[7] * v[1] + R[8] * v[2],
    ];
  }

  function generateTrajectory3D(opts) {
    const dur = Math.max(20, Math.min(120, Math.round(Number(opts.duration) || 60)));
    const mode = opts.trajMode || 'preset';
    const preset = opts.preset || 'spiral_3d';
    const seed = Number.isFinite(Number(opts.seed)) ? Math.round(Number(opts.seed)) : 42;

    let posFn;
    if (mode === 'custom_equation') {
      const fx = compileExpr(opts.xExpr || '28*cos(0.18*t)');
      const fy = compileExpr(opts.yExpr || '24*sin(0.18*t)');
      const fz = compileExpr(opts.zExpr || '8 + 0.25*t + 2*sin(0.3*t)');
      posFn = (t) => [fx(t), fy(t), fz(t)];
    } else if (mode === 'random_fourier') {
      const rng = mulberry32(seed);
      const baseW = (2 * Math.PI) / Math.max(25, dur);
      const mkAxis = (ampMin, ampMax, off) => {
        const terms = [];
        for (let h = 1; h <= 3; h++) {
          terms.push({
            a: ampMin + rng() * (ampMax - ampMin),
            w: h * baseW * (0.85 + 0.3 * rng()),
            ph: rng() * Math.PI * 2,
          });
        }
        return (t) => off + terms.reduce((s, q) => s + q.a * Math.sin(q.w * t + q.ph), 0);
      };
      const fx = mkAxis(6, 18, 0), fy = mkAxis(6, 18, 0), fz = mkAxis(1.5, 4.5, 8);
      posFn = (t) => [fx(t), fy(t), fz(t)];
    } else if (preset === 'figure8_3d') {
      const w = (2 * Math.PI) / 45;
      posFn = (t) => [55 * Math.sin(w * t), 28 * Math.sin(2 * w * t), 8 + 4.5 * Math.sin(w * t)];
    } else if (preset === 'hill_figure8') {
      const w = (2 * Math.PI) / 50;
      posFn = (t) => [75 * Math.sin(w * t), 38 * Math.sin(2 * w * t), 7 * (1 - Math.cos(w * t))];
    } else {
      // spiral_3d
      const r = 28, w = 0.2, vz = 0.35;
      posFn = (t) => [r * Math.cos(w * t) - r, r * Math.sin(w * t), 4 + vz * t + 1.5 * Math.sin(0.15 * t)];
    }

    const eps = 0.01;
    const t = [], pos = [], vel = [], acc = [], eul = [], R = [];
    for (let k = 0; k <= dur; k++) {
      const tk = k;
      t.push(tk);
      const p0 = posFn(tk);
      const pm = posFn(tk - eps);
      const pp = posFn(tk + eps);
      if (
        !p0.every(Number.isFinite) ||
        !pm.every(Number.isFinite) ||
        !pp.every(Number.isFinite)
      ) {
        throw new Error(`Biểu thức quỹ đạo cho giá trị không hợp lệ (NaN/Inf) tại t = ${tk} s.`);
      }
      const vx = (pp[0] - pm[0]) / (2 * eps);
      const vy = (pp[1] - pm[1]) / (2 * eps);
      const vz = (pp[2] - pm[2]) / (2 * eps);
      const ax = (pp[0] - 2 * p0[0] + pm[0]) / (eps * eps);
      const ay = (pp[1] - 2 * p0[1] + pm[1]) / (eps * eps);
      const az = (pp[2] - 2 * p0[2] + pm[2]) / (eps * eps);

      const vh = Math.hypot(vx, vy) + 1e-6;
      const yaw = (Math.atan2(vy, vx) * 180) / Math.PI;
      const pitch = (-Math.atan2(vz, vh) * 180) / Math.PI;
      const latAcc = -Math.sin((yaw * Math.PI) / 180) * ax + Math.cos((yaw * Math.PI) / 180) * ay;
      const roll = (0.5 * Math.atan2(latAcc, 9.81) * 180) / Math.PI;

      pos.push(p0);
      vel.push([vx, vy, vz]);
      acc.push([ax, ay, az]);
      eul.push([roll, pitch, yaw]);
      R.push(eulerZYXToMat(roll, pitch, yaw));
    }

    return { dur, t, pos, vel, acc, eul, R };
  }

  function simulateSensors3D(traj, opts) {
    const rng = mulberry32((Number(opts.seed) || 42) + 13);
    const grade = opts.imuGrade || 'consumer';
    const outages = opts.outages || [];
    const outProb = Math.max(0, Math.min(0.3, Number(opts.outlierProb) || 0));
    const leverArm = [0.3, 0.0, 0.5];

    const gradeMap = {
      ideal: { ba0: [0, 0, 0], bg0: [0, 0, 0], accW: 0.002, rwA: 0, biA: 0, misDeg: 0 },
      consumer: { ba0: [0.147, -0.098, 0.196], bg0: [0.0052, -0.0035, 0.0044], accW: 0.015, rwA: 0.002, biA: 0.001, misDeg: 0.5 },
      tactical: { ba0: [0.010, -0.008, 0.012], bg0: [2.4e-5, -1.9e-5, 2.9e-5], accW: 0.003, rwA: 0.0002, biA: 0.0001, misDeg: 0.02 },
    };
    const gradePrm = gradeMap[grade] || gradeMap.consumer;

    const K = traj.t.length;
    const accMeas = []; // Effective world-frame interval acceleration meas per step k (size K-1)
    const imuDr = [[...traj.pos[0]]];
    const imuVel = [[...traj.vel[0]]];

    let ba = [...gradePrm.ba0];
    let bg = [...gradePrm.bg0];
    let tiltErr = 0;
    let drP = [...traj.pos[0]];
    let drV = [...traj.vel[0]];

    for (let k = 0; k < K - 1; k++) {
      // Midpoint world acceleration between k and k+1
      const aMid = [
        0.5 * (traj.acc[k][0] + traj.acc[k + 1][0]),
        0.5 * (traj.acc[k][1] + traj.acc[k + 1][1]),
        0.5 * (traj.acc[k][2] + traj.acc[k + 1][2]),
      ];

      // Bias drift (RW + small BI)
      for (let d = 0; d < 3; d++) {
        ba[d] += gradePrm.rwA * randn(rng);
      }
      // Apparent horizontal gravity leakage from gyro bias accumulation
      const gLeak = 9.81 * Math.sin(tiltErr);
      tiltErr += Math.hypot(bg[0], bg[1]) * 0.5;

      // Rotate constant body bias into ENU using vehicle orientation R[k]
      const bWorld = matVec(traj.R[k], ba);
      const misLeak = (gradePrm.misDeg * Math.PI / 180) * 9.81 * 0.35;

      const am = [
        aMid[0] + bWorld[0] + gLeak * 0.4 + misLeak + randn(rng) * gradePrm.accW,
        aMid[1] + bWorld[1] - gLeak * 0.3 - misLeak + randn(rng) * gradePrm.accW,
        aMid[2] + bWorld[2] + randn(rng) * gradePrm.accW,
      ];
      accMeas.push(am);

      // Pure IMU Dead Reckoning propagation (starting from true state, no bias removal)
      drP = [
        drP[0] + drV[0] + 0.5 * am[0],
        drP[1] + drV[1] + 0.5 * am[1],
        drP[2] + drV[2] + 0.5 * am[2],
      ];
      drV = [drV[0] + am[0], drV[1] + am[1], drV[2] + am[2]];
      imuDr.push(drP);
      imuVel.push(drV);
    }

    // GPS measurements at 1 Hz
    const gps = []; // [t, E, N, U, isOutlier, errFromAnt, vE, vN, vU, validIdx]
    let cE = randn(rng) * 1.0, cN = randn(rng) * 1.0, cU = randn(rng) * 2.0;
    const phi = Math.exp(-1 / 30);
    const qC = Math.sqrt(1 - phi * phi);

    for (let k = 0; k < K; k++) {
      if (k > 0) {
        cE = phi * cE + qC * randn(rng) * 1.0;
        cN = phi * cN + qC * randn(rng) * 1.0;
        cU = phi * cU + qC * randn(rng) * 2.0;
      }
      const inOut = outages.some((w) => traj.t[k] >= w[0] && traj.t[k] <= w[1]);
      if (inOut) continue;

      const levW = matVec(traj.R[k], leverArm);
      const antTrue = [
        traj.pos[k][0] + levW[0],
        traj.pos[k][1] + levW[1],
        traj.pos[k][2] + levW[2],
      ];

      let gE = antTrue[0] + cE + randn(rng) * 1.5;
      let gN = antTrue[1] + cN + randn(rng) * 1.5;
      const gU = antTrue[2] + cU + randn(rng) * 3.0;

      const isOutlier = (k >= 2 && rng() < outProb) ? 1 : 0;
      if (isOutlier) {
        const mag = 15 + rng() * 25;
        const ang = rng() * Math.PI * 2;
        gE += mag * Math.cos(ang);
        gN += mag * Math.sin(ang);
      }
      const errAnt = Math.hypot(gE - antTrue[0], gN - antTrue[1]);
      const gv = [
        traj.vel[k][0] + randn(rng) * 0.1,
        traj.vel[k][1] + randn(rng) * 0.1,
        traj.vel[k][2] + randn(rng) * 0.1,
      ];
      gps.push([traj.t[k], gE, gN, gU, isOutlier, errAnt, gv[0], gv[1], gv[2], k]);
    }

    return { accMeas, imuDr, imuVel, gps, leverArm, gradePrm };
  }

  // Banded symmetric positive-definite solver (in-place on dense banded matrix with half-bandwidth bw)
  function solveBanded(A, b, n, bw) {
    // Gaussian elimination without pivoting (strictly SPD system)
    for (let i = 0; i < n; i++) {
      const pivot = A[i][i] || 1e-9;
      const iMax = Math.min(n - 1, i + bw);
      for (let r = i + 1; r <= iMax; r++) {
        const factor = A[r][i] / pivot;
        if (factor === 0) continue;
        for (let c = i + 1; c <= iMax; c++) {
          A[r][c] -= factor * A[i][c];
        }
        b[r] -= factor * b[i];
      }
    }
    const x = new Float64Array(n);
    for (let i = n - 1; i >= 0; i--) {
      let s = b[i];
      const cMax = Math.min(n - 1, i + bw);
      for (let c = i + 1; c <= cMax; c++) s -= A[i][c] * x[c];
      x[i] = s / (A[i][i] || 1e-9);
    }
    return x;
  }

  // Core Factor Graph solver on a window [k0..k1] across all 3 axes with coupled Cauchy IRLS weights
  function solveWindowFG(traj, sens, k0, k1, opts, priorInit) {
    const K = k1 - k0 + 1;
    const S = 4; // per node: [p, v, b, c]
    const N = S * K;
    const bw = 7; // coupling within node k and k+1

    const useBias = opts.useBias !== false;
    const useVel = opts.useVel !== false;
    const useLever = opts.useLever !== false;
    const useRobust = opts.useRobust !== false;
    const useCorr = opts.useCorr !== false;

    const sW_H = useCorr ? 1.5 : Math.hypot(1.5, 1.0);
    const sW_V = useCorr ? 3.0 : Math.hypot(3.0, 2.0);
    const sC_H = 1.0, sC_V = 2.0;
    const phi = Math.exp(-1 / 30);
    const sQ_H = sC_H * Math.sqrt(1 - phi * phi);
    const sQ_V = sC_V * Math.sqrt(1 - phi * phi);
    const cauchyC = 2.5;

    // Map GPS measurements inside [k0..k1]
    const gpsMap = new Map();
    sens.gps.forEach((g) => {
      const k = g[9];
      if (k >= k0 && k <= k1) gpsMap.set(k - k0, g);
    });

    const irlsW = new Float64Array(K).fill(1.0);
    const nIters = useRobust ? 6 : 1;
    const axisSol = [null, null, null];

    for (let it = 0; it < nIters; it++) {
      for (let ax = 0; ax < 3; ax++) {
        const H = Array.from({ length: N }, () => new Float64Array(N));
        const g = new Float64Array(N);

        const addFactor = (idxs, coeffs, rhs, sigma) => {
          const w = 1 / (sigma * sigma);
          for (let i = 0; i < idxs.length; i++) {
            g[idxs[i]] += w * coeffs[i] * rhs;
            for (let j = 0; j < idxs.length; j++) {
              H[idxs[i]][idxs[j]] += w * coeffs[i] * coeffs[j];
            }
          }
        };

        const sW = ax < 2 ? sW_H : sW_V;
        const sC = ax < 2 ? sC_H : sC_V;
        const sQ = ax < 2 ? sQ_H : sQ_V;

        // Prior on node 0 of window (reflects outage growth in causal V2 sliding window)
        const pInit = priorInit ? priorInit.p[ax] : traj.pos[k0][ax];
        const vInit = priorInit ? priorInit.v[ax] : traj.vel[k0][ax];
        const bInit = priorInit ? priorInit.b[ax] : 0;
        const cInit = priorInit ? priorInit.c[ax] : 0;
        const outGrow = priorInit && priorInit.outStreak ? priorInit.outStreak : 0;
        const sigP0 = priorInit ? Math.min(12.0, 0.35 + 0.55 * outGrow) : 0.2;
        const sigV0 = priorInit ? Math.min(2.5, 0.12 + 0.08 * outGrow) : 0.1;
        const sigB0 = (priorInit && k0 > 0) ? 0.018 : 0.35;
        addFactor([0], [1], pInit, sigP0);
        addFactor([1], [1], vInit, sigV0);
        addFactor([2], [1], bInit, useBias ? sigB0 : 1e-4);
        addFactor([3], [1], cInit, useCorr ? sC : 1e-4);

        // IMU + Bias RW + Gauss-Markov factors
        for (let k = 0; k < K - 1; k++) {
          const base = S * k;
          const next = S * (k + 1);
          const am = sens.accMeas[k0 + k][ax];
          const dt = 1.0;

          if (useBias) {
            addFactor([next + 0, base + 0, base + 1, base + 2], [1, -1, -dt, 0.5 * dt * dt], 0.5 * am * dt * dt, 0.06);
            addFactor([next + 1, base + 1, base + 2], [1, -1, dt], am * dt, 0.04);
            addFactor([next + 2, base + 2], [1, -1], 0, 0.045);
          } else {
            addFactor([next + 0, base + 0, base + 1], [1, -1, -dt], 0.5 * am * dt * dt, 0.06);
            addFactor([next + 1, base + 1], [1, -1], am * dt, 0.04);
            addFactor([next + 2], [1], 0, 1e-4);
          }

          if (useCorr) {
            addFactor([next + 3, base + 3], [1, -phi], 0, sQ);
          } else {
            addFactor([next + 3], [1], 0, 1e-4);
          }
        }

        // GPS position & velocity factors
        gpsMap.forEach((gp, locK) => {
          const base = S * locK;
          const levW = useLever ? matVec(traj.R[k0 + locK], sens.leverArm) : [0, 0, 0];
          const zP = gp[1 + ax] - levW[ax];
          const sigEff = sW / Math.sqrt(Math.max(1e-4, irlsW[locK]));
          if (useCorr) {
            addFactor([base + 0, base + 3], [1, 1], zP, sigEff);
          } else {
            addFactor([base + 0], [1], zP, sigEff);
          }
          if (useVel) {
            addFactor([base + 1], [1], gp[6 + ax], 0.1);
          }
        });

        // Tiny Tikhonov floor for guaranteed numerical stability
        for (let i = 0; i < N; i++) H[i][i] += 1e-7;
        axisSol[ax] = solveBanded(H, g, N, bw);
      }

      // Update coupled 3D Cauchy weights for next IRLS iteration
      if (useRobust && it < nIters - 1) {
        gpsMap.forEach((gp, locK) => {
          const levW = useLever ? matVec(traj.R[k0 + locK], sens.leverArm) : [0, 0, 0];
          let s2 = 0;
          for (let ax = 0; ax < 3; ax++) {
            const pEst = axisSol[ax][S * locK];
            const cEst = useCorr ? axisSol[ax][S * locK + 3] : 0;
            const zP = gp[1 + ax] - levW[ax];
            const sW = ax < 2 ? sW_H : sW_V;
            const r = (pEst + cEst - zP) / sW;
            s2 += r * r;
          }
          irlsW[locK] = 1 / (1 + s2 / (cauchyC * cauchyC));
        });
      }
    }

    return { axisSol, irlsW, gpsMap, S };
  }

  function runFactorGraphDemo(opts) {
    const t0 = performance.now();
    const traj = generateTrajectory3D(opts);
    const sens = simulateSensors3D(traj, opts);
    const K = traj.t.length;
    const mode = opts.solverMode || 'v1_batch';

    const fgOpts = {
      useBias: opts.useBias !== false,
      useVel: opts.useVel !== false,
      useLever: opts.useLever !== false,
      useRobust: opts.useRobust !== false,
      useCorr: opts.useCorr !== false,
    };

    const baseOpts = {
      useBias: false, useVel: false, useLever: false, useRobust: false, useCorr: false,
    };

    const solveCausalV2 = (runOpts) => {
      const W = 12;
      let totalWinMs = 0;
      const outEst = Array.from({ length: K }, () => [0, 0, 0]);
      const outVel = Array.from({ length: K }, () => [0, 0, 0]);
      const outWGps = new Map();
      const hasGps = new Array(K).fill(false);
      sens.gps.forEach((gp) => {
        const k = Math.round(gp[0]);
        if (k >= 0 && k < K) hasGps[k] = true;
      });
      const outStreakAt = new Array(K).fill(0);
      for (let k = 0; k < K; k++) {
        outStreakAt[k] = hasGps[k] ? 0 : (k > 0 ? outStreakAt[k - 1] + 1 : 1);
      }

      const winStartState = Array.from({ length: K }, () => null);
      winStartState[0] = { p: [...traj.pos[0]], v: [...traj.vel[0]], b: [0, 0, 0], c: [0, 0, 0], outStreak: 0 };

      for (let kEnd = 0; kEnd < K; kEnd++) {
        const kStart = Math.max(0, kEnd - W + 1);
        const tw0 = performance.now();
        const prior = winStartState[kStart];
        const res = solveWindowFG(traj, sens, kStart, kEnd, runOpts, prior);
        totalWinMs += performance.now() - tw0;

        const locEnd = kEnd - kStart;
        outEst[kEnd] = [res.axisSol[0][res.S * locEnd], res.axisSol[1][res.S * locEnd], res.axisSol[2][res.S * locEnd]];
        outVel[kEnd] = [res.axisSol[0][res.S * locEnd + 1], res.axisSol[1][res.S * locEnd + 1], res.axisSol[2][res.S * locEnd + 1]];

        if (kStart + 1 <= kEnd && !winStartState[kStart + 1]) {
          winStartState[kStart + 1] = {
            p: [res.axisSol[0][res.S], res.axisSol[1][res.S], res.axisSol[2][res.S]],
            v: [res.axisSol[0][res.S + 1], res.axisSol[1][res.S + 1], res.axisSol[2][res.S + 1]],
            b: [res.axisSol[0][res.S + 2], res.axisSol[1][res.S + 2], res.axisSol[2][res.S + 2]],
            c: [res.axisSol[0][res.S + 3], res.axisSol[1][res.S + 3], res.axisSol[2][res.S + 3]],
            outStreak: outStreakAt[kStart + 1],
          };
        }
        if (res.gpsMap.has(locEnd)) {
          outWGps.set(kEnd, res.irlsW[locEnd]);
        }
      }
      return { est: outEst, estVel: outVel, wGpsByEpoch: outWGps, msPerKf: totalWinMs / K };
    };

    let est, estVel, baseEst, wGpsByEpoch = new Map(), msPerKf = 0;

    if (mode === 'v2_realtime') {
      const fgOut = solveCausalV2(fgOpts);
      est = fgOut.est;
      estVel = fgOut.estVel;
      wGpsByEpoch = fgOut.wGpsByEpoch;
      msPerKf = fgOut.msPerKf;
      baseEst = solveCausalV2(baseOpts).est;
    } else {
      // Full Batch V1 (Team-5A style)
      const res = solveWindowFG(traj, sens, 0, K - 1, fgOpts, null);
      est = Array.from({ length: K }, (_, k) => [res.axisSol[0][res.S * k], res.axisSol[1][res.S * k], res.axisSol[2][res.S * k]]);
      estVel = Array.from({ length: K }, (_, k) => [res.axisSol[0][res.S * k + 1], res.axisSol[1][res.S * k + 1], res.axisSol[2][res.S * k + 1]]);
      for (let k = 0; k < K; k++) {
        if (res.gpsMap.has(k)) wGpsByEpoch.set(k, res.irlsW[k]);
      }
      const baseRes = solveWindowFG(traj, sens, 0, K - 1, baseOpts, null);
      baseEst = Array.from({ length: K }, (_, k) => [baseRes.axisSol[0][baseRes.S * k], baseRes.axisSol[1][baseRes.S * k], baseRes.axisSol[2][baseRes.S * k]]);
    }

    const sigP = new Float64Array(K);
    const errH = [], baseErrH = [];
    let sqImu = 0, maxImu = 0, sqGps = 0, maxGps = 0, sqBase = 0, maxBase = 0, sqFg = 0, maxFg = 0;
    let sqOutBase = 0, sqOutFg = 0, nOut = 0, sqVelFg = 0;

    // Approximate marginal std sigP[k] based on GPS presence & outage distance
    let distOut = 0;
    for (let k = 0; k < K; k++) {
      const eFg = Math.hypot(est[k][0] - traj.pos[k][0], est[k][1] - traj.pos[k][1]);
      const eV = Math.hypot(estVel[k][0] - traj.vel[k][0], estVel[k][1] - traj.vel[k][1]);
      const eBase = Math.hypot(baseEst[k][0] - traj.pos[k][0], baseEst[k][1] - traj.pos[k][1]);
      const eImu = Math.hypot(sens.imuDr[k][0] - traj.pos[k][0], sens.imuDr[k][1] - traj.pos[k][1]);
      errH.push(eFg);
      baseErrH.push(eBase);

      sqFg += eFg * eFg; maxFg = Math.max(maxFg, eFg);
      sqVelFg += eV * eV;
      sqBase += eBase * eBase; maxBase = Math.max(maxBase, eBase);
      sqImu += eImu * eImu; maxImu = Math.max(maxImu, eImu);

      const inOut = (opts.outages || []).some((w) => traj.t[k] >= w[0] && traj.t[k] <= w[1]);
      if (inOut) {
        distOut++;
        sqOutBase += eBase * eBase;
        sqOutFg += eFg * eFg;
        nOut++;
        sigP[k] = 0.45 + 0.06 * distOut;
      } else {
        distOut = 0;
        sigP[k] = 0.42;
      }
    }

    sens.gps.forEach((gp) => {
      const k = gp[9];
      const eG = Math.hypot(gp[1] - traj.pos[k][0], gp[2] - traj.pos[k][1]);
      sqGps += eG * eG;
      maxGps = Math.max(maxGps, eG);
    });

    const solveMs = performance.now() - t0;
    const gtFormatted = traj.pos.map((p, k) => [
      p[0], p[1], p[2],
      traj.vel[k][0], traj.vel[k][1], traj.vel[k][2],
      traj.eul[k][0], traj.eul[k][1], traj.eul[k][2],
    ]);

    return {
      title: `${mode === 'v2_realtime' ? 'V2 Sliding Window' : 'V1 Batch'} · ${opts.trajMode === 'preset' ? opts.preset : opts.trajMode} (${traj.dur}s)`,
      duration: traj.dur,
      outages: opts.outages || [],
      t: traj.t,
      gt: gtFormatted,
      est,
      estVel,
      imuDr: sens.imuDr,
      imuVel: sens.imuVel,
      errH,
      sigP,
      wGpsByEpoch,
      gps: sens.gps,
      solveMs,
      msPerKf,
      evalRows: [
        { method: 'IMU Dead Reckoning (chỉ IMU)', rmse: Math.sqrt(sqImu / K), max: maxImu, outRmse: null, velRmse: null, note: `Cấp IMU ${opts.imuGrade}: trôi tích lũy không có GPS` },
        { method: 'Raw GPS (1 Hz thô)', rmse: Math.sqrt(sqGps / Math.max(1, sens.gps.length)), max: maxGps, outRmse: null, velRmse: null, note: `${sens.gps.filter((x) => x[4] === 1).length} outliers nhảy 15–40 m` },
        { method: 'Baseline (tắt cả 5 cải tiến)', rmse: Math.sqrt(sqBase / K), max: maxBase, outRmse: nOut ? Math.sqrt(sqOutBase / nOut) : null, velRmse: null, note: 'Bộ giải thật khi tắt bias/Cauchy/lever arm/vận tốc' },
        {
          method: mode === 'v2_realtime' ? 'Team-5A Factor Graph (V2 Sliding Window)' : 'Team-5A Factor Graph (V1 Batch)',
          rmse: Math.sqrt(sqFg / K),
          max: maxFg,
          outRmse: nOut ? Math.sqrt(sqOutFg / nOut) : null,
          velRmse: Math.sqrt(sqVelFg / K),
          note: `${mode === 'v2_realtime' ? msPerKf.toFixed(2) + ' ms/keyframe' : solveMs.toFixed(1) + ' ms tổng'} · Đang bật ${Object.values(fgOpts).filter(Boolean).length}/5 cải tiến`,
          highlight: true,
        },
      ],
    };
  }

  // Shared 2D Baseline Demo: IMU 50 Hz, GPS 2 Hz, planar figure-8, white noise only (no bias/outage/outlier)
  function runBaseline2DDemo(opts) {
    const t0 = performance.now();
    const dur = Math.max(15, Math.min(120, Math.round(Number(opts.duration) || 30)));
    const seed = Number.isFinite(Number(opts.seed)) ? Math.round(Number(opts.seed)) : 42;
    const imuHz = 50;
    const gpsHz = 2;
    const dtImu = 1 / imuHz;
    const dtGps = 1 / gpsHz;
    const stepsPerGps = Math.round(imuHz / gpsHz); // 25
    const K = Math.round(dur * gpsHz) + 1;
    const Nimu = (K - 1) * stepsPerGps + 1;

    const sigAcc = 0.15;
    const sigGyro = 0.02;
    const sigGps = 1.2;
    const rng = mulberry32(seed + 502);

    const axAmp = 30.0, ayAmp = 15.0, w0 = 0.2;
    const tImu = new Float64Array(Nimu);
    const gtPosImu = [], gtVelImu = [], gtThetaImu = [];
    const accBodyMeas = [], gyroMeas = [];

    for (let i = 0; i < Nimu; i++) {
      const ti = i * dtImu;
      tImu[i] = ti;
      const x = axAmp * Math.sin(w0 * ti);
      const y = ayAmp * Math.sin(2 * w0 * ti);
      const vx = axAmp * w0 * Math.cos(w0 * ti);
      const vy = ayAmp * 2 * w0 * Math.cos(2 * w0 * ti);
      const ax = -axAmp * w0 * w0 * Math.sin(w0 * ti);
      const ay = -ayAmp * 4 * w0 * w0 * Math.sin(2 * w0 * ti);
      const th = Math.atan2(vy, vx);
      const om = (vx * ay - vy * ax) / (vx * vx + vy * vy + 1e-9);
      const ct = Math.cos(th), st = Math.sin(th);
      const abx = ct * ax + st * ay;
      const aby = -st * ax + ct * ay;

      gtPosImu.push([x, y]);
      gtVelImu.push([vx, vy]);
      gtThetaImu.push(th);
      accBodyMeas.push([abx + sigAcc * randn(rng), aby + sigAcc * randn(rng)]);
      gyroMeas.push(om + sigGyro * randn(rng));
    }

    // IMU-only dead reckoning at 50 Hz
    const drPos = [gtPosImu[0][0], gtPosImu[0][1]];
    const drVel = [gtVelImu[0][0], gtVelImu[0][1]];
    let drTh = gtThetaImu[0];
    const imuDr = [];
    const imuVel = [];
    const tGps = [];
    const gtFormatted = [];
    const gps = [];
    const dvPre = [];
    const dpPre = [];

    for (let k = 0; k < K; k++) {
      const idx = k * stepsPerGps;
      const tk = Number((k * dtGps).toFixed(2));
      tGps.push(tk);
      const gp = gtPosImu[idx];
      const gv = gtVelImu[idx];
      const thDeg = (gtThetaImu[idx] * 180) / Math.PI;
      gtFormatted.push([gp[0], gp[1], 0, gv[0], gv[1], 0, 0, 0, thDeg]);
      imuDr.push([drPos[0], drPos[1], 0]);
      imuVel.push([drVel[0], drVel[1], 0]);

      const gx = gp[0] + sigGps * randn(rng);
      const gy = gp[1] + sigGps * randn(rng);
      const errG = Math.hypot(gx - gp[0], gy - gp[1]);
      gps.push([tk, gx, gy, 0, 0, errG, gv[0], gv[1], 0, k]);

      if (k < K - 1) {
        let dvx = 0, dvy = 0, dpx = 0, dpy = 0;
        let thLoc = gtThetaImu[idx];
        for (let j = 0; j < stepsPerGps; j++) {
          const s = idx + j;
          const ab = accBodyMeas[s];
          const om = gyroMeas[s];
          // World-frame propagation for DR
          const cDr = Math.cos(drTh), sDr = Math.sin(drTh);
          const awxDr = cDr * ab[0] - sDr * ab[1];
          const awyDr = sDr * ab[0] + cDr * ab[1];
          drPos[0] += drVel[0] * dtImu + 0.5 * awxDr * dtImu * dtImu;
          drPos[1] += drVel[1] * dtImu + 0.5 * awyDr * dtImu * dtImu;
          drVel[0] += awxDr * dtImu;
          drVel[1] += awyDr * dtImu;
          drTh += om * dtImu;

          // Local preintegration for FG interval [k, k+1]
          const cL = Math.cos(thLoc), sL = Math.sin(thLoc);
          const awx = cL * ab[0] - sL * ab[1];
          const awy = sL * ab[0] + cL * ab[1];
          dpx += dvx * dtImu + 0.5 * awx * dtImu * dtImu;
          dpy += dvy * dtImu + 0.5 * awy * dtImu * dtImu;
          dvx += awx * dtImu;
          dvy += awy * dtImu;
          thLoc += om * dtImu;
        }
        dvPre.push([dvx, dvy]);
        dpPre.push([dpx, dpy]);
      }
    }

    // Solve 2D linear Factor Graph per axis: state [p_k, v_k], k=0..K-1
    const N = 2 * K;
    const sv = Math.max(0.02, sigAcc * Math.sqrt(stepsPerGps) * dtImu);
    const sp = Math.max(0.02, (sv * dtGps) / Math.sqrt(3));
    const axisSol = [null, null];

    for (let ax = 0; ax < 2; ax++) {
      const H = Array.from({ length: N }, () => new Float64Array(N));
      const g = new Float64Array(N);
      const addF = (idxs, coeffs, rhs, sigma) => {
        const w = 1 / (sigma * sigma);
        for (let i = 0; i < idxs.length; i++) {
          g[idxs[i]] += w * coeffs[i] * rhs;
          for (let j = 0; j < idxs.length; j++) {
            H[idxs[i]][idxs[j]] += w * coeffs[i] * coeffs[j];
          }
        }
      };

      // Loose GPS-derived prior on x_0 (self-initialized, no gt)
      const p0Init = gps[0][ax + 1];
      const v0Init = (gps[1][ax + 1] - gps[0][ax + 1]) / dtGps;
      addF([0], [1], p0Init, 2 * sigGps);
      addF([1], [1], v0Init, 10.0);

      // IMU preintegration factors
      for (let k = 0; k < K - 1; k++) {
        const i0 = 2 * k, i1 = 2 * (k + 1);
        addF([i1, i0, i0 + 1], [1, -1, -dtGps], dpPre[k][ax], sp);
        addF([i1 + 1, i0 + 1], [1, -1], dvPre[k][ax], sv);
      }

      // 2 Hz GPS position factors
      for (let k = 0; k < K; k++) {
        addF([2 * k], [1], gps[k][ax + 1], sigGps);
      }

      for (let i = 0; i < N; i++) H[i][i] += 1e-9;
      axisSol[ax] = solveBanded(H, g, N, 3);
    }

    const est = [], estVel = [], errH = [];
    const sigP = new Float64Array(K).fill(0.38);
    const wGpsByEpoch = new Map();
    let sqFg = 0, maxFg = 0, sqVelFg = 0, sqImu = 0, maxImu = 0, sqGps = 0, maxGps = 0;

    for (let k = 0; k < K; k++) {
      const px = axisSol[0][2 * k], py = axisSol[1][2 * k];
      const vx = axisSol[0][2 * k + 1], vy = axisSol[1][2 * k + 1];
      est.push([px, py, 0]);
      estVel.push([vx, vy, 0]);
      wGpsByEpoch.set(k, 1.0);

      const eFg = Math.hypot(px - gtFormatted[k][0], py - gtFormatted[k][1]);
      const eV = Math.hypot(vx - gtFormatted[k][3], vy - gtFormatted[k][4]);
      const eImu = Math.hypot(imuDr[k][0] - gtFormatted[k][0], imuDr[k][1] - gtFormatted[k][1]);
      const eG = gps[k][5];

      errH.push(eFg);
      sqFg += eFg * eFg; maxFg = Math.max(maxFg, eFg);
      sqVelFg += eV * eV;
      sqImu += eImu * eImu; maxImu = Math.max(maxImu, eImu);
      sqGps += eG * eG; maxGps = Math.max(maxGps, eG);
    }

    const solveMs = performance.now() - t0;
    const rmseFg = Math.sqrt(sqFg / K);
    const rmseGps = Math.sqrt(sqGps / K);

    return {
      title: `Baseline 2D chuẩn chung · IMU 50 Hz · GPS 2 Hz (${dur}s)`,
      solveBadge: `Giải thực: ${solveMs.toFixed(1)} ms · IMU 50 Hz / GPS 2 Hz`,
      duration: dur,
      dtStep: dtGps,
      imuHz,
      gpsHz,
      outages: [],
      t: tGps,
      gt: gtFormatted,
      est,
      estVel,
      imuDr,
      imuVel,
      errH,
      sigP,
      wGpsByEpoch,
      gps,
      solveMs,
      evalRows: [
        { method: 'IMU Dead Reckoning (50 Hz thô)', rmse: Math.sqrt(sqImu / K), max: maxImu, outRmse: null, velRmse: null, note: 'Tích phân IMU nhiễu trắng (σ_a = 0.15 m/s², σ_g = 0.02 rad/s)' },
        { method: 'Raw GPS (2 Hz thô)', rmse: rmseGps, max: maxGps, outRmse: null, velRmse: null, note: `Nhiễu trắng Gaussian σ = ${sigGps.toFixed(1)} m, chưa outage/outlier` },
        {
          method: 'Team-5A Factor Graph 2D (Baseline)',
          rmse: rmseFg,
          max: maxFg,
          outRmse: null,
          velRmse: Math.sqrt(sqVelFg / K),
          note: `Giảm ${((1 - rmseFg / rmseGps) * 100).toFixed(1)}% so với GPS thô · tự khởi tạo từ GPS (${solveMs.toFixed(1)} ms)`,
          highlight: true,
        },
      ],
    };
  }

  window.DemoSolver = {
    runFactorGraphDemo,
    runBaseline2DDemo,
    compileExpr,
  };
})();
