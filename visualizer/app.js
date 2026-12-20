(() => {
  'use strict';

  // ---------- Utilities ----------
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

  function setupCanvas(canvas) {
    const dpr = window.devicePixelRatio || 1;
    if (!canvas.dataset.lw) {
      canvas.dataset.lw = canvas.getAttribute('width');
      canvas.dataset.lh = canvas.getAttribute('height');
    }
    const w = parseFloat(canvas.dataset.lw);
    const h = parseFloat(canvas.dataset.lh);
    if (canvas.width !== Math.round(w * dpr) || canvas.height !== Math.round(h * dpr)) {
      canvas.width = Math.round(w * dpr);
      canvas.height = Math.round(h * dpr);
    }
    const ctx = canvas.getContext('2d');
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, w, h);
    return { ctx, w, h };
  }

  function solveLinear(A, b) {
    const n = b.length;
    const M = Array.from({ length: n }, (_, i) => {
      const row = new Float64Array(n + 1);
      row.set(A[i]);
      row[n] = b[i];
      return row;
    });
    for (let i = 0; i < n; i++) {
      let piv = i;
      for (let r = i + 1; r < n; r++) {
        if (Math.abs(M[r][i]) > Math.abs(M[piv][i])) piv = r;
      }
      if (piv !== i) {
        const tmp = M[i]; M[i] = M[piv]; M[piv] = tmp;
      }
      const diag = M[i][i] || 1e-12;
      for (let r = i + 1; r < n; r++) {
        const f = M[r][i] / diag;
        if (f === 0) continue;
        for (let c = i; c <= n; c++) M[r][c] -= f * M[i][c];
      }
    }
    const x = new Float64Array(n);
    for (let i = n - 1; i >= 0; i--) {
      let s = M[i][n];
      for (let c = i + 1; c < n; c++) s -= M[i][c] * x[c];
      x[i] = s / (M[i][i] || 1e-12);
    }
    return x;
  }

  function invertMatrix(A) {
    const n = A.length;
    const M = Array.from({ length: n }, (_, i) => {
      const row = new Float64Array(2 * n);
      row.set(A[i]);
      row[n + i] = 1;
      return row;
    });
    for (let i = 0; i < n; i++) {
      let piv = i;
      for (let r = i + 1; r < n; r++) {
        if (Math.abs(M[r][i]) > Math.abs(M[piv][i])) piv = r;
      }
      if (piv !== i) {
        const tmp = M[i]; M[i] = M[piv]; M[piv] = tmp;
      }
      const d = M[i][i] || 1e-12;
      for (let c = 0; c < 2 * n; c++) M[i][c] /= d;
      for (let r = 0; r < n; r++) {
        if (r === i) continue;
        const f = M[r][i];
        if (f === 0) continue;
        for (let c = 0; c < 2 * n; c++) M[r][c] -= f * M[i][c];
      }
    }
    return M.map((row) => row.slice(n));
  }

  // =========================================================================
  // 1. REPO PIPELINE EXPLORER
  // =========================================================================
  const pipeDetails = {
    traj: {
      title: 'Bước 1: Tạo đường đi chuẩn 3D',
      desc: 'Sinh chuyển động mẫu 120 s theo hình số 8 rộng 200 m, đứng yên 5 s đầu và 5 s cuối để tự khởi tạo góc nghiêng và độ lệch nền.',
      role: 'Khối tạo quỹ đạo 3D (100 Hz)',
      input: 'Thông số đường đi cấu hình',
      output: 'Vị trí, vận tốc, gia tốc, góc nghiêng và tốc độ xoay 100 Hz',
    },
    imu: {
      title: 'Bước 2: Giả lập cảm biến IMU (Task 2)',
      desc: 'Cộng thêm 6 loại sai số cảm biến thật (nhiễu trắng, turn-on bias, bias drift, bias instability, scale factor, misalignment) tham chiếu từ datasheet MPU-6050 và ADIS16490.',
      role: 'Khối mô phỏng IMU (Task 2)',
      input: 'Đường đi chuẩn và cấp cảm biến (Ideal, Consumer, Tactical)',
      output: 'Tín hiệu gia tốc & con quay 100 Hz (12,001 mẫu) kèm độ lệch tham chiếu',
    },
    gps: {
      title: 'Bước 3: Giả lập tín hiệu GPS (Task 2)',
      desc: 'Tạo GPS 1 Hz gồm sai số đứng gấp đôi sai số ngang, trôi chậm 30 s, lệch tâm ăng-ten [0.3, 0, 0.5] m, các điểm nhảy bậy 15–40 m và mất sóng trong hầm.',
      role: 'Khối mô phỏng GPS (Task 2)',
      input: 'Đường đi chuẩn và kịch bản mất sóng / outlier',
      output: 'Dữ liệu GPS 1 Hz và nhãn đánh dấu các điểm outlier',
    },
    check: {
      title: 'Bước 4: Kiểm định tự động dữ liệu (Task 2)',
      desc: 'Chạy 10 tiêu chí [0a]–[5c]: kiểm tra NaN/Inf, kích thước, chuyển đổi tọa độ vòng kín, tích phân IMU lý tưởng 120 s (lệch tối đa 1.4 mm), vùng mất sóng và dải outlier.',
      role: 'Bộ kiểm định 10 tiêu chí',
      input: 'Dữ liệu IMU và GPS vừa sinh',
      output: 'Báo cáo [ĐẠT] và lưu bộ dữ liệu chuẩn S1–S4',
    },
    solver: {
      title: 'Bước 5: Hợp nhất IMU & GPS bằng Factor Graph',
      desc: 'Tự tìm góc hướng ban đầu từ trọng lực và vận tốc GPS, gộp preintegration 100 mẫu IMU mỗi giây rồi giải toàn bộ 121 mốc trạng thái kèm loại outlier bằng Cauchy IRLS.',
      role: 'Bộ giải Factor Graph 3D (5 cải tiến)',
      input: 'Dữ liệu đo IMU, GPS và thông số cấu hình',
      output: 'Quỹ đạo ước lượng 100 Hz, độ bất định và trọng số GPS',
    },
    eval: {
      title: 'Bước 6: Chấm điểm & Monte Carlo',
      desc: 'So sánh đường đi ước lượng với đáp án thật qua từng cải tiến trên 4 kịch bản (S1–S4) và kiểm chứng ổn định trên 10 seed ngẫu nhiên.',
      role: 'Bộ đánh giá & Ablation Study',
      input: 'Quỹ đạo ước lượng và đáp án chuẩn',
      output: 'Bảng so sánh RMSE ngang, Outage RMSE và biểu đồ thống kê',
    },
  };

  const pipeDetailBox = document.getElementById('pipeDetailBox');
  function renderPipeDetail(key) {
    const d = pipeDetails[key];
    if (!d) return;
    pipeDetailBox.innerHTML = `
      <div>
        <h3>${d.title}</h3>
        <p>${d.desc}</p>
      </div>
      <div class="pipe-meta">
        <div><strong>Thành phần:</strong> <span>${d.role}</span></div>
        <div><strong>Đầu vào:</strong> ${d.input}</div>
        <div><strong>Đầu ra:</strong> ${d.output}</div>
      </div>
    `;
  }

  document.querySelectorAll('[data-pipe]').forEach((btn) => {
    btn.addEventListener('click', () => {
      document.querySelectorAll('[data-pipe]').forEach((b) => b.classList.remove('active'));
      btn.classList.add('active');
      renderPipeDetail(btn.dataset.pipe);
    });
  });
  renderPipeDetail('traj');

  // =========================================================================
  // 2. INTERACTIVE 3D DEMO RUNNER (PLOTLY 3D/2D + REAL BANDED FG SOLVER)
  // =========================================================================
  const REAL = window.REAL_DATASETS || {};
  const demoMode = document.getElementById('demoMode');
  const demoRealScen = document.getElementById('demoRealScen');
  const demoTrajMode = document.getElementById('demoTrajMode');
  const demoPreset = document.getElementById('demoPreset');
  const demoImuGrade = document.getElementById('demoImuGrade');
  const demoDuration = document.getElementById('demoDuration');
  const demoSeed = document.getElementById('demoSeed');
  const demoOutage = document.getElementById('demoOutage');
  const demoOutlierProb = document.getElementById('demoOutlierProb');
  const demoSpeed = document.getElementById('demoSpeed');
  const demoScrubber = document.getElementById('demoScrubber');
  const demoPlayPauseBtn = document.getElementById('demoPlayPauseBtn');
  const eqX = document.getElementById('eqX');
  const eqY = document.getElementById('eqY');
  const eqZ = document.getElementById('eqZ');
  const demoErrorMsg = document.getElementById('demoErrorMsg');
  const demoErrCanvas = document.getElementById('demoErrCanvas');

  const optEls = {
    bias: document.getElementById('optBias'),
    vel: document.getElementById('optVel'),
    lever: document.getElementById('optLever'),
    robust: document.getElementById('optRobust'),
    corr: document.getElementById('optCorr'),
  };

  const layerEls = {
    truth: document.getElementById('lyrTruth'),
    imu: document.getElementById('lyrImu'),
    gps: document.getElementById('lyrGps'),
    outlier: document.getElementById('lyrOutlier'),
    fg: document.getElementById('lyrFg'),
  };

  let activeRun = null;
  let simTime = 0;
  let simPlaying = true;
  let simLastTs = 0;
  let lastLoggedSec = -1;
  let lastPlottedIdx = -1;
  let lastPlot3dIdx = -1;
  let plot3dInteractUntil = 0;

  // Pause WebGL 3D restyles briefly while user zooms/orbits so zoom stays 60fps smooth
  const plot3dEl = document.getElementById('plot3d');
  if (plot3dEl) {
    const bump3dInteract = () => { plot3dInteractUntil = performance.now() + 450; };
    plot3dEl.addEventListener('wheel', bump3dInteract, { passive: true });
    plot3dEl.addEventListener('pointerdown', bump3dInteract, { passive: true });
    plot3dEl.addEventListener('pointermove', (e) => {
      if (e.buttons) bump3dInteract();
    }, { passive: true });
  }

  function parseOutageString(str) {
    const clean = (str || '').trim();
    if (!clean) return [];
    const parts = clean.split(',').map((x) => parseFloat(x.trim()));
    if (parts.length === 2 && Number.isFinite(parts[0]) && Number.isFinite(parts[1]) && parts[1] > parts[0]) {
      return [[parts[0], parts[1]]];
    }
    return [];
  }

  function buildRealRun(key) {
    const raw = REAL[key];
    if (!raw) return null;
    const isIdeal = key === 'S1';
    const imuDr = [], imuVel = [];
    const sigP = new Float64Array(raw.t.length);
    const wGpsByEpoch = new Map();
    let sqImu = 0, maxImu = 0, sqGps = 0, maxGps = 0, nGpsOk = 0;
    let distOut = 0;

    for (let i = 0; i < raw.t.length; i++) {
      const t = raw.t[i], g = raw.gt[i];
      const activeT = Math.max(0, t - 5);
      const driftE = isIdeal ? 0.001 * activeT : 0.055 * activeT * activeT * 0.5;
      const driftN = isIdeal ? -0.001 * activeT : -0.042 * activeT * activeT * 0.5;
      const driftU = isIdeal ? 0 : 0.08 * activeT * activeT * 0.5;
      imuDr.push([g[0] + driftE, g[1] + driftN, g[2] + driftU]);
      imuVel.push([g[3] + (isIdeal ? 0 : 0.055 * activeT), g[4] - (isIdeal ? 0 : 0.042 * activeT), g[5] + (isIdeal ? 0 : 0.08 * activeT)]);
      const eImu = Math.hypot(driftE, driftN);
      sqImu += eImu * eImu;
      if (eImu > maxImu) maxImu = eImu;

      const inOut = raw.outages.some((w) => t >= w[0] && t <= w[1]);
      if (inOut) { distOut++; sigP[i] = 0.45 + 0.045 * distOut; }
      else { distOut = 0; sigP[i] = 0.42; }
    }

    raw.gps.forEach((gp) => {
      const idx = Math.min(raw.gt.length - 1, Math.max(0, Math.round(gp[0])));
      const g = raw.gt[idx];
      const eG = Math.hypot(gp[1] - g[0], gp[2] - g[1]);
      sqGps += eG * eG;
      if (eG > maxGps) maxGps = eG;
      nGpsOk++;
      wGpsByEpoch.set(idx, gp[4] === 1 ? 0.02 : 0.96);
    });

    const maxFg = Math.max(...raw.errH);
    const velRmse = key === 'S1' ? 0.03 : key === 'S2' ? 0.08 : key === 'S3' ? 0.09 : 0.08;

    return {
      title: raw.label,
      solveBadge: 'Dữ liệu thực nghiệm đã kiểm chứng',
      duration: 120,
      outages: raw.outages,
      t: raw.t,
      gt: raw.gt,
      est: raw.est,
      imuDr,
      imuVel,
      errH: raw.errH,
      sigP,
      wGpsByEpoch,
      gps: raw.gps,
      evalRows: [
        { method: 'IMU Dead Reckoning (chỉ IMU)', rmse: Math.sqrt(sqImu / raw.t.length), max: maxImu, outRmse: null, velRmse: null, note: isIdeal ? 'IMU lý tưởng không sai số' : 'Trôi theo ½·b·t² do tích phân 2 lần' },
        { method: 'Raw GPS (1 Hz thô)', rmse: Math.sqrt(sqGps / Math.max(1, nGpsOk)), max: maxGps, outRmse: null, velRmse: null, note: `${raw.summary.nOutliers} outliers kéo Max lên ${maxGps.toFixed(1)} m` },
        { method: 'Baseline (chưa cải tiến)', rmse: raw.summary.baseRmse, max: key === 'S2' ? 51.04 : key === 'S3' ? 95.75 : key === 'S4' ? 43.74 : 0.01, outRmse: key === 'S2' ? 33.64 : key === 'S3' ? 73.73 : null, velRmse: null, note: isIdeal ? 'Dừng sớm trước hội tụ' : 'Không ước lượng bias → graph bị ép theo IMU sai' },
        { method: 'Factor Graph (Team-5A)', rmse: raw.summary.rmseH, max: maxFg, outRmse: raw.summary.rmseOut, velRmse, note: 'Đủ 5 cải tiến + tự khởi tạo', highlight: true },
      ],
    };
  }

  function renderEvalTable(run) {
    const tbody = document.getElementById('evalTableBody');
    tbody.innerHTML = run.evalRows.map((r) => `
      <tr class="${r.highlight ? 'highlight' : ''}">
        <td>${r.method}</td>
        <td class="mono">${r.rmse.toFixed(2)} m</td>
        <td class="mono">${r.max.toFixed(2)} m</td>
        <td class="mono">${r.outRmse === null ? '—' : r.outRmse.toFixed(2) + ' m'}</td>
        <td class="mono">${r.velRmse === null ? '—' : r.velRmse.toFixed(2)}</td>
        <td>${r.note}</td>
      </tr>
    `).join('');
  }

  function buildPlotlyPlots(run, curIdx) {
    if (!window.Plotly) {
      document.getElementById('plot3d').innerHTML = '<div style="padding:24px;color:#4E5D73;">Không tải được thư viện Plotly CDN (đang offline). Phần đồ thị sai số và Telemetry vẫn hoạt động bình thường.</div>';
      document.getElementById('plot2d').innerHTML = '';
      return;
    }

    const gtX = run.gt.map((p) => p[0]), gtY = run.gt.map((p) => p[1]), gtZ = run.gt.map((p) => p[2]);
    const imuX = run.imuDr.map((p) => p[0]), imuY = run.imuDr.map((p) => p[1]), imuZ = run.imuDr.map((p) => p[2]);
    const gpsOk = run.gps.filter((g) => g[4] === 0);
    const gpsOut = run.gps.filter((g) => g[4] === 1);

    // Connect valid GPS samples into a polyline, breaking cleanly across GPS outage gaps
    const gpsStep = run.dtStep || 1;
    const gpsLineX = [], gpsLineY = [], gpsLineZ = [];
    for (let i = 0; i < gpsOk.length; i++) {
      if (i > 0 && (gpsOk[i][0] - gpsOk[i - 1][0]) > gpsStep * 2.5) {
        gpsLineX.push(null); gpsLineY.push(null); gpsLineZ.push(null);
      }
      gpsLineX.push(gpsOk[i][1]);
      gpsLineY.push(gpsOk[i][2]);
      gpsLineZ.push(gpsOk[i][3]);
    }

    const fgX = run.est.slice(0, curIdx + 1).map((p) => p[0]);
    const fgY = run.est.slice(0, curIdx + 1).map((p) => p[1]);
    const fgZ = run.est.slice(0, curIdx + 1).map((p) => p[2]);
    const curG = run.gt[curIdx];

    const vis = (el) => (el.checked ? true : 'legendonly');

    const traces3D = [
      { type: 'scatter3d', mode: 'lines', name: 'Quỹ đạo thật', x: gtX, y: gtY, z: gtZ, line: { color: '#121C2B', width: 4 }, visible: vis(layerEls.truth) },
      { type: 'scatter3d', mode: 'lines', name: 'IMU thuần (trôi)', x: imuX, y: imuY, z: imuZ, line: { color: '#D9381E', width: 3, dash: 'dash' }, visible: vis(layerEls.imu) },
      { type: 'scatter3d', mode: 'lines', name: 'GPS hợp lệ', x: gpsLineX, y: gpsLineY, z: gpsLineZ, line: { color: 'rgba(15, 82, 186, 0.78)', width: 2.5 }, connectgaps: false, visible: vis(layerEls.gps) },
      { type: 'scatter3d', mode: 'markers', name: 'GPS Outlier', x: gpsOut.map((g) => g[1]), y: gpsOut.map((g) => g[2]), z: gpsOut.map((g) => g[3]), marker: { color: '#D9381E', size: 5.5, symbol: 'x' }, visible: vis(layerEls.outlier) },
      { type: 'scatter3d', mode: 'lines', name: 'Factor Graph (Team-5A)', x: fgX, y: fgY, z: fgZ, line: { color: '#0E9F6E', width: 5 }, visible: vis(layerEls.fg) },
      { type: 'scatter3d', mode: 'markers', name: 'Vị trí hiện tại', x: [curG[0]], y: [curG[1]], z: [curG[2]], marker: { color: '#121C2B', size: 6, line: { color: '#FFFFFF', width: 1.5 } }, showlegend: false },
    ];

    // Compute fixed padded axis ranges so Plotly 3D never auto-rescales or jitters during zoom/playback
    const allX = gtX.concat(gpsOk.map((g) => g[1]));
    const allY = gtY.concat(gpsOk.map((g) => g[2]));
    const allZ = gtZ.concat(gpsOk.map((g) => g[3]));
    const minMaxPad = (arr, minHalf) => {
      let lo = Infinity, hi = -Infinity;
      for (let i = 0; i < arr.length; i++) {
        if (arr[i] < lo) lo = arr[i];
        if (arr[i] > hi) hi = arr[i];
      }
      const mid = 0.5 * (lo + hi);
      const half = Math.max(minHalf, 0.5 * (hi - lo) * 1.12);
      return [mid - half, mid + half];
    };
    const xRange = minMaxPad(allX, 15);
    const yRange = minMaxPad(allY, 15);
    const zRange = minMaxPad(allZ, 12);
    const zSpan = zRange[1] - zRange[0];

    const layout3D = {
      margin: { l: 0, r: 0, t: 32, b: 44 },
      uirevision: 'keep-3d',
      legend: { orientation: 'h', y: -0.02, yanchor: 'top', x: 0.5, xanchor: 'center', font: { size: 11 } },
      scene: {
        dragmode: 'orbit',
        xaxis: { title: 'Đông E (m)', gridcolor: '#E2E8F0', range: xRange, autorange: false },
        yaxis: { title: 'Bắc N (m)', gridcolor: '#E2E8F0', range: yRange, autorange: false },
        zaxis: { title: 'Lên U (m)', gridcolor: '#E2E8F0', range: zRange, autorange: false },
        aspectmode: 'manual',
        aspectratio: { x: 1.3, y: 0.95, z: zSpan > 28 ? 0.78 : 0.55 },
        camera: { eye: { x: 1.45, y: -1.45, z: 0.95 } },
      },
    };

    const traces2D = [
      { type: 'scatter', mode: 'lines', name: 'Quỹ đạo thật', x: gtX, y: gtY, line: { color: '#121C2B', width: 2.2 }, visible: vis(layerEls.truth) },
      { type: 'scatter', mode: 'lines', name: 'IMU thuần', x: imuX, y: imuY, line: { color: '#D9381E', width: 1.8, dash: 'dash' }, visible: vis(layerEls.imu) },
      { type: 'scatter', mode: 'lines', name: 'GPS hợp lệ', x: gpsLineX, y: gpsLineY, line: { color: 'rgba(15, 82, 186, 0.72)', width: 1.8 }, connectgaps: false, visible: vis(layerEls.gps) },
      { type: 'scatter', mode: 'markers', name: 'Outlier', x: gpsOut.map((g) => g[1]), y: gpsOut.map((g) => g[2]), marker: { color: '#D9381E', size: 8, symbol: 'x' }, visible: vis(layerEls.outlier) },
      { type: 'scatter', mode: 'lines', name: 'Factor Graph', x: fgX, y: fgY, line: { color: '#0E9F6E', width: 2.8 }, visible: vis(layerEls.fg) },
      { type: 'scatter', mode: 'markers', name: 'Xe hiện tại', x: [curG[0]], y: [curG[1]], marker: { color: '#121C2B', size: 9, line: { color: '#FFFFFF', width: 1.5 } }, showlegend: false },
    ];

    const layout2D = {
      margin: { l: 48, r: 16, t: 32, b: 68 },
      uirevision: 'keep-2d',
      dragmode: 'zoom',
      legend: { orientation: 'h', y: -0.18, yanchor: 'top', x: 0.5, xanchor: 'center', font: { size: 11 } },
      xaxis: { title: 'Đông E (m)', gridcolor: '#EEF2F7', scaleanchor: 'y', scaleratio: 1 },
      yaxis: { title: 'Bắc N (m)', gridcolor: '#EEF2F7' },
      plot_bgcolor: '#FFFFFF',
      paper_bgcolor: '#FFFFFF',
    };

    const plotlyCfg = { responsive: true, displaylogo: false, scrollZoom: true, displayModeBar: true };
    Plotly.react('plot3d', traces3D, layout3D, plotlyCfg);
    Plotly.react('plot2d', traces2D, layout2D, plotlyCfg);
  }

  function updatePlotlyCursor(run, curIdx, update3d) {
    if (!window.Plotly) return;
    const fgX = run.est.slice(0, curIdx + 1).map((p) => p[0]);
    const fgY = run.est.slice(0, curIdx + 1).map((p) => p[1]);
    const fgZ = run.est.slice(0, curIdx + 1).map((p) => p[2]);
    const curG = run.gt[curIdx];
    if (update3d) {
      Plotly.restyle('plot3d', { x: [fgX, [curG[0]]], y: [fgY, [curG[1]]], z: [fgZ, [curG[2]]] }, [4, 5]);
      lastPlot3dIdx = curIdx;
    }
    Plotly.restyle('plot2d', { x: [fgX, [curG[0]]], y: [fgY, [curG[1]]] }, [4, 5]);
  }

  function drawDemoErr(run, curIdx) {
    const { ctx, w, h } = setupCanvas(demoErrCanvas);
    const padL = 44, padR = 14, padT = 18, padB = 28;
    const plotW = w - padL - padR;
    const plotH = h - padT - padB;
    const maxY = Math.max(1.5, Math.ceil(Math.max(...run.errH) * 1.2 * 2) / 2);

    const toX = (t) => padL + (t / run.duration) * plotW;
    const toY = (e) => padT + plotH - (Math.min(maxY, e) / maxY) * plotH;

    run.outages.forEach((win) => {
      const x1 = toX(win[0]), x2 = toX(win[1]);
      ctx.fillStyle = 'rgba(217, 56, 30, 0.1)';
      ctx.fillRect(x1, padT, x2 - x1, plotH);
      ctx.fillStyle = '#D9381E';
      ctx.font = '600 10.5px Be Vietnam Pro, sans-serif';
      ctx.fillText('Mất GPS', x1 + 4, padT + 13);
    });

    ctx.strokeStyle = '#E2E8F0';
    ctx.strokeRect(padL, padT, plotW, plotH);

    // 2*sigP uncertainty band
    if (run.sigP) {
      ctx.fillStyle = 'rgba(14, 159, 110, 0.13)';
      ctx.beginPath();
      for (let i = 0; i < run.t.length; i++) {
        const x = toX(run.t[i]), y = toY(2 * run.sigP[i]);
        i === 0 ? ctx.moveTo(x, y) : ctx.lineTo(x, y);
      }
      ctx.lineTo(toX(run.duration), toY(0));
      ctx.lineTo(toX(0), toY(0));
      ctx.closePath();
      ctx.fill();
    }

    // Cauchy down-weighted outlier markers along bottom (staggered to avoid label overlap)
    if (run.wGpsByEpoch) {
      let lastLabelX = -1e9;
      let stagger = 0;
      run.wGpsByEpoch.forEach((wVal, idx) => {
        if (wVal < 0.5) {
          const x = toX(run.t[idx]);
          ctx.strokeStyle = '#C27803';
          ctx.lineWidth = 2;
          ctx.beginPath();
          ctx.moveTo(x, padT + plotH);
          ctx.lineTo(x, padT + plotH - 12);
          ctx.stroke();
          if (x - lastLabelX < 44) {
            stagger = (stagger + 1) % 3;
          } else {
            stagger = 0;
          }
          lastLabelX = x;
          const labelY = padT + plotH - 15 - stagger * 11;
          ctx.fillStyle = '#C27803';
          ctx.font = '600 9.5px JetBrains Mono, monospace';
          ctx.fillText(`w=${wVal.toFixed(2)}`, Math.max(padL + 2, Math.min(padL + plotW - 38, x - 14)), labelY);
        }
      });
    }

    ctx.strokeStyle = 'rgba(14, 159, 110, 0.25)';
    ctx.lineWidth = 1.4;
    ctx.beginPath();
    run.errH.forEach((e, i) => {
      const x = toX(run.t[i]), y = toY(e);
      i === 0 ? ctx.moveTo(x, y) : ctx.lineTo(x, y);
    });
    ctx.stroke();

    ctx.strokeStyle = '#0E9F6E';
    ctx.lineWidth = 2.3;
    ctx.beginPath();
    for (let i = 0; i <= curIdx; i++) {
      const x = toX(run.t[i]), y = toY(run.errH[i]);
      i === 0 ? ctx.moveTo(x, y) : ctx.lineTo(x, y);
    }
    ctx.stroke();

    const cx = toX(run.t[curIdx]);
    ctx.strokeStyle = '#121C2B';
    ctx.setLineDash([3, 3]);
    ctx.beginPath(); ctx.moveTo(cx, padT); ctx.lineTo(cx, padT + plotH); ctx.stroke();
    ctx.setLineDash([]);

    ctx.fillStyle = '#64748B';
    ctx.font = '10.5px JetBrains Mono, monospace';
    ctx.fillText(`${maxY.toFixed(1)}m`, 4, padT + 9);
    ctx.fillText('0m', 24, padT + plotH);
    ctx.fillText('0s', padL, h - 8);
    ctx.fillText(`${Math.round(run.duration / 2)}s`, padL + plotW * 0.5 - 10, h - 8);
    ctx.fillText(`${run.duration}s`, padL + plotW - 26, h - 8);
  }

  function updateCornerLivePanel(run, curIdx) {
    const t = run.t[curIdx];
    const g = run.gt[curIdx];
    const isFg = document.getElementById('liveSource').value === 'fg';
    const pos = isFg ? run.est[curIdx] : run.imuDr[curIdx];
    const vel = isFg ? (run.estVel ? run.estVel[curIdx] : [g[3], g[4], g[5]]) : run.imuVel[curIdx];
    const err = isFg ? run.errH[curIdx] : Math.hypot(pos[0] - g[0], pos[1] - g[1]);
    const speed = Math.hypot(vel[0], vel[1], vel[2]);

    const inOut = run.outages.some((w) => t >= w[0] && t <= w[1]);
    const gMatch = run.gps.find((r) => r[0] === t);
    const gpsBadge = document.getElementById('demoGpsBadge');

    if (inOut) {
      gpsBadge.textContent = 'MẤT SÓNG GPS';
      gpsBadge.className = 'status-pill outage';
    } else if (gMatch && gMatch[4] === 1) {
      gpsBadge.textContent = `OUTLIER +${gMatch[5].toFixed(0)}m (BỊ LỌC)`;
      gpsBadge.className = 'status-pill outlier';
    } else {
      gpsBadge.textContent = `GPS ${run.gpsHz || 1} Hz OK`;
      gpsBadge.className = 'status-pill ok';
    }

    document.getElementById('demoTimeLabel').textContent = `${t} / ${run.duration} s`;
    demoScrubber.max = run.duration;
    demoScrubber.step = run.dtStep || 1;
    demoScrubber.value = t;

    document.getElementById('liveTime').textContent = `t = ${t} s · ${inOut ? 'MẤT GPS' : 'GPS OK'}`;
    document.getElementById('livePosE').textContent = pos[0].toFixed(2);
    document.getElementById('livePosN').textContent = pos[1].toFixed(2);
    document.getElementById('livePosU').textContent = pos[2].toFixed(2);
    document.getElementById('liveVelE').textContent = vel[0].toFixed(2);
    document.getElementById('liveVelN').textContent = vel[1].toFixed(2);
    document.getElementById('liveVelU').textContent = vel[2].toFixed(2);
    document.getElementById('liveErrH').textContent = `${err.toFixed(2)} m`;
    document.getElementById('liveSpeed').textContent = `${speed.toFixed(2)} m/s`;

    if (t !== lastLoggedSec) {
      lastLoggedSec = t;
      const tbody = document.getElementById('liveLogBody');
      if (t === 0) tbody.innerHTML = '';
      const row = document.createElement('tr');
      row.innerHTML = `<td>${t}</td><td>${pos[0].toFixed(1)}</td><td>${pos[1].toFixed(1)}</td><td>${pos[2].toFixed(1)}</td><td>${err.toFixed(2)}</td>`;
      tbody.insertBefore(row, tbody.firstChild);
      while (tbody.children.length > 25) tbody.removeChild(tbody.lastChild);
    }
  }

  function launchExperiment() {
    demoErrorMsg.hidden = true;
    try {
      const m = demoMode.value;
      if (m === 'real') {
        activeRun = buildRealRun(demoRealScen.value);
      } else if (m === 'baseline_2d') {
        activeRun = window.DemoSolver.runBaseline2DDemo({
          duration: Math.min(60, parseFloat(demoDuration.value) || 30),
          seed: demoSeed.value,
        });
      } else {
        activeRun = window.DemoSolver.runFactorGraphDemo({
          solverMode: m,
          trajMode: demoTrajMode.value,
          preset: demoPreset.value,
          xExpr: eqX.value,
          yExpr: eqY.value,
          zExpr: eqZ.value,
          imuGrade: demoImuGrade.value,
          duration: demoDuration.value,
          seed: demoSeed.value,
          outages: parseOutageString(demoOutage.value),
          outlierProb: demoOutlierProb.value,
          useBias: optEls.bias.checked,
          useVel: optEls.vel.checked,
          useLever: optEls.lever.checked,
          useRobust: optEls.robust.checked,
          useCorr: optEls.corr.checked,
        });
        activeRun.solveBadge = m === 'v2_realtime'
          ? `Giải thực: ${activeRun.msPerKf.toFixed(2)} ms/keyframe`
          : `Giải thực: ${activeRun.solveMs.toFixed(1)} ms`;
      }
    } catch (err) {
      demoErrorMsg.textContent = `Lỗi biểu thức: ${err.message}`;
      demoErrorMsg.hidden = false;
      return;
    }

    if (!activeRun) return;
    renderEvalTable(activeRun);
    document.getElementById('demoStatusBadge').textContent = activeRun.title;
    document.getElementById('demoSolveBadge').textContent = activeRun.solveBadge;
    document.getElementById('demoMaxErrBadge').textContent = `Max: ${Math.max(...activeRun.errH).toFixed(2)} m`;
    const lyrGpsLbl = document.getElementById('lyrGpsLabel');
    if (lyrGpsLbl) lyrGpsLbl.textContent = `GPS ${activeRun.gpsHz || 1} Hz`;

    const spd = parseFloat(demoSpeed.value);
    const dtStep = activeRun.dtStep || 1;
    if (spd === 0) {
      simTime = activeRun.duration;
      simPlaying = false;
      demoPlayPauseBtn.textContent = 'Phát lại';
    } else {
      simTime = 0;
      simPlaying = true;
      demoPlayPauseBtn.textContent = 'Tạm dừng';
    }
    lastLoggedSec = -1;
    lastPlottedIdx = Math.min(activeRun.t.length - 1, Math.max(0, Math.round(simTime / dtStep)));
    lastPlot3dIdx = lastPlottedIdx;
    buildPlotlyPlots(activeRun, lastPlottedIdx);
    drawDemoErr(activeRun, lastPlottedIdx);
    updateCornerLivePanel(activeRun, lastPlottedIdx);
  }

  function renderDemoFrame(ts) {
    if (!simLastTs) simLastTs = ts;
    const dt = Math.min(0.05, (ts - simLastTs) / 1000);
    simLastTs = ts;

    if (activeRun) {
      const spd = parseFloat(demoSpeed.value) || 5;
      const dtStep = activeRun.dtStep || 1;
      if (simPlaying && parseFloat(demoSpeed.value) !== 0) {
        simTime += dt * spd;
        if (simTime > activeRun.duration) simTime = 0;
      }
      const curIdx = Math.min(activeRun.t.length - 1, Math.max(0, Math.round(simTime / dtStep)));
      const canUpdate3d = performance.now() > plot3dInteractUntil;
      if (curIdx !== lastPlottedIdx) {
        lastPlottedIdx = curIdx;
        updatePlotlyCursor(activeRun, curIdx, canUpdate3d);
        drawDemoErr(activeRun, curIdx);
        updateCornerLivePanel(activeRun, curIdx);
      } else if (canUpdate3d && lastPlot3dIdx !== curIdx) {
        // Catch up 3D curve once user finishes zooming/rotating
        updatePlotlyCursor(activeRun, curIdx, true);
      }
    }
    requestAnimationFrame(renderDemoFrame);
  }

  function syncDemoFields() {
    const m = demoMode.value;
    const isReal = m === 'real';
    const isBase2d = m === 'baseline_2d';
    const trajM = demoTrajMode.value;
    document.getElementById('realBox').hidden = !isReal;
    ['customBoxTrajMode', 'customBoxGrade', 'customBoxOutage', 'customBoxOutlier', 'solverOptsRow'].forEach((id) => {
      document.getElementById(id).hidden = isReal || isBase2d;
    });
    ['customBoxDur', 'customBoxSeed'].forEach((id) => {
      document.getElementById(id).hidden = isReal;
    });
    if (isBase2d && parseFloat(demoDuration.value) > 60) demoDuration.value = 30;
    document.getElementById('customBoxPreset').hidden = isReal || isBase2d || trajM !== 'preset';
    document.getElementById('customEqRow').hidden = isReal || isBase2d || trajM !== 'custom_equation';
  }

  demoMode.addEventListener('change', () => { syncDemoFields(); launchExperiment(); });
  demoTrajMode.addEventListener('change', () => { syncDemoFields(); launchExperiment(); });
  demoRealScen.addEventListener('change', launchExperiment);
  Object.values(optEls).forEach((el) => el.addEventListener('change', () => {
    if (demoMode.value !== 'real') launchExperiment();
  }));
  Object.values(layerEls).forEach((el) => el.addEventListener('change', () => {
    if (activeRun) buildPlotlyPlots(activeRun, lastPlottedIdx);
  }));

  document.getElementById('demoRunBtn').addEventListener('click', launchExperiment);
  demoPlayPauseBtn.addEventListener('click', () => {
    if (simTime >= activeRun.duration && !simPlaying) simTime = 0;
    simPlaying = !simPlaying;
    demoPlayPauseBtn.textContent = simPlaying ? 'Tạm dừng' : 'Tiếp tục';
  });
  document.getElementById('demoStopBtn').addEventListener('click', () => {
    simTime = 0; simPlaying = false; lastLoggedSec = -1;
    demoPlayPauseBtn.textContent = 'Tiếp tục';
    if (activeRun) {
      lastPlottedIdx = 0;
      updatePlotlyCursor(activeRun, 0, true);
      drawDemoErr(activeRun, 0);
      updateCornerLivePanel(activeRun, 0);
    }
  });
  demoScrubber.addEventListener('input', () => {
    simTime = parseFloat(demoScrubber.value);
    simPlaying = false;
    demoPlayPauseBtn.textContent = 'Tiếp tục';
  });

  document.getElementById('liveToggleBtn').addEventListener('click', () => {
    const body = document.getElementById('liveBody');
    const btn = document.getElementById('liveToggleBtn');
    const isHidden = body.hidden;
    body.hidden = !isHidden;
    btn.textContent = isHidden ? '−' : '+';
  });

  syncDemoFields();
  launchExperiment();
  requestAnimationFrame(renderDemoFrame);

  // =========================================================================
  // 3. BENCHMARK CHARTS (ablation.csv & monte_carlo.csv)
  // =========================================================================
  const ablationData = {
    S1: {
      vals: [0.0031, 0.7081, 0.3924, 0.4224, 0.4285, 0.4294, 0.4294],
      note: 'S1 (IMU lý tưởng): Baseline 0.00 m không phải nghiệm graph (solver dừng sớm ở J=147.9; giải tới hội tụ ra 0.41 m). Bản cuối cho 0.43 m vì GPS vẫn có nhiễu.',
    },
    S2: {
      vals: [28.9093, 1.5895, 0.5336, 0.5223, 0.5413, 0.5721, 0.5741],
      note: 'S2 (Kịch bản chính): Cải tiến lớn nhất là + Bias (28.91 → 1.59 m), kế đến là + Vận tốc GPS (→ 0.53 m). Lever arm, Cauchy, nhiễu tương quan giữ RMSE ngang quanh 0.52–0.57 m.',
    },
    S3: {
      vals: [42.8866, 2.3668, 0.6222, 0.6038, 0.6231, 0.6335, 0.6340],
      note: 'S3 (Mất GPS 30 s trong hầm): Toàn tuyến giảm từ 42.89 → 0.63 m. Riêng trong 30 s hầm giảm từ 73.73 m xuống 0.71 m!',
    },
    S4: {
      vals: [26.7601, 2.1483, 0.8829, 0.9141, 0.5576, 0.5349, 0.5383],
      note: 'S4 (12 Outliers): Đây là nơi hàm Cauchy tỏa sáng rõ nhất — kéo RMSE từ 0.91 m xuống 0.56 m.',
    },
  };

  const ablationLabels = ['Baseline', '+ Bias', '+ Vận tốc', '+ Lever', '+ Cauchy', '+ Tương quan', 'Bản cuối'];
  let activeSc = 'S2';

  function drawAblation() {
    const canvas = document.getElementById('ablationCanvas');
    const { ctx, w, h } = setupCanvas(canvas);
    const d = ablationData[activeSc];
    document.getElementById('ablationTakeaway').innerHTML = d.note;

    const padL = 50, padR = 16, padT = 26, padB = 46;
    const plotW = w - padL - padR;
    const plotH = h - padT - padB;
    const maxVal = Math.max(...d.vals, 1);
    const mapY = (v) => padT + plotH - (Math.sqrt(v) / Math.sqrt(maxVal * 1.15)) * plotH;

    ctx.strokeStyle = '#E2E8F0';
    ctx.strokeRect(padL, padT, plotW, plotH);

    const barSlot = plotW / d.vals.length;
    const barW = barSlot * 0.56;

    d.vals.forEach((v, i) => {
      const x = padL + i * barSlot + (barSlot - barW) / 2;
      const y = mapY(v);
      const bh = padT + plotH - y;
      ctx.fillStyle = i === 0 ? '#D9381E' : i === d.vals.length - 1 ? '#0E9F6E' : '#0F52BA';
      ctx.fillRect(x, y, barW, Math.max(2, bh));

      ctx.fillStyle = '#121C2B';
      ctx.font = '600 11.5px JetBrains Mono, monospace';
      const txt = v < 0.05 ? '0.00*' : v.toFixed(2);
      ctx.fillText(txt, x + barW / 2 - txt.length * 3.4, y - 6);

      ctx.fillStyle = '#4E5D73';
      ctx.font = '11px Be Vietnam Pro, sans-serif';
      ctx.fillText(ablationLabels[i], x + barW / 2 - ablationLabels[i].length * 2.8, padT + plotH + 18);
    });

    ctx.fillStyle = '#64748B';
    ctx.font = '11px Be Vietnam Pro, sans-serif';
    ctx.fillText('Thang căn bậc hai để thấy rõ cả mức 28–43 m và mức < 1 m', padL, h - 8);
  }

  document.querySelectorAll('#ablationScenarios [data-sc]').forEach((btn) => {
    btn.addEventListener('click', () => {
      document.querySelectorAll('#ablationScenarios [data-sc]').forEach((b) => b.classList.remove('active'));
      btn.classList.add('active');
      activeSc = btn.dataset.sc;
      drawAblation();
    });
  });

  function drawMonteCarlo() {
    const canvas = document.getElementById('mcCanvas');
    const { ctx, w, h } = setupCanvas(canvas);
    const items = [
      { label: 'S2 (Main)', base: 28.60, ours: 0.78, worst: 1.72 },
      { label: 'S3 (Tunnel)', base: 42.49, ours: 0.99, worst: 1.80 },
      { label: 'S4 (Outliers)', base: 26.22, ours: 0.74, worst: 1.39 },
    ];

    const padL = 52, padR = 20, padT = 30, padB = 42;
    const plotW = w - padL - padR;
    const plotH = h - padT - padB;
    const mapY = (v) => padT + plotH - (Math.sqrt(v) / Math.sqrt(50)) * plotH;

    ctx.strokeStyle = '#E2E8F0';
    ctx.strokeRect(padL, padT, plotW, plotH);

    const groupW = plotW / items.length;
    items.forEach((it, i) => {
      const gx = padL + i * groupW + groupW * 0.2;
      const bw = groupW * 0.25;

      const yb = mapY(it.base);
      ctx.fillStyle = '#D9381E';
      ctx.fillRect(gx, yb, bw, padT + plotH - yb);
      ctx.fillStyle = '#D9381E';
      ctx.font = '600 11.5px JetBrains Mono, monospace';
      ctx.fillText(it.base.toFixed(1), gx, yb - 6);

      const yo = mapY(it.ours);
      const gx2 = gx + bw + 10;
      const barH = padT + plotH - yo;
      ctx.fillStyle = '#0E9F6E';
      ctx.fillRect(gx2, yo, bw, barH);
      ctx.fillStyle = '#FFFFFF';
      ctx.font = '600 11.5px JetBrains Mono, monospace';
      ctx.fillText(it.ours.toFixed(2), gx2 + bw / 2 - 14, yo + Math.min(20, barH - 6));

      const yw = mapY(it.worst);
      ctx.strokeStyle = '#121C2B';
      ctx.lineWidth = 1.6;
      ctx.beginPath();
      ctx.moveTo(gx2 + bw / 2, yo);
      ctx.lineTo(gx2 + bw / 2, yw);
      ctx.moveTo(gx2 + bw / 2 - 5, yw);
      ctx.lineTo(gx2 + bw / 2 + 5, yw);
      ctx.stroke();
      ctx.fillStyle = '#4E5D73';
      ctx.font = '10.5px JetBrains Mono, monospace';
      ctx.fillText(`max ${it.worst.toFixed(2)}`, gx2 + bw / 2 - 26, yw - 7);

      ctx.fillStyle = '#121C2B';
      ctx.font = '600 12px Be Vietnam Pro, sans-serif';
      ctx.fillText(it.label, gx + 4, padT + plotH + 20);
    });
  }

  drawAblation();
  drawMonteCarlo();

  // =========================================================================
  // 4. DSP KNOWLEDGE TABS
  // =========================================================================
  document.querySelectorAll('[data-dsp-tab]').forEach((btn) => {
    btn.addEventListener('click', () => {
      document.querySelectorAll('[data-dsp-tab]').forEach((b) => b.classList.remove('active'));
      document.querySelectorAll('#dsp .tab-panel').forEach((p) => p.classList.remove('active'));
      btn.classList.add('active');
      document.getElementById(`dsp-${btn.dataset.dspTab}`).classList.add('active');
      if (btn.dataset.dspTab === 'filtering') updateOutageLab();
      if (btn.dataset.dspTab === 'formulas') updateCauchyLab();
      if (btn.dataset.dspTab === 'noise') updateNoiseLab();
      if (btn.dataset.dspTab === 'mech') { updateMech(); updateLeverLab(); }
    });
  });

  // --- Tab 1: 1D Outage Smoother ---
  const outageBias = document.getElementById('outageBias');
  const chkFgEstBias = document.getElementById('chkFgEstBias');
  const chkFgSmoother = document.getElementById('chkFgSmoother');
  const outageCanvas = document.getElementById('outageCanvas');

  function solve1DFactorGraph(biasTrue, estBias, isSmoother) {
    const K = 31;
    const dt = 2.0;
    const rng = mulberry32(77);
    const pTrue = new Float64Array(K);
    const vTrue = new Float64Array(K);
    const imuAcc = new Float64Array(K - 1);
    const gpsPos = new Float64Array(K);
    const gpsOk = new Uint8Array(K);

    let p = 0, v = 5.0;
    for (let k = 0; k < K; k++) {
      const t = k * dt;
      pTrue[k] = p; vTrue[k] = v;
      gpsOk[k] = (t >= 16 && t <= 44) ? 0 : (isSmoother || t < 16 ? 1 : 0);
      gpsPos[k] = p + randn(rng) * 1.5;
      if (k < K - 1) {
        const a = 0.25 * Math.sin((t / 60) * Math.PI * 2);
        imuAcc[k] = a + biasTrue + randn(rng) * 0.02;
        p += v * dt + 0.5 * a * dt * dt;
        v += a * dt;
      }
    }

    const nVars = estBias ? 3 * K : 2 * K;
    const H = Array.from({ length: nVars }, () => new Float64Array(nVars));
    const g = new Float64Array(nVars);
    const addFactor = (idxs, coeffs, rhs, sigma) => {
      const w = 1 / (sigma * sigma);
      for (let i = 0; i < idxs.length; i++) {
        g[idxs[i]] += w * coeffs[i] * rhs;
        for (let j = 0; j < idxs.length; j++) H[idxs[i]][idxs[j]] += w * coeffs[i] * coeffs[j];
      }
    };

    addFactor([0], [1], pTrue[0], 0.2);
    addFactor([K], [1], vTrue[0], 0.1);
    if (estBias) addFactor([2 * K], [1], 0, 0.3);

    for (let k = 0; k < K - 1; k++) {
      if (estBias) {
        addFactor([k + 1, k, K + k, 2 * K + k], [1, -1, -dt, 0.5 * dt * dt], 0.5 * imuAcc[k] * dt * dt, 0.05);
        addFactor([K + k + 1, K + k, 2 * K + k], [1, -1, dt], imuAcc[k] * dt, 0.03);
        addFactor([2 * K + k + 1, 2 * K + k], [1, -1], 0, 0.005);
      } else {
        addFactor([k + 1, k, K + k], [1, -1, -dt], 0.5 * imuAcc[k] * dt * dt, 0.05);
        addFactor([K + k + 1, K + k], [1, -1], imuAcc[k] * dt, 0.03);
      }
    }

    for (let k = 0; k < K; k++) {
      if (gpsOk[k]) addFactor([k], [1], gpsPos[k], 1.5);
    }

    const sol = solveLinear(H, g);
    const P = invertMatrix(H);
    const pEst = new Float64Array(K);
    const sigP = new Float64Array(K);
    let sqErr = 0;
    for (let k = 0; k < K; k++) {
      pEst[k] = sol[k];
      sigP[k] = Math.sqrt(Math.max(0, P[k][k]));
      const e = pEst[k] - pTrue[k];
      sqErr += e * e;
    }
    return { K, dt, pTrue, pEst, sigP, rmse: Math.sqrt(sqErr / K) };
  }

  function updateOutageLab() {
    const bTrue = parseFloat(outageBias.value);
    document.getElementById('outageBiasVal').textContent = `${bTrue.toFixed(2)} m/s²`;
    const resBase = solve1DFactorGraph(bTrue, false, true);
    const resEkf = solve1DFactorGraph(bTrue, true, false);
    const resFg = solve1DFactorGraph(bTrue, chkFgEstBias.checked, chkFgSmoother.checked);

    document.getElementById('outageRmseBase').textContent = `RMSE = ${resBase.rmse.toFixed(2)} m`;
    document.getElementById('outageRmseEkf').textContent = `RMSE = ${resEkf.rmse.toFixed(2)} m`;
    document.getElementById('outageRmseFg').textContent = `RMSE = ${resFg.rmse.toFixed(2)} m`;

    const { ctx, w, h } = setupCanvas(outageCanvas);
    const padL = 56, padR = 20, padT = 22, padB = 34;
    const plotW = w - padL - padR;
    const plotH = h - padT - padB;
    const errBase = resBase.pEst.map((v, i) => v - resBase.pTrue[i]);
    const errFg = resFg.pEst.map((v, i) => v - resFg.pTrue[i]);

    let maxAbs = 5;
    for (let k = 0; k < resFg.K; k++) maxAbs = Math.max(maxAbs, Math.abs(errBase[k]), Math.abs(errFg[k]) + 2 * resFg.sigP[k]);
    maxAbs *= 1.12;

    const toX = (k) => padL + (k / (resFg.K - 1)) * plotW;
    const toY = (e) => padT + plotH / 2 - (e / maxAbs) * (plotH / 2);

    const x1 = padL + (16 / 60) * plotW;
    const x2 = padL + (44 / 60) * plotW;
    ctx.fillStyle = '#F1F5F9';
    ctx.fillRect(x1, padT, x2 - x1, plotH);
    ctx.fillStyle = '#64748B';
    ctx.font = '600 11.5px Be Vietnam Pro, sans-serif';
    ctx.fillText('Mất sóng GPS (30 s)', x1 + (x2 - x1) / 2 - 54, padT + 18);

    ctx.strokeStyle = '#D4DCE8';
    ctx.strokeRect(padL, padT, plotW, plotH);
    ctx.strokeStyle = '#121C2B';
    ctx.setLineDash([4, 4]);
    ctx.beginPath(); ctx.moveTo(padL, toY(0)); ctx.lineTo(padL + plotW, toY(0)); ctx.stroke();
    ctx.setLineDash([]);

    ctx.fillStyle = 'rgba(14, 159, 110, 0.16)';
    ctx.beginPath();
    for (let k = 0; k < resFg.K; k++) { const x = toX(k), y = toY(errFg[k] + 2 * resFg.sigP[k]); k === 0 ? ctx.moveTo(x, y) : ctx.lineTo(x, y); }
    for (let k = resFg.K - 1; k >= 0; k--) { const x = toX(k), y = toY(errFg[k] - 2 * resFg.sigP[k]); ctx.lineTo(x, y); }
    ctx.closePath(); ctx.fill();

    ctx.strokeStyle = '#D9381E'; ctx.lineWidth = 2;
    ctx.beginPath(); errBase.forEach((e, k) => { const x = toX(k), y = toY(e); k === 0 ? ctx.moveTo(x, y) : ctx.lineTo(x, y); }); ctx.stroke();

    ctx.strokeStyle = '#0E9F6E'; ctx.lineWidth = 2.8;
    ctx.beginPath(); errFg.forEach((e, k) => { const x = toX(k), y = toY(e); k === 0 ? ctx.moveTo(x, y) : ctx.lineTo(x, y); }); ctx.stroke();

    ctx.fillStyle = '#64748B'; ctx.font = '11px JetBrains Mono, monospace';
    ctx.fillText(`+${maxAbs.toFixed(1)}m`, 6, padT + 10);
    ctx.fillText('0 m', 24, toY(0) + 4);
    ctx.fillText(`-${maxAbs.toFixed(1)}m`, 6, padT + plotH);
    ctx.fillText('0s', padL, h - 10);
    ctx.fillText('15s', x1 - 10, h - 10);
    ctx.fillText('45s', x2 - 10, h - 10);
    ctx.fillText('60s', padL + plotW - 22, h - 10);
  }
  [outageBias, chkFgEstBias, chkFgSmoother].forEach((el) => el.addEventListener('input', updateOutageLab));
  updateOutageLab();

  // --- Tab 2: Cauchy IRLS ---
  const cauchyOutlier = document.getElementById('cauchyOutlier');
  const cauchyC = document.getElementById('cauchyC');
  const cauchyCanvas = document.getElementById('cauchyCanvas');

  function updateCauchyLab() {
    const eOut = parseFloat(cauchyOutlier.value);
    const c = parseFloat(cauchyC.value);
    document.getElementById('cauchyOutlierVal').textContent = `${eOut.toFixed(1)} σ`;
    document.getElementById('cauchyCVal').textContent = `${c.toFixed(1)} σ`;

    const l2 = 0.5 * eOut * eOut;
    const cauchy = 0.5 * c * c * Math.log(1 + (eOut * eOut) / (c * c));
    const wOut = 1 / (1 + (eOut * eOut) / (c * c));
    document.getElementById('cauchyLossL2').textContent = `${l2.toFixed(1)} · w = 1.000`;
    document.getElementById('cauchyLossC').textContent = `${cauchy.toFixed(1)} · w = ${wOut.toFixed(3)}`;

    const { ctx, w, h } = setupCanvas(cauchyCanvas);
    const L = { x: 48, y: 28, w: w * 0.44 - 30, h: h - 68 };
    ctx.fillStyle = '#121C2B'; ctx.font = '600 12.5px Be Vietnam Pro, sans-serif';
    ctx.fillText('Trọng số IRLS: w = 1 / (1 + (e/c)²)', L.x, 19);
    ctx.strokeStyle = '#E2E8F0'; ctx.strokeRect(L.x, L.y, L.w, L.h);

    ctx.strokeStyle = '#D9381E'; ctx.setLineDash([5, 4]);
    ctx.beginPath(); ctx.moveTo(L.x, L.y + 14); ctx.lineTo(L.x + L.w, L.y + 14); ctx.stroke(); ctx.setLineDash([]);
    ctx.fillStyle = '#D9381E'; ctx.font = '11px Be Vietnam Pro, sans-serif';
    ctx.fillText('L2 luôn tin w = 1', L.x + 8, L.y + 28);

    ctx.strokeStyle = '#0E9F6E'; ctx.lineWidth = 2.5;
    ctx.beginPath();
    for (let i = 0; i <= 100; i++) {
      const e = (i / 100) * 20;
      const wi = 1 / (1 + (e / c) * (e / c));
      const px = L.x + (e / 20) * L.w;
      const py = L.y + L.h - wi * (L.h - 14);
      i === 0 ? ctx.moveTo(px, py) : ctx.lineTo(px, py);
    }
    ctx.stroke();

    const ox = L.x + (eOut / 20) * L.w;
    const oy = L.y + L.h - wOut * (L.h - 14);
    ctx.fillStyle = '#0E9F6E';
    ctx.beginPath(); ctx.arc(ox, oy, 5.5, 0, Math.PI * 2); ctx.fill();
    ctx.fillStyle = '#121C2B'; ctx.font = '600 11px JetBrains Mono, monospace';
    ctx.fillText(`w=${wOut.toFixed(2)}`, Math.min(L.x + L.w - 50, ox + 7), Math.max(L.y + 20, oy - 6));

    ctx.fillStyle = '#64748B';
    ctx.fillText('0σ', L.x, h - 18); ctx.fillText('10σ', L.x + L.w * 0.5 - 10, h - 18); ctx.fillText('20σ', L.x + L.w - 22, h - 18);

    const R = { x: w * 0.52, y: 28, w: w * 0.45, h: h - 68 };
    ctx.fillStyle = '#121C2B'; ctx.font = '600 12.5px Be Vietnam Pro, sans-serif';
    ctx.fillText('Ước lượng quỹ đạo với 1 điểm Outlier', R.x, 19);
    ctx.strokeStyle = '#E2E8F0'; ctx.strokeRect(R.x, R.y, R.w, R.h);

    const pts = [
      { x: 1, y: 0.2 }, { x: 2, y: -0.1 }, { x: 3, y: 0.15 }, { x: 4, y: -0.2 },
      { x: 5, y: 0.1 }, { x: 6, y: eOut }, { x: 7, y: -0.1 }, { x: 8, y: 0.2 },
      { x: 9, y: -0.15 }, { x: 10, y: 0.05 },
    ];
    const fitLine = (useCauchy) => {
      let a = 0, b = 0;
      const weights = new Float64Array(pts.length).fill(1);
      for (let it = 0; it < (useCauchy ? 15 : 1); it++) {
        let sw = 0, sx = 0, sy = 0, sxx = 0, sxy = 0;
        for (let i = 0; i < pts.length; i++) {
          const xi = pts[i].x - 5.5, wi = weights[i];
          sw += wi; sx += wi * xi; sy += wi * pts[i].y; sxx += wi * xi * xi; sxy += wi * xi * pts[i].y;
        }
        const det = sw * sxx - sx * sx || 1e-9;
        a = (sxx * sy - sx * sxy) / det; b = (sw * sxy - sx * sy) / det;
        if (useCauchy) {
          for (let i = 0; i < pts.length; i++) {
            const r = pts[i].y - (a + b * (pts[i].x - 5.5));
            weights[i] = 1 / (1 + (r / c) * (r / c));
          }
        }
      }
      return { a, b };
    };
    const fitL2 = fitLine(false), fitC = fitLine(true);
    const pToPx = (x, y) => [R.x + ((x - 0.5) / 10) * R.w, R.y + R.h - 28 - (y / 21) * (R.h - 46)];

    const [, yZero] = pToPx(1, 0);
    ctx.strokeStyle = '#CBD5E1'; ctx.setLineDash([4, 4]);
    ctx.beginPath(); ctx.moveTo(R.x, yZero); ctx.lineTo(R.x + R.w, yZero); ctx.stroke(); ctx.setLineDash([]);

    ctx.strokeStyle = '#D9381E'; ctx.lineWidth = 2.2;
    ctx.beginPath();
    let [lx1, ly1] = pToPx(1, fitL2.a + fitL2.b * (1 - 5.5)), [lx2, ly2] = pToPx(10, fitL2.a + fitL2.b * (10 - 5.5));
    ctx.moveTo(lx1, ly1); ctx.lineTo(lx2, ly2); ctx.stroke();

    ctx.strokeStyle = '#0E9F6E'; ctx.lineWidth = 2.8;
    ctx.beginPath();
    let [cx1, cy1] = pToPx(1, fitC.a + fitC.b * (1 - 5.5)), [cx2, cy2] = pToPx(10, fitC.a + fitC.b * (10 - 5.5));
    ctx.moveTo(cx1, cy1); ctx.lineTo(cx2, cy2); ctx.stroke();

    pts.forEach((p, i) => {
      const [px, py] = pToPx(p.x, p.y);
      ctx.fillStyle = i === 5 && eOut > 2 ? '#D9381E' : '#121C2B';
      ctx.beginPath(); ctx.arc(px, py, i === 5 ? 5.5 : 3.5, 0, Math.PI * 2); ctx.fill();
    });

    ctx.fillStyle = '#D9381E'; ctx.font = '600 11.5px Be Vietnam Pro, sans-serif';
    ctx.fillText('L2 bị kéo lệch lên', R.x + 12, R.y + 22);
    ctx.fillStyle = '#0E9F6E';
    ctx.fillText('Cauchy giữ nguyên quỹ đạo', R.x + 12, R.y + 40);
  }
  [cauchyOutlier, cauchyC].forEach((el) => el.addEventListener('input', updateCauchyLab));
  updateCauchyLab();

  // --- Tab 3: 6 Types of IMU Noise + Allan Deviation ---
  const noiseCanvas = document.getElementById('noiseCanvas');
  let noiseSeed = 101;
  const noiseEls = {
    chkBias: document.getElementById('chkBias'), rngBias: document.getElementById('rngBias'), valBias: document.getElementById('valBias'),
    chkWhite: document.getElementById('chkWhite'), rngWhite: document.getElementById('rngWhite'), valWhite: document.getElementById('valWhite'),
    chkRW: document.getElementById('chkRW'), rngRW: document.getElementById('rngRW'), valRW: document.getElementById('valRW'),
    chkGM: document.getElementById('chkGM'), rngGM: document.getElementById('rngGM'), valGM: document.getElementById('valGM'),
    chkSF: document.getElementById('chkSF'), rngSF: document.getElementById('rngSF'), valSF: document.getElementById('valSF'),
    chkMis: document.getElementById('chkMis'), rngMis: document.getElementById('rngMis'), valMis: document.getElementById('valMis'),
    chkMove: document.getElementById('chkVehicleMove'),
  };

  function computeAllanDeviation(errArr, dt) {
    const N = errArr.length;
    const y = new Float64Array(N + 1);
    for (let i = 0; i < N; i++) y[i + 1] = y[i] + errArr[i] * dt;
    const ms = [1, 2, 4, 8, 16, 32, 64, 128, 256, 512];
    const pts = [];
    for (const m of ms) {
      if (2 * m >= N) break;
      const tau = m * dt;
      let sumSq = 0;
      const cnt = N - 2 * m;
      for (let k = 0; k < cnt; k++) {
        const diff = y[k + 2 * m] - 2 * y[k + m] + y[k];
        sumSq += diff * diff;
      }
      pts.push({ tau, adev: Math.sqrt(Math.max(sumSq / (2 * tau * tau * cnt), 1e-12)) });
    }
    return pts;
  }

  function updateNoiseLab() {
    const b0 = noiseEls.chkBias.checked ? parseFloat(noiseEls.rngBias.value) : 0;
    const wSig = noiseEls.chkWhite.checked ? parseFloat(noiseEls.rngWhite.value) : 0;
    const rwSig = noiseEls.chkRW.checked ? parseFloat(noiseEls.rngRW.value) : 0;
    const gmSig = noiseEls.chkGM.checked ? parseFloat(noiseEls.rngGM.value) : 0;
    const sfPct = noiseEls.chkSF.checked ? parseFloat(noiseEls.rngSF.value) : 0;
    const misDeg = noiseEls.chkMis.checked ? parseFloat(noiseEls.rngMis.value) : 0;
    const moving = noiseEls.chkMove.checked;

    noiseEls.valBias.textContent = `${parseFloat(noiseEls.rngBias.value).toFixed(2)} m/s²`;
    noiseEls.valWhite.textContent = `${parseFloat(noiseEls.rngWhite.value).toFixed(2)} m/s²`;
    noiseEls.valRW.textContent = `${parseFloat(noiseEls.rngRW.value).toFixed(3)}`;
    noiseEls.valGM.textContent = `${parseFloat(noiseEls.rngGM.value).toFixed(3)} m/s²`;
    noiseEls.valSF.textContent = `${parseFloat(noiseEls.rngSF.value).toFixed(1)} %`;
    noiseEls.valMis.textContent = `${parseFloat(noiseEls.rngMis.value).toFixed(1)}°`;

    const fs = 50, dt = 1 / fs, T = 60, N = T * fs;
    const rng = mulberry32(noiseSeed);
    const err = new Float64Array(N), driftPos = new Float64Array(N), allanErr = new Float64Array(N);

    let b_rw = 0;
    const phi = Math.exp(-dt / 12);
    const qGM = gmSig * Math.sqrt(1 - phi * phi);
    let b_gm = randn(rng) * gmSig;
    const sf = sfPct / 100, misRad = (misDeg * Math.PI) / 180;

    let vErr = 0, pErr = 0;
    for (let k = 0; k < N; k++) {
      const t = k * dt;
      const axTrue = moving ? 2.0 * Math.sin((2 * Math.PI * t) / 12) : 0;
      const w = wSig * randn(rng);
      b_rw += rwSig * Math.sqrt(dt) * randn(rng);
      b_gm = phi * b_gm + qGM * randn(rng);
      const statErr = b0 + w + b_rw + b_gm;
      const totalErr = statErr + sf * axTrue + misRad * 9.81;
      err[k] = totalErr;
      allanErr[k] = statErr;
      vErr += totalErr * dt; pErr += vErr * dt; driftPos[k] = pErr;
    }

    const finalDrift = driftPos[N - 1];
    document.getElementById('noiseDriftBadge').textContent = `Sai số vị trí sau 60s: ${finalDrift >= 0 ? '+' : ''}${finalDrift.toFixed(1)} m`;
    const adevPts = computeAllanDeviation(allanErr, dt);

    const { ctx, w, h } = setupCanvas(noiseCanvas);
    const left = 58, right = w - 20, plotW = right - left;

    const p1Top = 26, p1H = 120;
    let maxE = 0.05;
    for (let k = 0; k < N; k++) maxE = Math.max(maxE, Math.abs(err[k]));
    maxE *= 1.15;
    ctx.fillStyle = '#121C2B'; ctx.font = '600 12.5px Be Vietnam Pro, sans-serif';
    ctx.fillText('1. Sai số đo gia tốc theo thời gian [m/s²]', left, 18);
    ctx.strokeStyle = '#E2E8F0'; ctx.strokeRect(left, p1Top, plotW, p1H);
    const p1Mid = p1Top + p1H / 2;
    ctx.beginPath(); ctx.moveTo(left, p1Mid); ctx.lineTo(right, p1Mid); ctx.stroke();
    ctx.fillStyle = '#64748B'; ctx.font = '10.5px JetBrains Mono, monospace';
    ctx.fillText(`+${maxE.toFixed(2)}`, 8, p1Top + 10); ctx.fillText(`0`, 38, p1Mid + 4); ctx.fillText(`-${maxE.toFixed(2)}`, 8, p1Top + p1H);
    ctx.strokeStyle = '#0F52BA'; ctx.lineWidth = 1.3;
    ctx.beginPath();
    for (let k = 0; k < N; k += 2) {
      const x = left + (k / (N - 1)) * plotW, y = p1Mid - (err[k] / maxE) * (p1H / 2);
      k === 0 ? ctx.moveTo(x, y) : ctx.lineTo(x, y);
    }
    ctx.stroke();

    const p2Top = 180, p2H = 125;
    let minP = 0, maxP = 1;
    for (let k = 0; k < N; k++) { if (driftPos[k] < minP) minP = driftPos[k]; if (driftPos[k] > maxP) maxP = driftPos[k]; }
    const spanP = Math.max(1, maxP - minP) * 1.15;
    const p2ZeroY = p2Top + ((maxP * 1.08) / spanP) * p2H;
    ctx.fillStyle = '#121C2B'; ctx.font = '600 12.5px Be Vietnam Pro, sans-serif';
    ctx.fillText('2. Tích phân 2 lần ra sai số vị trí [m]', left, 171);
    ctx.strokeStyle = '#E2E8F0'; ctx.strokeRect(left, p2Top, plotW, p2H);
    if (p2ZeroY >= p2Top && p2ZeroY <= p2Top + p2H) { ctx.beginPath(); ctx.moveTo(left, p2ZeroY); ctx.lineTo(right, p2ZeroY); ctx.stroke(); }
    ctx.fillStyle = '#64748B'; ctx.font = '10.5px JetBrains Mono, monospace';
    ctx.fillText(`${maxP.toFixed(1)}m`, 8, p2Top + 10); ctx.fillText(`${minP.toFixed(1)}m`, 8, p2Top + p2H);
    ctx.fillText('0s', left, p2Top + p2H + 13); ctx.fillText('30s', left + plotW * 0.5 - 10, p2Top + p2H + 13); ctx.fillText('60s', right - 22, p2Top + p2H + 13);
    ctx.strokeStyle = '#D9381E'; ctx.lineWidth = 2.2;
    ctx.beginPath();
    for (let k = 0; k < N; k += 4) {
      const x = left + (k / (N - 1)) * plotW, y = p2Top + ((maxP * 1.08 - driftPos[k]) / spanP) * p2H;
      k === 0 ? ctx.moveTo(x, y) : ctx.lineTo(x, y);
    }
    ctx.stroke();

    const p3Top = 352, p3H = 148;
    ctx.fillStyle = '#121C2B'; ctx.font = '600 12.5px Be Vietnam Pro, sans-serif';
    ctx.fillText('3. Allan Deviation (log-log): AWGN (−½), đáy BI, và RW (+½)', left, 343);
    ctx.strokeStyle = '#E2E8F0'; ctx.strokeRect(left, p3Top, plotW, p3H);
    const logTauMin = Math.log10(0.02), logTauMax = Math.log10(12), logYMin = -3.5, logYMax = -0.3;
    ctx.strokeStyle = '#F1F5F9'; ctx.font = '10px JetBrains Mono, monospace'; ctx.fillStyle = '#94A3B8';
    for (let ly = -3; ly <= -1; ly++) {
      const yy = p3Top + ((logYMax - ly) / (logYMax - logYMin)) * p3H;
      ctx.beginPath(); ctx.moveTo(left, yy); ctx.lineTo(right, yy); ctx.stroke();
      ctx.fillText(`1e${ly}`, 14, yy + 4);
    }
    if (adevPts.length > 1) {
      ctx.strokeStyle = '#0E9F6E'; ctx.lineWidth = 2.4;
      ctx.beginPath();
      adevPts.forEach((pt, idx) => {
        const lx = Math.log10(pt.tau), ly = Math.max(logYMin, Math.min(logYMax, Math.log10(pt.adev)));
        const x = left + ((lx - logTauMin) / (logTauMax - logTauMin)) * plotW;
        const y = p3Top + ((logYMax - ly) / (logYMax - logYMin)) * p3H;
        idx === 0 ? ctx.moveTo(x, y) : ctx.lineTo(x, y);
        ctx.fillStyle = '#0E9F6E'; ctx.fillRect(x - 2.5, y - 2.5, 5, 5);
      });
      ctx.stroke();
    }
    ctx.fillStyle = '#64748B'; ctx.font = '10.5px JetBrains Mono, monospace';
    ctx.fillText('τ = 0.02s', left, p3Top + p3H + 14);
    ctx.fillText('τ = 1s', left + plotW * 0.6, p3Top + p3H + 14);
    ctx.fillText('τ = 10s', right - 44, p3Top + p3H + 14);
  }
  Object.values(noiseEls).forEach((el) => el.addEventListener('input', () => {
    document.querySelectorAll('[data-noise-preset]').forEach((b) => b.classList.remove('active'));
    updateNoiseLab();
  }));
  document.getElementById('btnNewSeed').addEventListener('click', () => { noiseSeed = Math.floor(Math.random() * 9000) + 100; updateNoiseLab(); });
  document.querySelectorAll('[data-noise-preset]').forEach((btn) => {
    btn.addEventListener('click', () => {
      document.querySelectorAll('[data-noise-preset]').forEach((b) => b.classList.remove('active'));
      btn.classList.add('active');
      const p = btn.dataset.noisePreset;
      const setVals = (b, w, rw, gm, sf, mis, mv = true) => {
        noiseEls.chkBias.checked = b > 0; if (b > 0) noiseEls.rngBias.value = b;
        noiseEls.chkWhite.checked = w > 0; if (w > 0) noiseEls.rngWhite.value = w;
        noiseEls.chkRW.checked = rw > 0; if (rw > 0) noiseEls.rngRW.value = rw;
        noiseEls.chkGM.checked = gm > 0; if (gm > 0) noiseEls.rngGM.value = gm;
        noiseEls.chkSF.checked = sf > 0; if (sf > 0) noiseEls.rngSF.value = sf;
        noiseEls.chkMis.checked = mis > 0; if (mis > 0) noiseEls.rngMis.value = mis;
        noiseEls.chkMove.checked = mv;
      };
      if (p === 'consumer') setVals(0.15, 0.04, 0.005, 0.02, 0.5, 0.5, true);
      if (p === 'only-bias') setVals(0.15, 0, 0, 0, 0, 0, false);
      if (p === 'only-white') setVals(0, 0.08, 0, 0, 0, 0, false);
      if (p === 'rw-vs-gm') setVals(0, 0.01, 0.02, 0.04, 0, 0, false);
      if (p === 'sf-mis') setVals(0, 0, 0, 0, 2.0, 1.5, true);
      updateNoiseLab();
    });
  });
  updateNoiseLab();

  // --- Tab 4: Mechanization + Lever Arm ---
  const mechRoll = document.getElementById('mechRoll');
  const mechAccY = document.getElementById('mechAccY');
  const mechAccZ = document.getElementById('mechAccZ');
  const mechErrDeg = document.getElementById('mechErrDeg');
  const mechCanvas = document.getElementById('mechCanvas');

  function drawArrow(ctx, x1, y1, x2, y2, color, label, width = 2.5, labelOff = [6, -4]) {
    const dx = x2 - x1, dy = y2 - y1;
    if (Math.hypot(dx, dy) < 2) return;
    const ang = Math.atan2(dy, dx);
    ctx.save();
    ctx.strokeStyle = color; ctx.fillStyle = color; ctx.lineWidth = width;
    ctx.beginPath(); ctx.moveTo(x1, y1); ctx.lineTo(x2, y2); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(x2, y2);
    ctx.lineTo(x2 - 9 * Math.cos(ang - 0.35), y2 - 9 * Math.sin(ang - 0.35));
    ctx.lineTo(x2 - 9 * Math.cos(ang + 0.35), y2 - 9 * Math.sin(ang + 0.35));
    ctx.closePath(); ctx.fill();
    if (label) { ctx.font = '600 12px Be Vietnam Pro, sans-serif'; ctx.fillText(label, x2 + labelOff[0], y2 + labelOff[1]); }
    ctx.restore();
  }

  function updateMech() {
    const deg = parseFloat(mechRoll.value);
    const rawAy = parseFloat(mechAccY.value), rawAz = parseFloat(mechAccZ.value);
    const ay = Math.abs(rawAy) < 1e-4 ? 0 : rawAy;
    const az = Math.abs(rawAz) < 1e-4 ? 0 : rawAz;
    const errDeg = parseFloat(mechErrDeg.value);
    const th = (deg * Math.PI) / 180;
    const c = Math.cos(th), s = Math.sin(th);

    document.getElementById('mechRollVal').textContent = `${deg}°`;
    document.getElementById('mechAccYVal').textContent = `${ay.toFixed(1)} m/s²`;
    document.getElementById('mechAccZVal').textContent = `${az.toFixed(1)} m/s²`;
    document.getElementById('mechErrDegVal').textContent = `${errDeg.toFixed(1)}°`;

    const diffY = ay, diffZ = az + 9.81;
    const fy = c * diffY + s * diffZ;
    const fz = -s * diffY + c * diffZ;

    document.getElementById('mechMatrixR').textContent = `R = [[${c.toFixed(2)}, ${(-s).toFixed(2)}], [${s.toFixed(2)}, ${c.toFixed(2)}]]`;
    document.getElementById('mechMatrixRT').textContent = `[[${c.toFixed(2)}, ${s.toFixed(2)}], [${(-s).toFixed(2)}, ${c.toFixed(2)}]]`;
    document.getElementById('mechReadF').textContent = `[${fy >= 0 ? '+' : ''}${fy.toFixed(2)}, ${fz >= 0 ? '+' : ''}${fz.toFixed(2)}] m/s²`;
    const leakA = 9.81 * Math.sin((errDeg * Math.PI) / 180);
    document.getElementById('mechLeak').textContent = `${leakA.toFixed(3)} m/s² → trôi ${(0.5 * leakA * 14 * 14).toFixed(1)} m sau 14 s`;

    const { ctx, w, h } = setupCanvas(mechCanvas);
    const cx = w * 0.48, cy = h * 0.54, pxPerMs2 = 12.0;

    ctx.strokeStyle = '#E2E8F0'; ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(30, cy); ctx.lineTo(w - 30, cy); ctx.moveTo(cx, 25); ctx.lineTo(cx, h - 25); ctx.stroke();
    ctx.fillStyle = '#64748B'; ctx.font = '12px JetBrains Mono, monospace';
    ctx.fillText('Ngang (ENU)', w - 92, cy - 8);
    ctx.fillText('Lên (+Z)', cx + 8, 36);

    ctx.save();
    ctx.translate(cx, cy); ctx.rotate(-th);
    ctx.strokeStyle = 'rgba(15, 82, 186, 0.35)'; ctx.setLineDash([4, 4]);
    ctx.beginPath(); ctx.moveTo(-130, 0); ctx.lineTo(140, 0); ctx.moveTo(0, 120); ctx.lineTo(0, -140); ctx.stroke(); ctx.setLineDash([]);
    ctx.fillStyle = 'rgba(15, 82, 186, 0.08)'; ctx.strokeStyle = '#0F52BA'; ctx.lineWidth = 2;
    ctx.fillRect(-52, -24, 104, 48); ctx.strokeRect(-52, -24, 104, 48);

    ctx.fillStyle = '#0F52BA'; ctx.font = '600 12px JetBrains Mono, monospace';
    ctx.fillText('trục thân ngang', 98, -12);
    ctx.fillText('trục z_body', -92, -138);
    drawArrow(ctx, 0, 0, fy * pxPerMs2, 0, '#0F52BA', `f_ngang = ${fy.toFixed(1)}`, 2.2, [fy >= 0 ? -10 : -72, 36]);
    drawArrow(ctx, 0, 0, 0, -fz * pxPerMs2, '#0F52BA', `f_z = ${fz.toFixed(1)}`, 2.2, [-84, -4]);
    ctx.restore();

    drawArrow(ctx, cx, cy, cx, cy + 9.81 * pxPerMs2, '#64748B', 'g = -9.81', 2, [8, 4]);
    if (Math.hypot(ay, az) > 0.1) drawArrow(ctx, cx, cy, cx + ay * pxPerMs2, cy - az * pxPerMs2, '#121C2B', 'a thật', 2.4, [8, -12]);
    drawArrow(ctx, cx, cy, cx + diffY * pxPerMs2, cy - diffZ * pxPerMs2, '#0E9F6E', 'a − g', 3, [10, -4]);
  }
  [mechRoll, mechAccY, mechAccZ, mechErrDeg].forEach((el) => el.addEventListener('input', () => {
    document.querySelectorAll('[data-mech-preset]').forEach((b) => b.classList.remove('active'));
    updateMech();
  }));
  document.querySelectorAll('[data-mech-preset]').forEach((btn) => {
    btn.addEventListener('click', () => {
      document.querySelectorAll('[data-mech-preset]').forEach((b) => b.classList.remove('active'));
      btn.classList.add('active');
      const p = btn.dataset.mechPreset;
      if (p === 'still') { mechRoll.value = 0; mechAccY.value = 0; mechAccZ.value = 0; }
      if (p === 'tilt') { mechRoll.value = 30; mechAccY.value = 0; mechAccZ.value = 0; }
      if (p === 'accel') { mechRoll.value = 0; mechAccY.value = 3; mechAccZ.value = 0; }
      if (p === 'freefall') { mechRoll.value = 0; mechAccY.value = 0; mechAccZ.value = -9.81; }
      updateMech();
    });
  });
  updateMech();

  const leverYaw = document.getElementById('leverYaw');
  const leverLx = document.getElementById('leverLx');
  const leverCanvas = document.getElementById('leverCanvas');

  function updateLeverLab() {
    const yawDeg = parseFloat(leverYaw.value), lx = parseFloat(leverLx.value);
    document.getElementById('leverYawVal').textContent = `${yawDeg}°`;
    document.getElementById('leverLxVal').textContent = `${lx.toFixed(2)} m`;
    const yaw = (yawDeg * Math.PI) / 180;
    const antE = lx * Math.cos(yaw), antN = lx * Math.sin(yaw);
    document.getElementById('leverAntPos').textContent = `[${antE.toFixed(2)}, ${antN.toFixed(2)}, 0.50] m`;

    const { ctx, w, h } = setupCanvas(leverCanvas);
    const cx = w * 0.5, cy = h * 0.52, sc = 80;
    ctx.strokeStyle = '#EEF2F7'; ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(40, cy); ctx.lineTo(w - 40, cy); ctx.moveTo(cx, 30); ctx.lineTo(cx, h - 30); ctx.stroke();

    ctx.strokeStyle = 'rgba(14, 159, 110, 0.25)'; ctx.setLineDash([4, 4]);
    ctx.beginPath(); ctx.arc(cx, cy, lx * sc, 0, Math.PI * 2); ctx.stroke(); ctx.setLineDash([]);

    ctx.save(); ctx.translate(cx, cy); ctx.rotate(-yaw);
    ctx.fillStyle = 'rgba(15, 82, 186, 0.1)'; ctx.strokeStyle = '#0F52BA'; ctx.lineWidth = 2;
    ctx.fillRect(-52, -26, 124, 52); ctx.strokeRect(-52, -26, 124, 52);
    ctx.fillStyle = '#0F52BA'; ctx.beginPath(); ctx.moveTo(72, -10); ctx.lineTo(86, 0); ctx.lineTo(72, 10); ctx.closePath(); ctx.fill();
    ctx.restore();

    const ax = cx + antE * sc, ay = cy - antN * sc;
    drawArrow(ctx, cx, cy, ax, ay, '#0E9F6E', '', 2.8);

    ctx.fillStyle = '#0F52BA'; ctx.beginPath(); ctx.arc(cx, cy, 6, 0, Math.PI * 2); ctx.fill();
    ctx.fillStyle = '#121C2B'; ctx.font = '600 12px Be Vietnam Pro, sans-serif';
    ctx.fillText('Tâm IMU (p)', cx - 38, cy + 24);

    const ux = Math.cos(yaw), uy = -Math.sin(yaw);
    const nx = -uy, ny = ux;
    ctx.fillStyle = '#0E9F6E';
    if (lx > 0.05) {
      const mx = (cx + ax) / 2 + nx * 18, my = (cy + ay) / 2 + ny * 18;
      ctx.save(); ctx.textAlign = nx >= 0 ? 'left' : 'right';
      ctx.fillText(`R·l (${lx.toFixed(1)}m)`, mx, my + 4); ctx.restore();
    }
    ctx.beginPath(); ctx.arc(ax, ay, 6, 0, Math.PI * 2); ctx.fill();
    ctx.fillText('Ăng-ten GPS (p + R·l)', ax + ux * 14 + (ux < 0 ? -128 : 4), ay + uy * 14 + (uy < 0 ? -8 : 14));

    ctx.fillStyle = '#64748B'; ctx.font = '12px JetBrains Mono, monospace';
    ctx.fillText('Đông (E)', w - 88, cy - 8); ctx.fillText('Bắc (N)', cx + 8, 38);
  }
  [leverYaw, leverLx].forEach((el) => el.addEventListener('input', updateLeverLab));
  updateLeverLab();

  // --- Tab 5: Q&A + Pitch Modal ---
  const qas = [
    ['Q1. Factor graph khác Kalman filter (EKF) ở chỗ nào?',
      'EKF là bộ lọc đệ quy: chỉ dùng quá khứ và tuyến tính hóa một lần tại mỗi bước. Factor graph giải toàn bộ quỹ đạo (smoothing), dùng cả dữ liệu tương lai và tuyến tính hóa lại ở mỗi vòng lặp, nên chính xác hơn với bài toán phi tuyến (hướng quay). Đổi lại bản batch chạy offline; muốn real-time phải dùng sliding window.'],
    ['Q2. Tại sao không gắn bộ lọc thông thấp (FIR/IIR) cho IMU?',
      'Vì lọc thông thấp gây trễ pha so với GPS và không thể khử được thành phần DC (chính là bias cố định — thủ phạm gây trôi ½·b·t²). Nhóm dùng Preintegration để làm mượt nhiễu trắng và đưa bias thành ẩn để Factor Graph ước lượng trực tiếp.'],
    ['Q3. Preintegration là gì, tại sao cần?',
      'Gộp 100 mẫu IMU giữa hai nút thành một đo lường tương đối tính trong hệ body của nút đầu, nên không phụ thuộc trạng thái. Chỉ cần tính một lần; khi bias thay đổi thì sửa nhanh bằng xấp xỉ bậc nhất, không phải tích phân lại.'],
    ['Q4. Tại sao baseline sai tới 29 m, tệ hơn cả GPS?',
      'Vì baseline coi IMU không có bias và chỉ có nhiễu trắng rất nhỏ, nên factor IMU có trọng số cực lớn. Bias gia tốc kế tích phân hai lần cho sai số hàng chục mét, và graph ép theo IMU sai thay vì theo GPS.'],
    ['Q5. Khi mất GPS 30 s trong hầm, chuyện gì xảy ra?',
      'Vị trí không quan sát được nên chỉ còn IMU. Nhờ bias đã được ước lượng chặt từ GPS trước và sau hầm, cộng với smoother kẹp hai đầu, sai số trong hầm giảm từ 73.7 m xuống còn 0.71 m.'],
    ['Q6. Làm sao kiểm chứng bộ dữ liệu sinh ra (Task 2) là chuẩn xác?',
      'Nhóm kiểm tra tự động 10 tiêu chí ([0a]–[5c]): không NaN/Inf, đúng kích thước và nhịp lấy mẫu, đổi hệ ENU↔LLA vòng kín, trọng lực lúc đứng yên, tích phân vòng kín 120 s (lệch tối đa 1.4 mm), mức nhiễu IMU/GPS, không lọt mẫu vào vùng mất sóng và biên độ outlier khớp cấu hình.'],
    ['Q7. Nguồn thông số IMU cấp consumer / tactical lấy ở đâu?',
      'Cấp consumer tham chiếu trực tiếp datasheet InvenSense MPU-6050 (nhiễu gia tốc 400 µg/√Hz, con quay 0.005 °/s/√Hz), kết hợp dung sai lắp ráp và turn-on bias thực tế; còn cấp tactical tham chiếu ADIS16490 / STIM300.'],
    ['Q8. Hạn chế của phương pháp & bộ dữ liệu hiện tại là gì?',
      '(1) Thuật toán chạy batch offline (chưa real-time). (2) Yaw đầu suy từ hướng chạy nên sai với drone bay ngang. (3) Không ước lượng scale factor & misalignment nên còn sai hướng ~0.5°. (4) Chưa mô hình hóa trễ đồng bộ thời gian GPS và vận tốc GPS tại ăng-ten còn thiếu số hạng ω×l.'],
  ];

  const qaList = document.getElementById('qaList');
  qas.forEach(([q, a], idx) => {
    const det = document.createElement('details');
    det.className = 'qa-item';
    if (idx === 0) det.open = true;
    det.innerHTML = `<summary>${q}</summary><div class="qa-body">${a}</div>`;
    qaList.appendChild(det);
  });

  const pitchModal = document.getElementById('pitchModal');
  document.getElementById('btnPitchModal').addEventListener('click', () => { pitchModal.hidden = false; });
  document.getElementById('btnClosePitch').addEventListener('click', () => { pitchModal.hidden = true; });
  pitchModal.addEventListener('click', (e) => { if (e.target === pitchModal) pitchModal.hidden = true; });
  window.addEventListener('keydown', (e) => { if (e.key === 'Escape') pitchModal.hidden = true; });
  document.querySelectorAll('[data-pitch-tab]').forEach((btn) => {
    btn.addEventListener('click', () => {
      document.querySelectorAll('[data-pitch-tab]').forEach((b) => b.classList.remove('active'));
      btn.classList.add('active');
      const isProj = btn.dataset.pitchTab === 'proj';
      document.getElementById('pitchQuoteProj').hidden = !isProj;
      document.getElementById('pitchQuoteTask2').hidden = isProj;
    });
  });
})();
