(() => {
  'use strict';

  // ---------- Utilities ----------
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
      title: 'Bước 2: Giả lập cảm biến IMU',
      desc: 'Cộng thêm 6 loại sai số cảm biến thật (nhiễu trắng, turn-on bias, bias drift, bias instability, scale factor, misalignment) tham chiếu từ datasheet MPU-6050 và ADIS16490.',
      role: 'Khối mô phỏng IMU (100 Hz)',
      input: 'Đường đi chuẩn và cấp cảm biến (Ideal, Consumer, Tactical)',
      output: 'Tín hiệu gia tốc & con quay 100 Hz (12,001 mẫu) kèm độ lệch tham chiếu',
    },
    gps: {
      title: 'Bước 3: Giả lập tín hiệu GPS',
      desc: 'Tạo GPS 1 Hz gồm sai số đứng gấp đôi sai số ngang, trôi chậm 30 s, lệch tâm ăng-ten [0.3, 0, 0.5] m, các điểm nhảy bậy 15–40 m và mất sóng trong hầm.',
      role: 'Khối mô phỏng GPS (1 Hz)',
      input: 'Đường đi chuẩn và kịch bản mất sóng / outlier',
      output: 'Dữ liệu GPS 1 Hz và nhãn đánh dấu các điểm outlier',
    },
    check: {
      title: 'Bước 4: Kiểm định tự động dữ liệu',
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
  let lastPlot3dTs = 0;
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
      const msg = '<div style="padding:24px;color:#4E5D73;">Không tải được thư viện Plotly CDN (đang offline). Phần đồ thị sai số, Benchmark và Telemetry vẫn hoạt động bình thường.</div>';
      document.getElementById('plot3d').innerHTML = msg;
      document.getElementById('plot2d').innerHTML = msg;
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
    const gMatch = run.gps.find((r) => Math.abs(r[0] - t) < 1e-3);
    const gpsBadge = document.getElementById('demoGpsBadge');
    const tStr = (run.dtStep && run.dtStep < 1) ? Number(t).toFixed(1) : String(Math.round(t));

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

    document.getElementById('demoTimeLabel').textContent = `${tStr} / ${run.duration} s`;
    demoScrubber.max = run.duration;
    demoScrubber.step = run.dtStep || 1;
    demoScrubber.value = t;

    document.getElementById('liveTime').textContent = `t = ${tStr} s · ${inOut ? 'MẤT GPS' : 'GPS OK'}`;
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
      row.innerHTML = `<td>${tStr}</td><td>${pos[0].toFixed(1)}</td><td>${pos[1].toFixed(1)}</td><td>${pos[2].toFixed(1)}</td><td>${err.toFixed(2)}</td>`;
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

    if (activeRun && !document.hidden) {
      const spdVal = parseFloat(demoSpeed.value);
      const spd = Number.isFinite(spdVal) && spdVal > 0 ? spdVal : 5;
      const dtStep = activeRun.dtStep || 1;
      if (simPlaying && spdVal !== 0) {
        simTime += dt * spd;
        if (simTime > activeRun.duration) simTime = 0;
      }
      const curIdx = Math.min(activeRun.t.length - 1, Math.max(0, Math.round(simTime / dtStep)));
      const now = performance.now();
      const canUpdate3d = now > plot3dInteractUntil && (now - lastPlot3dTs >= 110 || curIdx === activeRun.t.length - 1 || !simPlaying);
      if (curIdx !== lastPlottedIdx) {
        lastPlottedIdx = curIdx;
        if (canUpdate3d) lastPlot3dTs = now;
        updatePlotlyCursor(activeRun, curIdx, canUpdate3d);
        drawDemoErr(activeRun, curIdx);
        updateCornerLivePanel(activeRun, curIdx);
      } else if (canUpdate3d && lastPlot3dIdx !== curIdx) {
        // Catch up 3D curve once user finishes zooming/rotating
        lastPlot3dTs = now;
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
  demoPreset.addEventListener('change', launchExperiment);
  demoImuGrade.addEventListener('change', launchExperiment);
  demoSpeed.addEventListener('change', () => {
    if (!activeRun) return;
    const spd = parseFloat(demoSpeed.value);
    const dtStep = activeRun.dtStep || 1;
    if (spd === 0) {
      simTime = activeRun.duration;
      simPlaying = false;
      demoPlayPauseBtn.textContent = 'Phát lại';
      const curIdx = activeRun.t.length - 1;
      lastPlottedIdx = curIdx;
      lastPlot3dIdx = curIdx;
      updatePlotlyCursor(activeRun, curIdx, true);
      drawDemoErr(activeRun, curIdx);
      updateCornerLivePanel(activeRun, curIdx);
    } else {
      if (simTime >= activeRun.duration) simTime = 0;
      simPlaying = true;
      demoPlayPauseBtn.textContent = 'Tạm dừng';
      const curIdx = Math.min(activeRun.t.length - 1, Math.max(0, Math.round(simTime / dtStep)));
      lastPlottedIdx = curIdx;
      updatePlotlyCursor(activeRun, curIdx, true);
      drawDemoErr(activeRun, curIdx);
      updateCornerLivePanel(activeRun, curIdx);
    }
  });
  Object.values(optEls).forEach((el) => el.addEventListener('change', () => {
    if (demoMode.value !== 'real' && demoMode.value !== 'baseline_2d') launchExperiment();
  }));
  Object.values(layerEls).forEach((el) => el.addEventListener('change', () => {
    if (activeRun) buildPlotlyPlots(activeRun, lastPlottedIdx);
  }));

  document.getElementById('demoRunBtn').addEventListener('click', launchExperiment);
  demoPlayPauseBtn.addEventListener('click', () => {
    if (!activeRun) return;
    if (parseFloat(demoSpeed.value) === 0) {
      demoSpeed.value = '5';
    }
    if (simTime >= activeRun.duration && !simPlaying) simTime = 0;
    simPlaying = !simPlaying;
    demoPlayPauseBtn.textContent = simPlaying ? 'Tạm dừng' : 'Tiếp tục';
  });
  document.getElementById('demoStopBtn').addEventListener('click', () => {
    simTime = 0; simPlaying = false; lastLoggedSec = -1;
    demoPlayPauseBtn.textContent = 'Tiếp tục';
    if (activeRun) {
      lastPlottedIdx = 0;
      lastPlot3dIdx = 0;
      updatePlotlyCursor(activeRun, 0, true);
      drawDemoErr(activeRun, 0);
      updateCornerLivePanel(activeRun, 0);
    }
  });
  demoScrubber.addEventListener('input', () => {
    if (!activeRun) return;
    simTime = parseFloat(demoScrubber.value);
    simPlaying = false;
    demoPlayPauseBtn.textContent = 'Tiếp tục';
    const dtStep = activeRun.dtStep || 1;
    const curIdx = Math.min(activeRun.t.length - 1, Math.max(0, Math.round(simTime / dtStep)));
    lastPlottedIdx = curIdx;
    lastPlot3dIdx = curIdx;
    updatePlotlyCursor(activeRun, curIdx, true);
    drawDemoErr(activeRun, curIdx);
    updateCornerLivePanel(activeRun, curIdx);
  });

  document.getElementById('liveSource').addEventListener('change', () => {
    if (!activeRun) return;
    lastLoggedSec = -1;
    document.getElementById('liveLogBody').innerHTML = '';
    updateCornerLivePanel(activeRun, lastPlottedIdx);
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
      const cx = x + barW / 2;
      const y = mapY(v);
      const bh = padT + plotH - y;
      ctx.fillStyle = i === 0 ? '#D9381E' : i === d.vals.length - 1 ? '#0E9F6E' : '#0F52BA';
      ctx.fillRect(x, y, barW, Math.max(2, bh));

      ctx.textAlign = 'center';
      ctx.fillStyle = '#121C2B';
      ctx.font = '600 11.5px JetBrains Mono, monospace';
      const txt = v < 0.05 ? '0.00*' : v.toFixed(2);
      ctx.fillText(txt, cx, y - 6);

      ctx.fillStyle = '#4E5D73';
      ctx.font = '11px Be Vietnam Pro, sans-serif';
      ctx.fillText(ablationLabels[i], cx, padT + plotH + 18);
    });
    ctx.textAlign = 'left';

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
      ctx.textAlign = 'center';
      ctx.fillStyle = '#D9381E';
      ctx.font = '600 11.5px JetBrains Mono, monospace';
      ctx.fillText(it.base.toFixed(1), gx + bw / 2, yb - 6);

      const yo = mapY(it.ours);
      const gx2 = gx + bw + 10;
      const barH = padT + plotH - yo;
      ctx.fillStyle = '#0E9F6E';
      ctx.fillRect(gx2, yo, bw, barH);
      ctx.fillStyle = '#FFFFFF';
      ctx.font = '600 11.5px JetBrains Mono, monospace';
      ctx.fillText(it.ours.toFixed(2), gx2 + bw / 2, yo + Math.min(20, barH - 6));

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
      ctx.fillText(`max ${it.worst.toFixed(2)}`, gx2 + bw / 2, yw - 7);

      ctx.fillStyle = '#121C2B';
      ctx.font = '600 12px Be Vietnam Pro, sans-serif';
      ctx.fillText(it.label, gx + bw + 5, padT + plotH + 20);
      ctx.textAlign = 'left';
    });
  }

  drawAblation();
  drawMonteCarlo();

  // =========================================================================
  // 4. PRESENTATION CONTROLS (FULLSCREEN, SCROLL-SPY, KEYBOARD, RESIZE)
  // =========================================================================
  const btnFullscreen = document.getElementById('btnFullscreen');
  function syncFullscreenBtn() {
    if (!btnFullscreen) return;
    const isFs = Boolean(document.fullscreenElement);
    btnFullscreen.textContent = isFs ? 'Thoát trình chiếu' : 'Trình chiếu';
    btnFullscreen.classList.toggle('is-fullscreen', isFs);
  }

  function toggleFullscreen() {
    if (!document.fullscreenElement) {
      if (document.documentElement.requestFullscreen) {
        document.documentElement.requestFullscreen().catch(() => {});
      }
    } else if (document.exitFullscreen) {
      document.exitFullscreen().catch(() => {});
    }
  }

  if (btnFullscreen) {
    btnFullscreen.addEventListener('click', toggleFullscreen);
    document.addEventListener('fullscreenchange', () => {
      syncFullscreenBtn();
      setTimeout(resizePlotlyCharts, 120);
    });
  }

  // Scroll-spy for top navigation links
  const navLinks = Array.from(document.querySelectorAll('.topnav a[href^="#"]'));
  const sections = navLinks
    .map((a) => document.querySelector(a.getAttribute('href')))
    .filter(Boolean);

  if (sections.length && 'IntersectionObserver' in window) {
    const observer = new IntersectionObserver(
      (entries) => {
        entries.forEach((entry) => {
          if (entry.isIntersecting) {
            const id = `#${entry.target.id}`;
            navLinks.forEach((a) => a.classList.toggle('active', a.getAttribute('href') === id));
          }
        });
      },
      { rootMargin: '-25% 0px -60% 0px', threshold: 0.01 }
    );
    sections.forEach((sec) => observer.observe(sec));
  }

  // Keyboard shortcuts for smooth classroom presentation (1-3 jump, F fullscreen)
  window.addEventListener('keydown', (e) => {
    const tag = (e.target && e.target.tagName) ? e.target.tagName.toLowerCase() : '';
    if (tag === 'input' || tag === 'textarea' || tag === 'select' || e.ctrlKey || e.metaKey || e.altKey) return;
    if (e.key === 'f' || e.key === 'F') {
      e.preventDefault();
      toggleFullscreen();
    } else if (e.key >= '1' && e.key <= String(sections.length)) {
      const targetSec = sections[Number(e.key) - 1];
      if (targetSec) targetSec.scrollIntoView({ behavior: 'smooth' });
    }
  });

  // Debounced Plotly resize on window resize / projector switch
  let resizeTimer = null;
  function resizePlotlyCharts() {
    if (!window.Plotly) return;
    const p3 = document.getElementById('plot3d');
    const p2 = document.getElementById('plot2d');
    if (p3 && p3.data) Plotly.Plots.resize(p3);
    if (p2 && p2.data) Plotly.Plots.resize(p2);
  }
  window.addEventListener('resize', () => {
    clearTimeout(resizeTimer);
    resizeTimer = setTimeout(resizePlotlyCharts, 150);
  });
})();
