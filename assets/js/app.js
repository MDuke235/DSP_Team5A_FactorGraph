(function () {
  const DATA = window.WEB_DATA || { ablation: [], scenarios: {} };

  // ---------- 1. Comparison Tabs (Section 1) ----------
  const compareInfo = {
    imu: {
      title: "Chỉ dùng IMU (100 Hz)",
      badge: "Trôi cực nhanh",
      badgeClass: "pill-warn",
      body: "IMU đo gia tốc và tốc độ góc ở 100 Hz rất mượt và không bao giờ mất sóng. Tuy nhiên, IMU MEMS giá rẻ luôn có bias (~0.2 m/s², 0.3°/s). Khi tích phân hai lần để ra vị trí, sai số phình theo ½·b_a·t² và ⅙·g·b_g·t³ — chỉ sau vài chục giây quỹ đạo bay văng khỏi bản đồ hàng trăm mét."
    },
    gps: {
      title: "Chỉ dùng GPS (1 Hz)",
      badge: "Nhiễu & Mất sóng",
      badgeClass: "pill-warn",
      body: "GPS cho vị trí toàn cục không trôi theo thời gian, nhưng tần số thấp (1 Hz), có nhiễu trắng (1.5 m ngang / 3.0 m dọc), nhiễu tương quan chậm (~30 s), dễ nhảy bậy 15–40 m (outlier phản xạ nhà cao tầng) và mất tín hiệu hoàn toàn khi đi qua hầm."
    },
    ekf: {
      title: "Hợp nhất bằng EKF truyền thống",
      badge: "Lọc 1 chiều",
      badgeClass: "pill-blue",
      body: "EKF dự đoán bằng IMU và cập nhật bằng GPS theo từng bước (giả định Markov). Hạn chế: chỉ tuyến tính hóa 1 lần tại điểm dự đoán và chỉ truyền thông tin 1 chiều quá khứ → hiện tại. Khi mất GPS 30 s trong hầm, quỹ đạo trôi dần và bị nhảy bậc lúc ra khỏi hầm; nhạy với outlier."
    },
    fgo: {
      title: "Factor Graph 3D (Đề xuất)",
      badge: "Tối ưu 2 chiều & Bền vững",
      badgeClass: "pill-green",
      body: "Đồ thị nhân tử tối ưu đồng thời toàn bộ quỹ đạo (smoothing) trên đa tạp SO(3) với nút 15 ẩn (R, p, v, ba, bg). Tín hiệu GPS sau khi ra khỏi hầm kéo ngược lại chỉnh mượt cả quỹ đạo lẫn bias bên trong hầm; kết hợp Robust Kernel (Huber → Cauchy) triệt tiêu outlier 15–40 m."
    }
  };

  function renderCompare(key) {
    const c = compareInfo[key];
    const box = document.getElementById("compare-panel");
    if (!box || !c) return;
    box.innerHTML = `
      <div style="display:flex;align-items:center;justify-content:space-between;gap:0.75rem;flex-wrap:wrap;margin-bottom:0.5rem;">
        <h3 style="margin:0;">${c.title}</h3>
        <span class="pill ${c.badgeClass}">${c.badge}</span>
      </div>
      <p>${c.body}</p>
    `;
  }

  document.querySelectorAll("[data-compare]").forEach(btn => {
    btn.addEventListener("click", () => {
      document.querySelectorAll("[data-compare]").forEach(b => b.classList.remove("active"));
      btn.classList.add("active");
      renderCompare(btn.dataset.compare);
    });
  });
  renderCompare("fgo");

  // ---------- 2. Interactive Factor Graph Node Inspector (Section 3) ----------
  const fgNodes = {
    prior: {
      title: "Prior Factor (15 chiều)",
      desc: "Neo trạng thái ban đầu (R₁, p₁, v₁) tại t = 0 và đặt phân phối tiên nghiệm rộng cho bias (ba₁, bg₁). Tự động phát hiện đoạn đứng yên đầu để khởi tạo bias con quay bg₁ thuần từ cảm biến.",
      math: "r_prior = W₀ · [ Log(R₀ᵀ R₁);  p₁ − p₀;  v₁ − v₀;  ba₁ − ba₀;  bg₁ − bg₀ ]"
    },
    state: {
      title: "Nút trạng thái xₖ (15 bậc tự do, 1 Hz)",
      desc: "Mỗi giây đặt 1 nút gồm tư thế Rₖ ∈ SO(3) (tránh khóa gimbal), vị trí pₖ, vận tốc vₖ, bias gia tốc kế baₖ và bias con quay bgₖ. Cập nhật hướng trên đa tạp bằng phép nhân phải Rₖ ← Rₖ · Exp(δθₖ).",
      math: "xₖ = (Rₖ ∈ SO(3), pₖ ∈ ℝ³, vₖ ∈ ℝ³, baₖ ∈ ℝ³, bgₖ ∈ ℝ³)"
    },
    imu: {
      title: "IMU Preintegration Factor trên SO(3) (9 chiều)",
      desc: "Gộp 100 mẫu IMU (100 Hz) giữa 2 nút liên tiếp thành 1 phép đo tương đối (ΔR, Δv, Δp) kèm hiệp phương sai 9×9 và 5 ma trận Jacobian theo bias (Forster 2017). Khi bias thay đổi, cập nhật tức thì bậc 1 mà không phải tích phân lại 100 mẫu.",
      math: "ΔR̂ = ΔR·Exp(J_R_bg·δbg),   Δv̂ = Δv + J_v_ba·δba + J_v_bg·δbg,   Δp̂ = Δp + J_p_ba·δba + J_p_bg·δbg"
    },
    bias: {
      title: "Bias Random-Walk Factor (6 chiều)",
      desc: "Nối bias giữa nút k và k+1 để mô hình hóa bias cảm biến trôi chậm theo thời gian (randomWalk + biasInstability). Có Jacobian giải tích hằng số ±W_b rất gọn.",
      math: "r_bias = W_b · [ ba_{k+1} − ba_k ;  bg_{k+1} − bg_k ]"
    },
    gps: {
      title: "GPS Position + Lever-Arm + Robust IRLS (3 chiều)",
      desc: "Tính vị trí thật của ăng-ten GPS trong hệ ENU là pₖ + Rₖ·ℓ_arm (xóa sai số hệ thống khi xe quay/nghiêng). Bọc trong Robust Kernel 2 giai đoạn (Huber c=3.0 → Cauchy c=4.0) để tự hạ trọng số điểm nhảy 15–40 m về gần 0.",
      math: "e_GPS = (pₖ + Rₖ·ℓ_arm) − zₖ,   u = ||W_G · e_GPS||₂,   r_GPS = √w(u) · W_G · e_GPS"
    }
  };

  function showFgNode(id) {
    const info = fgNodes[id];
    const el = document.getElementById("fg-info");
    if (!info || !el) return;
    el.innerHTML = `
      <h4>${info.title}</h4>
      <p style="color:#1e293b;font-size:0.93rem;">${info.desc}</p>
      <div class="math-box"><code>${info.math}</code></div>
    `;
  }
  document.querySelectorAll("[data-fg]").forEach(el => {
    el.addEventListener("click", () => showFgNode(el.dataset.fg));
  });
  showFgNode("imu");

  // ---------- 3. Interactive Robust Kernel Simulator (Section 3) ----------
  const errSlider = document.getElementById("outlier-slider");
  const sigEff = Math.hypot(1.5, 1.0); // 1.803 m

  function calcWeights(errM) {
    const u = errM / sigEff;
    const wL2 = 1.0;
    const cH = 3.0, cC = 4.0, phiD = 12.0;
    const wH = u <= cH ? 1.0 : cH / u;
    const wC = 1.0 / (1.0 + (u / cC) ** 2);
    const sD = Math.min(1.0, (2 * phiD) / (phiD + u * u));
    const wD = sD * sD;
    return { u, wL2, wH, wC, wD };
  }

  function renderKernelChart(errM) {
    const { u, wH, wC, wD } = calcWeights(errM);
    const readEl = document.getElementById("kernel-readout");
    if (readEl) {
      readEl.innerHTML = `
        <span class="pill pill-blue">Lệch GPS: ${errM.toFixed(1)} m (u = ${u.toFixed(1)}σ)</span>
        <span class="pill pill-warn">L₂: w = 1.00 (kéo ${u.toFixed(1)}×)</span>
        <span class="pill pill-blue">Huber: w = ${wH.toFixed(3)}</span>
        <span class="pill pill-green">Cauchy: w = ${wC.toFixed(3)}</span>
        <span class="pill pill-green">DCS: w = ${wD.toFixed(3)}</span>
      `;
    }
    const xs = [], yL2 = [], yH = [], yC = [], yD = [];
    for (let e = 0; e <= 40; e += 0.5) {
      const r = calcWeights(e);
      xs.push(e);
      yL2.push(r.u);          // effective pull w * u
      yH.push(r.wH * r.u);
      yC.push(r.wC * r.u);
      yD.push(r.wD * r.u);
    }
    if (window.Plotly && document.getElementById("kernel-plot")) {
      Plotly.react("kernel-plot", [
        { x: xs, y: yL2, name: "L₂ thuần (Baseline)", line: { color: "#dc2626", dash: "dash", width: 2 } },
        { x: xs, y: yH,  name: "Huber (c=3.0)",       line: { color: "#2563eb", width: 2.5 } },
        { x: xs, y: yC,  name: "Cauchy (c=4.0)",      line: { color: "#059669", width: 3 } },
        { x: xs, y: yD,  name: "DCS (Φ=12)",          line: { color: "#7c3aed", dash: "dot", width: 2.2 } },
        { x: [errM, errM], y: [0, 22], name: "Điểm đang thử", mode: "lines", line: { color: "#f59e0b", width: 2 } }
      ], {
        margin: { t: 25, r: 20, b: 45, l: 55 },
        xaxis: { title: "Sai số GPS [m]" },
        yaxis: { title: "Lực kéo hiệu dụng (w · u)", range: [0, 12] },
        legend: { orientation: "h", y: 1.15 },
        paper_bgcolor: "rgba(0,0,0,0)",
        plot_bgcolor: "#ffffff"
      }, { responsive: true, displayModeBar: false });
    }
  }

  if (errSlider) {
    errSlider.addEventListener("input", () => renderKernelChart(parseFloat(errSlider.value)));
    renderKernelChart(parseFloat(errSlider.value));
  }

  // ---------- 4. Interactive Results Lab (Section 4) ----------
  function findRow(scen, cfg) {
    return DATA.ablation.find(r => r.scenario === scen && r.config === cfg);
  }

  function renderScenario(key) {
    const sc = DATA.scenarios[key];
    if (!sc) return;

    const rBase = findRow(key, "A0_Baseline");
    const rAdv  = findRow(key, "A3_FullAdv");
    const descEl = document.getElementById("scen-desc");
    if (descEl) descEl.textContent = sc.desc;

    // KPI strip
    const kpiEl = document.getElementById("scen-kpis");
    if (kpiEl && rAdv && rBase) {
      const drop = rBase.rmse_h > 1 ? `Giảm ${((1 - rAdv.rmse_h / rBase.rmse_h) * 100).toFixed(1)}% vs Baseline` : "Sanity Check OK";
      const outTxt = rAdv.outage === null ? "Không outage" : `${rAdv.outage.toFixed(2)} m`;
      const outSub = (rAdv.outage !== null && rBase.outage) ? `Baseline: ${rBase.outage.toFixed(1)} m` : "GPS liên tục 120 s";
      kpiEl.innerHTML = `
        <div class="kpi"><div class="k-lbl">RMSE Ngang (A3)</div><div class="k-val">${rAdv.rmse_h.toFixed(3)} m</div><div class="k-sub">${drop}</div></div>
        <div class="kpi"><div class="k-lbl">RMSE Trong Hầm</div><div class="k-val">${outTxt}</div><div class="k-sub">${outSub}</div></div>
        <div class="kpi"><div class="k-lbl">RMSE Vận tốc</div><div class="k-val">${rAdv.rmse_vel.toFixed(3)} m/s</div><div class="k-sub">Baseline: ${rBase.rmse_vel.toFixed(2)} m/s</div></div>
        <div class="kpi"><div class="k-lbl">RMSE Góc Yaw</div><div class="k-val">${rAdv.rmse_yaw.toFixed(2)}°</div><div class="k-sub">Baseline: ${rBase.rmse_yaw.toFixed(1)}°</div></div>
        <div class="kpi"><div class="k-lbl">Độ phủ Biên 3σ</div><div class="k-val">${rAdv.cov3s.toFixed(0)}%</div><div class="k-sub">Baseline: ${rBase.cov3s.toFixed(0)}%</div></div>
        <div class="kpi"><div class="k-lbl">Thời gian chạy</div><div class="k-val">${rAdv.runtime.toFixed(2)} s</div><div class="k-sub">120 s dữ liệu</div></div>
      `;
    }

    // Live Plotly 2D Trajectory Explorer
    if (window.Plotly && document.getElementById("live-traj-plot")) {
      const gE_ok = [], gN_ok = [], gE_out = [], gN_out = [];
      for (let i = 0; i < sc.gps.t.length; i++) {
        if (sc.gps.is_outlier[i]) { gE_out.push(sc.gps.E[i]); gN_out.push(sc.gps.N[i]); }
        else { gE_ok.push(sc.gps.E[i]); gN_ok.push(sc.gps.N[i]); }
      }
      const traces = [
        { x: sc.gt.E, y: sc.gt.N, mode: "lines", name: "Quỹ đạo thật (Ground Truth)", line: { color: "#059669", width: 3 } },
        { x: gE_ok, y: gN_ok, mode: "markers", name: "GPS bình thường", marker: { color: "#2563eb", size: 6, opacity: 0.75 } }
      ];
      if (gE_out.length > 0) {
        traces.push({ x: gE_out, y: gN_out, mode: "markers", name: `GPS Outlier (${gE_out.length} điểm)`, marker: { color: "#dc2626", symbol: "x", size: 9, line: { width: 2 } } });
      }
      // Highlight outage segment on ground truth
      if (sc.outages && sc.outages.length > 0) {
        const oE = [], oN = [];
        for (let i = 0; i < sc.gt.t.length; i++) {
          const t = sc.gt.t[i];
          if (sc.outages.some(o => t >= o[0] && t <= o[1])) { oE.push(sc.gt.E[i]); oN.push(sc.gt.N[i]); }
        }
        traces.push({ x: oE, y: oN, mode: "lines", name: "Đoạn mất GPS (Outage)", line: { color: "#f59e0b", width: 6 } });
      }
      Plotly.react("live-traj-plot", traces, {
        margin: { t: 25, r: 20, b: 45, l: 55 },
        xaxis: { title: "Đông E [m]", scaleanchor: "y", scaleratio: 1 },
        yaxis: { title: "Bắc N [m]" },
        legend: { orientation: "h", y: 1.12 },
        paper_bgcolor: "rgba(0,0,0,0)",
        plot_bgcolor: "#ffffff"
      }, { responsive: true });
    }

    // 4 High-Res MATLAB Plots
    const gal = document.getElementById("scen-gallery");
    if (gal) {
      const items = [
        { src: sc.images.map,      cap: "1. Bản đồ quỹ đạo 2D (Ground Truth vs GPS vs FG Advanced vs Chỉ IMU)" },
        { src: sc.images.error,    cap: "2. Sai số vị trí ngang theo thời gian & Đường biên tin cậy 3σ" },
        { src: sc.images.bias,     cap: "3. Quá trình hội tụ 6 thành phần Bias IMU (ba, bg)" },
        { src: sc.images.attitude, cap: "4. Ước lượng góc hướng 3D (Roll, Pitch, Yaw)" }
      ];
      gal.innerHTML = items.map(it => `
        <div class="plot-card" onclick="window.openLightbox('${it.src}')">
          <img src="${it.src}" alt="${it.cap}" loading="lazy" />
          <div class="cap">${it.cap}</div>
        </div>
      `).join("");
    }
  }

  document.querySelectorAll("[data-scen]").forEach(btn => {
    btn.addEventListener("click", () => {
      document.querySelectorAll("[data-scen]").forEach(b => b.classList.remove("active"));
      btn.classList.add("active");
      renderScenario(btn.dataset.scen);
    });
  });
  renderScenario("S2_figure8_consumer");

  // ---------- 5. Ablation Table & Plotly Chart ----------
  const tbody = document.getElementById("ablation-tbody");
  if (tbody && DATA.ablation.length) {
    tbody.innerHTML = DATA.ablation.map(r => {
      const cls = r.config === "A3_FullAdv" ? "highlight-row" : (r.config === "A2_Robust" && r.rmse_h > 50 ? "warn-row" : "");
      return `<tr class="${cls}">
        <td>${r.scenario}</td>
        <td>${r.config}</td>
        <td>${r.rmse_h.toFixed(3)}</td>
        <td>${r.rmse_3d.toFixed(3)}</td>
        <td>${r.outage === null ? "—" : r.outage.toFixed(3)}</td>
        <td>${r.rmse_vel.toFixed(3)}</td>
        <td>${r.rmse_yaw.toFixed(2)}°</td>
        <td>${r.cov3s.toFixed(1)}%</td>
        <td>${r.runtime.toFixed(2)} s</td>
      </tr>`;
    }).join("");
  }

  if (window.Plotly && document.getElementById("ablation-plotly")) {
    const scens = ["S1_figure8_ideal", "S2_figure8_consumer", "S3_figure8_tunnel", "S4_figure8_outliers"];
    const xLbl  = ["S1: Ideal", "S2: Consumer", "S3: Tunnel (30s)", "S4: Outliers (10%)"];
    const cfgs  = [
      { id: "A0_Baseline", name: "A0: Baseline", color: "#64748b" },
      { id: "A1_Bias",     name: "A1: +Bias", color: "#2563eb" },
      { id: "A2_Robust",   name: "A2: +Robust (no Bias)", color: "#ea580c" },
      { id: "A3_FullAdv",  name: "A3: Full Advanced", color: "#059669" }
    ];
    const traces = cfgs.map(c => ({
      x: xLbl,
      y: scens.map(s => findRow(s, c.id)?.rmse_h || 0),
      type: "bar",
      name: c.name,
      marker: { color: c.color }
    }));
    Plotly.newPlot("ablation-plotly", traces, {
      barmode: "group",
      yaxis: { type: "log", title: "Horizontal RMSE [m] (thang log)" },
      margin: { t: 25, r: 20, b: 45, l: 60 },
      legend: { orientation: "h", y: 1.12 },
      paper_bgcolor: "rgba(0,0,0,0)",
      plot_bgcolor: "#ffffff"
    }, { responsive: true });
  }

  // ---------- 6. Lightbox & Copy Buttons ----------
  const lb = document.getElementById("lightbox");
  const lbImg = document.getElementById("lightbox-img");
  window.openLightbox = function (src) {
    if (!lb || !lbImg) return;
    lbImg.src = src;
    lb.classList.add("open");
  };
  if (lb) lb.addEventListener("click", () => lb.classList.remove("open"));

  document.querySelectorAll(".copy-btn").forEach(btn => {
    btn.addEventListener("click", () => {
      const code = btn.parentElement.querySelector("code").innerText;
      navigator.clipboard.writeText(code).then(() => {
        const old = btn.textContent;
        btn.textContent = "Đã copy!";
        setTimeout(() => { btn.textContent = old; }, 1400);
      });
    });
  });
})();
