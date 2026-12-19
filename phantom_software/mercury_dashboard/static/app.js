/* Mercury dashboard client: live SSE telemetry, charts, alerts. No libraries. */
(function () {
  "use strict";

  const MAX_POINTS = 240;
  const history = [];
  let latest = null;
  let es = null;
  let lastRx = 0;

  const $ = (id) => document.getElementById(id);
  const fmt = (v, d = 1) => (v === undefined || v === null ? "—" : Number(v).toFixed(d));

  const LIMITS = { co2: 1000, pm25: 35, pm10: 50, gasLow: 650, temp: 45, battery: 13.6 };

  const charts = [
    {
      canvas: "chartClimate", legend: "legClimate", key: "climate",
      series: [
        { name: "Temp °C", color: "#fbbf24", get: (f) => f.temp_c, min: 0, max: 60 },
        { name: "Humidity %", color: "#22d3ee", get: (f) => f.humidity_pct, min: 0, max: 100 },
      ],
    },
    {
      canvas: "chartAir", legend: "legAir", key: "air",
      series: [
        { name: "CO₂ ppm", color: "#a78bfa", get: (f) => f.co2_ppm, min: 300, max: 1500 },
        { name: "Gas raw", color: "#34d399", get: (f) => f.gas_raw, min: 300, max: 900 },
      ],
    },
    {
      canvas: "chartPm", legend: "legPm", key: "pm",
      series: [
        { name: "PM2.5", color: "#f87171", get: (f) => f.pm2_5, min: 0, max: 120 },
        { name: "PM10", color: "#fb923c", get: (f) => f.pm10, min: 0, max: 200 },
        { name: "PM1.0", color: "#facc15", get: (f) => f.pm1_0, min: 0, max: 80 },
      ],
    },
  ];

  function setText(id, text) { const el = $(id); if (el) el.textContent = text; }

  function renderFrame(f) {
    latest = f;
    lastRx = Date.now();
    $("linkPill").className = "pill live";
    $("linkPill").textContent = "LIVE";
    $("sourceTag").textContent = "source: " + (f.source || "—");
    setText("frames", f.frame ?? history.length);

    setText("lat", fmt(f.lat, 5));
    setText("lon", fmt(f.lon, 5));
    setText("alt", fmt(f.alt_m, 0) + " m");
    setText("speed", fmt(f.speed_ms, 1) + " m/s");
    setText("heading", fmt(f.heading_deg, 0) + "°");
    setText("sats", f.sats !== undefined ? String(Math.round(f.sats)) : "—");
    setText("battery", fmt(f.battery_v, 2) + " V");
    setText("rssi", fmt(f.rssi_dbm, 0) + " dBm");

    setText("co2", fmt(f.co2_ppm, 0));
    setText("pm25", fmt(f.pm2_5, 1));
    setText("pm10", fmt(f.pm10, 1));
    setText("gas", fmt(f.gas_raw, 0));
    setText("temp", fmt(f.temp_c, 1));
    setText("hum", fmt(f.humidity_pct, 1));
    setText("pres", fmt(f.pressure_hpa, 1));
    setText("pm1", fmt(f.pm1_0, 1));

    // Colour the tiles that cross a limit.
    const tileBad = {
      co2: f.co2_ppm > LIMITS.co2, pm25: f.pm2_5 > LIMITS.pm25, pm10: f.pm10 > LIMITS.pm10,
      gas: f.gas_raw < LIMITS.gasLow, temp: f.temp_c > LIMITS.temp,
    };
    for (const id of Object.keys(tileBad)) {
      $(id).parentElement.classList.toggle("bad", Boolean(tileBad[id]));
    }

    // Banner: active alerts on this frame.
    const active = Array.isArray(f.alerts) ? f.alerts : [];
    const banner = $("banner");
    if (active.length) {
      const critical = active.some((k) => k === "gas_plume" || k === "link_lost");
      banner.className = "banner " + (critical ? "crit" : "warn");
      $("bannerText").textContent = active.map((k) => k.replace(/_/g, " ").toUpperCase()).join(" · ");
    } else {
      banner.className = "banner ok";
      $("bannerText").textContent = "No active alerts";
    }
  }

  function pushFrame(f) {
    history.push(f);
    if (history.length > MAX_POINTS) history.shift();
    renderFrame(f);
    drawAll();
  }

  function drawChart(cfg) {
    const canvas = $(cfg.canvas);
    if (!canvas) return;
    const dpr = window.devicePixelRatio || 1;
    const cssW = canvas.clientWidth || 500;
    const cssH = canvas.clientHeight || 150;
    if (canvas.width !== Math.round(cssW * dpr) || canvas.height !== Math.round(cssH * dpr)) {
      canvas.width = Math.round(cssW * dpr);
      canvas.height = Math.round(cssH * dpr);
    }
    const ctx = canvas.getContext("2d");
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    const W = cssW, H = cssH, padL = 34, padR = 8, padT = 8, padB = 16;
    ctx.clearRect(0, 0, W, H);

    // Grid lines.
    ctx.strokeStyle = "#1c2942";
    ctx.fillStyle = "#6f819f";
    ctx.font = "10px Consolas, monospace";
    ctx.lineWidth = 1;
    const rows = 4;
    for (let i = 0; i <= rows; i++) {
      const y = padT + ((H - padT - padB) * i) / rows;
      ctx.beginPath(); ctx.moveTo(padL, y); ctx.lineTo(W - padR, y); ctx.stroke();
      const frac = 1 - i / rows;
      ctx.fillText(String(Math.round(frac * 100)), 6, y + 3);
    }

    const plotW = W - padL - padR, plotH = H - padT - padB;
    const n = history.length;
    cfg.series.forEach((s) => {
      // Range mapping: chart vertical axis = 0..100% of this series range.
      // Values outside the configured range are clamped to the border.
      const xAt = (i) => padL + (n <= 1 ? plotW : (plotW * i) / (n - 1));
      const yAt = (v) => {
        const k = Math.max(0, Math.min(1, (v - s.min) / (s.max - s.min)));
        return padT + plotH * (1 - k);
      };
      ctx.beginPath();
      ctx.strokeStyle = s.color;
      ctx.lineWidth = 2;
      let started = false;
      history.forEach((f, i) => {
        const v = s.get(f);
        if (v === undefined || v === null || Number.isNaN(Number(v))) return;
        const x = xAt(i), y = yAt(Number(v));
        if (!started) { ctx.moveTo(x, y); started = true; } else ctx.lineTo(x, y);
      });
      ctx.stroke();
      if (n > 0) {
        const last = history[n - 1];
        const v = Number(s.get(last));
        if (!Number.isNaN(v)) {
          const x = padL + plotW, y = yAt(v);
          ctx.fillStyle = s.color;
          ctx.beginPath(); ctx.arc(x, y, 3, 0, Math.PI * 2); ctx.fill();
        }
      }
    });

    // Legend with current values.
    const leg = $(cfg.legend);
    if (leg) {
      leg.innerHTML = cfg.series.map((s) => {
        const v = latest ? Number(s.get(latest)) : NaN;
        const val = Number.isFinite(v) ? (Math.abs(v) >= 100 ? v.toFixed(0) : v.toFixed(1)) : "—";
        return `<span><i style="background:${s.color}"></i>${s.name}: <b>${val}</b></span>`;
      }).join("");
    }
  }

  function drawAll() { charts.forEach(drawChart); }

  async function loadAlerts() {
    try {
      const res = await fetch("/api/alerts", { cache: "no-store" });
      const data = await res.json();
      const list = $("alertList");
      if (!data.alerts || !data.alerts.length) {
        list.innerHTML = '<li class="empty">No alerts yet.</li>';
        return;
      }
      list.innerHTML = data.alerts.slice().reverse().map((a) => {
        const t = new Date(a.ts * 1000).toLocaleTimeString();
        return `<li class="${a.level}">${a.text}<span class="t">${t} · frame ${a.frame ?? "—"}</span></li>`;
      }).join("");
    } catch (err) { /* server down; keep old list */ }
  }

  async function bootstrap() {
    try {
      const res = await fetch("/api/history?n=120", { cache: "no-store" });
      const data = await res.json();
      if (data.frames && data.frames.length) {
        data.frames.forEach((f) => history.push(f));
        renderFrame(data.frames[data.frames.length - 1]);
        drawAll();
      }
    } catch (err) { /* first load before server ready */ }
  }

  function connect() {
    if (es) es.close();
    es = new EventSource("/api/stream");
    es.addEventListener("telemetry", (ev) => {
      try { pushFrame(JSON.parse(ev.data)); } catch (err) { /* bad frame */ }
    });
    es.onerror = () => {
      $("linkPill").className = "pill offline";
      $("linkPill").textContent = "OFFLINE";
    };
  }

  setInterval(() => {
    $("clock").textContent = new Date().toLocaleTimeString();
    if (lastRx && Date.now() - lastRx > 3000) {
      $("linkPill").className = "pill offline";
      $("linkPill").textContent = "OFFLINE";
    }
  }, 500);

  window.addEventListener("resize", () => drawAll());
  bootstrap().then(connect);
  loadAlerts();
  setInterval(loadAlerts, 2000);
})();
