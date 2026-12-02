/* Shared: tabs + analyze panel */

function switchTab(name) {
  document.querySelectorAll(".tab-panel").forEach((el) => {
    el.classList.toggle("active", el.id === "tab-" + name);
  });
  document.querySelectorAll("button.tab").forEach((btn) => {
    btn.classList.toggle("active", btn.dataset.tab === name);
  });
  if (name === "editor" && window.VehicleEditor) {
    window.VehicleEditor.onShow();
  }
  if (name === "turns" && window.TurnProfiles) {
    window.TurnProfiles.onShow();
  }
}

document.querySelectorAll("button.tab").forEach((btn) => {
  btn.addEventListener("click", () => switchTab(btn.dataset.tab));
});

function fillVehicleSelect(sel, vehicles, preferred) {
  if (!sel) return;
  const keep = preferred || sel.value;
  sel.innerHTML = "";
  for (const v of vehicles) {
    const opt = document.createElement("option");
    opt.value = v.id;
    opt.textContent = v.name;
    if (v.id === keep) opt.selected = true;
    sel.appendChild(opt);
  }
}

async function refreshVehicleLists(preferred) {
  const vRes = await fetch("/api/vehicles");
  const vData = await vRes.json();
  const vehicles = vData.vehicles || [];
  fillVehicleSelect(
    document.getElementById("vehicle"),
    vehicles,
    document.getElementById("vehicle")?.value
  );
  fillVehicleSelect(document.getElementById("ed-vehicle"), vehicles, preferred);
  fillVehicleSelect(document.getElementById("tp-vehicle"), vehicles, preferred);
  if (window.VehicleEditor) {
    window.VehicleEditor.setVehicleList(vehicles);
  }
  return vehicles;
}

async function loadLists() {
  const [vRes, dRes] = await Promise.all([
    fetch("/api/vehicles"),
    fetch("/api/demos"),
  ]);
  const vData = await vRes.json();
  const dData = await dRes.json();
  const vehicles = vData.vehicles || [];

  fillVehicleSelect(document.getElementById("vehicle"), vehicles, "ap_g34_prime_mover_semi_19m");
  fillVehicleSelect(document.getElementById("ed-vehicle"), vehicles, "semi_wb50");
  fillVehicleSelect(document.getElementById("tp-vehicle"), vehicles, "semi_wb50");

  const demo = document.getElementById("demo");
  for (const d of dData.demos || []) {
    const opt = document.createElement("option");
    opt.value = d.id;
    opt.textContent = d.name + (d.vertical ? " (vertical)" : "");
    if (d.id === "rectangle_20x60") opt.selected = true;
    demo.appendChild(opt);
  }

  if (window.VehicleEditor) {
    window.VehicleEditor.setVehicleList(vehicles);
  }
}

window.refreshVehicleLists = refreshVehicleLists;

const Anim = {
  data: null,
  frames: [],
  outline: null,
  i: 0,
  playing: false,
  timer: null,
  fps: 16,
  vertical: false,
};

function stopAnim() {
  Anim.playing = false;
  if (Anim.timer) {
    clearInterval(Anim.timer);
    Anim.timer = null;
  }
  const btn = document.getElementById("anim-play");
  if (btn) btn.textContent = "Play";
}

function xform(px, py, x, y, h) {
  const c = Math.cos(h);
  const s = Math.sin(h);
  return [x + px * c - py * s, y + px * s + py * c];
}

function segmentIndexForX(x, arts) {
  if (!arts || !arts.length) return 0;
  // Hitch station is the front of the child (turntable axle on the bogie).
  for (let k = 0; k < arts.length; k++) {
    if (x > arts[k] + 1e-9) return k;
  }
  return arts.length;
}

function drawCanvas(data, frame) {
  const canvas = document.getElementById("canvas");
  if (!canvas) return;
  const ctx = canvas.getContext("2d");
  const path = data.path_pts || [];
  const env = data.envelope_outer || [];
  const cw = data.carriageway_xy || [];
  const pos = data.positions_sample || [];
  const vertical = Anim.vertical;
  const all = [...path, ...env, ...cw];
  if (!vertical) {
    for (const p of pos) all.push([p[0], p[1]]);
    if (frame) {
      all.push([frame.x, frame.y]);
      for (const s of frame.segments || []) all.push([s.x, s.y]);
    }
  } else if (frame && frame.axles) {
    for (const a of frame.axles) all.push([a.s, a.z]);
  }
  const wrap = document.getElementById("anim-wrap");
  if (!all.length) {
    if (wrap) wrap.hidden = true;
    return;
  }
  if (wrap) wrap.hidden = false;

  let minX = Infinity, minY = Infinity, maxX = -Infinity, maxY = -Infinity;
  for (const p of all) {
    const x = p[0], y = p[1];
    if (x < minX) minX = x;
    if (y < minY) minY = y;
    if (x > maxX) maxX = x;
    if (y > maxY) maxY = y;
  }
  const pad = 28;
  const w = canvas.width, h = canvas.height;
  const dx = maxX - minX || 1;
  const dy = maxY - minY || 1;
  const scale = Math.min((w - 2 * pad) / dx, (h - 2 * pad) / dy);

  function tx(x, y) {
    return [pad + (x - minX) * scale, h - pad - (y - minY) * scale];
  }

  ctx.fillStyle = "#0a0e12";
  ctx.fillRect(0, 0, w, h);

  function strokePoly(pts, color, width, close) {
    if (!pts || pts.length < 2) return;
    ctx.beginPath();
    const [x0, y0] = tx(pts[0][0], pts[0][1]);
    ctx.moveTo(x0, y0);
    for (let i = 1; i < pts.length; i++) {
      const [x, y] = tx(pts[i][0], pts[i][1]);
      ctx.lineTo(x, y);
    }
    if (close) ctx.closePath();
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.stroke();
  }

  function fillPoly(pts, fill, stroke, width) {
    if (!pts || pts.length < 3) return;
    ctx.beginPath();
    const [x0, y0] = tx(pts[0][0], pts[0][1]);
    ctx.moveTo(x0, y0);
    for (let i = 1; i < pts.length; i++) {
      const [x, y] = tx(pts[i][0], pts[i][1]);
      ctx.lineTo(x, y);
    }
    ctx.closePath();
    if (fill) {
      ctx.fillStyle = fill;
      ctx.fill();
    }
    if (stroke) {
      ctx.strokeStyle = stroke;
      ctx.lineWidth = width || 1.5;
      ctx.stroke();
    }
  }

  if (vertical) {
    if (env.length) fillPoly(env, "rgba(240,113,120,0.18)", "#f07178", 1.5);
    strokePoly(path, "#e7eef5", 2, false);
    const r = (data.animation && data.animation.wheel_radius_m) || 0.45;
    if (frame && frame.axles) {
      for (const a of frame.axles) {
        const [cx, cy] = tx(a.s, a.z);
        const rr = r * scale;
        ctx.beginPath();
        ctx.arc(cx, cy, Math.max(3, rr), 0, Math.PI * 2);
        ctx.strokeStyle = "#3ecf8e";
        ctx.lineWidth = 2;
        ctx.stroke();
        if (a.zg != null) {
          const [gx, gy] = tx(a.s, a.zg);
          ctx.beginPath();
          ctx.moveTo(cx, cy);
          ctx.lineTo(gx, gy);
          ctx.strokeStyle = "rgba(62,207,142,0.45)";
          ctx.stroke();
        }
      }
      if (frame.axles.length >= 2) {
        strokePoly(
          frame.axles.map((a) => [a.s, a.z]),
          "#3d9cf0",
          3,
          false
        );
      }
    }
    return;
  }

  if (cw.length) {
    fillPoly(cw, "rgba(61, 156, 240, 0.08)", "rgba(61,156,240,0.5)", 1.5);
  }
  if (env.length) {
    fillPoly(env, "rgba(240, 113, 120, 0.18)", "#f07178", 2);
  }
  strokePoly(path, "#3ecf8e", 2, false);
  if (pos.length) {
    strokePoly(pos.map((p) => [p[0], p[1]]), "rgba(231,238,245,0.35)", 1, false);
  }

  const outline = Anim.outline;
  if (!frame || !outline) return;
  const pal = ["#3d9cf0", "#7c5cff", "#3ecf8e", "#e6b450"];
  const segs = frame.segments || [{ x: frame.x, y: frame.y, h: frame.h }];
  const arts = (outline.articulations || []).slice().sort((a, b) => b - a);
  (outline.bodies || []).forEach((b, i) => {
    const pose = segs[b.segment] || segs[i] || segs[0];
    if (!pose) return;
    const origin = b.origin_m || 0;
    const local = (b.outline || []).map(([x, y]) => [x - origin, y]);
    const world = local.map(([x, y]) => xform(x, y, pose.x, pose.y, pose.h));
    fillPoly(world, pal[i % pal.length] + "55", pal[i % pal.length], 2);
  });
  (outline.axles || []).forEach((ax, ai) => {
    const si = ax.segment != null ? ax.segment : segmentIndexForX(ax.x, arts);
    const pose = segs[si] || segs[0];
    if (!pose) return;
    const origin = (outline.bodies && outline.bodies[si] && outline.bodies[si].origin_m) || 0;
    const [wx, wy] = xform(ax.x - origin, 0, pose.x, pose.y, pose.h);
    const c = Math.cos(pose.h);
    const s = Math.sin(pose.h);
    const tw = (ax.track_width || 2) / 2;
    const left = [wx - tw * s, wy + tw * c];
    const right = [wx + tw * s, wy - tw * c];
    strokePoly([left, right], ax.is_steering ? "#3d9cf0" : "#e7eef5", 2, false);
    let steerDeg = 0;
    if (frame.axle_steer && frame.axle_steer[ai] != null) {
      steerDeg = frame.axle_steer[ai];
    } else if (ax.is_steering && si === 0) {
      steerDeg = frame.steer || 0;
    }
    const ang = pose.h + (ax.is_steering ? (steerDeg * Math.PI) / 180 : 0);
    const ca = Math.cos(ang);
    const sa = Math.sin(ang);
    const minL = 8 / Math.max(scale, 1e-6);
    const tyreL = Math.max(minL, (ax.tyre_width || 0.35) * 2.4);
    const tyreW = Math.max(minL * 0.4, (ax.tyre_width || 0.35) * 1.2);
    [left, right].forEach((pt) => {
      const corners = [
        [-tyreL / 2, -tyreW / 2],
        [tyreL / 2, -tyreW / 2],
        [tyreL / 2, tyreW / 2],
        [-tyreL / 2, tyreW / 2],
      ].map(([lx, ly]) => [pt[0] + lx * ca - ly * sa, pt[1] + lx * sa + ly * ca]);
      fillPoly(
        corners,
        ax.is_steering ? "#3d9cf0" : "#8b9aab",
        ax.is_steering ? "#9fd0ff" : "#c5d0da",
        1
      );
    });
  });
}

function showAnimFrame(i) {
  if (!Anim.data || !Anim.frames.length) return;
  Anim.i = Math.max(0, Math.min(Anim.frames.length - 1, i));
  drawCanvas(Anim.data, Anim.frames[Anim.i]);
  const scrub = document.getElementById("anim-scrub");
  const lab = document.getElementById("anim-frame");
  if (scrub) scrub.value = String(Anim.i);
  if (lab) lab.textContent = Anim.i + 1 + " / " + Anim.frames.length;
}

function playAnim() {
  if (!Anim.frames.length) return;
  if (Anim.playing) {
    stopAnim();
    return;
  }
  Anim.playing = true;
  const btn = document.getElementById("anim-play");
  if (btn) btn.textContent = "Pause";
  const dt = 1000 / Math.max(4, Anim.fps);
  Anim.timer = setInterval(() => {
    let n = Anim.i + 1;
    if (n >= Anim.frames.length) n = 0;
    showAnimFrame(n);
  }, dt);
}

function setupAnimation(data) {
  stopAnim();
  Anim.data = data;
  Anim.frames = (data.animation && data.animation.frames) || [];
  Anim.outline = (data.animation && data.animation.outline) || null;
  Anim.fps = (data.animation && data.animation.fps) || 16;
  Anim.vertical =
    (data.animation && data.animation.mode === "vertical") ||
    data.mode === "vertical" ||
    data.mode === "vertical_profile";
  Anim.i = 0;
  const wrap = document.getElementById("anim-wrap");
  const scrub = document.getElementById("anim-scrub");
  const gif = document.getElementById("anim-gif");
  if (gif) {
    gif.hidden = true;
    gif.removeAttribute("src");
  }
  if (!Anim.frames.length) {
    if (wrap) wrap.hidden = true;
    return;
  }
  if (wrap) wrap.hidden = false;
  if (scrub) {
    scrub.max = String(Anim.frames.length - 1);
    scrub.value = "0";
  }
  showAnimFrame(0);
  if (document.getElementById("animation")?.checked) playAnim();
}

function showReport(data) {
  const el = document.getElementById("report");
  const r = data.report || {};
  const pass = r.pass === true || r.pass_clearance === true;
  const badge = pass
    ? '<span class="pass">PASS</span>'
    : '<span class="fail">CHECK / FAIL</span>';
  const rows = Object.entries(r)
    .filter(([k]) => !["pass", "pass_clearance"].includes(k))
    .map(
      ([k, v]) =>
        `<dt>${k.replace(/_/g, " ")}</dt><dd>${
          typeof v === "number" ? (Number.isInteger(v) ? v : v.toFixed(3)) : v
        }</dd>`
    )
    .join("");
  el.classList.remove("empty");
  el.innerHTML = `<div>${badge} · ${data.mode || "plan"} · ${
    data.vehicle_name || ""
  }</div><dl>${rows}</dl>`;
}

function showDownloads(files) {
  const box = document.getElementById("downloads");
  const links = box.querySelector(".dl-links");
  links.innerHTML = "";
  let any = false;
  for (const [key, url] of Object.entries(files || {})) {
    if (!url) continue;
    any = true;
    const a = document.createElement("a");
    a.href = url;
    a.target = "_blank";
    a.rel = "noopener";
    a.download = "";
    a.textContent = key.replace(/_/g, " ");
    links.appendChild(a);
  }
  box.hidden = !any;
}

async function runSim() {
  const btn = document.getElementById("run");
  const status = document.getElementById("status");
  const plot = document.getElementById("plot");
  btn.disabled = true;
  status.className = "status";
  status.textContent = document.getElementById("animation")?.checked
    ? "Running simulation (animation on)…"
    : "Running simulation…";
  plot.hidden = true;
  stopAnim();
  const gif = document.getElementById("anim-gif");
  if (gif) {
    gif.hidden = true;
    gif.removeAttribute("src");
  }

  const fd = new FormData();
  fd.append("vehicle", document.getElementById("vehicle").value);
  const demo = document.getElementById("demo").value;
  if (demo) fd.append("demo", demo);
  fd.append("vertical_plane", document.getElementById("vertical").checked);
  fd.append("step_size_m", document.getElementById("step").value);
  fd.append("max_steer_angle_deg", document.getElementById("steer").value);
  fd.append("design_speed_kmh", document.getElementById("speed").value);
  fd.append("stop_lock", document.getElementById("stop_lock").checked);
  fd.append("animation", document.getElementById("animation").checked);
  fd.append("path_offset_m", document.getElementById("path_offset").value || "0");
  fd.append("path_reference", document.getElementById("path_reference").value || "centreline");
  const file = document.getElementById("dxf").files[0];
  if (file) fd.append("dxf", file);

  try {
    const res = await fetch("/api/simulate", { method: "POST", body: fd });
    const data = await res.json();
    if (!res.ok) throw new Error(data.detail || res.statusText);
    status.className = "status ok";
    status.textContent = data.message || "Done.";
    showReport(data);
    showDownloads(data.files);
    if (data.files && data.files.plot) {
      plot.src = data.files.plot + "?t=" + Date.now();
      plot.hidden = false;
    }
    setupAnimation(data);
    if (data.files && data.files.animation && gif) {
      gif.src = data.files.animation + "?t=" + Date.now();
      gif.hidden = false;
    }
    const n = data.animation && data.animation.frames && data.animation.frames.length;
    const warn = (data.report || {}).path_offset_warning;
    status.textContent =
      (data.message || "Done.") +
      (n ? " · " + n + " animation frames" : "") +
      (warn ? " · " + warn : "");
  } catch (err) {
    status.className = "status error";
    status.textContent = String(err.message || err);
  } finally {
    btn.disabled = false;
  }
}

document.getElementById("run").addEventListener("click", runSim);
document.getElementById("anim-play")?.addEventListener("click", playAnim);
document.getElementById("anim-scrub")?.addEventListener("input", (e) => {
  stopAnim();
  showAnimFrame(+e.target.value);
});

// Shared world→canvas helper for editor & turns
window.GeoCanvas = {
  fit(points, w, h, pad = 28) {
    let minX = Infinity, minY = Infinity, maxX = -Infinity, maxY = -Infinity;
    for (const p of points) {
      const x = p[0], y = p[1];
      if (x < minX) minX = x;
      if (y < minY) minY = y;
      if (x > maxX) maxX = x;
      if (y > maxY) maxY = y;
    }
    if (!isFinite(minX)) {
      minX = -5; maxX = 5; minY = -3; maxY = 3;
    }
    const dx = maxX - minX || 1;
    const dy = maxY - minY || 1;
    const scale = Math.min((w - 2 * pad) / dx, (h - 2 * pad) / dy);
    return {
      minX, minY, maxX, maxY, scale, pad, w, h,
      toScreen(x, y) {
        return [pad + (x - minX) * scale, h - pad - (y - minY) * scale];
      },
      toWorld(sx, sy) {
        return [(sx - pad) / scale + minX, (h - pad - sy) / scale + minY];
      },
    };
  },
};

loadLists().catch((e) => {
  const s = document.getElementById("status");
  if (s) s.textContent = "Failed to load lists: " + e;
});
