/**
 * Drag-and-drop vehicle configuration editor (plan view).
 * Vehicle frame: x = forward (m), y = left (m). Canvas y is flipped.
 */
(function () {
  const state = {
    vehicle: null, // editor JSON
    drag: null, // { type, index, startWorld, orig }
    view: null,
    viewMode: "both", // plan | profile | both
    outline: null,
    selectedSegment: 0,
    profileView: null,
    libraryId: null,
    dirty: false,
    articPose: true,
    poses: null,
  };

  const ARTIC_PREVIEW_DEG = 15;

  function defaultRigid() {
    return {
      name: "Custom rigid",
      version: "1.0",
      body: {
        width: 2.5,
        front_overhang: 1.2,
        rear_overhang: 2.0,
      },
      axles: [
        {
          index: 0,
          longitudinal_pos: 0,
          is_steering: true,
          track_width: 2.05,
          tyre_width: 0.35,
          max_steer_angle_deg: 42,
        },
        {
          index: 1,
          longitudinal_pos: -4.2,
          is_steering: false,
          track_width: 2.05,
          tyre_width: 0.35,
        },
      ],
      articulation_positions_m: [],
    };
  }

  function canvas() {
    return document.getElementById("ed-canvas");
  }

  function body() {
    return state.vehicle.body || state.vehicle;
  }

  function setStatus(msg, ok) {
    const el = document.getElementById("ed-status");
    if (!el) return;
    el.className = "status " + (ok === true ? "ok" : ok === false ? "error" : "");
    el.textContent = msg || "";
  }

  function markDirty() {
    state.dirty = true;
    const btn = document.getElementById("ed-save");
    if (btn) btn.classList.add("unsaved");
  }

  function clearDirty() {
    state.dirty = false;
    const btn = document.getElementById("ed-save");
    if (btn) btn.classList.remove("unsaved");
  }

  function slugFromName(name) {
    return (
      (name || "vehicle")
        .toLowerCase()
        .replace(/[^a-z0-9]+/g, "_")
        .replace(/^_|_$/g, "")
        .slice(0, 60) || "vehicle"
    );
  }

  function confirmDiscard() {
    if (!state.dirty) return true;
    return window.confirm("This vehicle has unsaved edits. Discard them?");
  }

  function selectedIndex() {
    const n = Math.max(1, segmentBoxes().length);
    let i = state.selectedSegment ?? 0;
    if (i < 0) i = 0;
    if (i >= n) i = n - 1;
    state.selectedSegment = i;
    return i;
  }

  function selectedSegmentObj() {
    const i = selectedIndex();
    if (state.vehicle.body_segments && state.vehicle.body_segments[i]) {
      return state.vehicle.body_segments[i];
    }
    if (i === 0 && state.vehicle.front_body) return state.vehicle.front_body;
    if (i === 1 && state.vehicle.rear_body) return state.vehicle.rear_body;
    if (!state.vehicle.body) state.vehicle.body = {};
    return state.vehicle.body;
  }

  function selectSegment(i) {
    state.selectedSegment = i;
    syncFormFromState();
    draw();
    const n = segmentBoxes().length;
    setStatus("Editing " + segmentLabel(i, n), true);
  }

  function syncFormFromState() {
    if (!state.vehicle) return;
    document.getElementById("ed-name").value = state.vehicle.name || "";
    const steer = (state.vehicle.axles || []).find((a) => a.is_steering);
    document.getElementById("ed-maxsteer").value =
      (steer && steer.max_steer_angle_deg) || 42;
    const arts = state.vehicle.articulation_positions_m || [];
    document.getElementById("ed-artic-on").checked = arts.length > 0;
    document.getElementById("ed-artic").value =
      arts.length ? arts[0] : -3.8;
    const i = selectedIndex();
    const boxes = segmentBoxes();
    const box = boxes[i] || boxes[0];
    const s = selectedSegmentObj();
    document.getElementById("ed-width").value = (box && box.width) || s.width || 2.5;
    if (s.front_longitudinal != null || s.rear_longitudinal != null) {
      document.getElementById("ed-front").value = (
        s.front_longitudinal ?? box.xFront
      ).toFixed(2);
      document.getElementById("ed-rear").value = (
        s.rear_longitudinal ?? box.xRear
      ).toFixed(2);
    } else {
      document.getElementById("ed-front").value = s.front_overhang ?? box.xFront;
      document.getElementById("ed-rear").value = s.rear_overhang ?? Math.abs(box.xRear);
    }
    const lenEl = document.getElementById("ed-length");
    if (lenEl && box) {
      lenEl.value = (Math.abs((box.xFront ?? 0) - (box.xRear ?? 0))).toFixed(2);
    }
    const nameEl = document.getElementById("ed-seg-name");
    if (nameEl) nameEl.textContent = segmentLabel(i, boxes.length);
    const jwrap = document.getElementById("ed-joint-wrap");
    const jsel = document.getElementById("ed-joint-type");
    if (jwrap && jsel) {
      if (i === 0) {
        jwrap.hidden = true;
      } else {
        jwrap.hidden = false;
        const j = (state.vehicle.joints || [])[i - 1];
        jsel.value = (j && j.type) || "hinge";
      }
    }
    const spWrap = document.getElementById("ed-self-prop-wrap");
    const spEl = document.getElementById("ed-self-propelled");
    const isLink = !!(s && s.role === "linkage");
    if (spWrap) spWrap.hidden = isLink || i === 0;
    if (spEl) spEl.checked = !!(s && s.self_propelled);
    renderSegChips();
    renderAxleList();
  }

  function renderSegChips() {
    const wrap = document.getElementById("ed-seg-chips");
    if (!wrap || !state.vehicle) return;
    const boxes = segmentBoxes();
    const pal = ["#3d9cf0", "#7c5cff", "#3ecf8e", "#e6b450"];
    const sel = selectedIndex();
    wrap.innerHTML = boxes
      .map((box, i) => {
        const col = pal[i % pal.length];
        const on = i === sel ? " active" : "";
        return `<button type="button" class="seg-chip${on}" data-seg="${i}" style="border-color:${col};${i === sel ? "background:" + col + "33" : ""}">${segmentLabel(i, boxes.length)}</button>`;
      })
      .join("");
    wrap.querySelectorAll("[data-seg]").forEach((btn) => {
      btn.addEventListener("click", () => selectSegment(+btn.dataset.seg));
    });
  }

  function readFormIntoState() {
    if (!state.vehicle) state.vehicle = defaultRigid();
    if (!state.vehicle.body) state.vehicle.body = {};
    state.vehicle.name = document.getElementById("ed-name").value || "Custom";
    const maxSteer = +document.getElementById("ed-maxsteer").value || 42;
    for (const a of state.vehicle.axles || []) {
      if (a.is_steering) a.max_steer_angle_deg = maxSteer;
    }
    const width = +document.getElementById("ed-width").value || 2.5;
    const front = +document.getElementById("ed-front").value;
    const rear = +document.getElementById("ed-rear").value;
    const lengthIn = +document.getElementById("ed-length")?.value;
    const i = selectedIndex();
    if (state.vehicle.body_segments && state.vehicle.body_segments.length) {
      const s = state.vehicle.body_segments[i] || state.vehicle.body_segments[0];
      const old = sta(s);
      s.width = width;
      let newFront = isFinite(front) ? front : old.front;
      let newRear = isFinite(rear) ? rear : old.rear;
      let lengthDriven = false;
      if (isFinite(lengthIn) && lengthIn >= 0.3) {
        const typedLen = Math.round(lengthIn * 20) / 20;
        const curLen = Math.round((old.front - old.rear) * 20) / 20;
        if (Math.abs(typedLen - curLen) > 1e-6) {
          newFront = old.front;
          newRear = old.front - typedLen;
          lengthDriven = true;
        }
      }
      s.front_longitudinal = newFront;
      s.rear_longitudinal = newRear;
      const now = sta(s);
      const dRear = now.rear - old.rear;
      if (Math.abs(dRear) > 1e-9) shiftTrailing(old.rear, dRear, i);
      if (lengthDriven) {
        document.getElementById("ed-front").value = now.front.toFixed(2);
        document.getElementById("ed-rear").value = now.rear.toFixed(2);
        console.log("length", i, old.front - old.rear, "→", now.front - now.rear);
      } else {
        const lenEl2 = document.getElementById("ed-length");
        if (lenEl2) lenEl2.value = (now.front - now.rear).toFixed(2);
      }
    } else if (state.vehicle.front_body && state.vehicle.rear_body) {
      const s = i === 0 ? state.vehicle.front_body : state.vehicle.rear_body;
      s.width = width;
      s.front_longitudinal = isFinite(front) ? front : s.front_longitudinal;
      s.rear_longitudinal = isFinite(rear) ? rear : s.rear_longitudinal;
    } else if (document.getElementById("ed-artic-on").checked) {
      const p = +document.getElementById("ed-artic").value;
      state.vehicle.articulation_positions_m = [isFinite(p) ? p : -3.8];
      const art = state.vehicle.articulation_positions_m[0];
      state.vehicle.body.width = width;
      state.vehicle.body.front_overhang = isFinite(front) ? front : 1.2;
      state.vehicle.body.rear_overhang = isFinite(rear) ? rear : 2.0;
      const rearmost = Math.min(
        ...state.vehicle.axles.map((a) => a.longitudinal_pos),
        art - state.vehicle.body.rear_overhang
      );
      state.vehicle.front_body = {
        width,
        front_longitudinal: state.vehicle.body.front_overhang,
        rear_longitudinal: art,
      };
      state.vehicle.rear_body = {
        width,
        front_longitudinal: art,
        rear_longitudinal: rearmost - 0.5,
      };
    } else {
      state.vehicle.articulation_positions_m = [];
      delete state.vehicle.front_body;
      delete state.vehicle.rear_body;
      state.vehicle.body.width = width;
      state.vehicle.body.front_overhang = isFinite(front) ? front : 1.2;
      state.vehicle.body.rear_overhang = isFinite(rear) ? Math.abs(rear) : 2.0;
    }
    const jsel = document.getElementById("ed-joint-type");
    if (jsel && i > 0) {
      if (!state.vehicle.joints) state.vehicle.joints = [];
      while (state.vehicle.joints.length < i) {
        const arts = state.vehicle.articulation_positions_m || [];
        state.vehicle.joints.push({
          longitudinal_pos: arts[state.vehicle.joints.length] ?? 0,
          type: "hinge",
        });
      }
      const j = state.vehicle.joints[i - 1];
      if (j) j.type = jsel.value || "hinge";
    }
    const spEl = document.getElementById("ed-self-propelled");
    if (spEl && state.vehicle.body_segments && state.vehicle.body_segments[i]) {
      const s = state.vehicle.body_segments[i];
      if (s.role === "linkage") {
        delete s.self_propelled;
      } else {
        s.self_propelled = !!spEl.checked;
      }
    }
  }

  function renderAxleList() {
    const list = document.getElementById("ed-axle-list");
    if (!list || !state.vehicle) return;
    list.innerHTML = "";
    (state.vehicle.axles || []).forEach((a, i) => {
      const row = document.createElement("div");
      row.className = "axle-row";
      row.innerHTML = `
        <span>${a.is_steering ? '<span class="tag-steer">STEER</span> ' : ""}x=
          <input type="number" step="0.05" data-i="${i}" data-f="pos" value="${a.longitudinal_pos.toFixed(2)}" ${a.is_steering && a.longitudinal_pos === 0 ? "title='Primary steer at 0'" : ""} />
        </span>
        <span>track
          <input type="number" step="0.05" data-i="${i}" data-f="track" value="${a.track_width}" />
        </span>
        <button type="button" class="x" data-del="${i}" title="Remove">×</button>
      `;
      list.appendChild(row);
    });
    list.querySelectorAll("input").forEach((inp) => {
      inp.addEventListener("change", () => {
        const i = +inp.dataset.i;
        const f = inp.dataset.f;
        const a = state.vehicle.axles[i];
        if (!a) return;
        if (f === "pos") {
          let v = +inp.value;
          if (a.is_steering && Math.abs(state.vehicle.axles[0]?.longitudinal_pos) < 1e-9 && i === 0) {
            // keep primary at 0 if first steer
          }
          a.longitudinal_pos = v;
        }
        if (f === "track") a.track_width = Math.max(0.5, +inp.value);
        markDirty();
        draw();
      });
    });
    list.querySelectorAll("button[data-del]").forEach((btn) => {
      btn.addEventListener("click", () => {
        const i = +btn.dataset.del;
        if (state.vehicle.axles.length <= 1) return;
        state.vehicle.axles.splice(i, 1);
        state.vehicle.axles.forEach((a, j) => (a.index = j));
        renderAxleList();
        draw();
        markDirty();
      });
    });
  }

  function segmentBoxes() {
    const segs = state.vehicle.body_segments;
    if (segs && segs.length) {
      return segs.map((s, i) => {
        const fl = s.front_longitudinal ?? s.front_overhang ?? 0;
        const rl = s.rear_longitudinal ?? -(s.rear_overhang ?? 0);
        return {
          xFront: Math.max(fl, rl),
          xRear: Math.min(fl, rl),
          width: s.width || 2.5,
          segment: i,
        };
      });
    }
    if (state.vehicle.front_body && state.vehicle.rear_body) {
      const fb = state.vehicle.front_body;
      const rb = state.vehicle.rear_body;
      return [
        {
          xFront: fb.front_longitudinal ?? fb.front_overhang ?? 1.2,
          xRear: fb.rear_longitudinal ?? 0,
          width: fb.width || 2.5,
          segment: 0,
        },
        {
          xFront: rb.front_longitudinal ?? 0,
          xRear: rb.rear_longitudinal ?? -(rb.rear_overhang ?? 2),
          width: rb.width || 2.5,
          segment: 1,
        },
      ];
    }
    const e = bodyExtents();
    return [{ xFront: e.xFront, xRear: e.xRear, width: e.width, segment: 0 }];
  }

  function bodyExtents() {
    const b = body();
    const front = b.front_overhang ?? 1.2;
    const rear = b.rear_overhang ?? 2.0;
    const boxes = [];
    const segs = state.vehicle.body_segments;
    if (segs && segs.length) {
      for (const s of segs) {
        const fl = s.front_longitudinal ?? s.front_overhang ?? front;
        const rl = s.rear_longitudinal ?? -(s.rear_overhang ?? rear);
        boxes.push({ xFront: Math.max(fl, rl), xRear: Math.min(fl, rl), width: s.width || 2.5 });
      }
    } else if (state.vehicle.front_body && state.vehicle.rear_body) {
      const fl = state.vehicle.front_body.front_longitudinal ?? front;
      const rr = state.vehicle.rear_body.rear_longitudinal ?? -rear;
      boxes.push({
        xFront: fl,
        xRear: rr,
        width: Math.max(state.vehicle.front_body.width || 2.5, state.vehicle.rear_body.width || 2.5),
      });
    }
    if (boxes.length) {
      return {
        xFront: Math.max(...boxes.map((x) => x.xFront)),
        xRear: Math.min(...boxes.map((x) => x.xRear)),
        width: Math.max(...boxes.map((x) => x.width)),
      };
    }
    return { xFront: front, xRear: -rear, width: b.width || 2.5 };
  }

  function jointTypeAt(i) {
    const j = (state.vehicle.joints || [])[i];
    return (j && j.type) || "hinge";
  }

  function jointBendDeg(jointIndex) {
    if (!state.articPose) return 0;
    if (jointTypeAt(jointIndex) === "rigid") return 0;
    let k = 0;
    for (let i = 0; i < jointIndex; i++) {
      if (jointTypeAt(i) !== "rigid") k++;
    }
    return (k % 2 === 0 ? 1 : -1) * ARTIC_PREVIEW_DEG;
  }

  function segForLong(x) {
    const segs = state.vehicle.body_segments || [];
    const hits = [];
    segs.forEach((s, i) => {
      const stn = sta(s);
      const lo = Math.min(stn.front, stn.rear);
      const hi = Math.max(stn.front, stn.rear);
      if (x >= lo - 1e-6 && x <= hi + 1e-6) hits.push(i);
    });
    if (hits.length) {
      const decks = hits.filter((i) => {
        const role = segs[i] && segs[i].role;
        return role !== "linkage" && role !== "rigid_body";
      });
      const use = decks.length ? decks : hits;
      return use[use.length - 1];
    }
    const arts = state.vehicle.articulation_positions_m || [];
    for (let k = 0; k < arts.length; k++) {
      if (x > arts[k] + 1e-9) return k;
    }
    return arts.length;
  }

  function segmentPoses() {
    const arts = state.vehicle.articulation_positions_m || [];
    const n = Math.max(1, (state.vehicle.body_segments || []).length, arts.length + 1);
    const poses = [{ x: 0, y: 0, h: 0, origin: 0 }];
    for (let i = 0; i < Math.max(arts.length, n - 1); i++) {
      const parent = poses[i] || poses[poses.length - 1];
      const hitch = arts[i] != null ? arts[i] : parent.origin - 3;
      const parentOrigin = parent.origin;
      const localX = hitch - parentOrigin;
      const c = Math.cos(parent.h);
      const s = Math.sin(parent.h);
      const hx = parent.x + localX * c;
      const hy = parent.y + localX * s;
      const dh = (jointBendDeg(i) * Math.PI) / 180;
      poses.push({ x: hx, y: hy, h: parent.h + dh, origin: hitch });
    }
    state.poses = poses;
    return poses;
  }

  function posePoint(poses, seg, vx, vy) {
    const p = poses[seg] || poses[0];
    const lx = vx - p.origin;
    const ly = vy;
    const c = Math.cos(p.h);
    const s = Math.sin(p.h);
    return [p.x + lx * c - ly * s, p.y + lx * s + ly * c];
  }

  function worldToLong(wx, wy, seg) {
    const poses = state.poses || segmentPoses();
    const p = poses[seg] || poses[0];
    const dx = wx - p.x;
    const dy = wy - p.y;
    const c = Math.cos(p.h);
    const s = Math.sin(p.h);
    return p.origin + dx * c + dy * s;
  }

  function worldToLat(wx, wy, seg) {
    const poses = state.poses || segmentPoses();
    const p = poses[seg] || poses[0];
    const dx = wx - p.x;
    const dy = wy - p.y;
    const c = Math.cos(p.h);
    const s = Math.sin(p.h);
    return -dx * s + dy * c;
  }

  function axleSteerRad(a) {
    if (!a.is_steering) return 0;
    const arts = state.vehicle.articulation_positions_m || [];
    if (!state.articPose || !arts.length) return 0;
    const max = ((a.max_steer_angle_deg || 42) * Math.PI) / 180;
    const gid =
      a.steering_group != null
        ? a.steering_group
        : a.steering_group_id != null
          ? a.steering_group_id
          : 0;
    const g = (state.vehicle.steering_groups || []).find((x) => Number(x.id) === Number(gid));
    const role = (g && g.role) || (gid === 0 ? "primary" : "subordinate");
    let s = (-ARTIC_PREVIEW_DEG * Math.PI) / 180;
    if (role === "path") {
      const poses = state.poses || segmentPoses();
      const si = segForLong(a.longitudinal_pos);
      const h = (poses[si] || poses[0]).h;
      const onSeg = (state.vehicle.axles || []).filter((x) => segForLong(x.longitudinal_pos) === si);
      const mid =
        onSeg.reduce((acc, x) => acc + x.longitudinal_pos, 0) / Math.max(1, onSeg.length);
      // Front group turns toward the target line; rear group opposite (counter-steer).
      s = a.longitudinal_pos >= mid - 1e-6 ? -h : h;
    } else if (g && g.inverse) {
      s = -s;
    }
    if (s > max) s = max;
    if (s < -max) s = -max;
    return s;
  }

  function collectPoints() {
    const poses = segmentPoses();
    const pts = [];
    segmentBoxes().forEach((box, i) => {
      const w2 = box.width / 2;
      pts.push(posePoint(poses, i, box.xRear, -w2));
      pts.push(posePoint(poses, i, box.xFront, -w2));
      pts.push(posePoint(poses, i, box.xFront, w2));
      pts.push(posePoint(poses, i, box.xRear, w2));
    });
    for (const a of state.vehicle.axles || []) {
      const si = segForLong(a.longitudinal_pos);
      pts.push(posePoint(poses, si, a.longitudinal_pos, a.track_width / 2));
      pts.push(posePoint(poses, si, a.longitudinal_pos, -a.track_width / 2));
    }
    for (const [i, art] of (state.vehicle.articulation_positions_m || []).entries()) {
      pts.push(posePoint(poses, i + 1, art, 0));
    }
    return pts;
  }

  function hitTest(worldX, worldY) {
    if (!state.view || !state.vehicle) return null;
    const thr = 12 / state.view.scale; // ~12 px
    const boxes = segmentBoxes();
    const poses = state.poses || segmentPoses();
    const selI = selectedIndex();
    const sel = boxes[selI] || boxes[0];

    function near(px, py) {
      return Math.hypot(worldX - px, worldY - py) < thr;
    }

    for (let i = 0; i < state.vehicle.axles.length; i++) {
      const a = state.vehicle.axles[i];
      const si = segForLong(a.longitudinal_pos);
      const [cx, cy] = posePoint(poses, si, a.longitudinal_pos, 0);
      if (near(cx, cy) || Math.hypot(worldX - cx, worldY - cy) < Math.max(thr, a.track_width / 2)) {
        const lat = Math.abs(worldToLat(worldX, worldY, si));
        const along = Math.abs(worldToLong(worldX, worldY, si) - a.longitudinal_pos);
        if (along < thr && lat < a.track_width / 2 + thr) return { type: "axle", index: i };
      }
    }

    for (let i = 0; i < (state.vehicle.articulation_positions_m || []).length; i++) {
      if (isHiddenLinkageFarEnd(i)) continue;
      const ax = state.vehicle.articulation_positions_m[i];
      const [px, py] = posePoint(poses, i + 1, ax, 0);
      if (near(px, py)) return { type: "artic", index: i };
    }

    if (sel) {
      const w2 = sel.width / 2;
      const midX = (sel.xFront + sel.xRear) / 2;
      const [w1x, w1y] = posePoint(poses, selI, midX, w2);
      const [w2x, w2y] = posePoint(poses, selI, midX, -w2);
      const [fx, fy] = posePoint(poses, selI, sel.xFront, 0);
      const [rx, ry] = posePoint(poses, selI, sel.xRear, 0);
      if (near(w1x, w1y)) return { type: "width", sign: 1 };
      if (near(w2x, w2y)) return { type: "width", sign: -1 };
      if (near(fx, fy)) return { type: "front" };
      if (near(rx, ry)) return { type: "rear" };
    }

    for (let i = boxes.length - 1; i >= 0; i--) {
      const box = boxes[i];
      const w2 = box.width / 2;
      const corners = [
        posePoint(poses, i, box.xRear, -w2),
        posePoint(poses, i, box.xFront, -w2),
        posePoint(poses, i, box.xFront, w2),
        posePoint(poses, i, box.xRear, w2),
      ];
      let minX = Infinity, minY = Infinity, maxX = -Infinity, maxY = -Infinity;
      for (const [x, y] of corners) {
        if (x < minX) minX = x;
        if (y < minY) minY = y;
        if (x > maxX) maxX = x;
        if (y > maxY) maxY = y;
      }
      if (worldX >= minX - thr && worldX <= maxX + thr && worldY >= minY - thr && worldY <= maxY + thr) {
        return { type: "segment", index: i };
      }
    }

    return null;
  }

  function applyViewMode() {
    const planWrap = document.getElementById("ed-plan-wrap");
    const profWrap = document.getElementById("ed-profile-wrap");
    const mode = state.viewMode || "both";
    if (planWrap) planWrap.hidden = mode === "profile";
    if (profWrap) profWrap.hidden = mode === "plan";
    document.querySelectorAll(".view-btn").forEach((btn) => {
      btn.classList.toggle("active", btn.dataset.view === mode);
    });
  }

  function segmentLabel(i, n) {
    const segs = state.vehicle.body_segments || [];
    const role = segs[i] && segs[i].role;
    let label;
    if (role === "linkage") label = "Linkage";
    else if (role === "rigid_body") {
      const w = Number(segs[i] && segs[i].width) || 0;
      label = w >= 5.0 ? "Beam / load" : "Rigid body";
    } else {
      const joints = state.vehicle.joints || [];
      if (n <= 1) label = "Body";
      else if (i === 0) label = "Prime mover / tractor";
      else {
        const prev = joints[i - 1];
        const jtype = (prev && prev.type) || "hinge";
        if (n === 2) label = jtype === "rigid" ? "Rigid trailer / beam" : "Trailer";
        else if (i === 1 && n >= 3) {
          label = jtype === "rigid" ? "Beam / load" : "Dolly / lead trailer";
        } else if (i === n - 1) {
          label = jtype === "rigid" ? "Rear bogie (rigid to beam)" : "Rear trailer / bogie";
        } else {
          label = "Body " + (i + 1);
        }
      }
    }
    if (segs[i] && segs[i].self_propelled) label += " · SP";
    return label;
  }

  function hitchColor(index) {
    const j = (state.vehicle.joints || [])[index];
    if (j && j.type === "rigid") return "#3ecf8e";
    if (j && j.type === "link") return "#7c5cff";
    if (j && j.type === "turntable") return "#3d9cf0";
    return "#e6b450";
  }

  function isHiddenLinkageFarEnd(jointIndex) {
    const segs = state.vehicle.body_segments || [];
    const seg = segs[jointIndex];
    return !!(seg && seg.role === "linkage");
  }

  function toggleLinkageRigid(segIndex) {
    const segs = state.vehicle.body_segments || [];
    const seg = segs[segIndex];
    const joints = state.vehicle.joints || [];
    let ji = -1;
    if (seg && seg.role === "linkage") {
      ji = segIndex - 1; // hitch at the front end
    } else if (segs[segIndex + 1] && segs[segIndex + 1].role === "linkage") {
      ji = segIndex; // hitch of the following linkage
    }
    if (ji < 0 || !joints[ji]) return false;
    const j = joints[ji];
    j.type = j.type === "rigid" ? "hinge" : "rigid";
    syncJointsFromArray();
    syncFormFromState();
    draw();
    markDirty();
    setStatus(
      j.type === "rigid"
        ? "Linkage locked rigid"
        : "Linkage free to rotate (double-click to lock)",
      true
    );
    return true;
  }

  function legendItem(cls, color, label) {
    return `<span class="legend-item"><span class="legend-swatch ${cls || ""}" style="color:${color};background:${color}33;border-color:${color}"></span>${label}</span>`;
  }

  function updateLegend() {
    const grid = document.getElementById("ed-legend-grid");
    if (!grid || !state.vehicle) return;
    const pal = ["#3d9cf0", "#7c5cff", "#3ecf8e", "#e6b450"];
    const boxes = segmentBoxes();
    const n = boxes.length;
    const parts = [];
    const sel = selectedIndex();
    boxes.forEach((box, i) => {
      const col = pal[i % pal.length];
      parts.push(
        `<span class="legend-item pick${i === sel ? " active" : ""}" data-seg="${i}"><span class="legend-swatch" style="color:${col};background:${col}33;border-color:${col}"></span>${segmentLabel(i, n)}</span>`
      );
    });
    parts.push(legendItem("line", "#3d9cf0", "Steering axle"));
    parts.push(legendItem("line", "#e7eef5", "Fixed axle"));
    parts.push(legendItem("circle", "#5b6b7a", "Wheel"));
    if ((state.vehicle.articulation_positions_m || []).length) {
      const types = (state.vehicle.joints || []).map((j) => j.type);
      const hasRigid = types.includes("rigid");
      const hasHinge = types.length === 0 || types.includes("hinge") || types.includes("link");
      if (hasHinge) parts.push(`<span class="legend-item"><span class="legend-swatch diamond"></span>Hinge / hitch</span>`);
      if (hasRigid) parts.push(`<span class="legend-item"><span class="legend-swatch diamond" style="background:#3ecf8e;border-color:#3ecf8e"></span>Rigid joint</span>`);
      if (types.includes("link")) parts.push(`<span class="legend-item"><span class="legend-swatch diamond" style="background:#7c5cff;border-color:#7c5cff"></span>Link / beam rod</span>`);
      if (types.includes("turntable")) parts.push(`<span class="legend-item"><span class="legend-swatch diamond" style="background:#3d9cf0;border-color:#3d9cf0"></span>Turntable (beam pin)</span>`);
    }
    parts.push(legendItem("circle", "#3ecf8e", "Front handle"));
    parts.push(legendItem("circle", "#f07178", "Rear handle"));
    parts.push(legendItem("circle", "#7c5cff", "Width handle"));
    parts.push(`<span class="legend-item"><span class="legend-swatch dash"></span>Centreline</span>`);
    parts.push(legendItem("line", "#8b9aab", "Ground (profile)"));
    parts.push(legendItem("line", "rgba(231,238,245,0.8)", "Axle height"));
    parts.push(legendItem("circle", "#ffffff", "Profile vertex (drag)"));
    if ((state.vehicle.body_segments || []).some((s) => s.role === "linkage")) {
      parts.push(
        `<span class="legend-item"><span class="legend-swatch circle" style="background:#e6b450;border-color:#e6b450"></span>Linkage hitch (dbl-click to lock)</span>`
      );
    }
    if ((state.vehicle.body_segments || []).some((s) => s.self_propelled)) {
      parts.push(
        `<span class="legend-item"><span class="legend-swatch" style="background:#e6b450;border-color:#e6b450"></span>Self propelled (SP) — crabs off the beam line</span>`
      );
    }
    grid.innerHTML = parts.join("");
    grid.querySelectorAll("[data-seg]").forEach((el) => {
      el.addEventListener("click", () => selectSegment(+el.dataset.seg));
    });
  }

  function draw() {
    if (!state.vehicle) return;
    applyViewMode();
    drawPlan();
    drawProfile();
    updateLegend();
  }

  function drawPlan() {
    const c = canvas();
    if (!c || !state.vehicle) return;
    if (state.viewMode === "profile") return;
    const ctx = c.getContext("2d");
    const w = c.width;
    const h = c.height;
    const pts = collectPoints();
    // padding in metres via fit
    state.view = window.GeoCanvas.fit(pts, w, h, 40);
    const view = state.view;

    ctx.fillStyle = "#0a0e12";
    ctx.fillRect(0, 0, w, h);

    // Grid
    ctx.strokeStyle = "rgba(255,255,255,0.04)";
    ctx.lineWidth = 1;
    const step = 1; // 1 m
    for (let x = Math.floor(view.minX) - 1; x <= view.maxX + 1; x += step) {
      const [sx0, sy0] = view.toScreen(x, view.minY);
      const [sx1, sy1] = view.toScreen(x, view.maxY);
      ctx.beginPath();
      ctx.moveTo(sx0, sy0);
      ctx.lineTo(sx1, sy1);
      ctx.stroke();
    }
    for (let y = Math.floor(view.minY) - 1; y <= view.maxY + 1; y += step) {
      const [sx0, sy0] = view.toScreen(view.minX, y);
      const [sx1, sy1] = view.toScreen(view.maxX, y);
      ctx.beginPath();
      ctx.moveTo(sx0, sy0);
      ctx.lineTo(sx1, sy1);
      ctx.stroke();
    }

    const poses = segmentPoses();
    const pal = ["#3d9cf0", "#7c5cff", "#3ecf8e", "#e6b450"];
    const boxes = segmentBoxes();
    const sel = selectedIndex();
    const e = bodyExtents();
    const w2 = e.width / 2;

    function poly(pts) {
      ctx.beginPath();
      pts.forEach((p, j) => {
        const [sx, sy] = view.toScreen(p[0], p[1]);
        if (j === 0) ctx.moveTo(sx, sy);
        else ctx.lineTo(sx, sy);
      });
      ctx.closePath();
    }

    // Posed centreline through each body
    {
      ctx.strokeStyle = "rgba(62, 207, 142, 0.45)";
      ctx.setLineDash([6, 4]);
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      let started = false;
      boxes.forEach((box, i) => {
        const a = posePoint(poses, i, box.xFront, 0);
        const bpt = posePoint(poses, i, box.xRear, 0);
        const [sx0, sy0] = view.toScreen(a[0], a[1]);
        const [sx1, sy1] = view.toScreen(bpt[0], bpt[1]);
        if (!started) {
          ctx.moveTo(sx0, sy0);
          started = true;
        } else ctx.lineTo(sx0, sy0);
        ctx.lineTo(sx1, sy1);
      });
      ctx.stroke();
      ctx.setLineDash([]);
    }

    boxes.forEach((box, i) => {
      const hw = box.width / 2;
      const corners = [
        posePoint(poses, i, box.xRear, -hw),
        posePoint(poses, i, box.xFront, -hw),
        posePoint(poses, i, box.xFront, hw),
        posePoint(poses, i, box.xRear, hw),
      ];
      poly(corners);
      ctx.fillStyle = pal[i % pal.length] + (i === sel ? "55" : "2e");
      ctx.fill();
      ctx.strokeStyle = i === sel ? "#ffffff" : pal[i % pal.length];
      ctx.lineWidth = i === sel ? 3 : 2;
      ctx.stroke();
    });

    if (!state.vehicle.articulation_positions_m?.length && boxes.length <= 1) {
      const cabRear = e.xFront - Math.min(2.2, (e.xFront - e.xRear) * 0.35);
      poly([
        posePoint(poses, 0, cabRear, -w2),
        posePoint(poses, 0, e.xFront, -w2),
        posePoint(poses, 0, e.xFront, w2),
        posePoint(poses, 0, cabRear, w2),
      ]);
      ctx.fillStyle = "rgba(124, 92, 255, 0.15)";
      ctx.fill();
    }

    for (const a of state.vehicle.axles) {
      const si = segForLong(a.longitudinal_pos);
      const p = poses[si] || poses[0];
      const steer = axleSteerRad(a);
      const [cxw, cyw] = posePoint(poses, si, a.longitudinal_pos, 0);
      const [lxw, lyw] = posePoint(poses, si, a.longitudinal_pos, a.track_width / 2);
      const [rxw, ryw] = posePoint(poses, si, a.longitudinal_pos, -a.track_width / 2);
      ctx.strokeStyle = a.is_steering ? "#3d9cf0" : "#e7eef5";
      ctx.lineWidth = 3;
      ctx.beginPath();
      const [lsx, lsy] = view.toScreen(lxw, lyw);
      const [rsx, rsy] = view.toScreen(rxw, ryw);
      ctx.moveTo(lsx, lsy);
      ctx.lineTo(rsx, rsy);
      ctx.stroke();
      const tyre = Math.max(0.25, a.tyre_width || 0.35);
      const L = tyre * 1.15;
      const T = tyre * 0.55;
      const ang = p.h + steer;
      const c = Math.cos(ang);
      const s = Math.sin(ang);
      for (const [wx, wy] of [
        [lxw, lyw],
        [rxw, ryw],
      ]) {
        const corners = [
          [-L, -T],
          [L, -T],
          [L, T],
          [-L, T],
        ].map(([lx, ly]) => [wx + lx * c - ly * s, wy + lx * s + ly * c]);
        poly(corners);
        ctx.fillStyle = a.is_steering ? "#3d9cf0" : "#8b9aab";
        ctx.fill();
        ctx.strokeStyle = a.is_steering ? "#1d6fb8" : "#5b6b7a";
        ctx.lineWidth = 1;
        ctx.stroke();
      }
      const [cx, cy] = view.toScreen(cxw, cyw);
      ctx.beginPath();
      ctx.arc(cx, cy, 7, 0, Math.PI * 2);
      ctx.fillStyle = a.is_steering ? "#3d9cf0" : "#e7eef5";
      ctx.fill();
      ctx.strokeStyle = "#0a0e12";
      ctx.lineWidth = 2;
      ctx.stroke();
    }

    for (const [i, art] of (state.vehicle.articulation_positions_m || []).entries()) {
      if (isHiddenLinkageFarEnd(i)) continue;
      const [wx, wy] = posePoint(poses, i + 1, art, 0);
      const [sx, sy] = view.toScreen(wx, wy);
      ctx.fillStyle = hitchColor(i);
      ctx.beginPath();
      ctx.moveTo(sx, sy - 9);
      ctx.lineTo(sx + 9, sy);
      ctx.lineTo(sx, sy + 9);
      ctx.lineTo(sx - 9, sy);
      ctx.closePath();
      ctx.fill();
      const bend = jointBendDeg(i);
      if (bend) {
        ctx.fillStyle = "#e7eef5";
        ctx.font = "11px sans-serif";
        ctx.fillText((bend > 0 ? "+" : "") + bend + "°", sx + 12, sy - 8);
      }
    }

    function handleXY(x, y, color, seg) {
      const [wx, wy] = posePoint(poses, seg, x, y);
      const [sx, sy] = view.toScreen(wx, wy);
      ctx.beginPath();
      ctx.arc(sx, sy, 6, 0, Math.PI * 2);
      ctx.fillStyle = color;
      ctx.fill();
      ctx.strokeStyle = "#fff";
      ctx.lineWidth = 1.5;
      ctx.stroke();
    }
    const selBox = boxes[sel] || e;
    const sw2 = (selBox.width || w2 * 2) / 2;
    (state.vehicle.body_segments || []).forEach((seg, i) => {
      if (seg.role !== "linkage") return;
      const box = boxes[i];
      if (!box) return;
      const hitchX = (seg.hitch_end || "front") === "rear" ? box.xRear : box.xFront;
      const [hxw, hyw] = posePoint(poses, i, hitchX, 0);
      const [hx, hy] = view.toScreen(hxw, hyw);
      const col = hitchColor(i - 1);
      ctx.beginPath();
      ctx.arc(hx, hy, 11, 0, Math.PI * 2);
      ctx.fillStyle = col;
      ctx.fill();
      ctx.strokeStyle = "#0a0e12";
      ctx.lineWidth = 2;
      ctx.stroke();
      ctx.beginPath();
      ctx.arc(hx, hy, 4, 0, Math.PI * 2);
      ctx.fillStyle = "#0a0e12";
      ctx.fill();
    });

    handleXY(selBox.xFront, 0, "#3ecf8e", sel);
    handleXY(selBox.xRear, 0, "#f07178", sel);
    handleXY((selBox.xFront + selBox.xRear) / 2, sw2, "#7c5cff", sel);
    handleXY((selBox.xFront + selBox.xRear) / 2, -sw2, "#7c5cff", sel);

    if (state.articPose && (state.vehicle.articulation_positions_m || []).length) {
      ctx.fillStyle = "rgba(231,238,245,0.8)";
      ctx.font = "12px sans-serif";
      ctx.fillText("Articulated pose  ±15°  ·  steer turning back", 14, h - 12);
    }

    // Origin cross
    {
      const [ox, oy] = view.toScreen(0, 0);
      ctx.strokeStyle = "rgba(62,207,142,0.8)";
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(ox - 10, oy);
      ctx.lineTo(ox + 10, oy);
      ctx.moveTo(ox, oy - 10);
      ctx.lineTo(ox, oy + 10);
      ctx.stroke();
    }

    // Dims
    const dims = document.getElementById("ed-dims");
    if (dims) {
      const len = e.xFront - e.xRear;
      const wb =
        state.vehicle.axles.length >= 2
          ? Math.abs(
              Math.max(...state.vehicle.axles.map((a) => a.longitudinal_pos)) -
                Math.min(...state.vehicle.axles.map((a) => a.longitudinal_pos))
            )
          : 0;
      const vp = state.vehicle.vertical || {};
      const h = vp.body_height_m || 2.8;
      dims.textContent = `Length ≈ ${len.toFixed(2)} m · Width ${e.width.toFixed(
        2
      )} m · Height ≈ ${Number(h).toFixed(2)} m · Wheelbase span ${wb.toFixed(2)} m · ${boxes.length} body segment${boxes.length === 1 ? "" : "s"}`;
    }
  }

  function axleHeight() {
    return Number((state.vehicle.vertical || {}).wheel_radius_m) || 0.45;
  }

  function roofHeight() {
    return Number((state.vehicle.vertical || {}).body_height_m) || 2.8;
  }

  function defaultProfilePoly(box, i) {
    const R = axleHeight();
    const segs = state.vehicle.body_segments || [];
    const isLink = segs[i] && segs[i].role === "linkage";
    if (isLink) {
      return [
        [box.xRear, R - 0.12],
        [box.xFront, R - 0.12],
        [box.xFront, R + 0.12],
        [box.xRear, R + 0.12],
      ];
    }
    const zBot = R; // sit on the axle line
    let zTop = roofHeight();
    if (i === 0) zTop = Math.max(zBot + 1.6, Math.min(zTop, 3.15));
    else if (box.width >= 4.5) zTop = Math.max(zTop, 3.2);
    if (zTop <= zBot + 0.4) zTop = zBot + 2.2;
    return [
      [box.xRear, zBot],
      [box.xFront, zBot],
      [box.xFront, zTop],
      [box.xRear, zTop],
    ];
  }

  function profilePolyFor(i) {
    const boxes = segmentBoxes();
    const box = boxes[i];
    if (!box) return [];
    const segs = state.vehicle.body_segments || [];
    const poly = segs[i] && segs[i].profile_polygon;
    if (poly && poly.length >= 3) {
      return poly.map((p) => [Number(p[0]), Number(p[1])]);
    }
    const s = i === 0 ? state.vehicle.body : null;
    if (s && s.profile_polygon && s.profile_polygon.length >= 3 && segs.length <= 1) {
      return s.profile_polygon.map((p) => [Number(p[0]), Number(p[1])]);
    }
    return defaultProfilePoly(box, i);
  }

  function ensureProfilePoly(i) {
    ensureBodySegments();
    const segs = state.vehicle.body_segments;
    if (!segs[i]) return [];
    if (!segs[i].profile_polygon || segs[i].profile_polygon.length < 3) {
      segs[i].profile_polygon = defaultProfilePoly(segmentBoxes()[i], i);
    }
    return segs[i].profile_polygon;
  }

  function profileHitTest(wx, wz) {
    if (!state.profileView || !state.vehicle) return null;
    const scale = Math.max(state.profileView.scale, state.profileView.scaleZ || state.profileView.scale);
    const thr = 12 / scale;
    const sel = selectedIndex();
    const poly = profilePolyFor(sel);
    for (let v = 0; v < poly.length; v++) {
      if (Math.hypot(wx - poly[v][0], wz - poly[v][1]) < thr) {
        return { type: "pvert", seg: sel, vertex: v };
      }
    }
    const boxes = segmentBoxes();
    for (let i = boxes.length - 1; i >= 0; i--) {
      const p = profilePolyFor(i);
      if (pointInPoly(wx, wz, p) || (wx >= boxes[i].xRear && wx <= boxes[i].xFront && wz >= 0)) {
        // prefer body interior
        if (pointInPoly(wx, wz, p)) return { type: "segment", index: i };
      }
    }
    for (let i = boxes.length - 1; i >= 0; i--) {
      const box = boxes[i];
      if (wx >= box.xRear && wx <= box.xFront) return { type: "segment", index: i };
    }
    return null;
  }

  function pointInPoly(x, z, poly) {
    if (!poly || poly.length < 3) return false;
    let inside = false;
    for (let i = 0, j = poly.length - 1; i < poly.length; j = i++) {
      const xi = poly[i][0], zi = poly[i][1];
      const xj = poly[j][0], zj = poly[j][1];
      const hit = zi > z !== zj > z && x < ((xj - xi) * (z - zi)) / (zj - zi + 1e-12) + xi;
      if (hit) inside = !inside;
    }
    return inside;
  }

  function insertProfileVertex(segIndex, wx, wz) {
    const poly = ensureProfilePoly(segIndex);
    if (poly.length < 2) return;
    let best = 0;
    let bestD = Infinity;
    for (let i = 0; i < poly.length; i++) {
      const a = poly[i];
      const b = poly[(i + 1) % poly.length];
      const dx = b[0] - a[0], dz = b[1] - a[1];
      const L2 = dx * dx + dz * dz || 1;
      let t = ((wx - a[0]) * dx + (wz - a[1]) * dz) / L2;
      t = Math.max(0, Math.min(1, t));
      const px = a[0] + t * dx, pz = a[1] + t * dz;
      const d = Math.hypot(wx - px, wz - pz);
      if (d < bestD) {
        bestD = d;
        best = i;
      }
    }
    poly.splice(best + 1, 0, [
      Math.round(wx * 20) / 20,
      Math.round(wz * 20) / 20,
    ]);
  }

  function drawProfile() {
    const c = document.getElementById("ed-profile");
    if (!c || !state.vehicle) return;
    if (state.viewMode === "plan") return;
    const ctx = c.getContext("2d");
    const w = c.width;
    const h = c.height;
    const vp = state.vehicle.vertical || {
      wheel_radius_m: 0.45,
      ground_clearance_m: 0.25,
      body_depth_m: 0.35,
      body_height_m: 2.8,
    };
    const R = Number(vp.wheel_radius_m) || 0.45;
    const height = Number(vp.body_height_m) || 2.8;
    const boxes = segmentBoxes();
    const e = bodyExtents();
    const pad = 36;
    const x0 = e.xRear - 1;
    const x1 = e.xFront + 1;
    let zMin = -0.15;
    let zMax = Math.max(height, R * 2) + 0.45;
    boxes.forEach((_, i) => {
      for (const p of profilePolyFor(i)) {
        zMin = Math.min(zMin, p[1] - 0.1);
        zMax = Math.max(zMax, p[1] + 0.25);
      }
    });
    const z0 = zMin;
    const z1 = zMax;
    const sx = (w - 2 * pad) / Math.max(x1 - x0, 1);
    const sz = (h - 2 * pad) / Math.max(z1 - z0, 0.5);
    const view = {
      scale: sx,
      scaleZ: sz,
      toScreen(x, z) {
        return [pad + (x - x0) * sx, h - pad - (z - z0) * sz];
      },
      toWorld(px, py) {
        return [(px - pad) / sx + x0, z0 + (h - pad - py) / sz];
      },
    };
    state.profileView = view;

    ctx.fillStyle = "#0a0e12";
    ctx.fillRect(0, 0, w, h);

    // Ground
    {
      const [gx0, gy0] = view.toScreen(e.xRear - 2, 0);
      const [gx1, gy1] = view.toScreen(e.xFront + 2, 0);
      ctx.strokeStyle = "#8b9aab";
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(gx0, gy0);
      ctx.lineTo(gx1, gy1);
      ctx.stroke();
      ctx.fillStyle = "rgba(139,154,171,0.12)";
      ctx.fillRect(0, gy0, w, h - gy0);
    }

    const pal = ["#3d9cf0", "#7c5cff", "#3ecf8e", "#e6b450"];
    const sel = selectedIndex();
    // Axle line
    {
      const [ax0, ay0] = view.toScreen(e.xRear - 1, R);
      const [ax1, ay1] = view.toScreen(e.xFront + 1, R);
      ctx.strokeStyle = "rgba(231,238,245,0.25)";
      ctx.setLineDash([4, 4]);
      ctx.beginPath();
      ctx.moveTo(ax0, ay0);
      ctx.lineTo(ax1, ay1);
      ctx.stroke();
      ctx.setLineDash([]);
    }
    boxes.forEach((box, i) => {
      const seg = (state.vehicle.body_segments || [])[i];
      const isLink = seg && seg.role === "linkage";
      const poly = profilePolyFor(i);
      ctx.beginPath();
      poly.forEach((p, j) => {
        const [sx, sy] = view.toScreen(p[0], p[1]);
        if (j === 0) ctx.moveTo(sx, sy);
        else ctx.lineTo(sx, sy);
      });
      ctx.closePath();
      ctx.fillStyle = pal[i % pal.length] + (i === sel ? "88" : "55");
      ctx.fill();
      ctx.strokeStyle = i === sel ? "#ffffff" : pal[i % pal.length];
      ctx.lineWidth = i === sel ? 3 : 2;
      ctx.stroke();
      if (isLink) {
        const hitchX = (seg.hitch_end || "front") === "rear" ? box.xRear : box.xFront;
        const [hx, hy] = view.toScreen(hitchX, R);
        ctx.beginPath();
        ctx.arc(hx, hy, 8, 0, Math.PI * 2);
        ctx.fillStyle = hitchColor(i - 1);
        ctx.fill();
        ctx.strokeStyle = "#0a0e12";
        ctx.lineWidth = 2;
        ctx.stroke();
      }
    });
    // Vertex handles on the selected body
    {
      const poly = profilePolyFor(sel);
      poly.forEach((p) => {
        const [sx, sy] = view.toScreen(p[0], p[1]);
        ctx.beginPath();
        ctx.arc(sx, sy, 6, 0, Math.PI * 2);
        ctx.fillStyle = "#ffffff";
        ctx.fill();
        ctx.strokeStyle = pal[sel % pal.length];
        ctx.lineWidth = 2;
        ctx.stroke();
      });
    }

    // Wheels
    for (const a of state.vehicle.axles || []) {
      const [cx, cy] = view.toScreen(a.longitudinal_pos, R);
      const rad = Math.max(4, R * view.scaleZ);
      ctx.beginPath();
      ctx.arc(cx, cy, rad, 0, Math.PI * 2);
      ctx.fillStyle = a.is_steering ? "#3d9cf0" : "#5b6b7a";
      ctx.fill();
      ctx.strokeStyle = "#e7eef5";
      ctx.lineWidth = 1.5;
      ctx.stroke();
      ctx.beginPath();
      ctx.arc(cx, cy, rad * 0.35, 0, Math.PI * 2);
      ctx.fillStyle = "#0a0e12";
      ctx.fill();
    }

    // Hitch diamonds at wheel-centre height
    for (const [i, art] of (state.vehicle.articulation_positions_m || []).entries()) {
      if (isHiddenLinkageFarEnd(i)) continue;
      const [sx, sy] = view.toScreen(art, R);
      ctx.fillStyle = hitchColor(i);
      ctx.beginPath();
      ctx.moveTo(sx, sy - 8);
      ctx.lineTo(sx + 8, sy);
      ctx.lineTo(sx, sy + 8);
      ctx.lineTo(sx - 8, sy);
      ctx.closePath();
      ctx.fill();
    }

    // Origin
    {
      const [ox, oy] = view.toScreen(0, 0);
      ctx.strokeStyle = "rgba(62,207,142,0.8)";
      ctx.beginPath();
      ctx.moveTo(ox, oy - 8);
      ctx.lineTo(ox, oy + 8);
      ctx.stroke();
    }
  }

  function pointerWorld(evt) {
    const c = canvas();
    const rect = c.getBoundingClientRect();
    const scaleX = c.width / rect.width;
    const scaleY = c.height / rect.height;
    const sx = (evt.clientX - rect.left) * scaleX;
    const sy = (evt.clientY - rect.top) * scaleY;
    return state.view.toWorld(sx, sy);
  }

  function onDown(evt) {
    if (!state.vehicle || !state.view) return;
    const [wx, wy] = pointerWorld(evt);
    const hit = hitTest(wx, wy);
    if (!hit) return;
    evt.preventDefault();
    if (hit.type === "segment") {
      selectSegment(hit.index);
      return;
    }
    state.drag = {
      ...hit,
      start: { x: wx, y: wy },
      orig: JSON.parse(JSON.stringify(state.vehicle)),
    };
    canvas().style.cursor = "grabbing";
  }

  function onMove(evt) {
    const c = canvas();
    if (!state.view) return;
    const [wx, wy] = pointerWorld(evt);
    if (!state.drag) {
      const hit = hitTest(wx, wy);
      c.style.cursor = hit ? "grab" : "crosshair";
      return;
    }
    evt.preventDefault();
    const d = state.drag;
    const b = body();
    if (d.type === "axle") {
      const a = state.vehicle.axles[d.index];
      const si = segForLong(d.orig.axles[d.index].longitudinal_pos);
      const x = Math.round(worldToLong(wx, wy, si) * 20) / 20;
      if (a.is_steering && Math.abs(d.orig.axles[d.index].longitudinal_pos) < 1e-6) {
        a.longitudinal_pos = 0;
      } else {
        a.longitudinal_pos = x;
      }
      renderAxleList();
    } else if (d.type === "front") {
      const si = selectedIndex();
      const x = Math.round(worldToLong(wx, wy, si) * 20) / 20;
      const s = selectedSegmentObj();
      if (s.front_longitudinal != null || state.vehicle.body_segments) {
        s.front_longitudinal = x;
        document.getElementById("ed-front").value = x;
      } else {
        b.front_overhang = Math.max(0.1, x);
        document.getElementById("ed-front").value = b.front_overhang;
      }
      syncLengthField();
    } else if (d.type === "rear") {
      const si = selectedIndex();
      const x = Math.round(worldToLong(wx, wy, si) * 20) / 20;
      const s = selectedSegmentObj();
      if (s.rear_longitudinal != null || state.vehicle.body_segments) {
        const prev = sta(s).rear;
        s.rear_longitudinal = x;
        const now = sta(s).rear;
        if (state.vehicle.body_segments) shiftTrailing(prev, now - prev, si);
        document.getElementById("ed-rear").value = x;
      } else {
        b.rear_overhang = Math.max(0.1, Math.abs(x));
        document.getElementById("ed-rear").value = b.rear_overhang;
      }
      syncLengthField();
    } else if (d.type === "width") {
      const si = selectedIndex();
      const w = Math.max(0.8, Math.round(Math.abs(worldToLat(wx, wy, si)) * 2 * 20) / 20);
      const s = selectedSegmentObj();
      s.width = w;
      if (s === state.vehicle.body) b.width = w;
      document.getElementById("ed-width").value = w;
    } else if (d.type === "artic") {
      const p = Math.round(worldToLong(wx, wy, d.index) * 20) / 20;
      state.vehicle.articulation_positions_m[d.index] = p;
      if (state.vehicle.joints && state.vehicle.joints[d.index]) {
        state.vehicle.joints[d.index].longitudinal_pos = p;
      }
      document.getElementById("ed-artic").value = p;
      readFormIntoState();
    }
    draw();
  }

  function onUp() {
    if (state.drag) {
      state.drag = null;
      readFormIntoState();
      draw();
      markDirty();
      setStatus("Updated — generate turn profiles to verify", true);
    }
  }

  async function loadFromLibrary(id) {
    setStatus("Loading…");
    const res = await fetch("/api/vehicles/" + encodeURIComponent(id));
    if (!res.ok) throw new Error("Load failed");
    const data = await res.json();
    state.outline = data.outline || null;
    state.selectedSegment = 0;
    state.libraryId = data.id || id;
    const skip = { outline: 1, id: 1, file: 1, meta: 1 };
    state.vehicle = {};
    for (const [k, val] of Object.entries(data)) {
      if (!skip[k]) state.vehicle[k] = val;
    }
    if (!state.vehicle.articulation_positions_m) state.vehicle.articulation_positions_m = [];
    if (!state.vehicle.joints) state.vehicle.joints = [];
    // Normalize overhangs from longitudinal if needed
    if (
      state.vehicle.body &&
      state.vehicle.body.front_longitudinal != null &&
      !state.vehicle.body.front_overhang
    ) {
      state.vehicle.body.front_overhang = state.vehicle.body.front_longitudinal;
    }
    if (
      state.vehicle.body &&
      state.vehicle.body.rear_longitudinal != null &&
      !state.vehicle.body.rear_overhang
    ) {
      state.vehicle.body.rear_overhang = Math.abs(state.vehicle.body.rear_longitudinal);
    }
    // For articulated AP-G34 vehicles, synthesize overhangs for drag handles
    if (state.vehicle.front_body && state.vehicle.rear_body) {
      const fl = state.vehicle.front_body.front_longitudinal ?? 1.2;
      const rr = state.vehicle.rear_body.rear_longitudinal ?? -10;
      state.vehicle.body = state.vehicle.body || {};
      state.vehicle.body.width =
        state.vehicle.front_body.width || state.vehicle.body.width || 2.5;
      state.vehicle.body.front_overhang = fl;
      state.vehicle.body.rear_overhang = Math.abs(rr);
    }
    syncFormFromState();
    draw();
    clearDirty();
    setStatus("Loaded " + state.vehicle.name, true);
  }

  function sta(seg) {
    const a = Number(seg.front_longitudinal);
    const b = Number(seg.rear_longitudinal);
    if (!isFinite(a) || !isFinite(b)) {
      return { front: seg.front_overhang ?? 1.2, rear: -(seg.rear_overhang ?? 2) };
    }
    return { front: Math.max(a, b), rear: Math.min(a, b) };
  }

  function syncLengthField() {
    const el = document.getElementById("ed-length");
    const s = selectedSegmentObj();
    if (!el || !s) return;
    const stn = sta(s);
    el.value = (stn.front - stn.rear).toFixed(2);
  }

  function shiftTrailing(oldRear, d, fromSeg) {
    if (!state.vehicle.body_segments || !isFinite(d) || Math.abs(d) < 1e-9) return;
    const segs = state.vehicle.body_segments;
    const next = segs[fromSeg + 1];
    const nextFront = next ? sta(next).front : null;
    const axles = state.vehicle.axles || [];
    const move = axles.filter((a) => segForLong(a.longitudinal_pos) > fromSeg);
    for (const a of move) a.longitudinal_pos += d;
    const curPoly = segs[fromSeg] && segs[fromSeg].profile_polygon;
    if (curPoly) {
      for (const p of curPoly) {
        if (p[0] <= oldRear + 0.08) p[0] += d;
      }
    }
    for (let k = fromSeg + 1; k < segs.length; k++) {
      segs[k].front_longitudinal += d;
      segs[k].rear_longitudinal += d;
      const pp = segs[k].profile_polygon;
      if (pp) for (const p of pp) p[0] += d;
    }
    const joints = state.vehicle.joints || [];
    for (let k = 0; k < joints.length; k++) {
      if (k < fromSeg) continue;
      if (k === fromSeg) {
        const atRear = Math.abs(joints[k].longitudinal_pos - oldRear) <= 0.4;
        const glued = nextFront != null && Math.abs(joints[k].longitudinal_pos - nextFront) <= 0.4;
        if (!atRear && !glued) continue;
      }
      joints[k].longitudinal_pos += d;
    }
    syncJointsFromArray();
    renderAxleList();
    console.log("shiftTrailing seg", fromSeg, "d", d.toFixed(3), "from", oldRear.toFixed(3));
  }

  function syncJointsFromArray() {
    const joints = state.vehicle.joints || [];
    state.vehicle.articulation_positions_m = joints.map((j) => j.longitudinal_pos);
  }

  function ensureBodySegments() {
    if (state.vehicle.body_segments && state.vehicle.body_segments.length) {
      if (!state.vehicle.joints) state.vehicle.joints = [];
      const need = Math.max(0, state.vehicle.body_segments.length - 1);
      const arts = state.vehicle.articulation_positions_m || [];
      while (state.vehicle.joints.length < need) {
        const k = state.vehicle.joints.length;
        const segs = state.vehicle.body_segments;
        const rear = sta(segs[k]).rear;
        state.vehicle.joints.push({
          longitudinal_pos: arts[k] ?? rear,
          type: "hinge",
        });
      }
      return;
    }
    const boxes = segmentBoxes();
    state.vehicle.body_segments = boxes.map((b) => ({
      width: b.width,
      front_longitudinal: b.xFront,
      rear_longitudinal: b.xRear,
    }));
    const arts = state.vehicle.articulation_positions_m || [];
    if (!state.vehicle.joints || !state.vehicle.joints.length) {
      state.vehicle.joints = [];
      for (let k = 0; k < state.vehicle.body_segments.length - 1; k++) {
        const rear = sta(state.vehicle.body_segments[k]).rear;
        state.vehicle.joints.push({
          longitudinal_pos: arts[k] ?? rear,
          type: "hinge",
        });
      }
    }
    syncJointsFromArray();
  }

  function insertSegmentAfter(kind) {
    readFormIntoState();
    ensureBodySegments();
    const segs = state.vehicle.body_segments;
    const i = selectedIndex();
    const cur = segs[i];
    const next = segs[i + 1];
    const isLink = kind === "link";
    const len = isLink ? 2.0 : 3.0;
    const width = isLink
      ? 0.45
      : ((cur.width || 2.5) + ((next && next.width) || cur.width || 2.5)) / 2;
    const curS = sta(cur);
    const newFront = curS.rear;
    let newRear = newFront - len;
    if (next) {
      const nS = sta(next);
      // Steal length from the following segment if it starts at this station
      if (nS.front <= newFront + 0.05) {
        const steal = Math.min(len, Math.max(0.8, (nS.front - nS.rear) * 0.35));
        newRear = newFront - steal;
        next.front_longitudinal = newRear;
      }
    }
    const newSeg = {
      width,
      front_longitudinal: newFront,
      rear_longitudinal: newRear,
      role: isLink ? "linkage" : "rigid_body",
      hitch_end: isLink ? "front" : undefined,
    };
    segs.splice(i + 1, 0, newSeg);
    const joints = state.vehicle.joints || [];
    const old = joints[i] || {
      longitudinal_pos: newFront,
      type: "hinge",
    };
    // Linkage: single rotating hitch at the FRONT end; far end is bolted to the next body.
    // Rigid body: bolted to the segment in front.
    const jNew = {
      longitudinal_pos: newFront,
      type: isLink ? "hinge" : "rigid",
    };
    const jAfter = {
      longitudinal_pos: newRear,
      type: isLink ? "rigid" : old.type || "hinge",
    };
    if (i >= joints.length) {
      joints.push(jNew);
    } else {
      joints.splice(i, 1, jNew, jAfter);
    }
    state.vehicle.joints = joints;
    syncJointsFromArray();
    state.selectedSegment = i + 1;
    syncFormFromState();
    draw();
    markDirty();
    setStatus(
      isLink
        ? "Inserted linkage (rotates at the front hitch — double-click to lock rigid)"
        : "Inserted rigid body after " + segmentLabel(i, segs.length),
      true
    );
  }

  function removeSelectedSegment() {
    readFormIntoState();
    ensureBodySegments();
    const segs = state.vehicle.body_segments;
    if (segs.length <= 1) {
      setStatus("Need at least one body segment", false);
      return;
    }
    const i = selectedIndex();
    segs.splice(i, 1);
    const joints = state.vehicle.joints || [];
    if (i === 0) {
      joints.splice(0, 1);
    } else if (i >= joints.length) {
      joints.pop();
    } else {
      joints.splice(i, 1);
    }
    state.vehicle.joints = joints;
    syncJointsFromArray();
    state.selectedSegment = Math.max(0, i - 1);
    syncFormFromState();
    draw();
    markDirty();
    setStatus("Removed segment", true);
  }

  function newRigid() {
    if (!confirmDiscard()) return;
    state.vehicle = defaultRigid();
    state.selectedSegment = 0;
    state.libraryId = null;
    syncFormFromState();
    draw();
    clearDirty();
    setStatus("New rigid vehicle", true);
  }

  async function saveToLibrary(id, overwrite) {
    readFormIntoState();
    const vehicleId = id || state.libraryId || slugFromName(state.vehicle.name);
    if (!vehicleId) {
      setStatus("Give the vehicle a name before saving", false);
      return;
    }
    setStatus("Saving…");
    try {
      const res = await fetch("/api/vehicles/save", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({
          vehicle: state.vehicle,
          id: vehicleId,
          overwrite: overwrite !== false,
        }),
      });
      const j = await res.json().catch(() => ({}));
      if (res.status === 409) {
        if (window.confirm("A library vehicle named “" + vehicleId + "” already exists. Overwrite it?")) {
          return saveToLibrary(vehicleId, true);
        }
        setStatus("Save cancelled", false);
        return;
      }
      if (!res.ok) throw new Error(j.detail || res.statusText);
      state.libraryId = j.id || vehicleId;
      if (j.outline) state.outline = j.outline;
      if (window.refreshVehicleLists) {
        await window.refreshVehicleLists(state.libraryId);
      }
      const sel = document.getElementById("ed-vehicle");
      if (sel && state.libraryId) sel.value = state.libraryId;
      clearDirty();
      setStatus("Saved " + (state.vehicle.name || state.libraryId) + " to library", true);
    } catch (e) {
      setStatus(String(e.message || e), false);
    }
  }

  function saveAs() {
    readFormIntoState();
    const suggested = slugFromName(state.vehicle.name);
    const raw = window.prompt("Save as library id (filename without .xml):", suggested);
    if (raw == null) return;
    const id = slugFromName(raw || suggested);
    saveToLibrary(id, false);
  }

  async function exportXml() {
    readFormIntoState();
    try {
      const res = await fetch("/api/vehicles/export-xml", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ vehicle: state.vehicle }),
      });
      if (!res.ok) {
        const j = await res.json().catch(() => ({}));
        throw new Error(j.detail || res.statusText);
      }
      const blob = await res.blob();
      const a = document.createElement("a");
      a.href = URL.createObjectURL(blob);
      a.download = (state.vehicle.name || "vehicle").replace(/\s+/g, "_") + ".xml";
      a.click();
      URL.revokeObjectURL(a.href);
      setStatus("XML downloaded", true);
    } catch (e) {
      setStatus(String(e.message || e), false);
    }
  }

  function getVehicle() {
    readFormIntoState();
    return state.vehicle;
  }

  function bind() {
    const c = canvas();
    if (!c) return;
    c.addEventListener("pointerdown", onDown);
    c.addEventListener("dblclick", (evt) => {
      if (!state.vehicle || !state.view) return;
      const [wx, wy] = pointerWorld(evt);
      const hit = hitTest(wx, wy);
      let idx = selectedIndex();
      if (hit && hit.type === "segment") idx = hit.index;
      if (hit && hit.type === "artic") idx = hit.index + 1;
      evt.preventDefault();
      if (!toggleLinkageRigid(idx)) {
        setStatus("Double-click a linkage to lock/unlock rotation", false);
      }
    });
    window.addEventListener("pointermove", onMove);
    window.addEventListener("pointerup", onUp);
    const pc = document.getElementById("ed-profile");
    function profilePointerWorld(evt) {
      const rect = pc.getBoundingClientRect();
      const scaleX = pc.width / rect.width;
      const scaleY = pc.height / rect.height;
      const sx = (evt.clientX - rect.left) * scaleX;
      const sy = (evt.clientY - rect.top) * scaleY;
      return state.profileView.toWorld(sx, sy);
    }
    if (pc) {
      pc.addEventListener("pointerdown", (evt) => {
        if (!state.vehicle || !state.profileView) return;
        const [wx, wz] = profilePointerWorld(evt);
        const hit = profileHitTest(wx, wz);
        if (!hit) return;
        evt.preventDefault();
        if (hit.type === "segment") {
          selectSegment(hit.index);
          return;
        }
        if (hit.type === "pvert") {
          state.drag = {
            type: "pvert",
            seg: hit.seg,
            vertex: hit.vertex,
            start: { x: wx, z: wz },
          };
          pc.style.cursor = "grabbing";
        }
      });
      pc.addEventListener("pointermove", (evt) => {
        if (!state.profileView || !state.vehicle) return;
        const [wx, wz] = profilePointerWorld(evt);
        if (state.drag && state.drag.type === "pvert") {
          evt.preventDefault();
          const poly = ensureProfilePoly(state.drag.seg);
          const v = poly[state.drag.vertex];
          if (v) {
            v[0] = Math.round(wx * 20) / 20;
            v[1] = Math.max(0, Math.round(wz * 20) / 20);
            draw();
          }
          return;
        }
        const hit = profileHitTest(wx, wz);
        pc.style.cursor = hit && hit.type === "pvert" ? "grab" : "crosshair";
      });
      pc.addEventListener("pointerup", () => {
        if (state.drag && state.drag.type === "pvert") {
          state.drag = null;
          markDirty();
          setStatus("Profile shape updated — drag vertices, double-click an edge to add one", true);
        }
      });
      pc.addEventListener("dblclick", (evt) => {
        if (!state.vehicle || !state.profileView) return;
        const [wx, wz] = profilePointerWorld(evt);
        const hit = profileHitTest(wx, wz);
        evt.preventDefault();
        const segs = state.vehicle.body_segments || [];
        if (hit && hit.type === "pvert") {
          const poly = ensureProfilePoly(hit.seg);
          if (poly.length > 3) {
            poly.splice(hit.vertex, 1);
            draw();
            markDirty();
            setStatus("Removed profile vertex", true);
          }
          return;
        }
        if (hit && hit.type === "segment" && segs[hit.index] && segs[hit.index].role === "linkage") {
          toggleLinkageRigid(hit.index);
          return;
        }
        const idx = hit && hit.type === "segment" ? hit.index : selectedIndex();
        insertProfileVertex(idx, wx, wz);
        selectSegment(idx);
        markDirty();
        setStatus("Added profile vertex", true);
      });
    }

    document.getElementById("ed-load")?.addEventListener("click", () => {
      if (!confirmDiscard()) return;
      const id = document.getElementById("ed-vehicle").value;
      loadFromLibrary(id).catch((e) => setStatus(String(e), false));
    });
    document.getElementById("ed-vehicle")?.addEventListener("change", () => {
      const sel = document.getElementById("ed-vehicle");
      const id = sel.value;
      if (!id) return;
      if (!confirmDiscard()) {
        if (state.libraryId) sel.value = state.libraryId;
        return;
      }
      loadFromLibrary(id).catch((e) => setStatus(String(e), false));
    });
    document.querySelectorAll(".view-btn").forEach((btn) => {
      btn.addEventListener("click", () => {
        state.viewMode = btn.dataset.view || "both";
        draw();
      });
    });
    document.getElementById("ed-artic-pose")?.addEventListener("change", (e) => {
      state.articPose = !!e.target.checked;
      draw();
      setStatus(
        state.articPose
          ? "Articulated pose on — hinges ±15°, steering turning back"
          : "Straight layout",
        true
      );
    });
    document.getElementById("ed-new")?.addEventListener("click", newRigid);
    document.getElementById("ed-add-rigid")?.addEventListener("click", () =>
      insertSegmentAfter("rigid")
    );
    document.getElementById("ed-add-link")?.addEventListener("click", () =>
      insertSegmentAfter("link")
    );
    document.getElementById("ed-remove-seg")?.addEventListener("click", removeSelectedSegment);
    document.getElementById("ed-joint-type")?.addEventListener("change", () => {
      readFormIntoState();
      draw();
      markDirty();
      setStatus("Joint type updated", true);
    });
    document.getElementById("ed-self-propelled")?.addEventListener("change", () => {
      readFormIntoState();
      draw();
      markDirty();
      setStatus(
        document.getElementById("ed-self-propelled").checked
          ? "Self propelled — trailer can crab / cut inside"
          : "Towed trailer — follows the hitch",
        true
      );
    });
    document.getElementById("ed-export")?.addEventListener("click", exportXml);
    document.getElementById("ed-save")?.addEventListener("click", () => saveToLibrary());
    document.getElementById("ed-save-as")?.addEventListener("click", saveAs);
    window.addEventListener("keydown", (e) => {
      if (!(e.ctrlKey || e.metaKey) || e.key.toLowerCase() !== "s") return;
      const tab = document.getElementById("tab-editor");
      if (!tab || !tab.classList.contains("active")) return;
      e.preventDefault();
      saveToLibrary();
    });
    document.getElementById("ed-to-turns")?.addEventListener("click", () => {
      readFormIntoState();
      switchTab("turns");
      if (window.TurnProfiles) window.TurnProfiles.run();
    });
    document.getElementById("ed-add-axle")?.addEventListener("click", () => {
      const axles = state.vehicle.axles;
      const last = axles[axles.length - 1];
      axles.push({
        index: axles.length,
        longitudinal_pos: (last ? last.longitudinal_pos : 0) - 1.4,
        is_steering: false,
        track_width: last?.track_width || 2.05,
        tyre_width: 0.35,
      });
      renderAxleList();
      draw();
      markDirty();
    });
    document.getElementById("ed-add-steer")?.addEventListener("click", () => {
      state.vehicle.axles.push({
        index: state.vehicle.axles.length,
        longitudinal_pos: -1.5,
        is_steering: true,
        track_width: 2.05,
        tyre_width: 0.35,
        max_steer_angle_deg: +document.getElementById("ed-maxsteer").value || 42,
      });
      renderAxleList();
      draw();
      markDirty();
    });

    document.getElementById("ed-length")?.addEventListener("change", () => {
      readFormIntoState();
      draw();
      markDirty();
      setStatus("Length updated — trailing elements shifted", true);
    });
    [
      "ed-name",
      "ed-width",
      "ed-front",
      "ed-rear",
      "ed-maxsteer",
      "ed-artic",
      "ed-artic-on",
    ].forEach((id) => {
      document.getElementById(id)?.addEventListener("change", () => {
        readFormIntoState();
        draw();
        markDirty();
      });
      document.getElementById(id)?.addEventListener("input", () => {
        if (id === "ed-name") {
          markDirty();
          return;
        }
        readFormIntoState();
        draw();
        markDirty();
      });
    });
  }

  window.VehicleEditor = {
    getVehicle,
    setVehicleList() {},
    saveToLibrary,
    onShow() {
      if (!state.vehicle) {
        const id = document.getElementById("ed-vehicle")?.value || "semi_wb50";
        loadFromLibrary(id).catch(() => newRigid());
      } else {
        draw();
      }
    },
    loadFromLibrary,
  };

  if (document.readyState === "loading") {
    document.addEventListener("DOMContentLoaded", bind);
  } else {
    bind();
  }
})();
