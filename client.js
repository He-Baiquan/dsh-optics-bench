window.__ModuleLoader__.load({
  id: 'dsh-optics-bench',
  factory(require) {
    const React = require('react');
    const h = React.createElement;
    const { useState, useEffect, useRef, useId, useMemo } = React;

    // ==================================================================
    // Constants & example (v2: 3D square table). Units mm; λ nm; pitch µm.
    // ==================================================================
    const NS = 'opticsBench';
    const LS_KEY = 'dsh.optics-bench.layout.v3';
    const LS_KEY_V2 = 'dsh.optics-bench.layout.v2';
    const LS_KEY_V1 = 'dsh.optics-bench.layout.v1';
    const VIEW_W = 1000, VIEW_H = 660;
    const CX = VIEW_W / 2, CY = VIEW_H / 2;
    const FPX = 900;            // perspective focal length in px
    const NEAR = 1;             // near clip (mm, camera space zc)
    const RAY_PROJ = '#3b82f6';
    const RAY_COLLECT = '#f59e0b';
    const RAY_ILLUM = '#f59e0b';
    const TOL_C = 2;            // coaxial center offset tol (mm)
    const TOL_A = 2;            // coaxial normal angle tol (deg)
    const DEG = Math.PI / 180;
    // 2D axis view (x–z side view): horizontal x = true distance, vertical z auto-scaled.
    const V2_W = 1000, V2_H = 600;
    const P2 = { left: 60, right: 975, top: 40, bottom: 520 };
    const P2_W = P2.right - P2.left;
    const P2_H = P2.bottom - P2.top;
    const V2_MIN_SPAN = 20, V2_MAX_SPAN = 50000;

    const EXAMPLE = {
      version: 2,
      tableSizeMM: 1200,
      active: { source: 'led', dmd: 'dmd', scene: 'scene', detector: 'det' },
      components: [
        { id: 'led', kind: 'source', xMM: 173.08, yMM: 632.54, zMM: 100, yawDeg: 0, pitchDeg: 0, wavelengthNm: 550, powerW: 0.3 },
        { id: 'dmd', kind: 'dmd', xMM: 100, yMM: 600, zMM: 100, yawDeg: 0, pitchDeg: 0, pitchUm: 7.6, nPix: 1024, mirrorTiltDeg: 12, mirrorTiltAxis: 'u', fillFactor: 0.92, contrastRatio: 1000 },
        { id: 'lensP', kind: 'lens', xMM: 200, yMM: 600, zMM: 100, yawDeg: 0, pitchDeg: 0, focalMM: 87.5, apertureMM: 20 },
        { id: 'scene', kind: 'scene', xMM: 900, yMM: 600, zMM: 100, yawDeg: 0, pitchDeg: 0, sizeMM: 54.48, sceneMode: 'transmit' },
        { id: 'lensC', kind: 'lens', xMM: 1050, yMM: 600, zMM: 100, yawDeg: 0, pitchDeg: 0, focalMM: 60, apertureMM: 80 },
        { id: 'det', kind: 'detector', xMM: 1150, yMM: 600, zMM: 100, yawDeg: 0, pitchDeg: 0, sizeMM: 50 },
      ],
    };

    const clone = (o) => JSON.parse(JSON.stringify(o));
    const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));
    const fnum = (v, d = 2) => (v == null || !isFinite(v)) ? '—' : Number(v).toFixed(d);

    // ==================================================================
    // Vector math (plain [x,y,z] arrays)
    // ==================================================================
    const vadd = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
    const vsub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
    const vscale = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
    const vdot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    const vcross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
    const vlen = (a) => Math.sqrt(vdot(a, a));
    const vnorm = (a) => { const l = vlen(a); return l > 1e-12 ? vscale(a, 1 / l) : [0, 0, 0]; };
    const center = (c) => [c.xMM, c.yMM, c.zMM];

    // Local right-handed basis from yaw/pitch (spec §1). n = r × u.
    function basis(yawDeg, pitchDeg) {
      const cy = Math.cos(yawDeg * DEG), sy = Math.sin(yawDeg * DEG);
      const cp = Math.cos(pitchDeg * DEG), sp = Math.sin(pitchDeg * DEG);
      return {
        n: [cy * cp, sy * cp, sp],
        r: [-sy, cy, 0],
        u: [-cy * sp, -sy * sp, cp],
      };
    }
    const compBasis = (c) => basis(c.yawDeg || 0, c.pitchDeg || 0);

    // Active-area half size (mm) per kind.
    function halfSize(c) {
      switch (c.kind) {
        case 'dmd': return c.nPix * c.pitchUm / 2000;
        case 'lens': return c.apertureMM / 2;
        case 'scene': return c.sizeMM / 2;
        case 'detector': return c.sizeMM / 2;
        default: return 5;
      }
    }

    // ==================================================================
    // 3D thin-lens ray tracing (spec §2)
    // ==================================================================
    // Intersect ray P+t d with plane (C, n). Returns {t, X} or {parallel} or {behind}.
    function planeHit(P, d, C, n) {
      const denom = vdot(n, d);
      if (Math.abs(denom) < 1e-9) return { parallel: true };
      const t = vdot(n, vsub(C, P)) / denom;
      if (t <= 0) return { behind: true, t };
      return { t, X: vadd(P, vscale(d, t)) };
    }
    // Thin lens: intersect, aperture check, paraxial 3D deflection.
    function lensHit(P, d, lens) {
      const C = center(lens), n = compBasis(lens).n, R = lens.apertureMM / 2, f = lens.focalMM;
      const hit = planeHit(P, d, C, n);
      if (hit.parallel) return { pass: true };           // ray parallel to lens plane: skip
      if (hit.behind) return { blocked: true, X: P };     // lens behind ray
      const X = hit.X;
      let hv = vsub(X, C);
      hv = vsub(hv, vscale(n, vdot(hv, n)));              // remove normal component
      if (vlen(hv) > R) return { blocked: true, X };      // outside aperture
      const dn = Math.abs(vdot(d, n));
      const nd = vnorm(vsub(d, vscale(hv, dn / f)));
      return { X, d: nd };
    }
    // Trace one ray through a group's lenses then to the terminal plane.
    function traceOne(P0, d0, lenses, terminal) {
      const pts = [P0];
      let P = P0, d = d0;
      for (const lens of lenses) {
        const r = lensHit(P, d, lens);
        if (r.pass) continue;
        if (r.blocked) { pts.push(r.X); return { pts, status: 'blocked' }; }
        pts.push(r.X); P = r.X; d = r.d;
      }
      // terminal plane (scene/detector): square active area
      const C = center(terminal), bb = compBasis(terminal), hs = halfSize(terminal);
      const hit = planeHit(P, d, C, bb.n);
      if (hit.parallel || hit.behind) return { pts, status: 'missed' };
      const X = hit.X;
      let hv = vsub(X, C); hv = vsub(hv, vscale(bb.n, vdot(hv, bb.n)));
      const a = vdot(hv, bb.r), b = vdot(hv, bb.u);
      pts.push(X);
      if (Math.abs(a) <= hs && Math.abs(b) <= hs) return { pts, status: 'ok', end: X };
      return { pts, status: 'missed', end: X };
    }
    // Field points (center + ±a/±b) on object active area; pupil targets on first lens.
    function traceGroup(obj, lenses, terminal) {
      if (!lenses.length) return { rays: [], blocked: 0, missed: 0 };
      const ob = compBasis(obj), oc = center(obj), oh = halfSize(obj);
      const fields = [[0, 0], [oh, 0], [-oh, 0], [0, oh], [0, -oh]];
      const first = lenses[0], fb = compBasis(first), fc = center(first), R = first.apertureMM / 2;
      const pupils = [[0, 0], [0.8 * R, 0], [-0.8 * R, 0], [0, 0.8 * R], [0, -0.8 * R]];
      const rays = []; let blocked = 0, missed = 0;
      for (const [fa, fbv] of fields) {
        const P0 = vadd(oc, vadd(vscale(ob.r, fa), vscale(ob.u, fbv)));
        for (const [pa, pb] of pupils) {
          const target = vadd(fc, vadd(vscale(fb.r, pa), vscale(fb.u, pb)));
          const d0 = vnorm(vsub(target, P0));
          const r = traceOne(P0, d0, lenses, terminal);
          if (r.status === 'blocked') blocked++;
          else if (r.status === 'missed') missed++;
          rays.push(r);
        }
      }
      return { rays, blocked, missed };
    }
    // On-state micro-mirror normal. v7 planar: hinge along local u (vertical z),
    // so the normal tilts toward local r (y) → the beam folds in the x–y plane.
    // mirrorTiltAxis='u' (default) tilts toward r; legacy 'r' tilts toward u.
    function onStateNormal(dmd) {
      const b = compBasis(dmd);
      const tilt = ((dmd.mirrorTiltDeg == null ? 12 : dmd.mirrorTiltDeg) * DEG);
      const tiltDir = (dmd.mirrorTiltAxis === 'r') ? b.u : b.r;
      return vnorm(vadd(vscale(b.n, Math.cos(tilt)), vscale(tiltDir, Math.sin(tilt))));
    }
    // Source-driven projection trace: LED → DMD (on-state mirror reflection)
    // → projection lenses → scene. The DMD is a reflective SLM, not an emitter.
    function traceSourceGroup(source, dmd, lenses, terminal) {
      if (!lenses.length) return { rays: [], blocked: 0, missed: 0 };
      const oc = center(dmd), ob = compBasis(dmd), oh = halfSize(dmd);
      const on = onStateNormal(dmd);
      const L = center(source);
      const rays = []; let blocked = 0, missed = 0;
      const n = 5;
      for (let i = 0; i < n; i++) {
        for (let j = 0; j < n; j++) {
          const fa = ((i / (n - 1)) * 2 - 1) * oh * 0.75;
          const fb = ((j / (n - 1)) * 2 - 1) * oh * 0.75;
          const P = vadd(oc, vadd(vscale(ob.r, fa), vscale(ob.u, fb)));
          const dIn = vnorm(vsub(P, L));
          const dOut = vnorm(vsub(dIn, vscale(on, 2 * vdot(dIn, on))));
          const r = traceOne(P, dOut, lenses, terminal);
          r.pts = [L, ...r.pts];
          if (r.status === 'blocked') blocked++;
          else if (r.status === 'missed') missed++;
          rays.push(r);
        }
      }
      return { rays, blocked, missed };
    }
    // Collection is driven by the illuminated scene: every collection ray
    // starts at a scene point actually hit by a projection ray (diffuse
    // secondary source) and ends at the detector (a sink, never an emitter).
    function traceCollectionFromScene(projectionRays, lenses, terminal) {
      if (!lenses.length) return { rays: [], blocked: 0, missed: 0 };
      const hits = [];
      for (const r of projectionRays) if (r.status === 'ok' && r.end) hits.push(r.end);
      const first = lenses[0], fb = compBasis(first), fc = center(first), R = first.apertureMM / 2;
      const pupils = [[0, 0], [0.7 * R, 0], [-0.7 * R, 0]];
      const rays = []; let blocked = 0, missed = 0;
      for (const Q of hits) {
        for (const [pa, pb] of pupils) {
          const target = vadd(fc, vadd(vscale(fb.r, pa), vscale(fb.u, pb)));
          const d = vnorm(vsub(target, Q));
          const r = traceOne(Q, d, lenses, terminal);
          if (r.status === 'blocked') blocked++;
          else if (r.status === 'missed') missed++;
          rays.push(r);
        }
      }
      return { rays, blocked, missed };
    }
    // Transmit (default): the scene is a transparent object. Each projection ray
    // that hits the scene continues along its OWN last-segment direction (projection
    // lens → scene), straight through the scene into the passive collection group →
    // detector. No new directions, no scene fan; the orange collection segment starts
    // at the scene hit Q and is collinear with the blue projection segment there.
    function traceCollectionFromTransmission(projectionRays, lenses, terminal) {
      if (!lenses.length) return { rays: [], blocked: 0, missed: 0 };
      const rays = []; let blocked = 0, missed = 0;
      for (const pr of projectionRays) {
        if (pr.status !== 'ok' || !pr.end) continue;
        const pts = pr.pts;
        if (pts.length < 2) continue;
        const Q = pr.end;
        const d = vnorm(vsub(pts[pts.length - 1], pts[pts.length - 2]));
        const r = traceOne(Q, d, lenses, terminal);
        if (r.status === 'blocked') blocked++;
        else if (r.status === 'missed') missed++;
        rays.push(r);
      }
      return { rays, blocked, missed };
    }

    // ==================================================================
    // Coaxial check + 1D ABCD first-order quantities (spec §3)
    // ==================================================================
    function coaxialCheck(obj, lenses, terminal) {
      const A = vnorm(vsub(center(terminal), center(obj)));
      const sEnd = vlen(vsub(center(terminal), center(obj)));
      const members = [obj].concat(lenses, [terminal]);
      let maxOff = 0, maxAng = 0, orderBad = false, prevS = 0;
      for (const c of members) {
        const rel = vsub(center(c), center(obj));
        const perp = vsub(rel, vscale(A, vdot(rel, A)));
        maxOff = Math.max(maxOff, vlen(perp));
        const n = compBasis(c).n;
        const ang = Math.acos(clamp(Math.abs(vdot(n, A)), -1, 1)) / DEG;
        maxAng = Math.max(maxAng, ang);
      }
      // A lens can be "on the axis" but behind the object or beyond the
      // terminal, or out of chain order: the ABCD path would be meaningless.
      for (const l of lenses) {
        const s = vdot(vsub(center(l), center(obj)), A);
        if (!(s > 0 && s < sEnd) || s <= prevS) orderBad = true;
        prevS = s;
      }
      return { coaxial: maxOff <= TOL_C && maxAng <= TOL_A && !orderBad, maxOff, maxAng, orderBad, axis: A };
    }
    function matMul(a, b) {
      return [
        [a[0][0] * b[0][0] + a[0][1] * b[1][0], a[0][0] * b[0][1] + a[0][1] * b[1][1]],
        [a[1][0] * b[0][0] + a[1][1] * b[1][0], a[1][0] * b[0][1] + a[1][1] * b[1][1]],
      ];
    }
    // ABCD along the group axis. obj at s=0; lens s=dot(C-obj,A); terminal s_end.
    function abcd(obj, lenses, terminal, axis, wavelengthNm, pitchUm) {
      const oc = center(obj);
      const sOf = (c) => vdot(vsub(center(c), oc), axis);
      const sEnd = vlen(vsub(center(terminal), oc));
      const sLens = lenses.map(sOf);
      let M = [[1, 0], [0, 1]], prev = 0;
      for (let i = 0; i < lenses.length; i++) {
        const dx = sLens[i] - prev;
        M = matMul([[1, 0], [-1 / lenses[i].focalMM, 1]], matMul([[1, dx], [0, 1]], M));
        prev = sLens[i];
      }
      const A = M[0][0], B = M[0][1], C = M[1][0], D = M[1][1];
      const so = sLens[0];
      const naobj = (lenses[0].apertureMM / 2) / so;
      let si = null, m = null, sImgAbs = null, real = false;
      if (Math.abs(D) >= 1e-9) {
        si = -B / D;
        sImgAbs = sLens[sLens.length - 1] + si;
        m = A + C * si;
        real = si > 0 && isFinite(m) && Math.abs(m) > 1e-12;
      }
      const defocus = sImgAbs != null ? sEnd - sImgAbs : null;
      let naimg = null, fwork = null, airyUm = null, blurUm = null, combUm = null, pixelUm = null;
      if (real) {
        naimg = naobj / Math.abs(m);
        fwork = 1 / (2 * naimg);
        const lmm = wavelengthNm * 1e-6;
        const airyMM = 1.22 * lmm * fwork;
        const blurMM = Math.abs(defocus) / fwork;
        const combMM = Math.sqrt(airyMM * airyMM + (blurMM / 2) * (blurMM / 2));
        airyUm = airyMM * 1000; blurUm = blurMM * 1000; combUm = combMM * 1000;
        pixelUm = pitchUm != null ? Math.abs(m) * pitchUm : null;
      }
      return { so, si, m, sImgAbs, defocus, naobj, naimg, fwork, airyUm, blurUm, combUm, pixelUm, real, sEnd };
    }

    // ==================================================================
    // Camera (spec §4.1): perspective projection + fit + pointer ray
    // ==================================================================
    function camBasis(cam) {
      const az = cam.az * DEG, el = cam.el * DEG;
      const E = vadd(cam.T, vscale([Math.cos(el) * Math.cos(az), Math.cos(el) * Math.sin(az), Math.sin(el)], cam.R));
      const fwd = vnorm(vsub(cam.T, E));
      const right = vnorm(vcross(fwd, [0, 0, 1]));
      const upv = vcross(right, fwd);
      return { E, fwd, right, upv };
    }
    function projectPoint(cam, P) {
      const { E, fwd, right, upv } = camBasis(cam);
      const v = vsub(P, E);
      const zc = vdot(v, fwd);
      if (zc <= NEAR) return null;
      return { x: CX + FPX * vdot(v, right) / zc, y: CY - FPX * vdot(v, upv) / zc, zc };
    }
    function camDepth(cam, P) { return vdot(vsub(P, camBasis(cam).E), camBasis(cam).fwd); }
    // Fit R so table corners + device tops project inside 90% of viewBox.
    function fitCamera(L, comps, az, el) {
      const pts = [[0, 0, 0], [L, 0, 0], [L, L, 0], [0, L, 0]];
      for (const c of comps) pts.push(vadd(center(c), [0, 0, halfSize(c)]));
      const T = [L / 2, L / 2, 0];
      const fits = (R) => {
        const cam = { T, az, el, R };
        for (const P of pts) {
          const p = projectPoint(cam, P);
          if (!p) return false;
          if (p.x < VIEW_W * 0.05 || p.x > VIEW_W * 0.95 || p.y < VIEW_H * 0.05 || p.y > VIEW_H * 0.95) return false;
        }
        return true;
      };
      let lo = 50, hi = 200000;
      if (!fits(hi)) return { T, az, el, R: hi };
      for (let i = 0; i < 50; i++) { const mid = (lo + hi) / 2; if (fits(mid)) hi = mid; else lo = mid; }
      return { T, az, el, R: hi };
    }
    // Fit the components only (not the whole table): the "Focus optics" view.
    function fitOptics(comps, az, el) {
      const pts = [];
      for (const c of comps) {
        const C = center(c), bb = compBasis(c), hs = halfSize(c);
        pts.push(C, [c.xMM, c.yMM, 0]);
        for (const sr of [-1, 1]) for (const su of [-1, 1]) pts.push(vadd(C, vadd(vscale(bb.r, sr * hs), vscale(bb.u, su * hs))));
      }
      let mn = [Infinity, Infinity, Infinity], mx = [-Infinity, -Infinity, -Infinity];
      for (const p of pts) for (let i = 0; i < 3; i++) { mn[i] = Math.min(mn[i], p[i]); mx[i] = Math.max(mx[i], p[i]); }
      const T = [(mn[0] + mx[0]) / 2, (mn[1] + mx[1]) / 2, (mn[2] + mx[2]) / 2];
      const fits = (R) => {
        const cam = { T, az, el, R };
        for (const P of pts) {
          const p = projectPoint(cam, P);
          if (!p) return false;
          if (p.x < VIEW_W * 0.05 || p.x > VIEW_W * 0.95 || p.y < VIEW_H * 0.05 || p.y > VIEW_H * 0.95) return false;
        }
        return true;
      };
      let lo = 50, hi = 200000;
      if (!fits(hi)) return { T, az, el, R: hi };
      for (let i = 0; i < 50; i++) { const mid = (lo + hi) / 2; if (fits(mid)) hi = mid; else lo = mid; }
      return { T, az, el, R: hi };
    }
    // ---- 2D axis-view helpers (pure) ----
    // Fit the visible x range to the components (min−5% / max+5%), not the whole table.
    function fitView2d(comps) {
      let mn = Infinity, mx = -Infinity;
      for (const c of comps) { mn = Math.min(mn, c.xMM); mx = Math.max(mx, c.xMM); }
      if (!isFinite(mn)) { mn = 0; mx = 100; }
      const range = Math.max(mx - mn, 1);
      const pad = Math.max(20, range * 0.05);
      return { x0: mn - pad, span: clamp(range + 2 * pad, V2_MIN_SPAN, V2_MAX_SPAN) };
    }
    function niceStep(raw) {
      const p = Math.pow(10, Math.floor(Math.log10(Math.max(raw, 1e-9))));
      const n = raw / p;
      return (n <= 1 ? 1 : n <= 2 ? 2 : n <= 5 ? 5 : 10) * p;
    }
    // Vertical half extent (mm) used for the 2D side-view glyph / z auto-scale.
    function vhalf2d(c) {
      switch (c.kind) {
        case 'lens': return c.apertureMM / 2;
        case 'scene': return c.sizeMM / 2;
        case 'detector': return c.sizeMM / 2;
        case 'dmd': return Math.max(c.nPix * c.pitchUm / 2000, 2); // min visible 2 mm
        default: return 5;
      }
    }
    // Auto z span (mm) for the x–z side view: device tops + ray z, capped at 2.5×
    // device height so a far-off LED does not squash the optics. Shared by render
    // and the x/z drag lock so the frozen mapping matches the live one.
    function zSpan2d(comps, rays) {
      let zDev = 10;
      for (const c of comps) zDev = Math.max(zDev, c.zMM + vhalf2d(c));
      let zRaw = zDev;
      for (const r of rays) for (const p of r.pts) zRaw = Math.max(zRaw, p[2]);
      return Math.min(zRaw, zDev * 2.5) * 1.12;
    }
    // Lateral (y-direction) full size (mm) for the x–y top-view glyph width.
    function latSize2d(c) {
      switch (c.kind) {
        case 'lens': return c.apertureMM;
        case 'dmd': return c.nPix * c.pitchUm / 1000;
        case 'scene': return c.sizeMM;
        case 'detector': return c.sizeMM;
        default: return 10;
      }
    }
    // Pointer (viewBox sx,sy) → world ray; intersect horizontal plane z=z0.
    function pointerToWorld(cam, sx, sy, z0) {
      const { E, fwd, right, upv } = camBasis(cam);
      const d = vnorm(vadd(fwd, vadd(vscale(right, (sx - CX) / FPX), vscale(upv, (CY - sy) / FPX))));
      if (Math.abs(d[2]) < 1e-9) return null;
      const t = (z0 - E[2]) / d[2];
      if (t <= 0) return null;
      return vadd(E, vscale(d, t));
    }
    // Near-clip a 3D polyline → array of screen-space point strings.
    function clipPolyline(cam, pts3) {
      const { E, fwd, right, upv } = camBasis(cam);
      const camSpace = pts3.map((P) => { const v = vsub(P, E); return { xc: vdot(v, right), yc: vdot(v, upv), zc: vdot(v, fwd) }; });
      const segs = []; let cur = [];
      const toScreen = (p) => [CX + FPX * p.xc / p.zc, CY - FPX * p.yc / p.zc];
      const lerp = (a, b, t) => ({ xc: a.xc + (b.xc - a.xc) * t, yc: a.yc + (b.yc - a.yc) * t, zc: a.zc + (b.zc - a.zc) * t });
      for (let i = 0; i < camSpace.length; i++) {
        const p = camSpace[i];
        if (i === 0) { if (p.zc > NEAR) cur.push(toScreen(p)); continue; }
        const q = camSpace[i - 1];
        const pin = p.zc > NEAR, qin = q.zc > NEAR;
        if (pin && qin) cur.push(toScreen(p));
        else if (pin && !qin) { const t = (NEAR - q.zc) / (p.zc - q.zc); cur = [toScreen(lerp(q, p, t)), toScreen(p)]; }
        else if (!pin && qin) { const t = (NEAR - q.zc) / (p.zc - q.zc); cur.push(toScreen(lerp(q, p, t))); segs.push(cur); cur = []; }
        else { cur = []; }
      }
      if (cur.length >= 2) segs.push(cur);
      return segs.map((s) => s.map((p) => p[0].toFixed(2) + ',' + p[1].toFixed(2)).join(' '));
    }

    // ==================================================================
    // Validation / migration (spec §1)
    // ==================================================================
    const KINDS = ['source', 'dmd', 'lens', 'scene', 'detector'];
    const PARAM_RULES = {
      xMM: (v, L) => isFinite(v) && v >= 0 && v <= L,
      yMM: (v, L) => isFinite(v) && v >= 0 && v <= L,
      zMM: (v) => isFinite(v) && v >= 0 && v <= 5000,
      yawDeg: (v) => isFinite(v) && v >= -180 && v <= 180,
      pitchDeg: (v) => isFinite(v) && v >= -80 && v <= 80,
      wavelengthNm: (v) => isFinite(v) && v >= 1 && v <= 1e6,
      powerW: (v) => isFinite(v) && v >= 0 && v <= 1e6,
      pitchUm: (v) => isFinite(v) && v >= 0.1 && v <= 1000,
      nPix: (v) => Number.isInteger(v) && v >= 1 && v <= 4096,
      mirrorTiltDeg: (v) => isFinite(v) && v >= -45 && v <= 45,
      fillFactor: (v) => isFinite(v) && v > 0 && v <= 1,
      contrastRatio: (v) => isFinite(v) && v > 1 && v <= 1e9,
      focalMM: (v) => isFinite(v) && v > 0 && v <= 1e6,
      apertureMM: (v) => isFinite(v) && v > 0 && v <= 1e4,
      sizeMM: (v) => isFinite(v) && v > 0 && v <= 1e5,
    };
    function validKindFields(c) {
      const pos = (v) => isFinite(v) && v > 0;
      switch (c.kind) {
        case 'source': return pos(c.wavelengthNm) && isFinite(c.powerW) && c.powerW >= 0;
        case 'dmd': return pos(c.pitchUm) && Number.isInteger(c.nPix) && c.nPix >= 1 && c.nPix <= 4096
          && (c.mirrorTiltDeg === undefined || c.mirrorTiltDeg === null
              || (isFinite(c.mirrorTiltDeg) && c.mirrorTiltDeg >= -45 && c.mirrorTiltDeg <= 45))
          && (c.mirrorTiltAxis === undefined || c.mirrorTiltAxis === null || c.mirrorTiltAxis === 'u' || c.mirrorTiltAxis === 'r')
          && isFinite(c.fillFactor) && c.fillFactor > 0 && c.fillFactor <= 1 && pos(c.contrastRatio) && c.contrastRatio > 1;
        case 'lens': return pos(c.focalMM) && pos(c.apertureMM);
        case 'scene': return pos(c.sizeMM)
          && (c.sceneMode === undefined || c.sceneMode === null || c.sceneMode === 'transmit' || c.sceneMode === 'diffuse');
        case 'detector': return pos(c.sizeMM);
      }
      return false;
    }
    function orderOk(comps) {
      const idx = (k) => comps.findIndex((c) => c.kind === k);
      const s = idx('source'), d = idx('dmd'), sc = idx('scene'), de = idx('detector');
      return s >= 0 && d >= 0 && sc >= 0 && de >= 0 && s < d && d < sc && sc < de;
    }
    function validateV2(obj) {
      try {
        if (!obj || obj.version !== 2 || !Array.isArray(obj.components)) return { ok: false };
        if (obj.components.length > 64) return { ok: false };
        const L = clamp(Number(obj.tableSizeMM) || 1200, 300, 10000);
        const ids = new Set();
        const comps = [];
        for (const c0 of obj.components) {
          if (!c0 || typeof c0.id !== 'string' || !KINDS.includes(c0.kind) || ids.has(c0.id)) return { ok: false };
          if (!validKindFields(c0)) return { ok: false };
          ids.add(c0.id);
          const c = clone(c0);
          c.xMM = clamp(Number(c.xMM), 0, L); c.yMM = clamp(Number(c.yMM), 0, L);
          c.zMM = 100; // v7: height fixed (planar x–y optics)
          if (c.kind === 'dmd') {
            const mt = (c.mirrorTiltDeg === undefined || c.mirrorTiltDeg === null) ? 12 : Number(c.mirrorTiltDeg);
            if (!isFinite(mt) || mt < -45 || mt > 45) return { ok: false };
            c.mirrorTiltDeg = mt;
            c.mirrorTiltAxis = (c.mirrorTiltAxis === 'r') ? 'r' : 'u';
          }
          if (c.kind === 'scene') {
            // default / legacy missing field → transmit (continuous path)
            c.sceneMode = (c.sceneMode === 'diffuse') ? 'diffuse' : 'transmit';
          }
          const yawN = (c.yawDeg === undefined || c.yawDeg === null) ? 0 : Number(c.yawDeg);
          const pitchN = (c.pitchDeg === undefined || c.pitchDeg === null) ? 0 : Number(c.pitchDeg);
          if (!isFinite(yawN) || !isFinite(pitchN)) return { ok: false };
          c.yawDeg = clamp(yawN, -180, 180);
          c.pitchDeg = clamp(pitchN, -80, 80);
          if (!isFinite(c.xMM) || !isFinite(c.yMM) || !isFinite(c.zMM)) return { ok: false };
          comps.push(c);
        }
        // v8: allow 0..many of each kind; active selection normalized below.
        const active = normalizeActive(comps, obj.active);
        return { ok: true, layout: { version: 2, tableSizeMM: L, active, components: comps } };
      } catch (e) { return { ok: false }; }
    }
    // v8: pick a valid active id per kind (existing + kind-matched), else the first
    // of that kind in array order, else null when the kind has no device.
    function normalizeActive(comps, active) {
      const out = {};
      for (const k of ['source', 'dmd', 'scene', 'detector']) {
        const ofKind = comps.filter((c) => c.kind === k);
        const want = active && active[k];
        if (ofKind.some((c) => c.id === want)) out[k] = want;
        else out[k] = ofKind.length ? ofKind[0].id : null;
      }
      return out;
    }
    function migrateV1(v1) {
      try {
        if (!v1 || v1.version !== 1 || !Array.isArray(v1.components)) return { ok: false };
        const cs = [...v1.components].sort((a, b) => a.xMM - b.xMM);
        let maxX = 0; for (const c of cs) maxX = Math.max(maxX, Number(c.xMM) || 0);
        const L = clamp(Math.max(1200, maxX + 200), 300, 10000);
        const comps = cs.map((c0) => {
          const c = clone(c0);
          c.yMM = L / 2; c.zMM = 100; c.yawDeg = 0; c.pitchDeg = 0;
          c.xMM = clamp(Number(c.xMM), 0, L);
          return c;
        });
        const v2 = { version: 2, tableSizeMM: L, components: comps };
        const v = validateV2(v2);
        return v.ok ? { ok: true, layout: v.layout, migrated: true } : { ok: false };
      } catch (e) { return { ok: false }; }
    }
    // v7 planar migration: hinge vertical (mirrorTiltAxis='u'), LED moved from the
    // old z-above position to the y-off-axis position in the x–y plane (along the
    // chip normal's 2×tilt side toward local r), preserving the LED–DMD distance R;
    // every device height normalized to z=100. sceneMode / lens D / x / y preserved.
    function migrateSource(layout) {
      try {
        const out = clone(layout);
        const dmd = out.components.find((c) => c.kind === 'dmd');
        const src = out.components.find((c) => c.kind === 'source');
        if (!dmd) return { ok: true, layout: out, migrated: false };
        if (dmd.mirrorTiltDeg == null) dmd.mirrorTiltDeg = 12;
        dmd.mirrorTiltAxis = 'u';
        const tilt = Number(dmd.mirrorTiltDeg) * DEG;
        if (src) {
          const b = compBasis(dmd);
          const dir = vnorm(vadd(vscale(b.n, Math.cos(2 * tilt)), vscale(b.r, Math.sin(2 * tilt))));
          const C = center(dmd), Lp = center(src);
          const R = Math.max(20, vlen(vsub(Lp, C)));
          src.xMM = clamp(C[0] + dir[0] * R, 0, out.tableSizeMM);
          src.yMM = clamp(C[1] + dir[1] * R, 0, out.tableSizeMM);
          src.zMM = 100;
        }
        for (const c of out.components) c.zMM = 100;
        return { ok: true, layout: out, migrated: true };
      } catch (e) { return { ok: false }; }
    }
    function validateAny(obj) {
      if (obj && obj.version === 1) {
        const m = migrateV1(obj);
        if (!m.ok) return m;
        const p = migrateSource(m.layout);
        if (!p.ok) return p;
        const v = validateV2(p.layout);
        return v.ok ? { ok: true, layout: v.layout, migrated: true } : v;
      }
      if (obj && obj.version === 2) {
        const rawDmd = obj.components.find((c) => c.kind === 'dmd');
        const rawLed = obj.components.find((c) => c.kind === 'source');
        const old = !rawDmd || rawDmd.mirrorTiltAxis == null || (rawLed && Number(rawLed.zMM) !== 100);
        if (old) {
          const p = migrateSource(obj);
          if (!p.ok) return p;
          const v = validateV2(p.layout);
          return v.ok ? { ok: true, layout: v.layout, migrated: true } : v;
        }
        return validateV2(obj);
      }
      return validateV2(obj);
    }

    // ==================================================================
    // analyze (groups, coaxial, readouts, rays)
    // ==================================================================
    function analyze(layout) {
      const comps = layout.components;
      const active = normalizeActive(comps, layout.active);
      const byId = (id) => comps.find((c) => c.id === id) || null;
      const led = byId(active.source), dmd = byId(active.dmd), scene = byId(active.scene), det = byId(active.detector);
      const iD = dmd ? comps.indexOf(dmd) : -1, iS = scene ? comps.indexOf(scene) : -1, iDe = det ? comps.indexOf(det) : -1;
      const lenses = comps.filter((c) => c.kind === 'lens');
      const projL = (iD >= 0 && iS >= 0) ? lenses.filter((l) => { const i = comps.indexOf(l); return i > iD && i < iS; }) : [];
      const colL = (iS >= 0 && iDe >= 0) ? lenses.filter((l) => { const i = comps.indexOf(l); return i > iS && i < iDe; }) : [];
      const freeL = lenses.filter((l) => !projL.includes(l) && !colL.includes(l));
      // active chain order: present active indices must increase source<dmd<scene<detector
      const chainIdx = [active.source, active.dmd, active.scene, active.detector]
        .map((id) => comps.findIndex((c) => c.id === id)).filter((i) => i >= 0);
      let chainOrderBad = false;
      for (let i = 1; i < chainIdx.length; i++) if (chainIdx[i] <= chainIdx[i - 1]) chainOrderBad = true;
      const projCoax = (projL.length && dmd && scene) ? coaxialCheck(dmd, projL, scene) : null;
      const colCoax = (colL.length && scene && det) ? coaxialCheck(scene, colL, det) : null;
      const okProj = projCoax && projCoax.coaxial && !chainOrderBad && led;
      const okCol = colCoax && colCoax.coaxial && !chainOrderBad && led;
      const proj = okProj ? abcd(dmd, projL, scene, projCoax.axis, led.wavelengthNm, dmd.pitchUm) : null;
      const collect = okCol ? abcd(scene, colL, det, colCoax.axis, led.wavelengthNm, null) : null;
      const gp = (led && dmd && scene && !chainOrderBad) ? traceSourceGroup(led, dmd, projL, scene) : { rays: [], blocked: 0, missed: 0 };
      const sceneMode = (scene && scene.sceneMode === 'diffuse') ? 'diffuse' : 'transmit';
      const gc = (scene && det && !chainOrderBad)
        ? (sceneMode === 'diffuse' ? traceCollectionFromScene(gp.rays, colL, det) : traceCollectionFromTransmission(gp.rays, colL, det))
        : { rays: [], blocked: 0, missed: 0 };
      return {
        comps, active, led, dmd, scene, det, projL, colL, freeL,
        projCoax, colCoax, proj, collect, sceneMode, chainOrderBad,
        missing: { source: !led, dmd: !dmd, scene: !scene, detector: !det },
        raysProj: gp.rays, raysCollect: gc.rays,
        collectBlocked: gc.blocked, collectMissed: gc.missed,
        blocked: gp.blocked + gc.blocked, missed: gp.missed + gc.missed,
      };
    }

    // ==================================================================
    // Sidebar icon (3D table line art, currentColor)
    // ==================================================================
    function BenchIcon(props) {
      const size = props.size || 18;
      return h('svg', {
        width: size, height: size, viewBox: '0 0 36 36', fill: 'none',
        stroke: 'currentColor', strokeWidth: props.active ? 2.2 : 1.7,
        strokeLinecap: 'round', strokeLinejoin: 'round', 'aria-hidden': true, style: { display: 'block' },
      },
        h('path', { d: 'M4 22 L18 15 L32 22 L18 29 Z' }),
        h('line', { x1: 18, y1: 15, x2: 18, y2: 8, opacity: 0.7 }),
        h('ellipse', { cx: 18, cy: 8, rx: 3, ry: 1.6, opacity: 0.9 }),
        h('line', { x1: 8, y1: 22, x2: 28, y2: 22, opacity: 0.4 }),
      );
    }

    // ==================================================================
    // Numeric field with local draft (v1 pattern; type=text inputMode=decimal)
    // ==================================================================
    function ParamField(props) {
      const id = useId();
      const [text, setText] = useState(String(props.value));
      const [focused, setFocused] = useState(false);
      const [bad, setBad] = useState(false);
      useEffect(() => { if (!focused) { setText(String(props.value)); setBad(false); } }, [props.value, focused]);
      return h('div', { className: 'obx-field' },
        h('label', { htmlFor: id }, props.label),
        h('input', {
          id, className: 'obx-input' + (bad ? ' bad' : ''),
          type: 'text', inputMode: 'decimal', autoComplete: 'off', spellCheck: false,
          value: text, 'aria-label': props.label,
          onFocus: () => setFocused(true),
          onChange: (e) => {
            const raw = e.target.value; setText(raw);
            if (raw === '') { setBad(false); return; }
            const v = Number(raw);
            if (Number.isFinite(v) && props.validate(v)) { setBad(false); props.onCommit(v); } else setBad(true);
          },
          onBlur: () => {
            setFocused(false);
            const v = Number(text);
            const ok = text !== '' && Number.isFinite(v) && props.validate(v);
            if (!ok && props.onInvalid) props.onInvalid();
            setText(String(props.value)); setBad(false);
          },
          onKeyDown: (e) => { if (e.key === 'Enter') e.currentTarget.blur(); },
        }));
    }

    // ==================================================================
    // Main page
    // ==================================================================
    function BenchPage(props) {
      const t = props.t;
      const initRef = useRef(null);
      if (initRef.current === null) {
        let layout = clone(EXAMPLE), restored = false, hasLegacy = false;
        try {
          const raw1 = localStorage.getItem(LS_KEY_V1);
          if (raw1) { const v1 = validateAny(JSON.parse(raw1)); hasLegacy = !!v1.ok; }
          const raw2 = localStorage.getItem(LS_KEY_V2);
          if (raw2) { const v2 = validateAny(JSON.parse(raw2)); if (v2.ok) hasLegacy = true; }
          const raw3 = localStorage.getItem(LS_KEY);
          if (raw3) { const v3 = validateV2(JSON.parse(raw3)); if (v3.ok) { layout = v3.layout; restored = true; } }
        } catch (e) { /* corrupt storage */ }
        initRef.current = { layout, restored, hasLegacy };
      }
      const [layout, setLayout] = useState(initRef.current.layout);
      const [selected, setSelected] = useState(null);
      const [cam, setCam] = useState(() => fitCamera(initRef.current.layout.tableSizeMM, initRef.current.layout.components, -55, 35));
      const [viewMode, setViewMode] = useState('3d');
      const [view2d, setView2d] = useState(() => fitView2d(initRef.current.layout.components));
      const [saveState, setSaveState] = useState('saved');
      const [toast, setToast] = useState(null);
      const [menuOpen, setMenuOpen] = useState(false);

      const svgRef = useRef(null);
      const rootRef = useRef(null);
      const fileRef = useRef(null);
      const menuRef = useRef(null);
      const camRef = useRef(cam); camRef.current = cam;
      const view2dRef = useRef(view2d); view2dRef.current = view2d;
      const viewModeRef = useRef(viewMode); viewModeRef.current = viewMode;
      const layoutRef = useRef(layout); layoutRef.current = layout;
      const dragRef = useRef(null);
      const winListeners = useRef(null);
      const urlRef = useRef(null);
      const timersRef = useRef([]);
      const idCounter = useRef(0);
      const toastTimer = useRef(null);
      const saveTimer = useRef(null);

      const showToast = (msg, kind) => {
        setToast({ msg, kind: kind || 'info' });
        if (toastTimer.current) clearTimeout(toastTimer.current);
        toastTimer.current = setTimeout(() => { toastTimer.current = null; setToast(null); }, 2600);
      };
      const fitTable = (lay, az, el) => {
        const c = camRef.current;
        setCam(fitCamera(lay.tableSizeMM, lay.components, az != null ? az : c.az, el != null ? el : c.el));
      };
      const fit2d = (lay) => setView2d(fitView2d((lay || layoutRef.current).components));
      const switchView = (mode) => {
        if (mode === viewModeRef.current) return;
        detachWindow(); dragRef.current = null;
        if (mode === '2d') fit2d();
        setViewMode(mode);
      };

      useEffect(() => {
        fitTable(initRef.current.layout, -55, 35);
        if (initRef.current.restored) showToast(t('save.restored'));
        else if (initRef.current.hasLegacy) showToast(t('save.legacyAvailable'));
        // eslint-disable-next-line
      }, []);

      useEffect(() => {
        setSaveState('saving');
        if (saveTimer.current) clearTimeout(saveTimer.current);
        saveTimer.current = setTimeout(() => {
          saveTimer.current = null;
          try { localStorage.setItem(LS_KEY, JSON.stringify(layout)); setSaveState('saved'); }
          catch (e) { setSaveState('failed'); }
        }, 400);
        return () => { if (saveTimer.current) { clearTimeout(saveTimer.current); saveTimer.current = null; } };
      }, [layout]);

      // wheel zoom (native passive:false); re-mounts on view switch so the
      // listener always belongs to the currently rendered SVG.
      useEffect(() => {
        const svg = svgRef.current; if (!svg) return;
        const onWheel = (e) => {
          e.preventDefault();
          if (viewModeRef.current === '2d') {
            const pt = svgPoint(svg, e); if (!pt) return;
            const v = view2dRef.current;
            const frac = clamp((pt.x - P2.left) / P2_W, 0, 1);
            const mm = v.x0 + frac * v.span;
            const span = clamp(v.span * Math.exp(e.deltaY * 0.0015), V2_MIN_SPAN, V2_MAX_SPAN);
            setView2d({ x0: mm - frac * span, span });
          } else {
            const c = camRef.current;
            setCam(Object.assign({}, c, { R: clamp(c.R * Math.exp(e.deltaY * 0.0015), 100, 50000) }));
          }
        };
        svg.addEventListener('wheel', onWheel, { passive: false });
        return () => svg.removeEventListener('wheel', onWheel);
      }, [viewMode]);

      useEffect(() => () => {
        try { localStorage.setItem(LS_KEY, JSON.stringify(layoutRef.current)); } catch (e) { /* unavailable */ }
        detachWindow();
        if (toastTimer.current) { clearTimeout(toastTimer.current); toastTimer.current = null; }
        for (const tid of timersRef.current) clearTimeout(tid);
        if (urlRef.current) { URL.revokeObjectURL(urlRef.current); urlRef.current = null; }
      }, []);

      function svgPoint(svg, e) {
        if (!svg || !svg.createSVGPoint || !svg.getScreenCTM) return null;
        const p = svg.createSVGPoint(); p.x = e.clientX; p.y = e.clientY;
        const ctm = svg.getScreenCTM();
        return ctm ? p.matrixTransform(ctm.inverse()) : null;
      }
      // v8 device menu: close on outside pointerdown or Escape (no body append).
      useEffect(() => {
        if (!menuOpen) return;
        const onDown = (e) => { if (menuRef.current && !menuRef.current.contains(e.target)) setMenuOpen(false); };
        const onKey = (e) => { if (e.key === 'Escape') setMenuOpen(false); };
        window.addEventListener('pointerdown', onDown);
        window.addEventListener('keydown', onKey);
        return () => { window.removeEventListener('pointerdown', onDown); window.removeEventListener('keydown', onKey); };
      }, [menuOpen]);
      function attachWindow() {
        detachWindow();
        const move = (e) => onDragMove(e);
        const up = (e) => { const d = dragRef.current; dragRef.current = null; detachWindow(); if (d && (d.mode === 'orbit' || d.mode === 'pan2d') && !d.moved) setSelected(null); };
        const cancel = () => { dragRef.current = null; detachWindow(); };
        window.addEventListener('pointermove', move);
        window.addEventListener('pointerup', up);
        window.addEventListener('pointercancel', cancel);
        winListeners.current = { move, up, cancel };
      }
      function detachWindow() {
        if (winListeners.current) {
          window.removeEventListener('pointermove', winListeners.current.move);
          window.removeEventListener('pointerup', winListeners.current.up);
          window.removeEventListener('pointercancel', winListeners.current.cancel);
          winListeners.current = null;
        }
      }
      function onDragMove(e) {
        const d = dragRef.current; if (!d || !svgRef.current) return;
        const pt = svgPoint(svgRef.current, e); if (!pt) return;
        const dx = pt.x - d.startX, dy = pt.y - d.startY;
        if (Math.abs(dx) > 3 || Math.abs(dy) > 3) d.moved = true;
        const c = camRef.current;
        if (d.mode === 'orbit') {
          setCam(Object.assign({}, c, { az: d.startCam.az + dx * 0.3, el: clamp(d.startCam.el - dy * 0.3, 5, 89.5) }));
        } else if (d.mode === 'pan') {
          const { right, upv } = camBasis(c);
          const scale = c.R / FPX;
          const T = vadd(d.startCam.T, vadd(vscale(right, -dx * scale), vscale(upv, dy * scale)));
          setCam(Object.assign({}, c, { T }));
        } else if (d.mode === 'device') {
          const w = pointerToWorld(c, pt.x, pt.y, d.zPlane);
          if (!w) return;
          const L = layoutRef.current.tableSizeMM;
          const nx = clamp(w[0] + d.offX, 0, L), ny = clamp(w[1] + d.offY, 0, L);
          setLayout((prev) => ({ version: 2, tableSizeMM: prev.tableSizeMM, active: prev.active, components: prev.components.map((cc) => cc.id === d.id ? Object.assign({}, cc, { xMM: nx, yMM: ny }) : cc) }));
        } else if (d.mode === 'pan2d') {
          const v = d.startView;
          setView2d({ x0: v.x0 - (pt.x - d.startX) / P2_W * v.span, span: v.span });
        } else if (d.mode === 'device2d') {
          const v = view2dRef.current;
          const L = layoutRef.current.tableSizeMM;
          const nx = clamp(v.x0 + (pt.x - P2.left) / P2_W * v.span + d.offX, 0, L);
          const ny = clamp((P2.bottom - pt.y) / P2_H * L + d.offY, 0, L);
          setLayout((prev) => ({ version: 2, tableSizeMM: prev.tableSizeMM, active: prev.active, components: prev.components.map((cc) => cc.id === d.id ? Object.assign({}, cc, { xMM: nx, yMM: ny }) : cc) }));
        } else if (d.mode === 'axis2d') {
          const v = view2dRef.current;
          const L = layoutRef.current.tableSizeMM;
          if (d.axis === 'x') {
            const nx = clamp(v.x0 + (pt.x - P2.left) / P2_W * v.span + d.off, 0, L);
            setLayout((prev) => ({ version: 2, tableSizeMM: prev.tableSizeMM, active: prev.active, components: prev.components.map((cc) => cc.id === d.id ? Object.assign({}, cc, { xMM: nx }) : cc) }));
          } else {
            const ny = clamp((P2.bottom - pt.y) / P2_H * L + d.off, 0, L);
            setLayout((prev) => ({ version: 2, tableSizeMM: prev.tableSizeMM, active: prev.active, components: prev.components.map((cc) => cc.id === d.id ? Object.assign({}, cc, { yMM: ny }) : cc) }));
          }
        }
      }
      function startBlank(e) {
        if (!svgRef.current) return;
        const pt = svgPoint(svgRef.current, e); if (!pt) return;
        const pan = e.button === 2 || e.shiftKey;
        dragRef.current = { mode: pan ? 'pan' : 'orbit', startX: pt.x, startY: pt.y, startCam: Object.assign({}, camRef.current), moved: false };
        attachWindow();
      }
      function startDeviceDrag(e, comp) {
        e.stopPropagation(); e.preventDefault();
        if (!svgRef.current) return;
        setSelected(comp.id);
        const pt = svgPoint(svgRef.current, e); if (!pt) return;
        const c = camRef.current;
        const w = pointerToWorld(c, pt.x, pt.y, comp.zMM);
        const offX = w ? comp.xMM - w[0] : 0, offY = w ? comp.yMM - w[1] : 0;
        dragRef.current = { mode: 'device', id: comp.id, zPlane: comp.zMM, offX, offY, startX: pt.x, startY: pt.y, moved: false };
        attachWindow();
      }
      // 2D axis view: blank drag pans x; device drag changes xMM only.
      function startBlank2d(e) {
        if (!svgRef.current) return;
        const pt = svgPoint(svgRef.current, e); if (!pt) return;
        dragRef.current = { mode: 'pan2d', startX: pt.x, startY: pt.y, startView: Object.assign({}, view2dRef.current), moved: false };
        attachWindow();
      }
      function startDeviceDrag2d(e, comp) {
        e.stopPropagation(); e.preventDefault();
        if (!svgRef.current) return;
        setSelected(comp.id);
        const pt = svgPoint(svgRef.current, e); if (!pt) return;
        const v = view2dRef.current;
        const L = layoutRef.current.tableSizeMM;
        const mmX = v.x0 + (pt.x - P2.left) / P2_W * v.span;
        const mmY = (P2.bottom - pt.y) / P2_H * L;
        dragRef.current = { mode: 'device2d', id: comp.id, offX: comp.xMM - mmX, offY: comp.yMM - mmY, startX: pt.x, startY: pt.y, moved: false };
        attachWindow();
      }
      // Axis projection handle: drag changes only that axis coordinate.
      function startAxisDrag(e, comp, axis) {
        e.stopPropagation(); e.preventDefault();
        if (!svgRef.current) return;
        setSelected(comp.id);
        const pt = svgPoint(svgRef.current, e); if (!pt) return;
        const v = view2dRef.current;
        const L = layoutRef.current.tableSizeMM;
        const off = axis === 'x'
          ? comp.xMM - (v.x0 + (pt.x - P2.left) / P2_W * v.span)
          : comp.yMM - ((P2.bottom - pt.y) / P2_H * L);
        dragRef.current = { mode: 'axis2d', axis, id: comp.id, off, startX: pt.x, startY: pt.y, moved: false };
        attachWindow();
      }

      // ----- toolbar / panel actions -----
      function uniqueId() { idCounter.current += 1; return 'lens_' + Date.now().toString(36) + '_' + idCounter.current; }
      function addLens(group) {
        const comps = layout.components;
        const a = analyze(layout);
        const groupL = group === 'proj' ? a.projL : a.colL;
        const obj = group === 'proj' ? a.dmd : a.scene;
        let insertIdx;
        if (groupL.length) insertIdx = comps.indexOf(groupL[groupL.length - 1]) + 1;
        else insertIdx = comps.indexOf(obj) + 1;
        const prev = comps[insertIdx - 1], next = comps[insertIdx];
        const x = next ? (prev.xMM + next.xMM) / 2 : prev.xMM + 100;
        const nl = {
          id: uniqueId(), kind: 'lens', xMM: clamp(x, 0, layout.tableSizeMM), yMM: prev.yMM, zMM: prev.zMM,
          yawDeg: prev.yawDeg, pitchDeg: prev.pitchDeg, focalMM: 100, apertureMM: 20,
        };
        const cs = comps.slice(); cs.splice(insertIdx, 0, nl);
        const nextLayout = { version: 2, tableSizeMM: layout.tableSizeMM, active: layout.active, components: cs };
        setLayout(nextLayout); setSelected(nl.id); showToast(t('save.lensAdded'));
        const p = projectPoint(camRef.current, center(nl));
        if (!p || p.x < 0 || p.x > VIEW_W || p.y < 0 || p.y > VIEW_H) fitTable(nextLayout);
        if (viewModeRef.current === '2d') {
          const v2 = view2dRef.current;
          if (nl.xMM < v2.x0 || nl.xMM > v2.x0 + v2.span) fit2d(nextLayout);
        }
      }
      // v8: delete any kind; if the active device of a kind is removed, fall back
      // to the first remaining of that kind, else null (missing-part warning).
      function deleteDevice(id) {
        const sel = layout.components.find((c) => c.id === id);
        if (!sel) return;
        const cs = layout.components.filter((c) => c.id !== id);
        const active = normalizeActive(cs, layout.active);
        setLayout({ version: 2, tableSizeMM: layout.tableSizeMM, active, components: cs });
        if (selected === id) setSelected(null);
        showToast(t('save.deviceDeleted', { name: devName(sel) }));
      }
      function delLens() { if (selComp && selComp.kind === 'lens') deleteDevice(selComp.id); }
      // v8: reorder any device in the chain list.
      function moveDevice(id, dir) {
        const cs = layout.components.slice();
        const i = cs.findIndex((c) => c.id === id);
        const j = i + dir;
        if (i < 0 || j < 0 || j >= cs.length) return;
        const tmp = cs[i]; cs[i] = cs[j]; cs[j] = tmp;
        setLayout({ version: 2, tableSizeMM: layout.tableSizeMM, active: layout.active, components: cs });
        showToast(t('save.orderMoved'));
      }
      function moveLens(id, dir) { moveDevice(id, dir); }
      function setActive(kind, id) {
        setLayout((prev) => ({ version: 2, tableSizeMM: prev.tableSizeMM, active: Object.assign({}, prev.active, { [kind]: id }), components: prev.components }));
      }
      // v8: add a device of any kind. z=100, yaw/pitch=0; position offset >=50mm
      // from the active same-kind device (or a default). New device becomes active
      // only if its kind had none; otherwise it is a standby (gray).
      function addDevice(kind) {
        const L = layout.tableSizeMM;
        const a = analyze(layout);
        const ref = { source: a.led, dmd: a.dmd, scene: a.scene, detector: a.det }[kind];
        const id = kind + '_' + Date.now().toString(36) + '_' + (idCounter.current += 1);
        const base = ref ? { x: ref.xMM, y: ref.yMM } : { source: { x: 173.08, y: 632.54 }, dmd: { x: 100, y: 600 }, scene: { x: 900, y: 600 }, detector: { x: 1150, y: 600 } }[kind];
        let x = clamp(base.x + 60, 0, L), y = clamp(base.y, 0, L);
        if (ref && Math.abs(x - ref.xMM) < 50) x = clamp(ref.xMM + 60, 0, L);
        const dev = { id, kind, xMM: x, yMM: y, zMM: 100, yawDeg: 0, pitchDeg: 0 };
        if (kind === 'source') Object.assign(dev, { wavelengthNm: 550, powerW: 0.3 });
        else if (kind === 'dmd') Object.assign(dev, { pitchUm: 7.6, nPix: 1024, mirrorTiltDeg: 12, mirrorTiltAxis: 'u', fillFactor: 0.92, contrastRatio: 1000 });
        else if (kind === 'scene') Object.assign(dev, { sizeMM: 54.48, sceneMode: 'transmit' });
        else if (kind === 'detector') Object.assign(dev, { sizeMM: 50 });
        const hadKind = layout.components.some((c) => c.kind === kind);
        // Insert near the active same-kind peer so activating it keeps a valid chain
        // order and lens groups (which are bounded by array index): source before
        // the active DMD; dmd/scene/detector right after their active peer.
        const idxOf = (id) => layout.components.findIndex((c) => c.id === id);
        let insertIdx;
        if (kind === 'source') insertIdx = a.dmd ? idxOf(a.dmd.id) : 0;
        else if (kind === 'dmd') insertIdx = a.dmd ? idxOf(a.dmd.id) + 1 : (a.scene ? idxOf(a.scene.id) : layout.components.length);
        else if (kind === 'scene') insertIdx = a.scene ? idxOf(a.scene.id) + 1 : (a.det ? idxOf(a.det.id) : layout.components.length);
        else insertIdx = a.det ? idxOf(a.det.id) + 1 : layout.components.length;
        const cs = layout.components.slice(); cs.splice(insertIdx, 0, dev);
        const active = hadKind ? layout.active : Object.assign({}, layout.active, { [kind]: id });
        const next = { version: 2, tableSizeMM: L, active: normalizeActive(cs, active), components: cs };
        setLayout(next); setSelected(id);
        showToast(t(hadKind ? 'save.deviceAddedStandby' : 'save.deviceAddedActive', { name: t('kind.' + kind) }));
        const p = projectPoint(camRef.current, center(dev));
        if (!p || p.x < 0 || p.x > VIEW_W || p.y < 0 || p.y > VIEW_H) fitTable(next);
        if (viewModeRef.current === '2d') { const v2 = view2dRef.current; if (dev.xMM < v2.x0 || dev.xMM > v2.x0 + v2.span) fit2d(next); }
      }
      function resetExample() {
        if (!window.confirm(t('confirmReset'))) return;
        const ex = clone(EXAMPLE);
        setLayout(ex); setSelected(null); fitTable(ex, -55, 35); fit2d(ex); showToast(t('save.resetDone'));
      }
      function importLegacy() {
        try {
          const raw2 = localStorage.getItem(LS_KEY_V2);
          const raw1 = localStorage.getItem(LS_KEY_V1);
          const raw = raw2 || raw1;
          if (!raw) { showToast(t('save.legacyNone'), 'error'); return; }
          const v = validateAny(JSON.parse(raw));
          if (!v.ok) throw new Error('bad');
          setLayout(v.layout); setSelected(null); fitTable(v.layout, -55, 35); fit2d(v.layout);
          showToast(t('save.migrated'));
        } catch (e) { showToast(t('save.importError'), 'error'); }
      }
      function alignToAxis() {
        const a = analyze(layout);
        const dmd = a.dmd, scene = a.scene, det = a.det;
        if (!dmd) { showToast(t('warn.noDmd'), 'error'); return; }
        const cs = layout.components.map((c) => (c.kind === 'source') ? c : Object.assign({}, c, { yMM: dmd.yMM, zMM: 100, yawDeg: 0, pitchDeg: 0 }));
        let next;
        if (scene && det && dmd.xMM < scene.xMM && scene.xMM < det.xMM) {
          const lenses = cs.filter((c) => c.kind === 'lens');
          const proj = lenses.filter((l) => l.xMM > dmd.xMM && l.xMM < scene.xMM).sort((p, q) => p.xMM - q.xMM);
          const coll = lenses.filter((l) => l.xMM > scene.xMM && l.xMM < det.xMM).sort((p, q) => p.xMM - q.xMM);
          const other = lenses.filter((l) => !proj.includes(l) && !coll.includes(l));
          const srcA = cs.find((c) => c.id === a.active.source);
          const dmdA = cs.find((c) => c.id === dmd.id), sceneA = cs.find((c) => c.id === scene.id), detA = cs.find((c) => c.id === det.id);
          const head = [srcA, dmdA, ...proj, sceneA, ...coll, detA].filter(Boolean);
          const rest = cs.filter((c) => !head.includes(c));
          next = { version: 2, tableSizeMM: layout.tableSizeMM, active: layout.active, components: head.concat(rest) };
        } else {
          next = { version: 2, tableSizeMM: layout.tableSizeMM, active: layout.active, components: cs };
        }
        setLayout(next); showToast(t('save.aligned'));
      }
      function setTableSize(v) {
        const L = clamp(v, 300, 10000);
        let clamped = false;
        const cs = layout.components.map((c) => {
          const x = clamp(c.xMM, 0, L), y = clamp(c.yMM, 0, L);
          if (x !== c.xMM || y !== c.yMM) clamped = true;
          return Object.assign({}, c, { xMM: x, yMM: y });
        });
        const next = { version: 2, tableSizeMM: L, active: layout.active, components: cs };
        setLayout(next); fitTable(next); fit2d(next);
        showToast(clamped ? t('save.tableClamped') : t('save.tableSet', { value: fnum(L, 0) }));
      }
      function exportJSON() {
        try {
          if (!rootRef.current) return;
          const blob = new Blob([JSON.stringify(layout, null, 2)], { type: 'application/json' });
          const url = URL.createObjectURL(blob);
          if (urlRef.current) URL.revokeObjectURL(urlRef.current);
          urlRef.current = url;
          const a = document.createElement('a');
          a.href = url; a.download = 'optics-bench-layout.json';
          rootRef.current.appendChild(a); a.click(); a.remove();
          const tid = setTimeout(() => { URL.revokeObjectURL(url); if (urlRef.current === url) urlRef.current = null; }, 1000);
          timersRef.current.push(tid);
          showToast(t('save.exported'));
        } catch (e) { showToast(t('save.importError'), 'error'); }
      }
      function onImportFile(e) {
        const file = e.target.files && e.target.files[0];
        e.target.value = '';
        if (!file) return;
        const reader = new FileReader();
        reader.onload = () => {
          try {
            const v = validateAny(JSON.parse(String(reader.result)));
            if (!v.ok) throw new Error('bad');
            setLayout(v.layout); setSelected(null); fitTable(v.layout, -55, 35); fit2d(v.layout);
            showToast(v.migrated ? t('save.migrated') : t('save.imported'));
          } catch (err) { showToast(t('save.importError'), 'error'); }
        };
        reader.onerror = () => showToast(t('save.importError'), 'error');
        reader.readAsText(file);
      }
      function updateParam(id, key, v) {
        const L = layout.tableSizeMM;
        if (key === 'sceneMode') {
          if (v !== 'transmit' && v !== 'diffuse') return;
          setLayout((prev) => ({ version: 2, tableSizeMM: prev.tableSizeMM, active: prev.active, components: prev.components.map((c) => c.id === id ? Object.assign({}, c, { sceneMode: v }) : c) }));
          return;
        }
        if (key === 'xMM' || key === 'yMM') {
          const cv = clamp(v, 0, L);
          setLayout((prev) => ({ version: 2, tableSizeMM: prev.tableSizeMM, active: prev.active, components: prev.components.map((c) => c.id === id ? Object.assign({}, c, { [key]: cv }) : c) }));
          if (Math.abs(cv - v) > 1e-9) showToast(t('save.clamped', { value: fnum(cv, 1) }));
          return;
        }
        const rule = PARAM_RULES[key];
        if (rule && !rule(v, L)) { showToast(t('save.invalidParam'), 'error'); return; }
        setLayout((prev) => ({ version: 2, tableSizeMM: prev.tableSizeMM, active: prev.active, components: prev.components.map((c) => c.id === id ? Object.assign({}, c, { [key]: v }) : c) }));
      }

      // ----- derived -----
      const a = useMemo(() => analyze(layout), [layout]);
      const L = layout.tableSizeMM;
      const selComp = layout.components.find((c) => c.id === selected) || null;
      function devName(c) {
        if (c.kind === 'lens') {
          const pi = a.projL.findIndex((l) => l.id === c.id);
          if (pi >= 0) return t('kind.lensProj') + (a.projL.length > 1 ? ' ' + (pi + 1) : '');
          const ci = a.colL.findIndex((l) => l.id === c.id);
          if (ci >= 0) return t('kind.lensCollect') + (a.colL.length > 1 ? ' ' + (ci + 1) : '');
          return t('kind.lensFree');
        }
        return t('kind.' + c.kind);
      }

      // warnings (missing active parts / chain order first, then coaxial/defocus/NA)
      const warnings = [];
      if (a.missing.source) warnings.push(t('warn.noSource'));
      if (a.missing.dmd) warnings.push(t('warn.noDmd'));
      if (a.missing.scene) warnings.push(t('warn.noScene'));
      if (a.missing.detector) warnings.push(t('warn.noDetector'));
      if (a.chainOrderBad) warnings.push(t('warn.chainOrder'));
      if (!a.missing.dmd && !a.missing.scene && !a.projL.length) warnings.push(t('warn.noProj'));
      if (!a.missing.scene && !a.missing.detector && !a.colL.length) warnings.push(t('warn.noCollect'));
      if (a.projCoax && a.projCoax.orderBad) warnings.push(t('warn.orderProj'));
      else if (a.projCoax && !a.projCoax.coaxial) warnings.push(t('warn.notCoaxProj', { offset: fnum(a.projCoax.maxOff, 2), angle: fnum(a.projCoax.maxAng, 2) }));
      if (a.colCoax && a.colCoax.orderBad) warnings.push(t('warn.orderCollect'));
      else if (a.colCoax && !a.colCoax.coaxial) warnings.push(t('warn.notCoaxCollect', { offset: fnum(a.colCoax.maxOff, 2), angle: fnum(a.colCoax.maxAng, 2) }));
      if (a.proj && !a.proj.real) warnings.push(t('warn.noRealProj'));
      if (a.collect && !a.collect.real) warnings.push(t('warn.noRealCollect'));
      if (a.proj && a.proj.real && Math.abs(a.proj.defocus) > 0.01) warnings.push(t('warn.sceneDefocus', { value: fnum(a.proj.defocus, 2) }));
      if (a.collect && a.collect.real && Math.abs(a.collect.defocus) > 0.01) warnings.push(t('warn.detDefocus', { value: fnum(a.collect.defocus, 2) }));
      for (const na of [a.proj && a.proj.naobj, a.proj && a.proj.naimg, a.collect && a.collect.naobj]) {
        if (na != null && na > 0.9) warnings.push(t('warn.na', { value: fnum(na, 3) }));
      }
      for (const l of a.freeL) warnings.push(t('warn.unassigned', { name: devName(l) }));
      if (a.sceneMode === 'transmit' && a.colL.length && a.collectBlocked > 0)
        warnings.push(t('warn.collectCut', { blocked: a.collectBlocked }));

      // ----- 3D rendering -----
      const proj = (P) => projectPoint(cam, P);
      function polyStr(pts3) { const s = pts3.map(proj).filter(Boolean); return s.length >= 2 ? s.map((p) => p.x.toFixed(2) + ',' + p.y.toFixed(2)).join(' ') : null; }

      // table grid
      function tableEls() {
        const els = [];
        const corners = [[0, 0, 0], [L, 0, 0], [L, L, 0], [0, L, 0]];
        const cs = corners.map(proj);
        if (cs.every(Boolean)) {
          els.push(h('polygon', { key: 'top', points: cs.map((p) => p.x.toFixed(1) + ',' + p.y.toFixed(1)).join(' '), fill: 'var(--dsw-alias-bg-layer-2)', opacity: 0.55, stroke: 'var(--dsw-alias-border-l2)', strokeWidth: 1.5 }));
        }
        let step = 100; if (L / step > 40) step = Math.ceil(L / 40 / 100) * 100;
        const lines = [];
        for (let g = step; g < L; g += step) {
          lines.push([[g, 0, 0], [g, L, 0]]);
          lines.push([[0, g, 0], [L, g, 0]]);
        }
        lines.forEach((ln, i) => { const s = polyStr(ln); if (s) els.push(h('polyline', { key: 'g' + i, points: s, fill: 'none', stroke: 'var(--dsw-alias-border-l1)', strokeWidth: 0.6, opacity: 0.7 })); });
        // holes (cap ~600)
        const n = Math.floor(L / step);
        let stride = 1; while ((n + 1) * (n + 1) / (stride * stride) > 600) stride++;
        for (let gx = 0; gx <= L; gx += step * stride) for (let gy = 0; gy <= L; gy += step * stride) {
          const p = proj([gx, gy, 0]); if (p) els.push(h('circle', { key: 'h' + gx + '_' + gy, cx: p.x.toFixed(1), cy: p.y.toFixed(1), r: 1.1, fill: 'var(--dsw-alias-border-l2)', opacity: 0.8 }));
        }
        const c0 = proj([0, 0, 0]), cX = proj([L, 0, 0]), cY = proj([0, L, 0]);
        if (c0 && cX) els.push(h('text', { key: 'ax', x: cX.x + 6, y: cX.y, fontSize: 11, fill: 'var(--dsw-alias-label-secondary)' }, 'x'));
        if (c0 && cY) els.push(h('text', { key: 'ay', x: cY.x - 12, y: cY.y, fontSize: 11, fill: 'var(--dsw-alias-label-secondary)' }, 'y'));
        if (c0) els.push(h('text', { key: 'sz', x: c0.x, y: c0.y + 18, fontSize: 11, fill: 'var(--dsw-alias-label-secondary)' }, t('table.size', { value: fnum(L, 0) })));
        return els;
      }

      function activePoly(c) {
        const C = center(c), bb = compBasis(c), hs = halfSize(c);
        if (c.kind === 'lens') {
          const pts = []; for (let k = 0; k < 28; k++) { const ang = 2 * Math.PI * k / 28; pts.push(vadd(C, vadd(vscale(bb.r, hs * Math.cos(ang)), vscale(bb.u, hs * Math.sin(ang))))); }
          return pts;
        }
        if (c.kind === 'source') return null;
        return [vadd(C, vadd(vscale(bb.r, hs), vscale(bb.u, hs))), vadd(C, vadd(vscale(bb.r, -hs), vscale(bb.u, hs))),
          vadd(C, vadd(vscale(bb.r, -hs), vscale(bb.u, -hs))), vadd(C, vadd(vscale(bb.r, hs), vscale(bb.u, -hs)))];
      }
      const DEV_FILL = { lens: 'rgba(56,189,248,0.16)', dmd: 'rgba(100,116,139,0.55)', scene: 'rgba(156,163,175,0.55)', detector: 'rgba(16,185,129,0.5)', source: '#f59e0b' };
      const DEV_STROKE = { lens: '#38bdf8', dmd: '#cbd5e1', scene: '#9ca3af', detector: '#10b981', source: '#fbbf24' };
      // v8: a non-lens device is "standby" (gray) unless it is the active one of its kind.
      const isStandby = (c) => c.kind !== 'lens' && a.active[c.kind] !== c.id;

      function deviceEls() {
        const order = a.comps.map((c) => ({ c, depth: camDepth(cam, center(c)) })).sort((x, y) => y.depth - x.depth);
        const els = [];
        for (const { c } of order) {
          const C = center(c), pc = proj(C); if (!pc) continue;
          const foot = proj([c.xMM, c.yMM, 0]);
          const isSel = c.id === selected;
          const g = [];
          if (foot) {
            g.push(h('ellipse', { key: 'foot', cx: foot.x, cy: foot.y, rx: 5, ry: 2.5, fill: 'var(--dsw-alias-border-l2)', opacity: 0.7 }));
            g.push(h('line', { key: 'post', x1: foot.x, y1: foot.y, x2: pc.x, y2: pc.y, stroke: 'var(--dsw-alias-border-l2)', strokeWidth: 1.4 }));
          }
          const poly = activePoly(c);
          if (poly) {
            const s = polyStr(poly);
            if (s) {
              const pp = poly.map(proj).filter(Boolean);
              let tiny = false;
              if (pp.length) {
                let x0 = Infinity, x1 = -Infinity, y0 = Infinity, y1 = -Infinity;
                for (const q of pp) { x0 = Math.min(x0, q.x); x1 = Math.max(x1, q.x); y0 = Math.min(y0, q.y); y1 = Math.max(y1, q.y); }
                tiny = (x1 - x0) < 9 || (y1 - y0) < 9;
              }
              if (tiny) g.push(h('circle', { key: 'minsize', cx: pc.x, cy: pc.y, r: 5, fill: 'none', stroke: isSel ? 'var(--dsw-alias-brand-primary)' : DEV_STROKE[c.kind], strokeWidth: 1.2, opacity: 0.9 }));
              g.push(h('polygon', { key: 'face', points: s, fill: DEV_FILL[c.kind], stroke: isSel ? 'var(--dsw-alias-brand-primary)' : DEV_STROKE[c.kind], strokeWidth: isSel ? 2.6 : 1.4, style: { cursor: 'grab' }, onPointerDown: (e) => startDeviceDrag(e, c) }));
            }
          } else {
            g.push(h('circle', { key: 'face', cx: pc.x, cy: pc.y, r: 6, fill: DEV_FILL.source, stroke: isSel ? 'var(--dsw-alias-brand-primary)' : DEV_STROKE.source, strokeWidth: isSel ? 2.6 : 1.4, style: { cursor: 'grab' }, onPointerDown: (e) => startDeviceDrag(e, c) }));
            g.push(h('circle', { key: 'glow', cx: pc.x, cy: pc.y, r: 10, fill: 'none', stroke: DEV_STROKE.source, strokeWidth: 1, opacity: 0.4 }));
          }
          els.push(h('g', { key: 'dev' + c.id, opacity: isStandby(c) ? 0.4 : 1 }, g));
        }
        return els;
      }
      function rayEls(rays, color) {
        const els = [];
        rays.forEach((r, i) => {
          const segs = clipPolyline(cam, r.pts);
          const bad = r.status !== 'ok';
          segs.forEach((s, j) => els.push(h('polyline', {
            key: color + i + '_' + j, points: s, fill: 'none', stroke: color,
            strokeWidth: bad ? 1 : 1.3, strokeDasharray: bad ? '4 3' : null, opacity: bad ? 0.35 : 0.55,
          })));
          if (r.status === 'missed' && r.end) { const p = proj(r.end); if (p) els.push(h('path', { key: 'x' + i, d: 'M' + (p.x - 3) + ' ' + (p.y - 3) + ' l6 6 M' + (p.x + 3) + ' ' + (p.y - 3) + ' l-6 6', stroke: color, strokeWidth: 1, opacity: 0.6 })); }
        });
        return els;
      }
      function labelEls() {
        const placed = [];
        const estW = (s) => { let w = 6; for (const ch of String(s)) w += /[\u3400-\u9fff]/.test(ch) ? 11 : 6.2; return w; };
        const els = [];
        for (const c of a.comps) {
          const pc = proj(center(c)); if (!pc) continue;
          const name = devName(c), w = estW(name);
          const baseY = pc.y - 16;
          let y = baseY, ok = false;
          for (let row = 0; row < 6; row++) { y = baseY - row * 15; if (y < 8) break; if (!placed.some((p) => Math.abs(p.x - pc.x) < (p.w + w) / 2 && Math.abs(p.y - y) < 13)) { ok = true; break; } }
          if (!ok) y = Math.max(8, baseY - 75);
          placed.push({ x: pc.x, y, w });
          els.push(h('line', { key: 'ld' + c.id, x1: pc.x, y1: pc.y - 6, x2: pc.x, y2: y + 3, stroke: 'var(--dsw-alias-border-l2)', strokeWidth: 0.7, opacity: 0.7 }));
          els.push(h('text', { key: 'lb' + c.id, x: pc.x, y, textAnchor: 'middle', fontSize: 11, fill: c.id === selected ? 'var(--dsw-alias-brand-primary)' : 'var(--dsw-alias-label-secondary)' }, name));
        }
        return els;
      }
      function hitEls() {
        return a.comps.map((c) => {
          const pc = proj(center(c)); if (!pc) return null;
          return h('circle', { key: 'hit' + c.id, cx: pc.x, cy: pc.y, r: 14, fill: 'transparent', style: { cursor: 'grab' }, onPointerDown: (e) => startDeviceDrag(e, c) });
        }).filter(Boolean);
      }

      const canvas3d = h('svg', {
        ref: svgRef, className: 'obx-svg', viewBox: '0 0 ' + VIEW_W + ' ' + VIEW_H,
        preserveAspectRatio: 'xMidYMid meet', onPointerDown: startBlank,
        onContextMenu: (e) => e.preventDefault(),
      },
        tableEls(),
        deviceEls(),
        rayEls(a.raysProj, RAY_PROJ),
        rayEls(a.raysCollect, RAY_COLLECT),
        labelEls(),
        hitEls(),
        h('g', { transform: 'translate(16,18)' },
          h('line', { x1: 0, y1: 0, x2: 20, y2: 0, stroke: RAY_PROJ, strokeWidth: 2 }),
          h('text', { x: 26, y: 4, fontSize: 11, fill: 'var(--dsw-alias-label-secondary)' }, t('legend.proj')),
          h('line', { x1: 120, y1: 0, x2: 140, y2: 0, stroke: RAY_COLLECT, strokeWidth: 2 }),
          h('text', { x: 146, y: 4, fontSize: 11, fill: 'var(--dsw-alias-label-secondary)' }, t('legend.collect')),
          h('text', { x: 270, y: 4, fontSize: 11, fill: 'var(--dsw-alias-label-secondary)' }, t('legend.bad', { b: a.blocked, m: a.missed })),
        ),
        h('text', { x: 16, y: VIEW_H - 12, fontSize: 10, fill: 'var(--dsw-alias-label-secondary)' }, t('note.hint3d')),
      );

      // ----- 2D x–y view: x true distance (view2d shared), y spans the table 0..L -----
      const sx2 = (xMM) => P2.left + (xMM - view2d.x0) / view2d.span * P2_W;
      // Image planes (when the group is coaxial): dashed vertical guide at the
      // computed image x, so defocus is visible in the 2D view, not only in text.
      const projImgX = (a.proj && a.proj.real && a.projCoax && a.projCoax.coaxial)
        ? a.dmd.xMM + a.projCoax.axis[0] * a.proj.sImgAbs : null;
      const colImgX = (a.collect && a.collect.real && a.colCoax && a.colCoax.coaxial)
        ? a.scene.xMM + a.colCoax.axis[0] * a.collect.sImgAbs : null;
      const inView2 = (x) => x != null && x >= view2d.x0 && x <= view2d.x0 + view2d.span;
      const imgPlaneEls = [];
      for (const [key, x] of [['ip', projImgX], ['ic', colImgX]]) {
        if (!inView2(x)) continue;
        const sx = sx2(x);
        imgPlaneEls.push(h('line', { key: key + 'l', x1: sx, y1: P2.top, x2: sx, y2: P2.bottom, stroke: 'var(--dsw-alias-state-success-primary)', strokeWidth: 1, strokeDasharray: '4 4', opacity: 0.75 }));
        imgPlaneEls.push(h('text', { key: key + 't', x: sx, y: P2.top - 4, textAnchor: 'middle', fontSize: 10, fill: 'var(--dsw-alias-state-success-primary)' }, t('note.imageplane2d')));
      }
      function ticks2d() {
        const els = [];
        const step = niceStep(view2d.span / 10);
        const start = Math.ceil(view2d.x0 / step) * step;
        let count = 0;
        for (let g = start; g <= view2d.x0 + view2d.span && count < 25; g += step, count++) {
          const x = sx2(g);
          els.push(h('line', { key: 'tk' + g, x1: x, y1: P2.bottom, x2: x, y2: P2.bottom + 5, stroke: 'var(--dsw-alias-border-l2)', strokeWidth: 1 }));
          els.push(h('text', { key: 'tl' + g, x, y: P2.bottom + 18, textAnchor: 'middle', fontSize: 10, fill: 'var(--dsw-alias-label-secondary)' }, fnum(g, 0)));
        }
        return els;
      }
      function distances2d() {
        const els = [];
        const cs = [...a.comps].sort((p, q) => p.xMM - q.xMM);
        for (let i = 1; i < cs.length; i++) {
          const x0 = sx2(cs[i - 1].xMM), x1 = sx2(cs[i].xMM);
          if (x1 - x0 > 60 && x0 > P2.left - 10 && x1 < P2.right + 10) {
            const y = P2.bottom - 8;
            els.push(h('line', { key: 'dl' + i, x1: x0, y1: y, x2: x1, y2: y, stroke: 'var(--dsw-alias-border-l2)', strokeWidth: 0.8, opacity: 0.8 }));
            els.push(h('text', { key: 'dt' + i, x: (x0 + x1) / 2, y: y - 4, textAnchor: 'middle', fontSize: 10, fill: 'var(--dsw-alias-label-secondary)' }, fnum(cs[i].xMM - cs[i - 1].xMM, 0) + ' mm'));
          }
        }
        return els;
      }
      // ----- 2D x–y top view: x true distance (view2d), y spans the table 0..L -----
      const yScaleXY = P2_H / L;
      const sy2y = (yMM) => P2.bottom - (yMM / L) * P2_H;
      const axisY = a.dmd ? a.dmd.yMM : L / 2;
      function rays2dXY(rays, color) {
        const els = [];
        rays.forEach((r, i) => {
          const pts = r.pts.map((p) => sx2(p[0]).toFixed(2) + ',' + sy2y(p[1]).toFixed(2)).join(' ');
          const bad = r.status !== 'ok';
          els.push(h('polyline', { key: 'ry' + color + i, points: pts, fill: 'none', stroke: color, strokeWidth: bad ? 1 : 1.3, strokeDasharray: bad ? '4 3' : null, opacity: bad ? 0.35 : 0.55 }));
          if (r.status === 'missed' && r.end) { const x = sx2(r.end[0]), y = sy2y(r.end[1]); els.push(h('path', { key: 'xy' + i, d: 'M' + (x - 3) + ' ' + (y - 3) + ' l6 6 M' + (x + 3) + ' ' + (y - 3) + ' l-6 6', stroke: color, strokeWidth: 1, opacity: 0.6 })); }
        });
        return els;
      }
      function devices2dXY() {
        const els = [];
        for (const c of a.comps) {
          const x = sx2(c.xMM); if (x < P2.left - 30 || x > P2.right + 30) continue;
          const y = sy2y(c.yMM);
          const wpx = Math.max(latSize2d(c) * yScaleXY, 10);
          const isSel = c.id === selected;
          const stroke = isSel ? 'var(--dsw-alias-brand-primary)' : DEV_STROKE[c.kind];
          const sw = isSel ? 2.6 : 1.4;
          const g = [];
          if (c.kind === 'lens') g.push(h('ellipse', { key: 'face', cx: x, cy: y, rx: wpx / 2, ry: 3.5, fill: DEV_FILL.lens, stroke, strokeWidth: sw }));
          else if (c.kind === 'source') { g.push(h('circle', { key: 'face', cx: x, cy: y, r: 5, fill: DEV_FILL.source, stroke, strokeWidth: sw })); g.push(h('circle', { key: 'glow', cx: x, cy: y, r: 9, fill: 'none', stroke: DEV_STROKE.source, strokeWidth: 1, opacity: 0.4 })); }
          else g.push(h('rect', { key: 'face', x: x - wpx / 2, y: y - 4, width: wpx, height: 8, fill: DEV_FILL[c.kind], stroke, strokeWidth: sw }));
          if (isSel) g.push(h('rect', { key: 'halo', x: x - wpx / 2 - 5, y: y - 9, width: wpx + 10, height: 18, rx: 5, fill: 'none', stroke: 'var(--dsw-alias-brand-primary)', strokeWidth: 1.4, opacity: 0.7 }));
          els.push(h('g', { key: 'dy' + c.id, opacity: isStandby(c) ? 0.4 : 1 }, g));
        }
        return els;
      }
      function labels2dXY() {
        const placed = [];
        const estW = (s) => { let w = 6; for (const ch of String(s)) w += /[\u3400-\u9fff]/.test(ch) ? 11 : 6.2; return w; };
        const els = [];
        for (const c of a.comps) {
          const x = sx2(c.xMM); if (x < P2.left - 20 || x > P2.right + 20) continue;
          const baseY = sy2y(c.yMM) - 12;
          const name = devName(c), w = estW(name);
          let y = baseY, ok = false;
          for (let row = 0; row < 6; row++) { y = baseY - row * 15; if (y < 12) break; if (!placed.some((p) => Math.abs(p.x - x) < (p.w + w) / 2 && Math.abs(p.y - y) < 13)) { ok = true; break; } }
          if (!ok) y = Math.max(10, baseY - 75);
          placed.push({ x, y, w });
          els.push(h('text', { key: 'ly' + c.id, x, y, textAnchor: 'middle', fontSize: 11, fill: c.id === selected ? 'var(--dsw-alias-brand-primary)' : 'var(--dsw-alias-label-secondary)', style: { cursor: 'grab' }, onPointerDown: (e) => startDeviceDrag2d(e, c) }, name));
        }
        return els;
      }
      function hits2dXY() {
        return a.comps.map((c) => {
          const x = sx2(c.xMM); if (x < P2.left - 30 || x > P2.right + 30) return null;
          const y = sy2y(c.yMM);
          const wpx = Math.max(latSize2d(c) * yScaleXY, 10);
          const hw = Math.max(wpx, 24) + 8;
          return h('rect', { key: 'hy' + c.id, x: x - hw / 2, y: y - 14, width: hw, height: 28, fill: 'transparent', style: { cursor: 'grab' }, onPointerDown: (e) => startDeviceDrag2d(e, c) });
        }).filter(Boolean);
      }
      function yTicksXY() {
        const els = [];
        const step = niceStep(L / 8);
        let count = 0;
        for (let g = 0; g <= L + 1e-6 && count < 20; g += step, count++) {
          const y = sy2y(g);
          els.push(h('line', { key: 'yk' + g, x1: P2.left - 5, y1: y, x2: P2.left, y2: y, stroke: 'var(--dsw-alias-border-l2)', strokeWidth: 1 }));
          els.push(h('text', { key: 'yl' + g, x: P2.left - 8, y: y + 3, textAnchor: 'end', fontSize: 10, fill: 'var(--dsw-alias-label-secondary)' }, fnum(g, 0)));
        }
        return els;
      }
      // Projection lines from each device to the bottom x-axis and left y-axis.
      function projLinesXY() {
        const els = [];
        for (const c of a.comps) {
          const x = sx2(c.xMM), y = sy2y(c.yMM);
          const isSel = c.id === selected;
          const stroke = isSel ? 'var(--dsw-alias-brand-primary)' : 'var(--dsw-alias-border-l2)';
          const op = isSel ? 0.7 : 0.3, sw = isSel ? 1.2 : 0.7;
          if (x >= P2.left - 12 && x <= P2.right + 12) els.push(h('line', { key: 'plx' + c.id, x1: x, y1: y, x2: x, y2: P2.bottom, stroke, strokeWidth: sw, opacity: op, strokeDasharray: '2 3' }));
          if (y >= P2.top - 12 && y <= P2.bottom + 12) els.push(h('line', { key: 'ply' + c.id, x1: x, y1: y, x2: P2.left, y2: y, stroke, strokeWidth: sw, opacity: op, strokeDasharray: '2 3' }));
        }
        return els;
      }
      // Draggable handles at each device's axis projections. Selected device's
      // handles are drawn last (on top) so overlapping y=600 handles stay usable:
      // select the device first, then drag its highlighted handle.
      function axisHandlesXY() {
        const els = [];
        const order = [...a.comps].sort((p, q) => (p.id === selected ? 1 : 0) - (q.id === selected ? 1 : 0));
        for (const c of order) {
          const x = sx2(c.xMM), y = sy2y(c.yMM);
          const isSel = c.id === selected;
          const col = DEV_STROKE[c.kind];
          const stroke = isSel ? 'var(--dsw-alias-brand-primary)' : col;
          const sw = isSel ? 2 : 1;
          if (x >= P2.left - 12 && x <= P2.right + 12) {
            els.push(h('rect', { key: 'axh' + c.id, x: x - 9, y: P2.bottom - 9, width: 18, height: 18, rx: 3, fill: col, fillOpacity: isSel ? 1 : 0.85, stroke, strokeWidth: sw, style: { cursor: 'ew-resize' }, onPointerDown: (e) => startAxisDrag(e, c, 'x') }));
            if (isSel) els.push(h('text', { key: 'axht' + c.id, x, y: P2.bottom + 30, textAnchor: 'middle', fontSize: 10, fill: 'var(--dsw-alias-brand-primary)' }, fnum(c.xMM, 0)));
          }
          if (y >= P2.top - 12 && y <= P2.bottom + 12) {
            els.push(h('rect', { key: 'ayh' + c.id, x: P2.left - 9, y: y - 9, width: 18, height: 18, rx: 3, fill: col, fillOpacity: isSel ? 1 : 0.85, stroke, strokeWidth: sw, style: { cursor: 'ns-resize' }, onPointerDown: (e) => startAxisDrag(e, c, 'y') }));
            if (isSel) els.push(h('text', { key: 'ayht' + c.id, x: P2.left + 14, y: y + 3, fontSize: 10, fill: 'var(--dsw-alias-brand-primary)' }, fnum(c.yMM, 0)));
          }
        }
        return els;
      }
      const tablePolyXY = [[0, 0], [L, 0], [L, L], [0, L]].map((p) => sx2(p[0]).toFixed(1) + ',' + sy2y(p[1]).toFixed(1)).join(' ');
      const canvas2d = h('svg', {
        ref: svgRef, className: 'obx-svg', viewBox: '0 0 ' + V2_W + ' ' + V2_H,
        preserveAspectRatio: 'xMidYMid meet', onPointerDown: startBlank2d,
        onContextMenu: (e) => e.preventDefault(),
      },
        h('defs', null, h('clipPath', { id: 'obx-clip2dxy' }, h('rect', { x: P2.left, y: P2.top - 24, width: P2_W, height: P2_H + 24 }))),
        h('g', { clipPath: 'url(#obx-clip2dxy)' },
          h('polygon', { points: tablePolyXY, fill: 'var(--dsw-alias-bg-layer-2)', opacity: 0.45, stroke: 'var(--dsw-alias-border-l2)', strokeWidth: 1.5 }),
          h('line', { x1: P2.left, y1: sy2y(axisY), x2: P2.right, y2: sy2y(axisY), stroke: 'var(--dsw-alias-border-l2)', strokeWidth: 1, strokeDasharray: '6 5', opacity: 0.7 }),
          projLinesXY(),
          devices2dXY(),
          rays2dXY(a.raysProj, RAY_PROJ),
          rays2dXY(a.raysCollect, RAY_COLLECT),
        ),
        // edge coordinate axes: bottom = x, left = y (with arrows)
        h('line', { x1: P2.left, y1: P2.bottom, x2: P2.right, y2: P2.bottom, stroke: 'var(--dsw-alias-label-secondary)', strokeWidth: 1.5 }),
        h('path', { d: 'M ' + P2.right + ' ' + P2.bottom + ' l -7 -3.5 v 7 z', fill: 'var(--dsw-alias-label-secondary)' }),
        h('line', { x1: P2.left, y1: P2.bottom, x2: P2.left, y2: P2.top, stroke: 'var(--dsw-alias-label-secondary)', strokeWidth: 1.5 }),
        h('path', { d: 'M ' + P2.left + ' ' + P2.top + ' l -3.5 7 h 7 z', fill: 'var(--dsw-alias-label-secondary)' }),
        h('text', { x: P2.right, y: sy2y(axisY) - 5, textAnchor: 'end', fontSize: 10, fill: 'var(--dsw-alias-label-secondary)' }, t('note.axis2dxy', { value: fnum(axisY, 0) })),
        imgPlaneEls,
        labels2dXY(),
        hits2dXY(),
        axisHandlesXY(),
        distances2d(),
        ticks2d(),
        yTicksXY(),
        h('text', { x: P2.right - 10, y: P2.bottom + 34, textAnchor: 'end', fontSize: 10, fill: 'var(--dsw-alias-label-secondary)' }, 'x [mm]'),
        h('text', { x: P2.left - 44, y: P2.top, fontSize: 10, fill: 'var(--dsw-alias-label-secondary)' }, 'y [mm]'),
        h('g', { transform: 'translate(60,20)' },
          h('line', { x1: 0, y1: 0, x2: 20, y2: 0, stroke: RAY_PROJ, strokeWidth: 2 }),
          h('text', { x: 26, y: 4, fontSize: 11, fill: 'var(--dsw-alias-label-secondary)' }, t('legend.proj')),
          h('line', { x1: 120, y1: 0, x2: 140, y2: 0, stroke: RAY_COLLECT, strokeWidth: 2 }),
          h('text', { x: 146, y: 4, fontSize: 11, fill: 'var(--dsw-alias-label-secondary)' }, t('legend.collect')),
          h('text', { x: 270, y: 4, fontSize: 11, fill: 'var(--dsw-alias-label-secondary)' }, t('legend.bad', { b: a.blocked, m: a.missed })),
        ),
        h('text', { x: P2.left, y: V2_H - 26, fontSize: 10, fill: 'var(--dsw-alias-label-secondary)' }, t('view.hint2d')),
        h('text', { x: P2.right, y: V2_H - 26, textAnchor: 'end', fontSize: 10, fill: 'var(--dsw-alias-label-secondary)' }, t('note.offaxis2dxy')),
        h('text', { x: P2.left, y: V2_H - 12, fontSize: 10, fill: 'var(--dsw-alias-label-secondary)' }, t('note.topScale2d')),
      );

      const camButtons = h('div', { className: 'obx-cambar' },
        h('button', { type: 'button', className: 'obx-btn', onClick: () => { const c = camRef.current; setCam(fitOptics(layout.components, c.az, c.el)); }, 'aria-label': t('btn.optics') }, t('btn.optics')),
        h('button', { type: 'button', className: 'obx-btn', onClick: () => fitTable(layout, -55, 35), 'aria-label': t('btn.persp') }, t('btn.persp')),
        h('button', { type: 'button', className: 'obx-btn', onClick: () => fitTable(layout, -90, 89.5), 'aria-label': t('btn.top') }, t('btn.top')),
        h('button', { type: 'button', className: 'obx-btn', onClick: () => fitTable(layout), 'aria-label': t('btn.fit') }, t('btn.fit')),
      );

      // ----- right panel -----
      const selFields = selComp ? [
        ['xMM', 'form.x'], ['yMM', 'form.y'], ['yawDeg', 'form.yaw'], ['pitchDeg', 'form.pitch'],
      ].concat(({
        source: [['wavelengthNm', 'form.wavelengthNm'], ['powerW', 'form.powerW']],
        dmd: [['pitchUm', 'form.pitchUm'], ['nPix', 'form.nPix'], ['mirrorTiltDeg', 'form.mirrorTilt'], ['fillFactor', 'form.fillFactor'], ['contrastRatio', 'form.contrastRatio']],
        lens: [['focalMM', 'form.focalMM'], ['apertureMM', 'form.apertureMM']],
        scene: [['sizeMM', 'form.sizeMM']],
        detector: [['sizeMM', 'form.sizeMM']],
      })[selComp.kind]) : [];

      function row(label, value) {
        return h('div', { className: 'obx-row', key: label }, h('span', { className: 'obx-row-label' }, label), h('span', { className: 'obx-row-value' }, value));
      }
      const dash = '—';
      const pv = (v, d) => a.proj ? fnum(v, d) : dash;
      const cv = (v, d) => a.collect ? fnum(v, d) : dash;
      const projRows = a.projL.length ? [
        row(t('readout.coaxial'), a.projCoax && a.projCoax.coaxial ? t('readout.coaxOk') : t('readout.coaxBad')),
        row(t('readout.f'), fnum(a.projL[0].focalMM, 2)),
        row(t('readout.so'), pv(a.proj && a.proj.so, 2)),
        row(t('readout.si'), pv(a.proj && a.proj.si, 2)),
        row(t('readout.m'), pv(a.proj && a.proj.m, 3)),
        row(t('readout.ximg'), pv(a.proj && a.proj.sImgAbs, 2)),
        row(t('readout.defocus'), pv(a.proj && a.proj.defocus, 2)),
        row(t('readout.naobj'), pv(a.proj && a.proj.naobj, 4)),
        row(t('readout.naimg'), pv(a.proj && a.proj.naimg, 5)),
        row(t('readout.fwork'), pv(a.proj && a.proj.fwork, 2)),
        row(t('readout.airy'), pv(a.proj && a.proj.airyUm, 2)),
        row(t('readout.blur'), pv(a.proj && a.proj.blurUm, 2)),
        row(t('readout.comb'), pv(a.proj && a.proj.combUm, 2)),
        row(t('readout.pixel'), pv(a.proj && a.proj.pixelUm, 2)),
      ] : [h('div', { className: 'obx-note', key: 'np' }, t('warn.noProj'))];
      const collectRows = a.colL.length ? [
        row(t('readout.coaxial'), a.colCoax && a.colCoax.coaxial ? t('readout.coaxOk') : t('readout.coaxBad')),
        row(t('readout.fc'), fnum(a.colL[0].focalMM, 2)),
        row(t('readout.soc'), cv(a.collect && a.collect.so, 2)),
        row(t('readout.sic'), cv(a.collect && a.collect.si, 2)),
        row(t('readout.mc'), cv(a.collect && a.collect.m, 3)),
        row(t('readout.ximgc'), cv(a.collect && a.collect.sImgAbs, 2)),
        row(t('readout.defocusc'), cv(a.collect && a.collect.defocus, 2)),
        row(t('readout.nac'), cv(a.collect && a.collect.naobj, 4)),
      ] : [h('div', { className: 'obx-note', key: 'nc' }, t('warn.noCollect'))];

      const panel = h('div', { className: 'obx-panel' },
        h('div', { className: 'obx-card' },
          h('h3', null, t('list.title')),
          h('div', { className: 'obx-note', style: { marginBottom: 4 } }, t('list.hint')),
          h('div', { className: 'obx-note', style: { marginBottom: 4 } }, t('note.fixedHeight')),
          a.comps.map((c) => {
            const standby = isStandby(c);
            const isActive = c.kind !== 'lens' && a.active[c.kind] === c.id;
            return h('div', { key: c.id, className: 'obx-devrowwrap' + (standby ? ' standby' : '') },
              c.kind !== 'lens' ? h('button', { type: 'button', className: 'obx-active' + (isActive ? ' on' : ''), onClick: () => setActive(c.kind, c.id), 'aria-pressed': isActive, 'aria-label': t('list.setActive', { name: t('kind.' + c.kind) }) }, isActive ? '●' : '○') : null,
              h('button', { type: 'button', className: 'obx-devrow' + (c.id === selected ? ' sel' : ''), onClick: () => setSelected(c.id), 'aria-pressed': c.id === selected },
                h('span', null, devName(c)), h('span', { className: 'obx-note' }, fnum(c.xMM, 0) + ',' + fnum(c.yMM, 0))),
              h('span', { className: 'obx-move' },
                h('button', { type: 'button', className: 'obx-mini', onClick: () => moveDevice(c.id, -1), 'aria-label': t('btn.up') }, '↑'),
                h('button', { type: 'button', className: 'obx-mini', onClick: () => moveDevice(c.id, 1), 'aria-label': t('btn.down') }, '↓')),
            );
          }),
          h('div', { className: 'obx-note', style: { marginTop: 6 } }, t('note.small')),
        ),
        h('div', { className: 'obx-card' },
          h('h3', null, t('form.title')),
          selComp ? selFields.map(([key, lk]) => h(ParamField, {
            key: selComp.id + ':' + key, label: t(lk), value: selComp[key],
            validate: (v) => PARAM_RULES[key] ? PARAM_RULES[key](v, L) : isFinite(v),
            onCommit: (v) => updateParam(selComp.id, key, v),
            onInvalid: () => showToast(t('save.invalidParam'), 'error'),
          })) : h('div', { className: 'obx-note' }, t('form.empty')),
          selComp && selComp.kind === 'scene' ? h('div', { className: 'obx-field' },
            h('label', null, t('form.sceneMode')),
            h('div', { className: 'obx-views', role: 'group', 'aria-label': t('form.sceneMode') },
              h('button', { type: 'button', className: 'obx-viewbtn' + ((selComp.sceneMode || 'transmit') === 'transmit' ? ' active' : ''), 'aria-pressed': (selComp.sceneMode || 'transmit') === 'transmit', onClick: () => updateParam(selComp.id, 'sceneMode', 'transmit') }, t('form.sceneTransmit')),
              h('button', { type: 'button', className: 'obx-viewbtn' + (selComp.sceneMode === 'diffuse' ? ' active' : ''), 'aria-pressed': selComp.sceneMode === 'diffuse', onClick: () => updateParam(selComp.id, 'sceneMode', 'diffuse') }, t('form.sceneDiffuse')),
            ),
            h('div', { className: 'obx-note', style: { marginTop: 4 } }, t((selComp.sceneMode || 'transmit') === 'diffuse' ? 'note.sceneDiffuse' : 'note.sceneTransmit')),
          ) : null,
        ),
        h('div', { className: 'obx-card' },
          h('h3', null, t('readout.title')),
          h('div', { className: 'obx-note', style: { marginBottom: 4 } }, t('readout.proj')),
          projRows,
          h('div', { className: 'obx-note', style: { margin: '8px 0 4px' } }, t('readout.collect')),
          collectRows,
          h('div', { className: 'obx-note', style: { marginTop: 8 } }, t('note.readout')),
          h('div', { className: 'obx-note', style: { marginTop: 4 } }, t(a.sceneMode === 'diffuse' ? 'note.illumDiffuse' : 'note.illumTransmit')),
        ),
        h('div', { className: 'obx-card' },
          h('h3', null, t('table.title')),
          h(ParamField, { key: 'table', label: t('form.tableSize'), value: L, validate: (v) => isFinite(v) && v >= 300 && v <= 10000, onCommit: setTableSize, onInvalid: () => showToast(t('save.invalidParam'), 'error') }),
          h('div', { style: { display: 'flex', gap: 6, flexWrap: 'wrap' } },
            h('button', { type: 'button', className: 'obx-btn', onClick: alignToAxis, 'aria-label': t('btn.align') }, t('btn.align')),
            initRef.current.hasLegacy
              ? h('button', { type: 'button', className: 'obx-btn', onClick: importLegacy, 'aria-label': t('btn.legacy') }, t('btn.legacy'))
              : null,
          ),
        ),
        warnings.length ? h('div', { className: 'obx-card' }, warnings.map((w, i) => h('div', { className: 'obx-warn', key: i }, w))) : null,
      );

      const selIsLens = selComp && selComp.kind === 'lens';
      const header = h('div', { className: 'obx-header' },
        h('div', null, h('div', { className: 'obx-title' }, t('title')), h('div', { className: 'obx-sub' }, t('subtitle'))),
        h('div', { className: 'obx-views', role: 'group', 'aria-label': t('view.mode3d') + ' / ' + t('view.mode2d') },
          h('button', { type: 'button', className: 'obx-viewbtn' + (viewMode === '3d' ? ' active' : ''), 'aria-pressed': viewMode === '3d', onClick: () => switchView('3d') }, t('view.mode3d')),
          h('button', { type: 'button', className: 'obx-viewbtn' + (viewMode === '2d' ? ' active' : ''), 'aria-pressed': viewMode === '2d', onClick: () => switchView('2d') }, t('view.mode2d')),
        ),
        h('div', { className: 'obx-spacer' }),
        h('div', { className: 'obx-menuwrap', ref: menuRef },
          h('button', { type: 'button', className: 'obx-btn', 'aria-haspopup': 'menu', 'aria-expanded': menuOpen, onClick: () => setMenuOpen((o) => !o) }, t('btn.devices')),
          menuOpen ? h('div', { className: 'obx-menu', role: 'menu' },
            h('div', { className: 'obx-menu-group' }, t('menu.add')),
            h('button', { type: 'button', className: 'obx-menuitem', role: 'menuitem', onClick: () => { addDevice('source'); setMenuOpen(false); } }, t('menu.addSource')),
            h('button', { type: 'button', className: 'obx-menuitem', role: 'menuitem', onClick: () => { addDevice('dmd'); setMenuOpen(false); } }, t('menu.addDmd')),
            h('button', { type: 'button', className: 'obx-menuitem', role: 'menuitem', onClick: () => { addDevice('scene'); setMenuOpen(false); } }, t('menu.addScene')),
            h('button', { type: 'button', className: 'obx-menuitem', role: 'menuitem', onClick: () => { addDevice('detector'); setMenuOpen(false); } }, t('menu.addDetector')),
            h('button', { type: 'button', className: 'obx-menuitem', role: 'menuitem', onClick: () => { addLens('proj'); setMenuOpen(false); } }, t('menu.addProj')),
            h('button', { type: 'button', className: 'obx-menuitem', role: 'menuitem', onClick: () => { addLens('collect'); setMenuOpen(false); } }, t('menu.addCollect')),
            h('div', { className: 'obx-menu-group' }, t('menu.delete')),
            h('button', { type: 'button', className: 'obx-menuitem', role: 'menuitem', disabled: !selComp, onClick: () => { if (selComp) { deleteDevice(selComp.id); setMenuOpen(false); } } }, t('menu.deleteSelected')),
          ) : null,
        ),
        h('button', { type: 'button', className: 'obx-btn', onClick: resetExample, 'aria-label': t('btn.reset') }, t('btn.reset')),
        h('button', { type: 'button', className: 'obx-btn', onClick: exportJSON, 'aria-label': t('btn.export') }, t('btn.export')),
        h('button', { type: 'button', className: 'obx-btn obx-btn-primary', onClick: () => fileRef.current && fileRef.current.click(), 'aria-label': t('btn.import') }, t('btn.import')),
        h('span', { className: 'obx-save' + (saveState === 'failed' ? ' failed' : '') }, saveState === 'saving' ? t('save.saving') : saveState === 'failed' ? t('save.failed') : t('save.saved')),
        h('input', { ref: fileRef, type: 'file', accept: '.json,application/json', style: { display: 'none' }, onChange: onImportFile }),
      );

      const fit2dButton = h('div', { className: 'obx-cambar' },
        h('button', { type: 'button', className: 'obx-btn', onClick: () => fit2d(), 'aria-label': t('view.fit2d') }, t('view.fit2d')),
      );

      return h('div', { className: 'obx-root', ref: rootRef },
        h('style', null, CSS),
        header,
        h('div', { className: 'obx-body' },
          h('div', { className: 'obx-canvas' },
            viewMode === '3d' ? canvas3d : canvas2d,
            viewMode === '3d' ? camButtons : fit2dButton,
            toast ? h('div', { className: 'obx-toast' + (toast.kind === 'error' ? ' error' : '') }, toast.msg) : null),
          panel,
        ),
      );
    }

    const CSS = `
.obx-root{width:100%;height:100%;min-width:0;min-height:0;overflow:hidden;display:flex;flex-direction:column;background:var(--dsw-alias-bg-base);color:var(--dsw-alias-label-primary);font-size:13px;}
.obx-header{display:flex;align-items:center;gap:8px;padding:10px 14px;border-bottom:1px solid var(--dsw-alias-border-l1);flex-wrap:wrap;}
.obx-title{font-size:16px;font-weight:600;}
.obx-sub{font-size:12px;color:var(--dsw-alias-label-secondary);}
.obx-spacer{flex:1;}
.obx-views{display:inline-flex;border:1px solid var(--dsw-alias-border-l1);border-radius:8px;overflow:hidden;}
.obx-viewbtn{background:var(--dsw-alias-bg-layer-2);border:none;color:var(--dsw-alias-label-secondary);padding:5px 12px;font-size:12px;cursor:pointer;}
.obx-viewbtn + .obx-viewbtn{border-left:1px solid var(--dsw-alias-border-l1);}
.obx-viewbtn.active{background:var(--dsw-alias-brand-primary);color:#fff;}
.obx-viewbtn:focus-visible{outline:2px solid var(--dsw-alias-brand-primary);outline-offset:-2px;}
.obx-btn{background:var(--dsw-alias-bg-layer-2);border:1px solid var(--dsw-alias-border-l1);color:var(--dsw-alias-label-primary);border-radius:8px;padding:5px 10px;font-size:12px;cursor:pointer;}
.obx-btn:hover{border-color:var(--dsw-alias-brand-primary);}
.obx-btn:focus-visible{outline:2px solid var(--dsw-alias-brand-primary);outline-offset:1px;}
.obx-btn:disabled{opacity:.45;cursor:not-allowed;}
.obx-btn-primary{background:var(--dsw-alias-brand-primary);color:#fff;border-color:transparent;}
.obx-save{font-size:11px;color:var(--dsw-alias-label-secondary);min-width:90px;}
.obx-save.failed{color:var(--dsw-alias-state-error);}
.obx-body{flex:1;min-height:0;display:flex;gap:12px;padding:12px;}
.obx-canvas{flex:1;min-width:0;background:var(--dsw-alias-bg-layer-1);border:1px solid var(--dsw-alias-border-l1);border-radius:10px;position:relative;overflow:hidden;}
.obx-svg{width:100%;height:100%;display:block;touch-action:none;}
.obx-cambar{position:absolute;top:10px;right:10px;display:flex;gap:6px;}
.obx-panel{width:330px;flex-shrink:0;overflow:auto;display:flex;flex-direction:column;gap:12px;}
.obx-card{background:var(--dsw-alias-bg-layer-1);border:1px solid var(--dsw-alias-border-l1);border-radius:10px;padding:10px;}
.obx-card h3{margin:0 0 8px;font-size:13px;}
.obx-devrowwrap{display:flex;align-items:center;gap:4px;}
.obx-devrow{display:flex;justify-content:space-between;align-items:center;flex:1;box-sizing:border-box;padding:5px 6px;border-radius:6px;cursor:pointer;background:none;border:none;color:inherit;font:inherit;text-align:left;}
.obx-devrow:hover{background:var(--dsw-alias-bg-layer-2);}
.obx-devrow:focus-visible{outline:2px solid var(--dsw-alias-brand-primary);outline-offset:1px;}
.obx-devrow.sel{background:var(--dsw-alias-bg-layer-2);outline:1px solid var(--dsw-alias-brand-primary);}
.obx-move{display:flex;gap:2px;}
.obx-mini{background:var(--dsw-alias-bg-layer-2);border:1px solid var(--dsw-alias-border-l1);color:inherit;border-radius:5px;width:22px;height:22px;cursor:pointer;font-size:12px;line-height:1;}
.obx-mini:focus-visible{outline:2px solid var(--dsw-alias-brand-primary);}
.obx-menuwrap{position:relative;}
.obx-menu{position:absolute;top:calc(100% + 4px);right:0;z-index:20;min-width:184px;background:var(--dsw-alias-bg-overlay);border:1px solid var(--dsw-alias-border-l1);border-radius:8px;padding:4px;box-shadow:0 4px 16px rgba(0,0,0,0.18);}
.obx-menu-group{font-size:10px;color:var(--dsw-alias-label-secondary);padding:4px 8px 2px;}
.obx-menuitem{display:block;width:100%;text-align:left;background:none;border:none;color:var(--dsw-alias-label-primary);padding:6px 8px;border-radius:6px;font-size:12px;cursor:pointer;}
.obx-menuitem:hover{background:var(--dsw-alias-bg-layer-2);}
.obx-menuitem:focus-visible{outline:2px solid var(--dsw-alias-brand-primary);outline-offset:-2px;}
.obx-menuitem:disabled{opacity:.45;cursor:not-allowed;}
.obx-active{background:none;border:none;cursor:pointer;font-size:13px;line-height:1;color:var(--dsw-alias-label-secondary);width:22px;height:22px;flex-shrink:0;}
.obx-active.on{color:var(--dsw-alias-brand-primary);}
.obx-active:focus-visible{outline:2px solid var(--dsw-alias-brand-primary);outline-offset:1px;}
.obx-devrowwrap.standby .obx-devrow{opacity:.5;}
.obx-field{display:flex;flex-direction:column;gap:3px;margin-bottom:8px;}
.obx-field label{font-size:11px;color:var(--dsw-alias-label-secondary);}
.obx-input{background:var(--dsw-alias-bg-layer-2);border:1px solid var(--dsw-alias-border-l1);color:var(--dsw-alias-label-primary);border-radius:6px;padding:4px 6px;font-size:12px;font-variant-numeric:tabular-nums;width:100%;box-sizing:border-box;}
.obx-input:focus{outline:none;border-color:var(--dsw-alias-brand-primary);}
.obx-input.bad{border-color:var(--dsw-alias-state-error);}
.obx-row{display:flex;justify-content:space-between;gap:8px;padding:2px 0;font-variant-numeric:tabular-nums;}
.obx-row-label{color:var(--dsw-alias-label-secondary);font-size:11px;}
.obx-row-value{font-size:12px;}
.obx-warn{color:var(--dsw-alias-state-warn);font-size:12px;padding:3px 0;}
.obx-note{color:var(--dsw-alias-label-secondary);font-size:11px;}
.obx-toast{position:absolute;left:12px;bottom:12px;background:var(--dsw-alias-bg-overlay);border:1px solid var(--dsw-alias-border-l1);border-radius:8px;padding:6px 10px;font-size:12px;pointer-events:none;}
.obx-toast.error{color:var(--dsw-alias-state-error);}
@media (max-width:900px){.obx-body{flex-direction:column;}.obx-panel{width:auto;}.obx-canvas{min-height:360px;}}
`;

    // ==================================================================
    // Locale dictionaries (flattened to dotted keys before registration)
    // ==================================================================
    const flattenDict = (obj, prefix) => {
      const out = {};
      for (const k of Object.keys(obj)) {
        const v = obj[k]; const key = prefix ? prefix + '.' + k : k;
        if (v && typeof v === 'object') Object.assign(out, flattenDict(v, key)); else out[key] = String(v);
      }
      return out;
    };
    const zh = {
      sidebar: '光学平台', title: '光学平台', subtitle: 'x–y 平面光路 · 薄透镜光线追迹（3D 台面可看，高度固定）',
      view: { mode3d: '3D 台面', mode2d: '2D 光轴（调距离）', fit2d: '适应', hint2d: 'x–y 俯视：拖器件或坐标轴投影手柄调 x/y · 滚轮缩放 · 拖空白平移；高度固定 100 mm，几何在 x–y 平面' },
      btn: { fit: '适应台面', persp: '透视', top: '俯视', optics: '聚焦光路', devices: '增减设备', addProj: '投影透镜+', addCollect: '收集透镜+', delLens: '删除透镜', reset: '恢复示例', export: '导出 JSON', import: '导入 JSON', align: '对齐到 +X 光轴', legacy: '导入旧版布局', up: '上移', down: '下移' },
      menu: { add: '添加', addSource: '光源', addDmd: 'DMD', addScene: '场景', addDetector: '探测器', addProj: '投影透镜', addCollect: '收集透镜', delete: '删除', deleteSelected: '删除所选设备' },
      confirmReset: '恢复示例光路？当前布局将被替换。',
      save: { saving: '保存中…', saved: '已保存到浏览器', failed: '浏览器未保存（localStorage 不可用）', restored: '已恢复上次布局', migrated: '已迁移旧版布局（DMD 反射式，光源移到离轴照明位置）', legacyAvailable: '检测到旧版布局，可在「台面」卡片里导入（会按反射式 DMD 迁移光源）。', legacyNone: '没有可导入的旧版布局', orderMoved: '已调整光链顺序（投影/收集归属可能变化）', tableClamped: '台面缩小，部分器件已移回台面内', exported: '布局已导出', imported: '布局已导入', importError: '布局文件非法，未做更改', resetDone: '已恢复示例', lensAdded: '已添加透镜', lensDeleted: '已删除透镜', invalidParam: '数值非法，已拒绝修改', clamped: '位置受台面边界限制为 {value} mm', aligned: '已对齐到 +X 光轴', tableSet: '台面尺寸设为 {value} mm', deviceAddedStandby: '已添加{name}（备用）', deviceAddedActive: '已添加{name}（活动）', deviceDeleted: '已删除{name}' },
      legend: { proj: '投影光线', collect: '收集光线', bad: '被拦 {b} · 未命中 {m}' },
      note: { readout: '近轴近似；NA 按首片透镜口径估算；多透镜时非严格；一阶量沿光轴、仅共轴时有效。', hint3d: '左键拖空白旋转 · 右键/Shift 拖平移 · 滚轮缩放 · 拖器件在台面移动', illum: '唯一光源 LED → DMD 开态反射 → 投影镜头 → 场景（漫反射次级源）→ 收集镜头 → 探测器；DMD 图案调制未模拟', illumTransmit: '唯一光源 LED → DMD 开态反射 → 投影镜头 → 场景（透射：光沿原方向穿过场景继续）→ 收集镜头（被动折射）→ 探测器（终点）；场景不是光源；DMD 图案未模拟', illumDiffuse: '唯一光源 LED → DMD 开态反射 → 投影镜头 → 场景（漫反射散射成次级源，非主光源）→ 收集镜头（被动）→ 探测器（终点）；DMD 图案未模拟', sceneTransmit: '场景：透射（光沿原方向穿过场景继续）；场景不是光源', sceneDiffuse: '场景：漫反射（投影光在场景点被散射成收集镜头接收的方向）；场景是散射体，不是主光源', small: '小器件在全台面视角可能很小，用「聚焦光路」放大；圆环只是最小可见标记。', axis2d: '成像光轴 z={value} mm', side2d: 'x–z 侧视；y/朝向请在 3D 台面或右侧参数调整', zscale2d: '横向真实距离 · 纵向 z 自动缩放（器件最小可见）', offaxis2d: 'LED 为离轴照明（2×微镜倾角，位于成像光轴上方）', imageplane2d: '像面', axis2dxy: '成像光轴 y={value} mm', offaxis2dxy: 'LED 在 x–y 平面内 y 离轴（2×微镜倾角）、与器材同高（z=100）；不是 z 上方', topScale2d: 'x 真实距离 · y 为台面范围（x/y 可能非等比）', fixedHeight: '器材高度固定 z=100 mm（平面光路）；3D 台面可看但不可调 z' },
      list: { title: '器件列表（光链顺序）', hint: '列表顺序=光链顺序；每类只一个 ● 活动设备参与光路，其余灰色备用；↑/↓ 调顺序；增减设备在头部菜单。', setActive: '设为活动{name}' },
      table: { title: '台面', size: '台面 {value} × {value} mm' },
      form: { title: '参数', empty: '点选一个器件以编辑其参数。', x: '位置 x [mm]', y: '位置 y [mm]', z: '高度 z [mm]', yaw: '偏航 yaw [°]', pitch: '俯仰 pitch [°]', tableSize: '台面边长 [mm]', wavelengthNm: '波长 [nm]', powerW: '光功率 [W]', pitchUm: '像素节距 [µm]', nPix: '像素数（每边）', mirrorTilt: '微镜开态倾角 [°]', fillFactor: '填充因子', contrastRatio: '对比度', focalMM: '焦距 [mm]', apertureMM: '孔径直径 [mm]', sizeMM: '尺寸 [mm]', sceneMode: '场景类型', sceneTransmit: '透射（延续光路）', sceneDiffuse: '漫反射（散射）' },
      readout: { title: '一阶量（实时）', proj: '投影组', collect: '收集组', coaxial: '共轴状态', coaxOk: '共轴 ✓', coaxBad: '未共轴 ✗', f: '首片焦距 f [mm]', fc: '首片焦距 f_c [mm]', so: 's_o（DMD → 首片透镜）[mm]', si: 's_i（末片透镜 → 像面）[mm]', m: '放大率 m', ximg: '像面位置（沿光轴距 DMD）[mm]', defocus: '离焦（场景 − 像面）[mm]', naobj: 'NA_obj', naimg: 'NA_img', fwork: '工作 F/# F_work', airy: 'Airy 半径 [µm]', blur: '几何弥散直径 [µm]', comb: '合成像斑半径 [µm]', pixel: '投影像素 [µm]', soc: 's_o_c（场景 → 首片透镜）[mm]', sic: 's_i_c（末片透镜 → 像面）[mm]', mc: '放大率 m_c', ximgc: '像面位置（沿光轴距场景）[mm]', defocusc: '离焦（探测器 − 像面）[mm]', nac: 'NA_c' },
      warn: { noSource: '无活动光源（用「增减设备」添加或在列表点 ● 选择）。', noDmd: '无活动 DMD（用「增减设备」添加或在列表点 ● 选择）。', noScene: '无活动场景（用「增减设备」添加或在列表点 ● 选择）。', noDetector: '无活动探测器（用「增减设备」添加或在列表点 ● 选择）。', chainOrder: '活动链顺序不对（应 光源 < DMD < 场景 < 探测器）；用列表 ↑/↓ 调整顺序。', noProj: 'DMD 与场景之间没有投影透镜。', noCollect: '场景与探测器之间没有收集透镜。', notCoaxProj: '投影组未共轴（最大偏移 {offset} mm / 最大夹角 {angle}°），一阶量不可用。可用「对齐到 +X 光轴」快速对齐。', notCoaxCollect: '收集组未共轴（最大偏移 {offset} mm / 最大夹角 {angle}°），一阶量不可用。可用「对齐到 +X 光轴」快速对齐。', orderProj: '投影组透镜的空间顺序不对（沿 +X 应满足 DMD < 透镜 < 场景，且与光链顺序一致）；一阶量不可用。先把透镜 x 调到 DMD 与场景之间，或用「对齐到 +X 光轴」重排同组透镜。', orderCollect: '收集组透镜的空间顺序不对（沿 +X 应满足场景 < 透镜 < 探测器，且与光链顺序一致）；一阶量不可用。先把透镜 x 调到场景与探测器之间，或用「对齐到 +X 光轴」重排同组透镜。', noRealProj: '投影组不成实像（像在无穷远或为虚像）。', noRealCollect: '收集组不成实像（像在无穷远或为虚像）。', sceneDefocus: '场景偏离投影像面 {value} mm。', detDefocus: '探测器偏离收集像面 {value} mm。', na: 'NA = {value} > 0.9：近轴近似失效。', unassigned: '透镜 {name} 不在投影组/收集组内。', collectCut: '透射场景：收集镜头口径不足，已拦 {blocked} 条透射光；增大收集镜头 D（约 ≥50 mm）或把场景类型改为漫反射（散射）。' },
      kind: { source: '光源', dmd: 'DMD', lensProj: '投影镜头', lensCollect: '收集镜头', lensFree: '透镜（未归属）', scene: '场景', detector: '桶探测器' },
    };
    const en = {
      sidebar: 'Optics bench', title: 'Optics bench', subtitle: 'x–y planar optics · thin-lens ray tracing (3D table viewable, fixed height)',
      view: { mode3d: '3D table', mode2d: '2D axis (distances)', fit2d: 'Fit', hint2d: 'x–y top: drag a device or its axis projection handle to set x/y · wheel zoom · drag blank to pan; height fixed at 100 mm, geometry in the x–y plane' },
      btn: { fit: 'Fit table', persp: 'Perspective', top: 'Top view', optics: 'Focus optics', devices: 'Devices', addProj: 'Projection lens+', addCollect: 'Collection lens+', delLens: 'Delete lens', reset: 'Restore example', export: 'Export JSON', import: 'Import JSON', align: 'Align to +X axis', legacy: 'Import legacy layout', up: 'Move up', down: 'Move down' },
      menu: { add: 'Add', addSource: 'Light source', addDmd: 'DMD', addScene: 'Scene', addDetector: 'Detector', addProj: 'Projection lens', addCollect: 'Collection lens', delete: 'Delete', deleteSelected: 'Delete selected device' },
      confirmReset: 'Restore the example layout? The current layout will be replaced.',
      save: { saving: 'Saving…', saved: 'Saved in browser', failed: 'Not saved (localStorage unavailable)', restored: 'Restored previous layout', migrated: 'Legacy layout migrated (reflective DMD; source moved to off-axis illumination)', legacyAvailable: 'A legacy layout is available in the Table card (its source will be moved for the reflective DMD).', legacyNone: 'No legacy layout found', orderMoved: 'Chain order changed (projection/collection roles may change)', tableClamped: 'Table shrank; some devices were moved inside it', exported: 'Layout exported', imported: 'Layout imported', importError: 'Invalid layout file; nothing changed', resetDone: 'Example restored', lensAdded: 'Lens added', lensDeleted: 'Lens deleted', invalidParam: 'Invalid value; change rejected', clamped: 'Position limited to {value} mm by table bounds', aligned: 'Aligned to the +X axis', tableSet: 'Table size set to {value} mm', deviceAddedStandby: 'Added {name} (standby)', deviceAddedActive: 'Added {name} (active)', deviceDeleted: 'Deleted {name}' },
      legend: { proj: 'Projection rays', collect: 'Collection rays', bad: 'Blocked {b} · missed {m}' },
      note: { readout: 'Paraxial approximation; NA from the first lens aperture; not exact for multi-lens groups; first-order quantities are along-axis and valid only when coaxial.', hint3d: 'Left-drag blank to orbit · right/Shift-drag to pan · wheel to zoom · drag a device on the table', illum: 'Only source: LED → DMD on-state reflection → projection lens → scene (diffuse secondary source) → collection lens → detector; DMD pattern modulation not simulated', illumTransmit: 'Only main source LED → DMD on-state reflection → projection lens → scene (transmit: light continues straight through) → collection lens (passive refraction) → detector (sink); the scene is not a source; DMD pattern not simulated', illumDiffuse: 'Only main source LED → DMD on-state reflection → projection lens → scene (diffuse scatter into a secondary source, not the main source) → collection lens (passive) → detector (sink); DMD pattern not simulated', sceneTransmit: 'Scene: transmit (light continues straight through along its original direction); the scene is not a source', sceneDiffuse: 'Scene: diffuse (projection light is scattered at the scene into directions the collection lens accepts); the scene is a scatterer, not the main source', small: 'Small parts can be tiny in the full-table view; use "Focus optics". A ring is only a minimum visibility marker.', axis2d: 'Imaging axis z={value} mm', side2d: 'x–z side view; edit y/orientation in the 3D table or the panel', zscale2d: 'True horizontal distance · vertical z auto-scaled (min visible size)', offaxis2d: 'LED is off-axis illumination (2 × mirror tilt, above the imaging axis)', imageplane2d: 'Image plane', axis2dxy: 'Imaging axis y={value} mm', offaxis2dxy: 'LED is y-off-axis within the x–y plane (2 × mirror tilt), same height as devices (z=100); not above in z', topScale2d: 'True x distance · y spans the table (x/y may be non-uniform scale)', fixedHeight: 'Device height fixed at z=100 mm (planar optics); the 3D table is viewable but z is not adjustable' },
      list: { title: 'Devices (chain order)', hint: 'List order = beam order; one ● active device per kind takes part, the rest are gray standby; ↑/↓ reorder; add/remove in the header menu.', setActive: 'Set active {name}' },
      table: { title: 'Table', size: 'Table {value} × {value} mm' },
      form: { title: 'Parameters', empty: 'Select a device to edit its parameters.', x: 'Position x [mm]', y: 'Position y [mm]', z: 'Height z [mm]', yaw: 'Yaw [°]', pitch: 'Pitch [°]', tableSize: 'Table side [mm]', wavelengthNm: 'Wavelength [nm]', powerW: 'Optical power [W]', pitchUm: 'Pixel pitch [µm]', nPix: 'Pixel count (per side)', mirrorTilt: 'Micromirror on-state tilt [°]', fillFactor: 'Fill factor', contrastRatio: 'Contrast ratio', focalMM: 'Focal length [mm]', apertureMM: 'Aperture diameter [mm]', sizeMM: 'Size [mm]', sceneMode: 'Scene type', sceneTransmit: 'Transmit (continue path)', sceneDiffuse: 'Diffuse (scatter)' },
      readout: { title: 'First-order quantities (live)', proj: 'Projection group', collect: 'Collection group', coaxial: 'Coaxial', coaxOk: 'Coaxial ✓', coaxBad: 'Not coaxial ✗', f: 'First-lens focal length f [mm]', fc: 'First-lens focal length f_c [mm]', so: 's_o (DMD → first lens) [mm]', si: 's_i (last lens → image plane) [mm]', m: 'Magnification m', ximg: 'Image position (along axis from DMD) [mm]', defocus: 'Defocus (scene − image) [mm]', naobj: 'NA_obj', naimg: 'NA_img', fwork: 'Working F/# F_work', airy: 'Airy radius [µm]', blur: 'Geometric blur diameter [µm]', comb: 'Combined spot radius [µm]', pixel: 'Projected pixel [µm]', soc: 's_o_c (scene → first lens) [mm]', sic: 's_i_c (last lens → image plane) [mm]', mc: 'Magnification m_c', ximgc: 'Image position (along axis from scene) [mm]', defocusc: 'Defocus (detector − image) [mm]', nac: 'NA_c' },
      warn: { noSource: 'No active light source (add via Devices menu or pick ● in the list).', noDmd: 'No active DMD (add via Devices menu or pick ● in the list).', noScene: 'No active scene (add via Devices menu or pick ● in the list).', noDetector: 'No active detector (add via Devices menu or pick ● in the list).', chainOrder: 'Active chain order is wrong (need source < DMD < scene < detector); reorder with ↑/↓ in the list.', noProj: 'No projection lens between DMD and scene.', noCollect: 'No collection lens between scene and detector.', notCoaxProj: 'Projection group is not coaxial (max offset {offset} mm / max angle {angle}°); first-order quantities unavailable. Use "Align to +X axis" to fix it quickly.', notCoaxCollect: 'Collection group is not coaxial (max offset {offset} mm / max angle {angle}°); first-order quantities unavailable. Use "Align to +X axis" to fix it quickly.', orderProj: 'Projection lenses are out of spatial order (DMD < lens < scene along +X, matching the chain order); first-order quantities unavailable. Move the lens x between the DMD and scene, or use "Align to +X axis" to reorder the group.', orderCollect: 'Collection lenses are out of spatial order (scene < lens < detector along +X, matching the chain order); first-order quantities unavailable. Move the lens x between the scene and detector, or use "Align to +X axis" to reorder the group.', noRealProj: 'Projection group forms no real image (image at infinity or virtual).', noRealCollect: 'Collection group forms no real image (image at infinity or virtual).', sceneDefocus: 'Scene is {value} mm away from the projection image plane.', detDefocus: 'Detector is {value} mm away from the collection image plane.', na: 'NA = {value} > 0.9: paraxial approximation breaks down.', unassigned: 'Lens {name} is outside both projection and collection groups.', collectCut: 'Transmit scene: collection aperture too small, blocked {blocked} transmitted rays; increase the collection lens D (about ≥50 mm) or switch the scene type to diffuse (scatter).' },
      kind: { source: 'LED source', dmd: 'DMD', lensProj: 'Projection lens', lensCollect: 'Collection lens', lensFree: 'Lens (unassigned)', scene: 'Scene', detector: 'Bucket detector' },
    };

    return {
      inject: ['slots', 'locale', 'layout'],
      apply(ctx) {
        ctx.effect(() => ctx.locale.register(NS, { zh: flattenDict(zh), en: flattenDict(en) }), 'optics-bench: dictionaries');
        const t = ctx.locale.bind(NS);
        ctx.effect(() => () => {
          try {
            if (ctx.layout.panelInfo.getSnapshot().activePanelId === 'optics-bench') ctx.layout.selectPanel('conversation');
          } catch (e) { /* layout disposed */ }
        }, 'optics-bench: leave panel');
        ctx.slots.inject('sidebar.panellist', () => ctx.slots.register(
          { name: 'sidebar.panellist', id: 'optics-bench', order: 30, label: () => t('sidebar'), locale: NS }, BenchIcon));
        ctx.slots.inject('main', () => ctx.slots.register({ name: 'main', key: 'optics-bench', locale: NS }, BenchPage));
      },
      // Pure helpers exposed for offline self-tests (ignored by the module loader).
      __test: {
        EXAMPLE, basis, compBasis, halfSize, planeHit, lensHit, traceOne, traceGroup,
        onStateNormal, traceSourceGroup, traceCollectionFromScene, traceCollectionFromTransmission,
        coaxialCheck, abcd, matMul, camBasis, projectPoint, fitCamera, fitOptics, pointerToWorld, clipPolyline,
        fitView2d, niceStep, vhalf2d, zSpan2d, latSize2d,
        validateV2, migrateV1, migrateSource, validateAny, normalizeActive, analyze, center, vadd, vsub, vscale, vdot, vcross, vnorm, vlen,
        constants: { VIEW_W, VIEW_H, CX, CY, FPX, NEAR, TOL_C, TOL_A, V2_W, V2_H, P2, P2_W, P2_H, V2_MIN_SPAN, V2_MAX_SPAN },
      },
    };
  },
});
