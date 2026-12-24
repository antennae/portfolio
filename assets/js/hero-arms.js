/* Hero figure: a rigid arm and a tendon-driven soft arm keep their tips on one moving point
   and draw a five-petal pattern together. Runs by itself; nothing here listens to the visitor. */
(() => {
    const cv = document.getElementById('arm');
    if (!cv) return;
    const ctx = cv.getContext('2d');
    const GY = 268, SY = 242;
    const VX = 72, VY = 132, VW = 234, VH = 148;          /* the part of the scene that is shown: just the two arms, no empty margin */
    const RX = 120, L1 = 78, L2 = 68, GRIP = 15;          /* rigid arm: base x, link lengths, gripper */
    const FX = 275, LEN = 144, NSEG = 3, SUB = 10;        /* soft arm: base x, length, bending sections, samples per section */
    const INK = '#1c1c1a', OX = '#b8412a', BL = '#1f4b7a', PAPER = '#f8fafc';
    const still = window.matchMedia && window.matchMedia('(prefers-reduced-motion: reduce)').matches;
    const clamp = (v, a, b) => Math.max(a, Math.min(b, v));

    /* rigid arm: two-link inverse kinematics. Of the two elbow poses, keep the current one unless
       the other holds the elbow clearly higher, so the arm never flickers between them. */
    let elbow = 1;
    function solve(x, y) {
        const dx = x - RX, dy = y - SY, d = Math.hypot(dx, dy);
        const q2 = Math.acos(clamp((d * d - L1 * L1 - L2 * L2) / (2 * L1 * L2), -1, 1));
        const base = Math.atan2(dy, dx), k = Math.atan2(L2 * Math.sin(q2), L1 + L2 * Math.cos(q2));
        const yA = Math.sin(base - k), yB = Math.sin(base + k);
        if (elbow === 1 && yB < yA - 0.2) elbow = -1;
        else if (elbow === -1 && yA < yB - 0.2) elbow = 1;
        return elbow === 1 ? [base - k, q2] : [base + k, -q2];
    }
    function rigidPose(q) {
        const ex = RX + L1 * Math.cos(q[0]), ey = SY + L1 * Math.sin(q[0]), f = q[0] + q[1];
        return { ex, ey, f, tx: ex + L2 * Math.cos(f), ty: ey + L2 * Math.sin(f) };
    }
    /* soft arm: three sections, each bending in its own smooth arc. q holds how far each one bends (radians). */
    function softPose(q) {
        const pts = [[FX, SY, -Math.PI / 2]], step = LEN / (NSEG * SUB);
        let h = -Math.PI / 2, x = FX, y = SY;
        for (let k = 0; k < NSEG; k++) for (let i = 0; i < SUB; i++) {
            h += q[k] / SUB; x += step * Math.cos(h); y += step * Math.sin(h);
            pts.push([x, y, h]);
        }
        return { pts, tx: x, ty: y, f: h };
    }
    /* Three bends for a two-coordinate target leaves one freedom to spare. It is spent on comfort:
       of all the poses that put the tip on the point, take the gentlest, most even curve. */
    function solveSoft(P, q0, iters) {
        const q = q0.slice(), e = 1e-5;
        for (let it = 0; it < iters; it++) {
            const f = softPose(q), r = [P[0] - f.tx, P[1] - f.ty], J = [[0, 0, 0], [0, 0, 0]];
            for (let k = 0; k < 3; k++) { const qq = q.slice(); qq[k] += e; const g = softPose(qq); J[0][k] = (g.tx - f.tx) / e; J[1][k] = (g.ty - f.ty) / e; }
            const a = J[0][0] ** 2 + J[0][1] ** 2 + J[0][2] ** 2 + 1e-6, b = J[0][0] * J[1][0] + J[0][1] * J[1][1] + J[0][2] * J[1][2], d = J[1][0] ** 2 + J[1][1] ** 2 + J[1][2] ** 2 + 1e-6;
            const det = a * d - b * b; if (Math.abs(det) < 1e-9) break;
            const lam = v => [(d * v[0] - b * v[1]) / det, (a * v[1] - b * v[0]) / det];
            const Jt = v => [0, 1, 2].map(k => J[0][k] * v[0] + J[1][k] * v[1]);
            const Jv = v => [J[0][0] * v[0] + J[0][1] * v[1] + J[0][2] * v[2], J[1][0] * v[0] + J[1][1] * v[1] + J[1][2] * v[2]];
            const g = [0.6 * q[0] + 2 * (q[0] - q[1]), 0.6 * q[1] + 2 * (q[1] - q[0]) + 2 * (q[1] - q[2]), 0.6 * q[2] + 2 * (q[2] - q[1])];
            const toTarget = Jt(lam(r)), along = Jt(lam(Jv(g)));
            for (let k = 0; k < 3; k++) q[k] += clamp(toTarget[k], -0.2, 0.2) - 0.15 * (g[k] - along[k]);
        }
        return q;
    }

    /* the job: one target point traces a five-petal spirograph curve, and both arms keep their tips on it,
       drawing the pattern as they go */
    const LAP = 26, CX = 175, CY = 175, RAD = 16, STEPS = 600;
    /* one turn of a big wheel plus four turns the other way of a smaller one: five petals that cross each other */
    const onCurve = u => [CX + RAD * (0.58 * Math.cos(u) + 0.42 * Math.cos(4 * u)), CY + RAD * (0.58 * Math.sin(u) - 0.42 * Math.sin(4 * u))];
    /* the soft arm's poses for one whole lap are worked out once, here, then replayed */
    const TABLE = [];
    { let q = solveSoft(onCurve(0), [-0.5, -0.5, -0.5], 240);
      for (let pass = 0; pass < 2; pass++)                    /* first pass settles the pose; the second is the one kept, so the lap closes on itself */
        for (let i = 0; i < STEPS; i++) { q = solveSoft(onCurve(i / STEPS * 2 * Math.PI), q, 30); if (pass) TABLE.push(q.slice()); } }
    const softAt = f => { const x = f * STEPS, i = Math.floor(x) % STEPS, j = (i + 1) % STEPS, w = x - Math.floor(x); return TABLE[i].map((v, k) => v + (TABLE[j][k] - v) * w); };
    const point = { q: onCurve(0) };
    const arms = [{ real: { q: solve(point.q[0], point.q[1]) } }, { real: { q: softAt(0) } }];
    const trail = [], FADE = LAP;                              /* the line the tips leave behind, and how many seconds it lasts */
    let lap = 0, clock = 0, beat = false;
    function tick(dt) {
        clock += dt; lap = (lap + dt / LAP) % 1;
        point.q = onCurve(lap * 2 * Math.PI);
        arms[0].real.q = solve(point.q[0], point.q[1]);
        arms[1].real.q = softAt(lap);
        if ((beat = !beat)) trail.push([point.q[0], point.q[1], clock]);
        while (trail.length && clock - trail[0][2] > FADE) trail.shift();
    }

    /* ---- drawing ---- */
    function tube(pts, w) {
        ctx.lineCap = ctx.lineJoin = 'round';
        ctx.beginPath(); ctx.moveTo(pts[0][0], pts[0][1]);
        for (let i = 1; i < pts.length; i++) ctx.lineTo(pts[i][0], pts[i][1]);
        ctx.strokeStyle = INK; ctx.lineWidth = 2 * w; ctx.stroke();
        ctx.strokeStyle = PAPER; ctx.lineWidth = 2 * w - 3.2; ctx.stroke();
    }
    function joint(x, y, r) {
        ctx.beginPath(); ctx.arc(x, y, r, 0, 6.2832); ctx.fillStyle = PAPER; ctx.fill();
        ctx.strokeStyle = INK; ctx.lineWidth = 1.5; ctx.stroke();
        ctx.beginPath(); ctx.arc(x, y, 1.5, 0, 6.2832); ctx.fillStyle = INK; ctx.fill();
    }
    function base(x) {
        ctx.beginPath(); ctx.moveTo(x - 26, GY); ctx.lineTo(x - 17, SY + 3); ctx.lineTo(x + 17, SY + 3); ctx.lineTo(x + 26, GY); ctx.closePath();
        ctx.fillStyle = PAPER; ctx.fill(); ctx.strokeStyle = INK; ctx.lineWidth = 1.5; ctx.stroke();
    }
    function target(x, y) {                                 /* the one point both arms reach for */
        ctx.setLineDash([]); ctx.strokeStyle = BL; ctx.lineWidth = 1.2;
        ctx.beginPath(); ctx.arc(x, y, 3.6, 0, 6.2832); ctx.fillStyle = PAPER; ctx.fill(); ctx.stroke();
        ctx.beginPath(); ctx.arc(x, y, 1.2, 0, 6.2832); ctx.fillStyle = BL; ctx.fill();
    }
    function draw() {
        const px = cv.width / VW;
        ctx.setTransform(px, 0, 0, px, -VX * px, -VY * px);
        ctx.clearRect(VX, VY, VW, VH);
        ctx.setLineDash([]);

        /* ground: the same hatch as under the headline */
        ctx.strokeStyle = OX; ctx.lineCap = 'butt'; ctx.lineWidth = 1.3;
        ctx.beginPath(); ctx.moveTo(VX + 5, GY); ctx.lineTo(VX + VW - 5, GY); ctx.stroke();
        ctx.lineWidth = 0.9; ctx.beginPath();
        for (let x = VX + 11; x <= VX + VW - 5; x += 7) { ctx.moveTo(x, GY); ctx.lineTo(x - 5, GY + 8); }
        ctx.stroke();

        /* rigid arm: two links and a gripper */
        const r = rigidPose(arms[0].real.q), cf = Math.cos(r.f), sf = Math.sin(r.f);
        const wx = r.tx - cf * GRIP, wy = r.ty - sf * GRIP;
        base(RX);
        tube([[RX, SY], [r.ex, r.ey]], 8);
        tube([[r.ex, r.ey], [wx, wy]], 6);
        const g = 5, nx = -sf, ny = cf;
        ctx.strokeStyle = INK; ctx.lineWidth = 1.6; ctx.lineCap = 'round';
        ctx.beginPath();
        ctx.moveTo(wx + nx * g + cf * GRIP, wy + ny * g + sf * GRIP); ctx.lineTo(wx + nx * g, wy + ny * g);
        ctx.lineTo(wx - nx * g, wy - ny * g); ctx.lineTo(wx - nx * g + cf * GRIP, wy - ny * g + sf * GRIP);
        ctx.stroke();
        joint(RX, SY, 7.5); joint(r.ex, r.ey, 5.8); joint(wx, wy, 3.8);

        /* soft arm: a tendon-driven continuum arm. A thin flexible backbone carries a row of rigid
           discs that get smaller toward the tip; two cables run through the disc rims down to the housing. */
        const f = softPose(arms[1].real.q), last = f.pts.length - 1;
        const discs = [];
        for (let i = 5; i <= last; i += 5) {
            const p = f.pts[i], half = 15.5 - 8 * (i / last), ux = -Math.sin(p[2]), uy = Math.cos(p[2]);
            discs.push({ ax: p[0] - ux * half, ay: p[1] - uy * half, bx: p[0] + ux * half, by: p[1] + uy * half, ux, uy, half });
        }
        /* housing for the motors, standing on the ground */
        ctx.beginPath(); ctx.rect(FX - 22, SY, 44, GY - SY);
        ctx.fillStyle = PAPER; ctx.fill(); ctx.strokeStyle = INK; ctx.lineWidth = 1.5; ctx.lineJoin = 'round'; ctx.stroke();
        /* cables: straight between one disc rim and the next, the way a taut tendon runs */
        ctx.strokeStyle = INK; ctx.lineWidth = 0.9; ctx.lineCap = 'round'; ctx.lineJoin = 'round';
        for (const side of [-1, 1]) {
            ctx.beginPath(); ctx.moveTo(FX + side * 13, SY);
            for (const d of discs) { const k = 0.78 * d.half * side; ctx.lineTo((d.ax + d.bx) / 2 + d.ux * k, (d.ay + d.by) / 2 + d.uy * k); }
            ctx.stroke();
        }
        /* backbone */
        ctx.beginPath(); ctx.moveTo(FX, SY); for (const p of f.pts) ctx.lineTo(p[0], p[1]);
        ctx.strokeStyle = INK; ctx.lineWidth = 3; ctx.stroke();
        /* discs, seen edge-on */
        for (const d of discs) tube([[d.ax, d.ay], [d.bx, d.by]], 2.6);
        /* a small tool on the last disc */
        const tp = f.pts[last], hx = Math.cos(tp[2]), hy = Math.sin(tp[2]), sx = -hy, sy = hx;
        ctx.strokeStyle = INK; ctx.lineWidth = 1.6; ctx.lineCap = 'round'; ctx.beginPath();
        for (const side of [-1, 1]) { ctx.moveTo(tp[0] + sx * 3.2 * side + hx * 3, tp[1] + sy * 3.2 * side + hy * 3); ctx.lineTo(tp[0] + sx * 3.2 * side + hx * 12, tp[1] + sy * 3.2 * side + hy * 12); }
        ctx.stroke();

        /* the trail: nothing is pre-drawn; the line appears behind the tips and fades out. Drawn over the arms so it is never hidden. */
        ctx.strokeStyle = BL; ctx.lineWidth = 1.15; ctx.lineCap = 'round'; ctx.lineJoin = 'round';
        for (let i = 1; i < trail.length; i += 20) {         /* drawn in short runs, each a little fainter the older it is */
            const end = Math.min(i + 20, trail.length - 1);
            ctx.globalAlpha = 0.95 * Math.max(0, 1 - (clock - trail[end][2]) / FADE) ** 0.6;
            ctx.beginPath(); ctx.moveTo(trail[i - 1][0], trail[i - 1][1]);
            for (let k = i; k <= end; k++) ctx.lineTo(trail[k][0], trail[k][1]);
            ctx.stroke();
        }
        ctx.globalAlpha = 1;
        target(point.q[0], point.q[1]);                     /* drawn last, so it stays visible where the two tips meet */
    }

    /* ---- loop ---- */
    function fit() {
        const d = Math.min(window.devicePixelRatio || 1, 2), w = Math.round(cv.clientWidth * d);
        if (w && cv.width !== w) { cv.width = w; cv.height = Math.round(w * VH / VW); }
    }
    let visible = true;
    if ('IntersectionObserver' in window) new IntersectionObserver(es => { visible = es[0].isIntersecting; }).observe(cv);
    window.addEventListener('resize', fit);
    fit();
    if (still) { draw(); return; }                           /* reduced motion: one still frame */
    (function frame() {
        if (visible) { fit(); tick(1 / 120); tick(1 / 120); draw(); }
        requestAnimationFrame(frame);
    })();
})();
