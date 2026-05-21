"""
Hero SVG physics sim — controls the soft-body / probe interaction in index.html.
Run with `python3 scripts/probe_sim.py` from the portfolio root; it integrates
the trajectory, lerps the blob path each frame, and rewrites the <svg> block
inside index.html in place.

Tweak the constants below to retune the motion.
"""
import bisect, re
from pathlib import Path

# ===== physics — TUNE HERE =====
g           = 900.0    # gravity (px/s²) — controls fall acceleration
m           = 1.0      # probe mass
k           = 100.0    # blob spring stiffness — LOW = soft, deep dent, longer contact (but go too low and probe sticks)
c           = 5.0      # blob damping        — HIGH = absorbs energy. Keep below 2*sqrt(k*m) or probe gets stuck.
y_surface   = 105.0    # blob top in rest state (don't change unless redesigning the blob)
x_start     = 200.0    # probe x at start
y_start     = -130.0   # probe y at start (negative = above viewBox)
T           = 6.0      # full loop duration (s) — raise for slower, lower for snappier
dt          = 0.0005   # integration step (s)
hold        = 0.30     # pause at top before drop (s)
vx_kick     = 370.0    # horizontal velocity given to probe on bounce-release (px/s)
omega_kick  = 130.0    # angular velocity at release (deg/s) — 360 = 1 rotation/s
off_x_max   = 460.0    # right edge of viewBox (probe vanishes beyond)
off_y_min   = -260.0   # top edge (probe vanishes above)
body_x_min  = 100.0    # left x-extent of soft body (no contact outside this range)
body_x_max  = 300.0    # right x-extent of soft body
MAX_DENT    = 50.0     # caps how visually deep the blob path morph can render

x, y = x_start, y_start
vx, vy = 0.0, 0.0
omega = 0.0  # deg/sec
theta = 0.0  # rotation accumulated (deg)
t = 0.0
in_contact = False
gone = False
gone_xy_theta = (x, y, theta)

times, xs, ys, thetas, opa = [], [], [], [], []

while t < T - dt/2:
    F_y = 0.0
    if t < hold:
        vx, vy, omega, theta = 0.0, 0.0, 0.0, 0.0
    elif not gone:
        # Contact only when probe is within the body's x-extent AND below the surface.
        # Otherwise it's flying through empty air to the side of the body.
        if y > y_surface and body_x_min < x < body_x_max:
            # In contact: pure spring + damping. Suppress gravity here so the
            # probe oscillates around y=y_surface instead of around the
            # static-deflection equilibrium below it (otherwise it can sink
            # in and never escape).
            F_y -= k * (y - y_surface)
            F_y -= c * vy
            in_contact = True
        elif in_contact:
            vx = vx_kick
            omega = omega_kick   # impart spin at the same instant as the lateral kick
            in_contact = False
            F_y += m * g
        else:
            F_y += m * g

    if not gone:
        vy += (F_y / m) * dt
        x  += vx * dt
        y  += vy * dt
        theta += omega * dt
        if x > off_x_max or y < off_y_min:
            gone = True
            gone_xy_theta = (x, y, theta)

    times.append(t); xs.append(x); ys.append(y); thetas.append(theta)
    opa.append(0.0 if gone else 1.0)
    t += dt

# ===== detect contact + build keyframes =====
# Contact is only "real" when probe is inside the body's x-extent AND below
# the surface — same check the physics uses, otherwise the flight phase past
# the body's right edge gets mis-tagged as a second contact and the keyframe
# sampler skips the parabolic arc.
def in_body(xi, yi):
    return yi > y_surface and body_x_min < xi < body_x_max

contacts = []
in_c = False; t_in = None
for ti, xi, yi in zip(times, xs, ys):
    if not in_c and in_body(xi, yi): in_c = True; t_in = ti
    elif in_c and not in_body(xi, yi): in_c = False; contacts.append((t_in, ti))
if in_c: contacts.append((t_in, T))

print(f"# contacts: {len(contacts)}")
for a, b in contacts:
    i_a, i_b = bisect.bisect_left(times, a), bisect.bisect_left(times, b)
    peak = max(ys[i_a:i_b+1])
    print(f"#  t={a:.3f}->{b:.3f}, dent={peak-y_surface:.1f} px")

gone_t = None
for ti, o in zip(times, opa):
    if o == 0.0: gone_t = ti; break

keys = {0.0, T, hold}
for a, b in contacts:
    keys.add(round(a, 3))
    i_a, i_b = bisect.bisect_left(times, a), bisect.bisect_left(times, b)
    seg = ys[i_a:i_b+1]
    keys.add(round(times[i_a + max(range(len(seg)), key=lambda j: seg[j])], 3))
    keys.add(round(b, 3))
if contacts and gone_t:
    rel_t = contacts[-1][1]
    n = max(2, int((gone_t - rel_t) / 0.05))   # finer flight sampling now (rotation)
    for i in range(1, n + 1):
        keys.add(round(rel_t + i * (gone_t - rel_t) / n, 3))
if gone_t:
    keys.add(round(gone_t, 3))
    keys.add(round(min(T, gone_t + 0.04), 3))

key_times = sorted({round(k, 4) for k in keys if 0 <= k <= T})

def at(target):
    i = min(bisect.bisect_left(times, target), len(times)-1)
    return xs[i], ys[i], thetas[i], opa[i]

# ===== blob path lerp =====
REST = "M 200 105 C 240 102, 270 116, 282 138 C 308 162, 322 198, 320 230 C 322 268, 308 296, 290 318 C 260 340, 230 350, 200 350 C 170 350, 140 340, 110 320 C 92 296, 78 268, 78 228 C 78 200, 92 165, 115 140 C 140 116, 168 105, 200 105 Z"
DENT = "M 200 145 C 232 132, 256 132, 268 152 C 308 165, 327 200, 325 232 C 327 268, 308 296, 290 318 C 260 340, 230 350, 200 350 C 170 350, 140 340, 110 320 C 92 296, 75 268, 75 232 C 75 200, 92 165, 132 152 C 144 132, 168 132, 200 145 Z"
NUM_RE = re.compile(r"-?\d+(?:\.\d+)?")

def split_path(p):
    nums = []
    def repl(m):
        nums.append(float(m.group())); return f"{{{len(nums)-1}}}"
    return NUM_RE.sub(repl, p), nums

TPL, NR = split_path(REST)
TPL2, ND = split_path(DENT)
assert TPL == TPL2

def lerp_path(f):
    f = max(0.0, min(1.0, f))
    out = [a + f * (b - a) for a, b in zip(NR, ND)]
    fmt = []
    for v in out:
        fmt.append(str(int(round(v))) if abs(v - round(v)) < 0.05 else f"{v:.1f}")
    return TPL.format(*fmt)

# MAX_DENT defined at top with the other tunables

probe_pos = []
opacity_vals = []
rotations = []
blob_paths = []
F_op = []
for kt in key_times:
    xp, yp, th, op = at(kt)
    probe_pos.append((round(xp), round(yp)))
    opacity_vals.append(op)
    rotations.append(th)
    dent = max(0.0, yp - y_surface)
    blob_paths.append(lerp_path((dent / MAX_DENT) if op > 0 else 0))
    F_op.append(min(1.0, dent / 28.0) if op > 0 else 0.0)

ktstr = "; ".join(f"{k/T:.4f}" for k in key_times)
probe_str = "; ".join(f"{x},{y}" for x, y in probe_pos)
opa_str = "; ".join(f"{o:.0f}" for o in opacity_vals)
# rotation values: rotate around probe centre (0, -55)
rot_str = "; ".join(f"{r:.0f} 15 -25" for r in rotations)
blob_str = ";\n                                    ".join(blob_paths)
F_str = "; ".join(f"{o:.2f}" for o in F_op)

# ===== build new SVG hero block =====
NEW_SVG = f'''<svg viewBox="0 0 400 400" xmlns="http://www.w3.org/2000/svg">
                    <!-- Soft-body fill — physics-driven, single compression -->
                    <path fill="rgba(28, 28, 26, 0.045)" stroke="none" d="{REST}">
                        <animate attributeName="d"
                            values="{blob_str}"
                            keyTimes="{ktstr}"
                            calcMode="linear"
                            dur="{T}s" repeatCount="indefinite"/>
                    </path>

                    <!-- Soft-body outline -->
                    <path fill="none" stroke="#1c1c1a" stroke-width="1.4" stroke-linejoin="round" stroke-linecap="round" d="{REST}">
                        <animate attributeName="d"
                            values="{blob_str}"
                            keyTimes="{ktstr}"
                            calcMode="linear"
                            dur="{T}s" repeatCount="indefinite"/>
                    </path>

                    <!-- Probe — outer group translates, inner group rotates around probe centre -->
                    <g transform="translate({int(x_start)}, {int(y_start)})" opacity="1">
                        <animateTransform attributeName="transform" type="translate"
                            values="{probe_str}"
                            keyTimes="{ktstr}"
                            calcMode="linear"
                            dur="{T}s" repeatCount="indefinite"/>
                        <animate attributeName="opacity"
                            values="{opa_str}"
                            keyTimes="{ktstr}"
                            calcMode="discrete"
                            dur="{T}s" repeatCount="indefinite"/>
                        <g transform="rotate(0 15 -25)">
                            <!-- Lucide axe icon: scaled 5x, rotated 180 so blade points down, blade tip at local (0,0). -->
                            <g transform="translate(-10 -75) scale(5) rotate(180 12 12)">
                                <path d="m14 12-8.381 8.38a1 1 0 0 1-3.001-3L11 9"
                                      fill="none" stroke="#1c1c1a" stroke-width="2"
                                      vector-effect="non-scaling-stroke"
                                      stroke-linecap="round" stroke-linejoin="round"/>
                                <path d="M15 15.5a.5.5 0 0 0 .5.5A6.5 6.5 0 0 0 22 9.5a.5.5 0 0 0-.5-.5h-1.672a2 2 0 0 1-1.414-.586l-5.062-5.062a1.205 1.205 0 0 0-1.704 0L9.352 5.648a1.205 1.205 0 0 0 0 1.704l5.062 5.062A2 2 0 0 1 15 13.828z"
                                      fill="none" stroke="#1c1c1a" stroke-width="2"
                                      vector-effect="non-scaling-stroke"
                                      stroke-linecap="round" stroke-linejoin="round"/>
                            </g>
                            <animateTransform attributeName="transform" type="rotate"
                                values="{rot_str}"
                                keyTimes="{ktstr}"
                                calcMode="linear"
                                dur="{T}s" repeatCount="indefinite"/>
                        </g>
                    </g>

                    <!-- F (force) — pulses only during the single compression -->
                    <text x="218" y="142" font-family="Newsreader, serif" font-style="italic" font-size="18" fill="#b8412a" opacity="0">F<animate attributeName="opacity" values="{F_str}" keyTimes="{ktstr}" calcMode="linear" dur="{T}s" repeatCount="indefinite"/></text>

                    <!-- Reference frame (lower-right, oxide red) -->
                    <line x1="345" y1="385" x2="385" y2="385" stroke="#b8412a" stroke-width="1.2"/>
                    <line x1="345" y1="385" x2="345" y2="345" stroke="#b8412a" stroke-width="1.2"/>
                    <text x="388" y="389" font-family="JetBrains Mono, monospace" font-size="9" fill="#b8412a" letter-spacing="1">x</text>
                    <text x="340" y="338" font-family="JetBrains Mono, monospace" font-size="9" fill="#b8412a" letter-spacing="1">y</text>
                </svg>'''

# ===== patch index.html =====
p = Path(__file__).resolve().parent.parent / 'index.html'
text = p.read_text()
svg_re = re.compile(r'<svg viewBox="0 0 400 400" xmlns="http://www.w3.org/2000/svg">.*?</svg>', re.DOTALL)
new_text, n = svg_re.subn(NEW_SVG, text)
if n != 1:
    print(f"WARN: replaced {n} svg blocks (expected 1)")
else:
    p.write_text(new_text)
    print(f"OK: replaced 1 svg block, {len(NEW_SVG)} bytes")
print(f"keyframes: {len(key_times)}")
print()
print("# probe trajectory + rotation:")
for kt in key_times:
    xp, yp, th, op = at(kt)
    print(f"#  t={kt:.3f}  pos=({int(round(xp))},{int(round(yp))})  rot={th:7.1f}°  visible={int(op)}")
