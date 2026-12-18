"""
WHITWORTH QUICK RETURN MECHANISM — INTERACTIVE SIMULATOR v5
Group 8  |  pip install matplotlib numpy  →  python whitworth_v5.py
"""

import numpy as np
import matplotlib, matplotlib.pyplot as plt
import matplotlib.animation as animation
import warnings; warnings.filterwarnings("ignore")

matplotlib.rcParams.update({
    'font.family':'DejaVu Sans','font.size':9,
    'axes.titlesize':10,'axes.labelsize':9,
    'xtick.labelsize':8,'ytick.labelsize':8,'legend.fontsize':8,
    'figure.facecolor':'#1e1e2e','axes.facecolor':'#24273a',
    'axes.edgecolor':'#494d64','axes.grid':True,
    'grid.color':'#363a4f','grid.linewidth':0.5,
    'text.color':'#cad3f5','xtick.color':'#cad3f5',
    'ytick.color':'#cad3f5','axes.labelcolor':'#cad3f5',
    'legend.facecolor':'#24273a','legend.edgecolor':'#494d64',
    'axes.spines.top':False,'axes.spines.right':False,
})

# ═══════════════════════════════════════════════════════════════════
#  KINEMATICS ENGINE
# ═══════════════════════════════════════════════════════════════════

def compute_kinematics(d, r, R, L, rpm, steps=400):
    L = max(L, R + 1e-4)
    omega = 2*np.pi*rpm/60
    T     = 2*np.pi/omega
    t     = np.linspace(0, T, steps, endpoint=False)
    theta = omega*t

    Px  = d + r*np.cos(theta);  Py = r*np.sin(theta)
    phi = np.arctan2(Py, Px)
    Bx  = R*np.cos(phi);        By = R*np.sin(phi)
    val = L**2 - By**2
    Cx  = Bx + np.sqrt(val)

    sq          = np.sqrt(np.maximum(1e-14, val))
    dCx_dphi    = -R*np.sin(phi) - R**2*np.sin(phi)*np.cos(phi)/sq
    dphi_dtheta = (r*(d*np.cos(theta)+r))/(d**2+r**2+2*d*r*np.cos(theta))
    v           = dCx_dphi * dphi_dtheta * omega

    def vel_at(th):
        p  = np.arctan2(r*np.sin(th), d+r*np.cos(th))
        by = R*np.sin(p)
        s  = np.sqrt(np.maximum(1e-14, L**2-by**2))
        dc = -R*np.sin(p) - R**2*np.sin(p)*np.cos(p)/s
        dp = (r*(d*np.cos(th)+r))/(d**2+r**2+2*d*r*np.cos(th))
        return dc*dp*omega
    dth = 1e-5
    a   = (vel_at(theta+dth)-vel_at(theta-dth))/(2*dth)*omega

    return dict(theta=theta, t=t, omega=omega, T=T,
                x=Cx, v=v, a=a, phi=phi,
                Px=Px, Py=Py, Bx=Bx, By=By, Cx=Cx)


def error_stats(kin, noise_mm=0.2):
    np.random.seed(42)
    dt = kin['t'][1]-kin['t'][0]
    xn = kin['x'] + np.random.normal(0, noise_mm/1000, kin['x'].shape)
    vn = np.gradient(xn, dt);  an = np.gradient(vn, dt)
    def pct(th, si, thr):
        m = np.abs(th)>thr
        e = np.where(m, np.abs((th-si)/th)*100, np.nan)
        return np.nanmean(e), np.nanmax(e)
    mx,Mx = pct(kin['x'], xn, 1e-4)
    mv,Mv = pct(kin['v'], vn, 0.01)
    ma,Ma = pct(kin['a'], an, 0.5)
    return dict(xn=xn,vn=vn,an=an,mx=mx,Mx=Mx,mv=mv,Mv=Mv,ma=ma,Ma=Ma)


def qr_ratio(d, r):
    if r<=d: return 1.0, 180.0, 180.0
    alpha = np.arcsin(np.clip(d/r,-1,1))
    fwd   = 2*np.pi-2*alpha;  ret = 2*alpha
    return fwd/ret, np.degrees(fwd), np.degrees(ret)


# ═══════════════════════════════════════════════════════════════════
#  DEFAULTS
# ═══════════════════════════════════════════════════════════════════

P = dict(d=0.050, r=0.090, R=0.140, L=0.180, rpm=60)

# ═══════════════════════════════════════════════════════════════════
#  FIGURE
# ═══════════════════════════════════════════════════════════════════

fig = plt.figure(figsize=(17, 10), dpi=96)
fig.canvas.manager.set_window_title("Whitworth QRM – Interactive Simulator | Group 8")

ax_mech = fig.add_axes([0.03,  0.36, 0.40, 0.58])
ax_d    = fig.add_axes([0.52,  0.72, 0.46, 0.20])
ax_v    = fig.add_axes([0.52,  0.48, 0.46, 0.20])
ax_a    = fig.add_axes([0.52,  0.36, 0.46, 0.08])

# ═══════════════════════════════════════════════════════════════════
#  CONTROL CLASS  (slider + textbox pair, fully synced)
# ═══════════════════════════════════════════════════════════════════

SL_W   = 0.082
TB_W   = 0.030
TB_GAP = 0.003
SL_H   = 0.020
STEP4  = 0.116
STEP3  = 0.150

_all_label_texts = []

class Control:
    def __init__(self, left, bottom, label, vmin, vmax, vinit, fmt='%.3f'):
        self.vmin=vmin; self.vmax=vmax; self.fmt=fmt; self._busy=False

        total_w = SL_W + TB_GAP + TB_W
        lt = fig.text(left + total_w/2, bottom+SL_H+0.015,
                      label, ha='center', va='bottom',
                      fontsize=8.5, color='#cad3f5', fontweight='bold')
        _all_label_texts.append(lt)

        ax_sl = fig.add_axes([left, bottom, SL_W, SL_H], facecolor='#313244')
        self.sl = matplotlib.widgets.Slider(
            ax_sl, '', vmin, vmax, valinit=vinit,
            color='#89b4fa', initcolor='none', track_color='#45475a',
            handle_style={'facecolor':'#89b4fa','edgecolor':'#1e1e2e','size':11})
        self.sl.valtext.set_visible(False)
        self.sl.label.set_visible(False)
        self.sl.on_changed(self._sl_cb)

        ax_tb = fig.add_axes([left+SL_W+TB_GAP, bottom, TB_W, SL_H],
                              facecolor='#181926')
        self.tb = matplotlib.widgets.TextBox(
            ax_tb, '', initial=fmt%vinit,
            color='#181926', hovercolor='#2a2a3e')
        self.tb.label.set_visible(False)
        try:
            self.tb.text_disp.set_color('#a6e3a1')
            self.tb.text_disp.set_fontsize(8.5)
        except Exception:
            pass
        self.tb.on_submit(self._tb_cb)
        self._ext_cbs = []

    @property
    def val(self):
        return self.sl.val

    def set_val(self, v):
        self._busy = True
        v = float(np.clip(v, self.vmin, self.vmax))
        self.sl.set_val(v)
        self.tb.set_val(self.fmt % v)
        self._busy = False

    def on_changed(self, fn):
        self._ext_cbs.append(fn)
        self.sl.on_changed(lambda v: fn(v))

    def _sl_cb(self, v):
        if self._busy: return
        self._busy = True
        self.tb.set_val(self.fmt % v)
        self._busy = False

    def _tb_cb(self, text):
        if self._busy: return
        try:
            v = float(np.clip(float(text), self.vmin, self.vmax))
            self._busy = True
            self.sl.set_val(v)
            self.tb.set_val(self.fmt % v)
            self._busy = False
            for fn in self._ext_cbs:
                fn(v)
        except ValueError:
            self.tb.set_val(self.fmt % self.sl.val)


# ── Row 1: d, r, R, L ────────────────────────────────────────────
R1 = 0.262
ctrl_d = Control(0.030 + 0*STEP4, R1, 'd  fixed centres (m)', 0.010, 0.120, P['d'])
ctrl_r = Control(0.030 + 1*STEP4, R1, 'r  crank radius (m)',  0.020, 0.200, P['r'])
ctrl_R = Control(0.030 + 2*STEP4, R1, 'R  lever length (m)',  0.060, 0.300, P['R'])
ctrl_L = Control(0.030 + 3*STEP4, R1, 'L  rod length (m)',    0.080, 0.350, P['L'])

# ── Row 2: RPM, speed, noise ──────────────────────────────────────
R2 = 0.170
ctrl_rpm   = Control(0.030 + 0*STEP3, R2, 'RPM',            10,   240,  P['rpm'], '%.0f')
ctrl_speed = Control(0.030 + 1*STEP3, R2, 'Anim speed (×)',  0.1,  50.0, 1.0,    '%.1f')
ctrl_noise = Control(0.030 + 2*STEP3, R2, 'Noise (mm)',      0.0,   3.0, 0.2,    '%.2f')

# ── Buttons ───────────────────────────────────────────────────────
def make_btn(left, bottom, label, w=0.09):
    ax_b = fig.add_axes([left, bottom, w, 0.034], facecolor='#313244')
    b    = matplotlib.widgets.Button(ax_b, label, color='#313244', hovercolor='#45475a')
    b.label.set_color('#cad3f5'); b.label.set_fontsize(9)
    return b

btn_play  = make_btn(0.030, 0.090, '⏸  Pause')
btn_reset = make_btn(0.135, 0.090, '↺  Reset')
btn_save  = make_btn(0.240, 0.090, '💾  Save PNG')

# ── Info panel ────────────────────────────────────────────────────
ax_info = fig.add_axes([0.52, 0.058, 0.46, 0.270], facecolor='#181926')
ax_info.set_xticks([]);  ax_info.set_yticks([])
for sp in ax_info.spines.values(): sp.set_edgecolor('#494d64')
info_txt = ax_info.text(0.015, 0.96, '', transform=ax_info.transAxes,
                         fontsize=8.5, va='top', family='monospace',
                         color='#cad3f5', linespacing=1.7)

warn_txt = fig.text(0.03, 0.052, '', fontsize=8.5,
                    color='#ed8796', ha='left', va='top')

fig.text(0.5, 0.976,
         'Whitworth Quick Return Mechanism  —  Interactive Simulator  |  Group 8',
         ha='center', va='top', fontsize=13, fontweight='bold', color='#c6a0f6')


# ═══════════════════════════════════════════════════════════════════
#  GRAPHS
# ═══════════════════════════════════════════════════════════════════

ax_d.set_title('Displacement vs Time', pad=5); ax_d.set_ylabel('x  (mm)')
ax_v.set_title('Velocity vs Time',     pad=5); ax_v.set_ylabel('v  (m/s)')
ax_a.set_title('Acceleration vs Time', pad=5); ax_a.set_ylabel('a  (m/s²)')
ax_a.set_xlabel('Time  (s)')
ax_d.tick_params(labelbottom=False); ax_v.tick_params(labelbottom=False)
for ax in [ax_d, ax_v, ax_a]:
    ax.axhline(0, color='#494d64', lw=0.9, ls=':', zorder=1)

gl_d_th,  = ax_d.plot([], [], color='#8aadf4', lw=2.0, zorder=3, label='Analytical')
gl_d_num, = ax_d.plot([], [], color='#f5a97f', lw=0.9, ls='--', alpha=0.5, zorder=2, label='Numerical (noisy)')
gl_v_th,  = ax_v.plot([], [], color='#a6da95', lw=2.0, zorder=3)
gl_v_num, = ax_v.plot([], [], color='#f5a97f', lw=0.9, ls='--', alpha=0.5, zorder=2)
gl_a_th,  = ax_a.plot([], [], color='#ed8796', lw=2.0, zorder=3)
gl_a_num, = ax_a.plot([], [], color='#f5a97f', lw=0.9, ls='--', alpha=0.5, zorder=2)
dot_d, = ax_d.plot([], [], 'o', color='#c6a0f6', ms=7, zorder=5)
dot_v, = ax_v.plot([], [], 'o', color='#c6a0f6', ms=7, zorder=5)
dot_a, = ax_a.plot([], [], 'o', color='#c6a0f6', ms=7, zorder=5)
vl_d = ax_d.axvline(0, color='#c6a0f6', lw=1.0, ls=':', alpha=0.5, zorder=4)
vl_v = ax_v.axvline(0, color='#c6a0f6', lw=1.0, ls=':', alpha=0.5, zorder=4)
vl_a = ax_a.axvline(0, color='#c6a0f6', lw=1.0, ls=':', alpha=0.5, zorder=4)
ax_d.legend(loc='upper right', framealpha=0.35, ncol=2)


# ═══════════════════════════════════════════════════════════════════
#  MECHANISM VIEW
# ═══════════════════════════════════════════════════════════════════

ax_mech.set_title('Mechanism View', pad=6)
ax_mech.set_xlabel('x  (m)', labelpad=4)
ax_mech.set_ylabel('y  (m)', labelpad=4)
ax_mech.set_aspect('equal')

rail_patch = matplotlib.patches.FancyBboxPatch(
    (0,-0.015), 0.1, 0.030, boxstyle='round,pad=0.004',
    facecolor='#363a4f', edgecolor='#494d64', lw=1, zorder=1)
ax_mech.add_patch(rail_patch)
ax_mech.axhline(0, color='#494d64', lw=1.0, ls='--', alpha=0.5, zorder=2)

crank_ring = plt.Circle((P['d'],0), P['r'],
                          color='#8aadf4', fill=False, lw=0.8, alpha=0.18, zorder=1)
ax_mech.add_patch(crank_ring)

ml_crank, = ax_mech.plot([], [], '-',  color='#8aadf4', lw=4.0, solid_capstyle='round', zorder=4)
ml_lever, = ax_mech.plot([], [], '-',  color='#f5a97f', lw=4.0, solid_capstyle='round', zorder=4)
ml_slot,  = ax_mech.plot([], [], '--', color='#8aadf4', lw=1.2, alpha=0.28, zorder=3)
ml_rod,   = ax_mech.plot([], [], '-',  color='#a6da95', lw=2.8, solid_capstyle='round', zorder=4)
ml_trace, = ax_mech.plot([], [], '-',  color='#ed8796', lw=1.0, alpha=0.22, zorder=2)

jt_O1, = ax_mech.plot([0],      [0], 'D', color='#c6a0f6', ms=11, zorder=7)
jt_O2, = ax_mech.plot([P['d']], [0], 'D', color='#c6a0f6', ms=11, zorder=7)
jt_P,  = ax_mech.plot([], [], 'o', color='#8aadf4', ms=8,  zorder=6)
jt_B,  = ax_mech.plot([], [], 'o', color='#f5a97f', ms=8,  zorder=6)
jt_C,  = ax_mech.plot([], [], 's', color='#ed8796', ms=16, zorder=6)

txt_O1 = ax_mech.text(0.005,        -0.024, 'O₁',
                       fontsize=9.5, color='#c6a0f6', fontweight='bold', zorder=8)
txt_O2 = ax_mech.text(P['d']+0.005, -0.024, 'O₂',
                       fontsize=9.5, color='#c6a0f6', fontweight='bold', zorder=8)

# ── Direction label: fixed at y = -0.032 (just below the y=0 rail) ──
# Using a constant data-coordinate offset means it NEVER drifts when
# axis limits change — this was the root cause of the label moving.
dir_txt = ax_mech.text(
    0, -0.032, '', fontsize=7.5, ha='center', fontweight='bold',
    color='#8aadf4', zorder=7,
    bbox=dict(boxstyle='round,pad=0.25', facecolor='#181926',
              edgecolor='#8aadf4', alpha=0.85))

info_ov = ax_mech.text(
    0.015, 0.975, '', transform=ax_mech.transAxes,
    fontsize=8.5, va='top', family='monospace', color='#cad3f5', zorder=8,
    bbox=dict(boxstyle='round,pad=0.35', facecolor='#181926',
              edgecolor='#494d64', alpha=0.80))

ax_mech.legend(handles=[
    matplotlib.lines.Line2D([0],[0], color='#8aadf4', lw=3,   label='Crank'),
    matplotlib.lines.Line2D([0],[0], color='#f5a97f', lw=3,   label='Lever'),
    matplotlib.lines.Line2D([0],[0], color='#a6da95', lw=2.5, label='Con-rod'),
    matplotlib.patches.Patch(facecolor='#ed8796',             label='Slider C'),
], loc='lower right', framealpha=0.35, ncol=2)


# ═══════════════════════════════════════════════════════════════════
#  STATE
# ═══════════════════════════════════════════════════════════════════

S = dict(kin=None, err=None, frame=0, playing=True, valid=True,
         frac=0.0, reset_blit=False)

_Px=_Py=_Bx=_By=_Cx=_phi=_th=_v=_a=_t = None
_ani = [None]


# ═══════════════════════════════════════════════════════════════════
#  RECOMPUTE
# ═══════════════════════════════════════════════════════════════════

def recompute():
    global _Px,_Py,_Bx,_By,_Cx,_phi,_th,_v,_a,_t

    d,r,R,L,rpm = P['d'],P['r'],P['R'],P['L'],P['rpm']

    if r <= d:
        S['valid'] = False
        warn_txt.set_text(f'⚠  r={r*1e3:.0f} mm must be > d={d*1e3:.0f} mm')
        return
    warn_txt.set_text(f'⚠  L auto-clamped to R={R*1e3:.0f} mm' if L<R else '')
    S['valid'] = True

    kin = compute_kinematics(d,r,R,L,rpm)
    err = error_stats(kin, ctrl_noise.val)
    S['kin']=kin; S['err']=err; S['frame']=0; S['frac']=0.0

    _Px,_Py = kin['Px'],kin['Py']
    _Bx,_By = kin['Bx'],kin['By']
    _Cx     = kin['Cx']
    _phi,_th = kin['phi'],kin['theta']
    _v,_a    = kin['v'],kin['a']
    _t       = kin['t']

    t=kin['t']; x_mm=kin['x']*1000
    gl_d_th.set_data(t,x_mm);        gl_d_num.set_data(t,err['xn']*1000)
    gl_v_th.set_data(t,kin['v']);     gl_v_num.set_data(t,err['vn'])
    gl_a_th.set_data(t,kin['a']);     gl_a_num.set_data(t,err['an'])

    for ax,data in [(ax_d,x_mm),(ax_v,kin['v']),(ax_a,kin['a'])]:
        sp=max(np.ptp(data)*0.12,1e-4)
        ax.set_xlim(t[0],t[-1]); ax.set_ylim(data.min()-sp,data.max()+sp)

    allx = np.r_[kin['Px'],kin['Bx'],kin['Cx'],[0,d]]
    ally = np.r_[kin['Py'],kin['By'],[0]]
    pad  = max(0.04, (allx.max()-allx.min())*0.08)
    ax_mech.set_xlim(allx.min()-pad, allx.max()+pad)
    ax_mech.set_ylim(ally.min()-pad*1.8, ally.max()+pad)

    rail_patch.set_x(kin['Cx'].min()-0.012)
    rail_patch.set_width(kin['Cx'].max()-kin['Cx'].min()+0.024)
    crank_ring.center=(d,0); crank_ring.radius=r
    ml_trace.set_data(kin['Cx'], np.zeros_like(kin['Cx']))

    qr,fwd_d,ret_d = qr_ratio(d,r)
    stroke=(kin['x'].max()-kin['x'].min())*1000
    info_txt.set_text('\n'.join([
        f"  Quick-Return Ratio  :  {qr:.3f}",
        f"  Forward stroke      :  {fwd_d:.1f}°     Return: {ret_d:.1f}°",
        f"  Stroke length       :  {stroke:.1f} mm",
        f"  Max velocity        :  {np.abs(kin['v']).max():.3f} m/s",
        f"  Max acceleration    :  {np.abs(kin['a']).max():.2f} m/s²",
        f"  ── Error Analysis ─────────────────────────────",
        f"  Displacement (mean) :  {err['mx']:.4f}%   max: {err['Mx']:.4f}%",
        f"  Velocity     (mean) :  {err['mv']:.4f}%   max: {err['Mv']:.4f}%",
        f"  Acceleration (mean) :  {err['ma']:.4f}%   max: {err['Ma']:.4f}%",
    ]))

    S['reset_blit'] = True


# ═══════════════════════════════════════════════════════════════════
#  BLIT ARTISTS
# ═══════════════════════════════════════════════════════════════════

BLIT = (
    ml_crank, ml_lever, ml_slot, ml_rod, ml_trace,
    jt_O1, jt_O2, jt_P, jt_B, jt_C,
    txt_O1, txt_O2,
    dir_txt, info_ov,
    dot_d, dot_v, dot_a,
    vl_d, vl_v, vl_a,
)


# ═══════════════════════════════════════════════════════════════════
#  ANIMATE
# ═══════════════════════════════════════════════════════════════════

def animate(_):
    global _Cx

    if S['reset_blit']:
        S['reset_blit'] = False
        fig.canvas.draw()
        ani = _ani[0]
        if ani is not None and hasattr(ani, '_blit_cache'):
            ani._blit_cache.clear()
        return BLIT

    if _Cx is None or not S['valid']:
        return BLIT

    if S['playing']:
        S['frac'] += ctrl_speed.val
        steps     = int(S['frac'])
        S['frac'] -= steps
        S['frame'] = (S['frame'] + steps) % len(_Cx)

    i  = S['frame'];  d = P['d']
    Px=_Px[i]; Py=_Py[i]; Bx=_Bx[i]; By=_By[i]; Cx=_Cx[i]
    phi=_phi[i]; th=_th[i]; vel=_v[i]; acc=_a[i]; ti=_t[i]

    ml_crank.set_data([d, Px], [0,  Py])
    ml_lever.set_data([0, Bx], [0,  By])
    ml_rod.set_data(  [Bx,Cx], [By, 0 ])
    Plen = max((Px**2+Py**2)**0.5, 1e-9)
    ml_slot.set_data([0, Px*P['R']/Plen*1.10], [0, Py*P['R']/Plen*1.10])

    jt_O1.set_data([0], [0])
    jt_O2.set_data([d], [0])
    jt_P.set_data([Px], [Py])
    jt_B.set_data([Bx], [By])
    jt_C.set_data([Cx], [0])
    txt_O1.set_position((0.005,       -0.024))
    txt_O2.set_position((d+0.005,     -0.024))

    # ── Direction label: fixed y = -0.032 (constant, never drifts) ──
    fwd=vel>0; col='#8aadf4' if fwd else '#ed8796'
    dir_txt.set_position((Cx, -0.032))
    dir_txt.set_text('▶ FWD  (cutting)' if fwd else '◀ RETURN  (fast)')
    dir_txt.set_color(col)
    dir_txt.get_bbox_patch().set_edgecolor(col)

    info_ov.set_text(
        f"  θ = {np.degrees(th):6.1f}°\n"
        f"  φ = {np.degrees(phi):6.1f}°\n"
        f"  x = {Cx*1000:6.1f} mm\n"
        f"  v = {vel:+.3f} m/s\n"
        f"  a = {acc:+.2f} m/s²")

    dot_d.set_data([ti],[Cx*1000]); dot_v.set_data([ti],[vel]); dot_a.set_data([ti],[acc])
    vl_d.set_xdata([ti,ti]); vl_v.set_xdata([ti,ti]); vl_a.set_xdata([ti,ti])

    return BLIT


# ═══════════════════════════════════════════════════════════════════
#  CALLBACKS
# ═══════════════════════════════════════════════════════════════════

def on_param_change(val):
    P.update(d=ctrl_d.val, r=ctrl_r.val, R=ctrl_R.val,
             L=ctrl_L.val, rpm=ctrl_rpm.val)
    recompute()
    fig.canvas.draw_idle()


def on_noise_change(val):
    if not S['kin']: return
    S['err'] = error_stats(S['kin'], val)
    e=S['err']; t=S['kin']['t']
    gl_d_num.set_data(t, e['xn']*1000)
    gl_v_num.set_data(t, e['vn'])
    gl_a_num.set_data(t, e['an'])
    lines = info_txt.get_text().split('\n')
    if len(lines)>=9:
        lines[6]=f"  Displacement (mean) :  {e['mx']:.4f}%   max: {e['Mx']:.4f}%"
        lines[7]=f"  Velocity     (mean) :  {e['mv']:.4f}%   max: {e['Mv']:.4f}%"
        lines[8]=f"  Acceleration (mean) :  {e['ma']:.4f}%   max: {e['Ma']:.4f}%"
        info_txt.set_text('\n'.join(lines))
    fig.canvas.draw_idle()


for ctrl in [ctrl_d, ctrl_r, ctrl_R, ctrl_L, ctrl_rpm]:
    ctrl.on_changed(on_param_change)
ctrl_noise.on_changed(on_noise_change)


def on_play_pause(e):
    S['playing'] = not S['playing']
    btn_play.label.set_text('▶  Play ' if not S['playing'] else '⏸  Pause')
    fig.canvas.draw_idle()


def on_reset(e):
    ctrl_d.set_val(0.050); ctrl_r.set_val(0.090)
    ctrl_R.set_val(0.140); ctrl_L.set_val(0.180)
    ctrl_rpm.set_val(60);  ctrl_speed.set_val(1.0); ctrl_noise.set_val(0.2)
    S['frame']=0; S['frac']=0.0
    fig.canvas.draw_idle()


def on_save(e):
    fname='whitworth_snapshot.png'
    fig.savefig(fname, dpi=150, bbox_inches='tight', facecolor=fig.get_facecolor())
    print(f'[✓] Saved {fname}')


btn_play.on_clicked(on_play_pause)
btn_reset.on_clicked(on_reset)
btn_save.on_clicked(on_save)


# ═══════════════════════════════════════════════════════════════════
#  LAUNCH
# ═══════════════════════════════════════════════════════════════════

recompute()

ani = animation.FuncAnimation(
    fig, animate,
    interval=20,
    blit=True,
    cache_frame_data=False,
)
_ani[0] = ani

plt.show()