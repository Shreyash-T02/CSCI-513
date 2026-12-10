"""Point-cloud figures of the report (Figures 8 and 13).

Usage: python clouds.py <base>/   where <base> holds
  sweep/degradation/results.parquet   (python -m fastsim.run_sweep --name degradation --out <base>/sweep)
  v2/lc_states.npy                    (reachable states exported from verification.lockcheck)
Writes cloud_<variant>.png and cloud_states.png to <base>/report/img/.
"""
import numpy as np, pandas as pd, itertools, matplotlib, sys
matplotlib.use('Agg'); import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
plt.rcParams['font.family'] = 'DejaVu Sans'; plt.rcParams['font.weight'] = 'bold'
S = sys.argv[1]; OUT = S + 'report/img/'
rng = np.random.default_rng(1)
d = pd.read_parquet(S + 'sweep/degradation/results.parquet')
sc = ['intersection_4','intersection_N','merge_2','corridor_2']
INK = '#1A1F26'
for v in ['fifo_only','cbf_only','cbf_no_margin','full']:
    R = d[d.variant == v]
    x = R.delay_p95.to_numpy() + rng.normal(0,0.015,len(R))
    y = np.array([sc.index(s) for s in R.scenario]) + rng.normal(0,0.12,len(R))
    z = np.clip(R.min_h.to_numpy(), -0.25, 0.3)
    z = np.where(z>0, 0.05+0.25*np.sqrt(z/0.3), z) + rng.normal(0,0.01,len(R))
    un = ((R.collisions>0)|(R.violations>0)).to_numpy(); de = R.deadlock.astype(bool).to_numpy()
    z = np.where(un, -0.12 + rng.normal(0,0.04,len(R)), z)
    col = np.where(un, '#A83A2E', np.where(de, '#C86A2A', '#2E7D4F'))
    fig = plt.figure(figsize=(6,5.4), dpi=160, facecolor='white'); ax = fig.add_subplot(111, projection='3d', computed_zorder=False)
    gx, gy = np.meshgrid(np.linspace(0,1.05,2), np.linspace(-0.5,3.5,2))
    ax.plot_surface(gx, gy, np.zeros_like(gx), color='#A83A2E', alpha=0.13, shade=False)
    for k in np.linspace(0,1.05,8): ax.plot([k,k],[-0.5,3.5],[0,0], color='#A83A2E', alpha=0.3, lw=0.5)
    for k in np.linspace(-0.5,3.5,9): ax.plot([0,1.05],[k,k],[0,0], color='#A83A2E', alpha=0.3, lw=0.5)
    for s_, a_ in [(90,0.07),(30,0.2),(9,1.0)]:
        ax.scatter(x, y, z, c=col, s=s_, alpha=a_, depthshade=False, linewidths=0)
    ax.set_xlim(0,1.05); ax.set_ylim(-0.5,3.5); ax.set_zlim(-0.25,0.32)
    ax.set_xticks([0,0.5,1.0]); ax.set_xticklabels(['0 s','0.5 s','1 s'], color=INK, fontsize=26, fontweight='bold')
    ax.tick_params(axis='x', pad=6)
    ax.set_yticks([]); ax.set_zticks([])
    for a in (ax.xaxis, ax.yaxis, ax.zaxis):
        a.set_pane_color((0,0,0,0)); a._axinfo['grid']['color'] = (1,1,1,0.0); a.line.set_color((0,0,0,0.35))
    ax.view_init(elev=16, azim=-58); ax.set_box_aspect((1.5,1.3,1.0))
    plt.subplots_adjust(0,0,1,1); fig.savefig(OUT + f'cloud_{v}.png', facecolor='white', bbox_inches='tight', pad_inches=0.05)
    print(v, len(R), 'unsafe', un.sum(), 'stuck', de.sum())

a = np.load(S + 'v2/lc_states.npy')
idx = rng.choice(len(a), min(len(a), 60000), replace=False); b = a[idx]
fig = plt.figure(figsize=(12,9), dpi=150, facecolor='white'); ax = fig.add_subplot(111, projection='3d', computed_zorder=False)
hold = b[:,4]; c = np.where(hold==0, '#2B6CB0', np.where(hold==1, '#C86A2A', '#9AA3AE'))
jx = b[:,1] + rng.normal(0,0.012,len(b)); jy = b[:,2] + rng.normal(0,0.012,len(b)); jz = b[:,0] + rng.normal(0,0.15,len(b))
for s_, a_ in [(28,0.05),(4,0.55)]: ax.scatter(jx, jy, jz, c=c, s=s_, alpha=a_, depthshade=False, linewidths=0)
lo, hi = 1.0-0.05, 1.2+0.05; T = a[:,0].max()
for (x0,x1),(y0,y1) in [((lo,hi),(lo,lo)),((lo,hi),(hi,hi)),((lo,lo),(lo,hi)),((hi,hi),(lo,hi))]:
    for z in (0, T): ax.plot([x0,x1],[y0,y1],[z,z], color='#A83A2E', lw=1.8)
for x_,y_ in itertools.product((lo,hi),(lo,hi)): ax.plot([x_,x_],[y_,y_],[0,T], color='#A83A2E', lw=1.8)
for zf in np.linspace(0,T,6): ax.add_collection3d(Poly3DCollection([[(lo,lo,zf),(hi,lo,zf),(hi,hi,zf),(lo,hi,zf)]], color='#A83A2E', alpha=0.07))
print('states in forbidden box:', ((a[:,1]>=lo)&(a[:,1]<=hi)&(a[:,2]>=lo)&(a[:,2]<=hi)).sum())
kw = dict(color=INK, fontsize=24, fontweight='bold', labelpad=26)
ax.set_xlabel('car 1 position (m)', **kw); ax.set_ylabel('car 2 position (m)', **kw); ax.set_zlabel('time step', **kw)
ax.xaxis.set_major_locator(plt.MaxNLocator(4)); ax.yaxis.set_major_locator(plt.MaxNLocator(4)); ax.zaxis.set_major_locator(plt.MaxNLocator(4))
for a_ in (ax.xaxis, ax.yaxis, ax.zaxis):
    a_.set_pane_color((0,0,0,0)); a_._axinfo['grid']['color'] = (1,1,1,0.06); a_.line.set_color((0,0,0,0.3))
ax.tick_params(colors=INK, labelsize=19, pad=6)
for t in ax.get_xticklabels()+ax.get_yticklabels()+ax.get_zticklabels(): t.set_fontweight('bold')
ax.view_init(elev=22, azim=-128)
plt.subplots_adjust(0,0,1,1); fig.savefig(OUT + 'cloud_states.png', facecolor='white', bbox_inches='tight', pad_inches=0.3)
