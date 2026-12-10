import json, numpy as np, matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import animation
from matplotlib.patches import Polygon
plt.rcParams.update({'font.family':'DejaVu Sans','font.size':11,'axes.spines.top':False,'axes.spines.right':False,'axes.edgecolor':'#9aa4a8','axes.labelcolor':'#1d2326','xtick.color':'#5d676c','ytick.color':'#5d676c'})
COL=dict(truth='#1d2326',belief='#98a2a6',pred='#1f6f8b',resp='#2e7d4f',C='#7030A0',K='#E87722',Y='#7030A0',bad='#b23a30')
D=json.load(open('../framework_brief/scenarios.json'))
NAMES={'imu_scale':'Gyro scale ×1.8','imu_stuck':'Gyro frozen','imu_bias_003':'Gyro bias 0.03 rad/s (harmless)',
 'lidar_extr_yaw_all_50':'LiDAR mounting yaw 5°','lidar_extr_dy_all_10':'LiDAR mounting shift 1 m'}
def title(r):
    c=r['trial'].split('__'); return f"{NAMES.get(c[0],c[0])} · {c[1].replace('_',' ')} · {r['split']}"
def arr(a): return np.array([np.nan if v is None else v for v in a],float)
def consq(ax,r):
    rc=r['recorded']; ts=[x for x in (rc['lane_exit_s'],rc['departure_s']) if x is not None]
    if not ts: return
    te=min(ts); t=np.array(r['t']); y=np.interp(te,t,arr(r['truth_lat']))
    lab='lane exit' if te==rc['lane_exit_s'] else 'road edge'
    ax.plot([te],[y],'X',color=COL['bad'],ms=10,zorder=5)
    ax.annotate(f'real car: {lab} +{te:.1f} s',(te,y),xytext=(8,-14 if y>0 else 8),textcoords='offset points',color=COL['bad'],fontsize=9.5,weight='bold')
def marks(ax,r,label=False):
    ev=[(0,'onset','#5d676c'),(r['detect_s'],'alarm','#b26b00')]
    if r['hold']: ev.append((r['hold']['t_s'],'hold-out','#7030A0'))
    ev.append((r['decision_s'],'decide','#2e7d4f'))
    for t,n,c in ev:
        ax.axvline(t,color=c,lw=1,ls='--',alpha=.8)
        pass
from matplotlib.lines import Line2D
def evlegend(fig,r):
    h=[Line2D([],[],color='#5d676c',ls='--',label='onset'),Line2D([],[],color='#b26b00',ls='--',label=f"alarm +{r['detect_s']:.2f} s")]
    if r['hold']: h.append(Line2D([],[],color='#7030A0',ls='--',label=f"hold-out +{r['hold']['t_s']:.2f} s"))
    h.append(Line2D([],[],color='#2e7d4f',ls='--',label=f"decide ({r['choice']}) +{r['decision_s']:.2f} s"))
    fig.legend(handles=h,loc='upper right',ncol=len(h),frameon=False,fontsize=10,bbox_to_anchor=(.99,1.0))
def usemap(r): return r['family']=='imu'
def static(r,fn):
    t=np.array(r['t'])
    m=usemap(r)
    fig=plt.figure(figsize=(13,6.2),dpi=150)
    gs=fig.add_gridspec(3,2 if m else 1,width_ratios=[1.6,1] if m else [1],hspace=.35,wspace=.12)
    a1=fig.add_subplot(gs[0,0]); a2=fig.add_subplot(gs[1,0],sharex=a1); a3=fig.add_subplot(gs[2,0],sharex=a1); am=fig.add_subplot(gs[:,1]) if m else None
    a1.plot(t,arr(r['C']),color=COL['C'],label='C  NDT heading − gyro'); a1.plot(t,arr(r['K']),color=COL['K'],label='K  steering heading − gyro')
    a1.set_ylabel('deg'); a1.legend(loc='upper left',fontsize=9,frameon=False); marks(a1,r,True)
    a2.plot(t,arr(r['Y']),color=COL['Y'],label='Y  NDT sideways motion'); a2.set_ylabel('m'); a2.legend(loc='upper left',fontsize=9,frameon=False); marks(a2,r)
    for k,lab in (('truth_lat','truth (AWSIM)'),('belief_lat',"Autoware's belief"),('pred_lat','twin: estimated fault, no response'),('resp_lat','twin: true fault, hold-out + response')):
        a3.plot(t,arr(r[k]),color=COL[k.split('_')[0]],lw=2 if k in('truth_lat','resp_lat') else 1.4,label=lab)
    for s in (1.5,-1.5): a3.axhline(s,color=COL['bad'],lw=.8,ls=':')
    consq(a3,r); a3.set_ylabel('lateral dev. (m)'); a3.set_xlabel('seconds from fault onset'); a3.legend(loc='upper left',fontsize=8.5,frameon=False,ncol=2); marks(a3,r)
    plt.setp(a1.get_xticklabels(),visible=False); plt.setp(a2.get_xticklabels(),visible=False)
    if m: drawmap(am,r,len(t)-1)
    for a in (a1,a2): a.legend(loc='best',fontsize=9,frameon=False)
    evlegend(fig,r)
    fig.suptitle(title(r),x=.07,y=1.0,ha='left',fontsize=14,color='#1d2326',weight='bold')
    fig.savefig(fn,bbox_inches='tight',facecolor='white'); plt.close(fig)
def drawmap(am,r,k,artists=None):
    am.set_aspect('equal',adjustable='datalim'); am.axis('off')
    for poly in r['map']['lanelets']:
        am.add_patch(Polygon(np.array(poly),closed=True,fc='#eef0ef',ec='#c9cfd1',lw=.6))
    P=r['map']['paths']; out={}
    for n in ('belief','truth','pred','resp'):
        x,y=arr(P[n][0]),arr(P[n][1])
        out[n],=am.plot(x[:k+1],y[:k+1],color=COL[n],lw=2.2 if n in('truth','resp') else 1.5)
    allx=np.concatenate([np.array([p[0] for p in poly]) for poly in r['map']['lanelets']]); ally=np.concatenate([np.array([p[1] for p in poly]) for poly in r['map']['lanelets']])
    px=np.concatenate([arr(P[n][0]) for n in P]); py=np.concatenate([arr(P[n][1]) for n in P])
    am.set_xlim(np.nanmin(px)-6,np.nanmax(px)+6); am.set_ylim(np.nanmin(py)-6,np.nanmax(py)+6)
    return out
def video(r,fn):
    t=np.array(r['t']); P=r['map']['paths']
    m=usemap(r)
    fig=plt.figure(figsize=(12.8,6.0),dpi=100)
    gs=fig.add_gridspec(2,2 if m else 1,width_ratios=[1.5,1] if m else [1],hspace=.3,wspace=.12)
    a1=fig.add_subplot(gs[0,0]); a3=fig.add_subplot(gs[1,0],sharex=a1); am=fig.add_subplot(gs[:,1]) if m else None
    C,K=arr(r['C']),arr(r['K']); L={k:arr(r[k]) for k in ('truth_lat','belief_lat','pred_lat','resp_lat')}
    a1.set_xlim(t[0],t[-1]); a1.set_ylim(np.nanmin([C,K])-.5,np.nanmax([C,K])+.5); a1.set_ylabel('residual (deg)')
    lv=np.concatenate(list(L.values())); a3.set_ylim(min(np.nanmin(lv),-1.6)-.2,max(np.nanmax(lv),1.6)+.2); a3.set_ylabel('lateral dev. (m)'); a3.set_xlabel('seconds from fault onset')
    for s in (1.5,-1.5): a3.axhline(s,color=COL['bad'],lw=.8,ls=':')
    marks(a1,r,True); marks(a3,r)
    lc,=a1.plot([],[],color=COL['C'],label='C  NDT heading − gyro'); lk,=a1.plot([],[],color=COL['K'],label='K  steering − gyro'); a1.legend(loc='center left',fontsize=9,frameon=False)
    names={'truth_lat':'truth','belief_lat':"Autoware's belief",'pred_lat':'twin, no response','resp_lat':'twin, hold-out + response'}
    ll={k:a3.plot([],[],color=COL[k.split('_')[0]],lw=2 if k in('truth_lat','resp_lat') else 1.4,label=names[k])[0] for k in L}
    a3.legend(loc='lower left',fontsize=8.5,frameon=False,ncol=2)
    mp=drawmap(am,r,0) if m else {}; dots={n:am.plot([],[],'o',color=COL[n],ms=7)[0] for n in mp}
    clock=fig.text(.07,.915,'',fontsize=13,weight='bold',color='#7030A0')
    evlegend(fig,r)
    fig.suptitle(title(r),x=.07,y=.99,ha='left',fontsize=14,weight='bold',color='#1d2326')
    cur=[a1.axvline(t[0],color='#1d2326',lw=1),a3.axvline(t[0],color='#1d2326',lw=1)]
    def upd(k):
        lc.set_data(t[:k+1],C[:k+1]); lk.set_data(t[:k+1],K[:k+1])
        for q in L: ll[q].set_data(t[:k+1],L[q][:k+1])
        for n in mp:
            x,y=arr(P[n][0]),arr(P[n][1]); mp[n].set_data(x[:k+1],y[:k+1])
            dots[n].set_data([x[k]] if np.isfinite(x[k]) else [],[y[k]] if np.isfinite(y[k]) else [])
        for c in cur: c.set_xdata([t[k],t[k]])
        rc=r['recorded']; ts=[x for x in (rc['lane_exit_s'],rc['departure_s']) if x is not None]
        if ts and t[k]>=min(ts) and not getattr(upd,'done',False): consq(a3,r); upd.done=True
        ph='before fault' if t[k]<0 else 'fault active'
        if t[k]>=r['detect_s']: ph='alarm'
        if r['hold'] and t[k]>=r['hold']['t_s']: ph='sensor held out'
        if t[k]>=r['decision_s']: ph=f"decided: {r['choice']}"
        clock.set_text(f"t = {t[k]:+.1f} s   {ph}")
        return []
    frames=list(range(len(t)))+[len(t)-1]*15
    anim=animation.FuncAnimation(fig,upd,frames=frames,blit=False)
    anim.save(fn,writer=animation.FFMpegWriter(fps=10,codec='libx264',extra_args=['-pix_fmt','yuv420p']),savefig_kwargs={'facecolor':'white'})
    upd.done=True; upd(len(t)-1); fig.savefig(fn.replace('.mp4','_poster.png'),facecolor='white'); plt.close(fig)
for i,r in enumerate(D): static(r,f'assets/trial{i}.png')
video(D[1],'assets/stuck.mp4'); video(D[4],'assets/lidar_yaw.mp4'); video(D[0],'assets/scale.mp4')
