"""Blog charts and clocked trajectory replay drawn solely from the recorded samples."""
from pathlib import Path
import json

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
import numpy as np
from analysis import records
from study import scene

ROOT = Path(__file__).parent
OUT = ROOT/'figures'
OUT.mkdir(exist_ok=True)
navy, teal, coral, blue, gray = '#102540','#00796d','#c94427','#3056c3','#516780'
plt.rcParams.update({'font.family':'Noto Sans CJK JP','axes.unicode_minus':False,
                     'font.size':12,'text.color':navy,'axes.labelcolor':gray,
                     'axes.edgecolor':'#c5d3df','xtick.color':gray,'ytick.color':gray})


def canvas(title, subtitle, height=6):
    fig = plt.figure(figsize=(11,height),facecolor='#f6f8fc')
    fig.text(.06,.925,'MOVEIT    /    ROS 2 JAZZY     +     NAV2                                      RESEARCH 03',
             color=teal,size=11,weight='bold')
    fig.text(.06,.823,title,weight='bold',size=24)
    fig.text(.06,.755,subtitle,color=gray,size=13)
    return fig


def read(name):
    return json.loads((ROOT/'data/gazebo'/(name+'.json')).read_text())


def draw_static():
    fig=canvas('가장 빠른 로봇이 가장 정확하게 멈췄을까?',
               '공항 Gazebo   ·   HOME → S4 → G8 → HOME   ·   제어기별 5회 평균')
    import csv
    with (ROOT.parent/'results/metrics.csv').open() as f:
        rows=list(csv.DictReader(f))
    for j,(label,key,scale) in enumerate([('왕복 시간 (초)','seconds',1),('HOME 정차 오차 (cm)','end_error',100)]):
        ax=fig.add_axes([.14+j*.46,.19,.32,.43])
        vals=[sum(float(r[key]) for r in rows if r['trial'].startswith(p)
                  and r['leg'] in (['S4','G8','HOME'] if not j else ['HOME']))*scale/5
              for p in ('DWB','RPP','MPPI')]
        ax.barh([2,1,0],vals,color=[gray,teal,blue],height=.53)
        ax.set_yticks([2,1,0],['DWB','RPP','MPPI'])
        ax.set_title(label,loc='left',pad=14)
        ax.set_xlim(0,max(vals)*1.28)
        for i,v in enumerate(vals):
            ax.text(v+max(vals)*.03,2-i,f'{v:.2f}',va='center',weight='bold')
        ax.set_xticks([])
        ax.spines[:].set_visible(False)
        ax.set_facecolor('none')
    fig.text(.06,.075,'짧을수록 유리한 두 지표에서 서로 다른 제어기가 앞섰다.',color=gray)
    fig.savefig(OUT/'01-static.png',dpi=150)
    plt.close(fig)


def series(folder, scenario):
    r=next(r for r in records(ROOT/'data'/folder) if r['profile']=='RPP' and r['s']==scenario and r['seed']==301)
    return np.array(r['samples'],float)


def draw_crossing():
    fig=canvas('멈췄는데도 사람이 로봇에 닿았다',
               '횡단 장면 301   ·   RPP   ·   2D 차동구동 모형에서 관측한 중심 간 거리 − 두 반경')
    ax=fig.add_axes([.12,.21,.82,.46])
    for key,label,c in [('plugins','현재 간격으로 정지',coral),('yield','횡단 전 대기',teal)]:
        a=series(key,3)
        ax.plot(a[:,0],a[:,12],label=label,lw=3,c=c)
        k=a[:,12].argmin()
        ax.scatter(*a[k,[0,12]],s=50,c=c,zorder=4)
    ax.axhline(0,c=navy,lw=1)
    ax.set(xlim=(0,8),ylim=(-.2,2.65),xlabel='모형 시간 (초)',ylabel='표면 간격 (m)')
    ax.legend(loc='upper center',frameon=False,ncol=2,fontsize=11)
    ax.grid(axis='y',alpha=.18)
    fig.text(.06,.052,'0 m 아래는 모형 간 겹침이다. 대기 규칙은 상대의 위치와 속도를 정확히 안다고 가정했다.',size=11,color=gray)
    fig.savefig(OUT/'02-crossing.png',dpi=150)
    plt.close(fig)


def replay():
    base=read('RPP2')
    hybrid=read('FOT2_301')
    fig=canvas('같은 가방, 같은 RPP, 서로 다른 길',
               'Gazebo 기록 재생   ·   가방 위치 301   ·   선은 로봇 중심이 실제로 지나간 궤적',6.35)
    ax=fig.add_axes([.08,.16,.84,.52])
    a,b=[np.array(d['samples']) for d in (base,hybrid)]
    ax.set_aspect('equal')
    ax.set_xlim(-.5,4.5)
    ax.set_ylim(-1.44,1.44)
    ax.grid(alpha=.18)
    ax.set_xlabel('출발점에서의 전방 거리 (m)')
    ax.axhline(0,ls='--',c=gray,lw=1)
    ax.add_patch(plt.Circle(a[0,3:5],.20,color=navy,zorder=4))
    ax.text(a[0,3],a[0,4]-.45,'가방',ha='center',weight='bold')
    ax.scatter([4],[0],marker='*',s=180,c=blue)
    ax.text(4,-.48,'목표',ha='center')
    trails=[]
    for d,c,label in [(a,coral,'RPP 기본'),(b,teal,'우회 경로 + RPP')]:
        line,=ax.plot([],[],color=c,lw=3,label=label)
        body=plt.Circle((0,0),.22,fc=c,ec='white',lw=1.6,alpha=.9,zorder=5)
        ax.add_patch(body)
        trails.append((d,line,body))
    ax.legend(loc='lower center',frameon=False,ncol=2,fontsize=10)
    stamp=fig.text(.81,.695,'',color=navy,weight='bold')
    fig.text(.06,.047,'1회씩 별도 실행한 월드 좌표를 같은 시각에 맞췄다. 기록이 끝난 로봇은 마지막 위치에 표시한다.',size=10,color=gray)
    def update(t):
        for d,line,body in trails:
            i=min(len(d),np.searchsorted(d[:,0],t,side='right'))
            line.set_data(*d[:i,1:3].T)
            body.center=d[i-1,1:3]
        stamp.set_text(f'{min(t,b[-1,0]):04.1f} s')
    update(b[-1,0])
    fig.savefig(OUT/'03-detour.png',dpi=150)
    ani=FuncAnimation(fig,update,frames=np.arange(0,b[-1,0]+1.2,.125))
    ani.save(OUT/'04-gazebo.gif',writer=PillowWriter(fps=12),dpi=88)
    plt.close(fig)


def details():
    from scipy.signal import savgol_filter
    from study import DT
    fig, axes = plt.subplots(3, 2, figsize=(12, 8), sharex=True, layout='constrained')
    fig.suptitle('가방 앞에서 멈춘 RPP와 우회한 RPP  ·  2D 모형 301', weight='bold')
    for key, title, c in [('control','직진 후 정지',gray),('hybrid','Frenet 우회',teal)]:
        a = series(key,2)
        for col in range(2):
            v = a[:,4+col]
            for order, unit in enumerate(['속도','가속도','저크']):
                y = savgol_filter(v,7,3,deriv=order,delta=DT) if order else v
                ax = axes[order,col]
                ax.plot(a[:,0],y,color=c,label=title)
                ax.set_ylabel(('선' if not col else '각')+unit+' ('+('rad' if col else 'm')+'/s'+['','²','³'][order]+')')
                ax.grid(alpha=.15)
    axes[0,0].legend(frameon=False)
    for ax in axes[-1]:
        ax.set_xlabel('모형 시간 (초)')
    fig.savefig(OUT/'05-motion.png',dpi=130)
    plt.close(fig)
    fig, axes = plt.subplots(1,2,figsize=(12,5),layout='constrained')
    fig.suptitle('가방을 마주친 세 제어기와 전체 계산 시간 분포',weight='bold')
    for p,c in [('DWB',gray),('MPPI',blue),('RPP',coral),('FOT',teal)]:
        d = read(p+'2' if p!='FOT' else 'FOT2_301')
        xy = np.array(d['samples'])
        name = p if p!='FOT' else 'RPP + Frenet'
        axes[0].plot(xy[:,1],xy[:,2],color=c,lw=2,label=name)
        axes[0].scatter(*xy[-1,1:3],s=40,color=c)
        arr = [np.array(r['samples'],float) for r in records(ROOT/'data'/('hybrid' if p=='FOT' else 'plugins'))
               if r['profile']==('RPP' if p=='FOT' else p)]
        times = np.sort(np.concatenate([a[:,8]+a[:,9] for a in arr]))
        axes[1].semilogx(times,np.arange(1,len(times)+1)/len(times),color=c,label=name)
    axes[0].add_patch(plt.Circle(xy[0,3:5],.20,color=navy,alpha=.65))
    axes[0].set(xlabel='전진 (m)',ylabel='횡방향 (m)',title='Gazebo · 가방 위치 301 · 점은 최종 위치',aspect='equal')
    axes[1].set(xlabel='제어기 + 추가 계산 (ms, 로그 축)',ylabel='누적 비율',title='2D 모형 · 각 조건 70회에 포함된 모든 호출')
    axes[1].axvline(50,color=navy,ls=':')
    axes[1].legend(frameon=False,loc='lower right')
    for ax in axes:
        ax.grid(alpha=.15)
    fig.savefig(OUT/'06-controllers.png',dpi=130)
    plt.close(fig)


def outcomes():
    import csv
    fig = canvas('출발 2초 뒤에 가방이 나타난다면?',
                 '2D 모형  ·  같은 위치 10곳  ·  막대는 목표에 도착한 횟수')
    ax = fig.add_axes([.35,.21,.57,.46])
    for y,(folder,s,name) in enumerate([('replan',8,'돌발 가방  ·  정지 후 다시 계산'),
                                       ('r3-s8-h',8,'돌발 가방  ·  출발 전 한 번 계산'),
                                       ('hybrid',2,'미리 보인 가방  ·  출발 전 우회'),
                                       ('control',2,'미리 보인 가방  ·  기본 경로')]):
        with (ROOT/'data'/folder/'summary.csv').open() as fh:
            values = [int(r['goal']) for r in csv.DictReader(fh) if int(r['scene'])==s]
        n = sum(values)
        ax.barh(y,len(values),color='#e2e9f3',height=.55)
        ax.barh(y,n,color=teal if s==2 else blue,height=.55)
        ax.text(-.25,y,name,ha='right',va='center')
        ax.text(10.25,y,f'{n}/{len(values)}',va='center',weight='bold')
    ax.axis('off')
    fig.text(.06,.075,'정지 후 재계산에서도 5회는 경로를 찾지 못했다. 실차에서 측정한 성공률로 해석할 수 없다.',size=11,color=gray)
    fig.savefig(OUT/'07-surprise.png',dpi=150)
    plt.close(fig)


if __name__=='__main__':
    draw_static()
    draw_crossing()
    replay()
    details()
    outcomes()
