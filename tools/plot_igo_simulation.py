#!/usr/bin/env python3
"""Render saved, actually simulated IGO trajectories; no ROS/device interaction."""
import argparse
import csv
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Rectangle

NAMES = {
    'straight_forward': '前进直行', 'straight_reverse': '直线倒车',
    'forward_radius_2m': '前进转弯（参考半径 2 m）',
    'reverse_radius_2m': '倒车转弯（参考半径 2 m）',
    'automatic_reverse': '自主选择倒车',
    'local_obstacle_detour': '局部绕障，再回到全局参考线',
}


def read(path):
    with path.open() as f:
        return [{key: float(value) for key, value in row.items()} for row in csv.DictReader(f)]


def polygon(state):
    body = np.array([[1.32, .5], [1.32, -.5], [-.62, -.5], [-.62, .5]])
    c, s = np.cos(state['yaw']), np.sin(state['yaw'])
    return body @ np.array([[c, s], [-s, c]]) + [state['x'], state['y']]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('directory', type=Path)
    args = parser.parse_args()
    data = []
    for key, title in NAMES.items():
        data.append(dict(name=key, title=title,
                         trace=read(args.directory/(key+'_trace.csv')),
                         reference=read(args.directory/(key+'_reference.csv')),
                         obstacles=read(args.directory/(key+'_obstacles.csv'))))
    plt.rcParams.update({'font.family': 'Noto Sans CJK JP', 'axes.unicode_minus': False,
                         'font.size': 10})
    fig, axes = plt.subplots(3, 2, figsize=(15, 13), constrained_layout=True)
    for ax, case in zip(axes.flat, data):
        trace, ref = case['trace'], case['reference']
        for cell in case['obstacles']:
            ax.add_patch(Rectangle((cell['x']-.05, cell['y']-.05), .1, .1,
                                   color='#334155' if cell['cost'] == 254 else '#e2e8f0', lw=0))
        ax.plot([p['x'] for p in ref], [p['y'] for p in ref], '--', color='#2563eb', lw=2, label='全局参考线（不变）')
        for i in range(1, len(trace)):
            a, b = trace[i-1], trace[i]
            ax.plot([a['x'], b['x']], [a['y'], b['y']], color='#ea580c' if b['v'] < 0 else '#059669', lw=2.4)
        stride = max(1, len(trace)//7)
        for i in list(range(0, len(trace), stride))+[len(trace)-1]:
            p = trace[i]
            ax.add_patch(Polygon(polygon(p), closed=True, fill=False, edgecolor='#64748b', alpha=.3, lw=.8))
        ax.scatter([trace[0]['x']], [trace[0]['y']], c='#111827', marker='o', zorder=5, label='起点')
        ax.scatter([ref[-1]['x']], [ref[-1]['y']], c='#be123c', marker='*', s=110, zorder=5, label='目标')
        ax.plot([], [], color='#059669', label='IGO 前进轨迹')
        ax.plot([], [], color='#ea580c', label='IGO 倒车轨迹')
        ax.set_aspect('equal', adjustable='datalim'); ax.margins(.15)
        ax.grid(alpha=.2); ax.set_xlabel('X / m'); ax.set_ylabel('Y / m')
        ax.set_title(case['title']+' · {:.1f} s'.format(trace[-1]['time']), loc='left', fontweight='bold')
    axes.flat[0].legend(loc='upper left', fontsize=8, ncol=2)
    fig.suptitle('IGO 阿克曼局部规划仿真\n灰框：完整外廓及 0.10 m 余量；轴距 L=0.65 m，最小转弯半径 R=1.35 m', fontsize=15)
    fig.savefig(args.directory/'igo_routes.png', dpi=150)
    plt.close(fig)
    template = r'''<!doctype html><html lang="zh-CN"><meta charset="utf-8"><title>IGO 路线仿真</title>
<style>body{margin:0;background:#f1f5f9;color:#0f172a;font:16px system-ui}main{max-width:1150px;margin:28px auto;background:white;padding:28px;border-radius:16px}h1{margin:0 0 12px;font-size:26px}.muted{color:#64748b}canvas{width:100%;height:560px;border:1px solid #cbd5e1;border-radius:8px;margin:18px 0}button,select{padding:9px 14px;font:inherit;border:1px solid #cbd5e1;border-radius:6px;background:white;margin-right:12px}input{width:55%;vertical-align:middle}.legend{display:flex;gap:24px;flex-wrap:wrap}.box{padding:10px;background:#f8fafc;border-radius:8px;margin-top:12px}#metrics{font-variant-numeric:tabular-nums}</style>
<main><h1>IGO 阿克曼局部规划 · 仿真回放</h1><p class="muted">全局参考线保持不变。以下为运动学仿真与实际 IGO 求解结果；没有向实车发送控制。</p>
<select id="cases"></select><button id="play">播放</button><button id="reset">回到起点</button><input id="time" type="range" min="0" step="1" value="0">
<canvas id="canvas"></canvas><div class="legend"><span style="color:#2563eb">┄ 全局参考线</span><span style="color:#059669">━ 前进轨迹</span><span style="color:#ea580c">━ 倒车轨迹</span><span>■ 障碍</span><span class="muted">浅灰：障碍附近代价</span></div>
<p id="metrics"></p><div class="box">模型：轴距 0.65 m；最小转弯半径 1.35 m；前进上限 0.8 m/s，倒车上限 0.3 m/s。实线外廓为车体与清扫装置，虚线为 0.10 m 余量。蓝色短边表示前刷。</div>
<p class="muted">当前实验未包含轮胎侧滑、执行器延迟、定位噪声与移动行人预测。雷达接好后再进行实车验证。</p></main>
<script>const DATA=__DATA__;const names=document.querySelector('#cases'),slider=document.querySelector('#time'),canvas=document.querySelector('canvas'),ctx=canvas.getContext('2d');let running=false,last=0;
DATA.forEach((s,i)=>{const o=document.createElement('option');o.value=i;o.textContent=s.title;names.append(o)});names.value=5;
function select(){running=false;document.querySelector('#play').textContent='播放';slider.max=DATA[names.value].trace.length-1;slider.value=0;draw()}
function draw(){const d=DATA[names.value],n=+slider.value,s=d.trace[n];const w=canvas.clientWidth,h=canvas.clientHeight;canvas.width=w*devicePixelRatio;canvas.height=h*devicePixelRatio;ctx.setTransform(devicePixelRatio,0,0,devicePixelRatio,0,0);ctx.clearRect(0,0,w,h);
const pts=[...d.trace,...d.reference,...d.obstacles];let xmin=Math.min(...pts.map(p=>p.x))-1.8,xmax=Math.max(...pts.map(p=>p.x))+1.8,ymin=Math.min(...pts.map(p=>p.y))-1.8,ymax=Math.max(...pts.map(p=>p.y))+1.8;
const scale=Math.min((w-80)/(xmax-xmin),(h-60)/(ymax-ymin));let ox=w/2-scale*(xmin+xmax)/2,oy=h/2+scale*(ymin+ymax)/2;const xy=(x,y)=>[ox+x*scale,oy-y*scale];
ctx.font='12px system-ui';ctx.fillStyle='#64748b';ctx.strokeStyle='#e2e8f0';ctx.lineWidth=1;
for(let x=Math.ceil(xmin);x<=xmax;x++){ctx.beginPath();ctx.moveTo(...xy(x,ymin));ctx.lineTo(...xy(x,ymax));ctx.stroke();ctx.fillText(x+' m',...xy(x,ymin-.2))}
for(let y=Math.ceil(ymin);y<=ymax;y++){ctx.beginPath();ctx.moveTo(...xy(xmin,y));ctx.lineTo(...xy(xmax,y));ctx.stroke();ctx.fillText(y+' m',...xy(xmin-.5,y))}
d.obstacles.forEach(p=>{ctx.fillStyle=p.cost===254?'#334155':'#e2e8f0';const a=xy(p.x-.05,p.y+.05);ctx.fillRect(...a,scale*.1+1,scale*.1+1)});
ctx.setLineDash([7,5]);ctx.strokeStyle='#2563eb';ctx.lineWidth=2;ctx.beginPath();d.reference.forEach((p,i)=>ctx[i?'lineTo':'moveTo'](...xy(p.x,p.y)));ctx.stroke();ctx.setLineDash([]);
for(let i=1;i<d.trace.length;i++){ctx.strokeStyle=d.trace[i].v<0?'#fed7aa':'#a7f3d0';ctx.lineWidth=3;ctx.beginPath();ctx.moveTo(...xy(d.trace[i-1].x,d.trace[i-1].y));ctx.lineTo(...xy(d.trace[i].x,d.trace[i].y));ctx.stroke()}
for(let i=1;i<=n;i++){ctx.strokeStyle=d.trace[i].v<0?'#ea580c':'#059669';ctx.lineWidth=3;ctx.beginPath();ctx.moveTo(...xy(d.trace[i-1].x,d.trace[i-1].y));ctx.lineTo(...xy(d.trace[i].x,d.trace[i].y));ctx.stroke()}
function body(front,back,width,pad){const c=Math.cos(s.yaw),sn=Math.sin(s.yaw),p=[[front,width],[front,-width],[-back,-width],[-back,width]].map(([x,y])=>xy(s.x+c*x-sn*y,s.y+sn*x+c*y));ctx.beginPath();p.forEach((q,i)=>ctx[i?'lineTo':'moveTo'](...q));ctx.closePath();ctx.strokeStyle='#0f172a';ctx.lineWidth=pad?1:2;ctx.setLineDash(pad?[4,4]:[]);if(!pad){ctx.fillStyle='#cbd5e180';ctx.fill()}ctx.stroke();ctx.setLineDash([]);if(!pad){ctx.strokeStyle='#0ea5e9';ctx.lineWidth=4;ctx.beginPath();ctx.moveTo(...p[0]);ctx.lineTo(...p[1]);ctx.stroke()}}
body(1.32,.62,.5,true);body(1.22,.52,.4,false);const goal=d.reference.at(-1);ctx.fillStyle='#be123c';ctx.font='24px system-ui';const gp=xy(goal.x,goal.y);ctx.fillText('★',gp[0]-10,gp[1]+9);
document.querySelector('#metrics').textContent=`时间 ${s.time.toFixed(1)} / ${d.trace.at(-1).time.toFixed(1)} s　X ${s.x.toFixed(2)} m　Y ${s.y.toFixed(2)} m　速度 ${s.v.toFixed(2)} m/s　角速度 ${s.omega.toFixed(2)} rad/s`}
names.onchange=select;slider.oninput=()=>{running=false;document.querySelector('#play').textContent='播放';draw()};document.querySelector('#play').onclick=()=>{running=!running;document.querySelector('#play').textContent=running?'暂停':'播放'};document.querySelector('#reset').onclick=select;window.onresize=draw;
function animate(t){if(running&&t-last>=100){last=t;if(+slider.value<+slider.max){slider.value=+slider.value+1;draw()}else{running=false;document.querySelector('#play').textContent='播放'}}requestAnimationFrame(animate)}select();requestAnimationFrame(animate);
</script></html>'''
    (args.directory/'igo_simulation.html').write_text(template.replace('__DATA__', json.dumps(data, ensure_ascii=False)))


if __name__ == '__main__':
    main()
