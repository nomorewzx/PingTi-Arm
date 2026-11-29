"""Offline plots only. These simulator truth fields never drive the policy."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

HERE=Path(__file__).resolve().parent

def main(name):
    out=HERE/'outputs'/name
    samples=json.loads((out/'evaluation_only.json').read_text())
    scene=json.loads((HERE/'evaluation_scene_only.json').read_text())
    events=json.loads((out/'agent_events.json').read_text())
    samples=[x for x in samples if x['time']>.7]
    t=np.array([x['time'] for x in samples])
    xyz=np.array([x['position'] for x in samples])
    rpy=np.rad2deg([x['roll_pitch_yaw'] for x in samples])
    fig=plt.figure(figsize=(12,7),layout='constrained')
    grid=fig.add_gridspec(3,2,width_ratios=[1.0,1.5])
    route=fig.add_subplot(grid[:,0]);angle=fig.add_subplot(grid[0,1]);height=fig.add_subplot(grid[1,1]);contact=fig.add_subplot(grid[2,1])
    route.plot(xyz[:,0],xyz[:,1],color='#19759a',lw=2,label='Simulated base route')
    route.scatter(xyz[0,0],xyz[0,1],color='#19759a',marker='s',s=40,label='Start')
    for tree in scene['trees']:
        x,y=tree['position'];route.scatter(x,y,marker='^',color='#3d7143',s=70)
        route.annotate(f'Tree {tree["id"]}',(x,y),xytext=(0,8),ha='center',textcoords='offset points')
    for event in events:
        visit=event.get('skill_result',{})
        if visit.get('status')=='arrived':
            i=int(np.argmin(abs(t-visit['time'])))
            route.scatter(xyz[i,0],xyz[i,1],facecolors='none',edgecolors='#c67822',s=95,lw=2)
            for ax in [angle,height,contact]:ax.axvline(visit['time'],color='#c67822',ls=':',alpha=.7)
    route.set(xlabel='World x (m)',ylabel='World y (m)',title='Route: start → tree 1 → tree 2',aspect='equal',xlim=(-2.3,2.3),ylim=(-.4,3.45))
    route.legend(loc='lower left',fontsize=8)
    angle.plot(t,rpy[:,0],label='Roll');angle.plot(t,rpy[:,1],label='Pitch')
    angle.set(ylabel='Angle (deg)',title='Free chassis response / estimated rigid-tire model');angle.legend(loc='upper left',ncol=2,fontsize=8)
    height.plot(t,1000*(xyz[:,2]-xyz[0,2]),color='#19759a');height.set(ylabel='Height change (mm)')
    contact.step(t,[len(x['wheel_ground_contacts']) for x in samples],where='post',lw=.7,color='#73569b')
    contact.set(xlabel='Simulation time (s)',ylabel='Wheels with contact',yticks=[0,1,2,3,4],ylim=(-.1,4.2))
    for ax in [route,angle,height,contact]:ax.grid(alpha=.2)
    fig.suptitle('POST-RUN EVALUATION ONLY — no world pose / terrain truth supplied to navigation',fontsize=12)
    fig.savefig(out/'terrain_response.png',dpi=150)
    fig.savefig(out/'terrain_response.pdf')
    plt.close(fig)

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('name',nargs='?',default='rgb_tree_hop_v3');main(p.parse_args().name)
