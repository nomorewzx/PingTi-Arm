"""Offline review figures from recorded RGB and private evaluation, never control."""
import argparse,json,os
os.environ.setdefault('MPLCONFIGDIR','/private/tmp/mobile_picker_mpl')
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
import cv2,numpy as np
HERE=Path(__file__).resolve().parent

def main(name):
    out=HERE/'outputs'/name;s=json.loads((out/'summary.json').read_text());p=json.loads((out/'evaluation_only.json').read_text());scene=json.loads((HERE/'evaluation_scene_only.json').read_text())
    ok=[x for x in s['inspections'] if x['status']=='framed']
    validation=json.loads((out/'validation.json').read_text());checks={x['track_id']:x for x in validation['canopy_framing']}
    fig,axes=plt.subplots(len(ok),2,figsize=(12,4.7*len(ok)),squeeze=False,layout='constrained')
    for row,inspection in enumerate(ok):
        ident=inspection['track_id']
        for col,stage in enumerate(['before','after']):
            image=cv2.cvtColor(cv2.imread(str(out/f'canopy_{ident}_{stage}.png')),cv2.COLOR_BGR2RGB);ax=axes[row,col];ax.imshow(image);ax.axis('off')
            measure=checks[ident][stage];x0,y0,x1,y1=measure['full_fruit_envelope_bbox_px']
            ax.add_patch(Rectangle((x0,y0),x1-x0,y1-y0,fill=False,lw=1.5,edgecolor='#ffcd49' if col==0 else '#48e1b0'))
            ax.set_xlim(0,640);ax.set_ylim(480,0)
            ax.set_title(f'Target {row+1} / {stage}: {measure["fruit_bounding_volumes_inside"]} / {measure["total_fruit"]} whole fruit volumes in frame')
    fig.suptitle('Recorded wrist RGB / post-run target-fruit envelope (never used for control)')
    fig.savefig(out/'wrist_framing_comparison.png',dpi=140);plt.close(fig)
    p=[x for x in p if x['time']>1.];t=np.array([x['time'] for x in p]);xyz=np.array([x['position'] for x in p]);angles=np.rad2deg([x['roll_pitch_yaw'] for x in p])
    fig=plt.figure(figsize=(12,6),layout='constrained');g=fig.add_gridspec(2,2,width_ratios=[1,1.5]);route=fig.add_subplot(g[:,0]);angle=fig.add_subplot(g[0,1]);height=fig.add_subplot(g[1,1])
    trees=np.array([x['position'] for x in scene['trees']]);route.scatter(trees[:,0],trees[:,1],marker='^',s=65,color='#41764a',label='Orchard trees (evaluation only)');route.plot(xyz[:,0],xyz[:,1],color='#19759a',lw=2,label='Simulated base route');route.scatter(*xyz[0,:2],marker='s',color='#19759a',s=40)
    route.set(xlabel='World x (m)',ylabel='World y (m)',aspect='equal',title='3 rows x 4 columns / 3.6 m x 2.2 m spacing');route.legend(fontsize=7,loc='lower right')
    angle.plot(t,angles[:,0],label='Roll');angle.plot(t,angles[:,1],label='Pitch');angle.set(ylabel='Body angle (deg)');angle.legend(ncol=2)
    height.plot(t,(xyz[:,2]-xyz[0,2])*1000,color='#19759a');height.set(xlabel='Simulation time (s)',ylabel='Body height change (mm)')
    for ax in [route,angle,height]:ax.grid(alpha=.2)
    fig.suptitle('POST-RUN EVALUATION ONLY — no world pose / terrain truth fed to control')
    fig.savefig(out/'route_and_terrain.png',dpi=150);plt.close(fig)

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('name',nargs='?',default='natural_orchard_v2');main(p.parse_args().name)
