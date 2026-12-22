"""Render saved MATLAB CSV states. Requires numpy, matplotlib and ffmpeg on PATH.
These are numerical-result animations, not a 3D contact simulator.
"""
from pathlib import Path
import subprocess,shutil
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon,Circle
ROOT=Path(__file__).resolve().parents[1]
plt.rcParams.update({'font.size':11,'axes.spines.top':False,'axes.spines.right':False})
def fk(q):
 A=np.zeros(2);B=np.array([-.0292927824398651,.0435]);D=.135*np.array([-np.sin(q),-np.cos(q)])
 v=B-D;d=np.linalg.norm(v);u=v/d;a=(.025**2-.148**2+d*d)/(2*d);h=np.sqrt(.025**2-a*a)
 C=D+a*u+h*np.array([-u[1],u[0]]);E=D+(.135/.025)*(D-C)
 return np.array([A,B,C,D,E]).T
for mode,source,name in [('drive','drive.csv','02_balance_drive'),('height','height_study.csv','03_height_changes')]:
 data=np.genfromtxt(ROOT/'results'/source,delimiter=',',names=True);duration=data['time_s'][-1];fps=20
 fig=plt.figure(figsize=(12,6.8),dpi=100)
 proc=subprocess.Popen([shutil.which('ffmpeg'),'-y','-loglevel','error','-f','rawvideo','-vcodec','rawvideo','-s','1200x680','-pix_fmt','rgba','-r',str(fps),'-i','-','-an','-c:v','libx264','-pix_fmt','yuv420p','-crf','21',str(ROOT/'videos'/f'{name}.mp4')],stdin=subprocess.PIPE)
 for num,tm in enumerate(np.arange(0,duration+1e-8,1/fps)):
  k=min(np.searchsorted(data['time_s'],tm),len(data)-1);d=data[k];fig.clear();ax=fig.add_subplot(121)
  if mode=='drive':q=np.pi/4;tilt=d['tilt_rad'];phi=tilt-np.arctan2(-.00033125976,.15377055679)
  else:q=d['hip_rad'];phi=d['chassis_pitch_rad'];tilt=d['COM_tilt_rad']
  x=d['distance_m'];P=fk(q);R=np.array([[np.cos(phi),np.sin(phi)],[-np.sin(phi),np.cos(phi)]]);pts=R@(P-P[:,4:5])+np.array([[x],[.04]])
  ax.axhline(0,color='#475569');ax.plot(*pts[:,[0,3]],color='#167eaf',lw=11);ax.plot(*pts[:,[1,2]],color='#d59a22',lw=5);ax.plot(*pts[:,[2,3,4]],color='#249a70',lw=10)
  poly=np.array([[-.09,.09,.09,-.09],[.04,.04,.141379488,.141379488]])
  poly=R@(poly-P[:,4:5])+np.array([[x],[.04]]);ax.add_patch(Polygon(poly.T,color='#465567'))
  ax.add_patch(Circle((x,.04),.04,facecolor='#eef4f7',edgecolor='#1d2731',lw=4));spin=x/.04;ax.plot([x,x+.04*np.cos(spin)],[.04,.04+.04*np.sin(spin)],color='#167eaf',lw=3)
  ax.plot(*pts,'o',mfc='white',mec='#273b4a',ms=6);ax.set(xlim=(x-.25,x+.25),ylim=(-.02,.49),xlabel='Forward position (m)',ylabel='Height (m)',title=f'Side view | t = {tm:.2f} s | hip = {np.rad2deg(q):.1f} deg');ax.set_aspect('equal');ax.grid(alpha=.15)
  ax.text(x-.23,.46,f'COM tilt: {np.rad2deg(tilt):+.3f} deg',weight='bold')
  a=fig.add_subplot(222);b=fig.add_subplot(224)
  if mode=='drive':
   a.plot(data['world_x_m'],data['world_y_m'],color='.85');a.plot(data['world_x_m'][:k+1],data['world_y_m'][:k+1],color='#167eaf',lw=2);a.plot(d['world_x_m'],d['world_y_m'],'ro');a.set(xlabel='World X (m)',ylabel='World Y (m)',title='Forward, reverse and differential turning');a.set_aspect('equal',adjustable='datalim')
   b.plot(data['time_s'],data['speed_reference_m_s'],'--',color='.6',label='Command');b.plot(data['time_s'][:k+1],data['speed_m_s'][:k+1],color='#167eaf',label='Simulated');b.set(ylim=(-.17,.22),ylabel='Speed (m/s)');b.legend(loc='lower right',fontsize=9)
   subtitle='Nonlinear MATLAB results | pure rolling | simplified yaw | ideal feedback'
  else:
   a.plot(data['time_s'],data['nominal_height_m']*1000,color='.85');a.plot(data['time_s'][:k+1],data['nominal_height_m'][:k+1]*1000,color='#167eaf',lw=2);a.set(xlim=(0,duration),ylim=(290,440),ylabel='Nominal height (mm)',title='45 deg / 25 deg / 62 deg / 45 deg')
   b.plot(data['time_s'][:k+1],data['per_hip_torque_Nm'][:k+1],color='#b45a32',lw=2);b.set(ylim=(-3.5,-1.4),ylabel='Per-hip torque (N m)');subtitle='Nonlinear MATLAB results | prescribed hips | scheduled LQR | ideal actuators'
  for aa in [a,b]:aa.grid(alpha=.2)
  b.set(xlim=(0,duration),xlabel='Time (s)');fig.suptitle(subtitle,fontsize=13,weight='bold');fig.tight_layout(rect=(0,0,1,.94));fig.canvas.draw();proc.stdin.write(fig.canvas.buffer_rgba())
  if num in [0,int(duration*fps/2),int(duration*fps)]:fig.savefig(ROOT/'results'/f'{name}_frame_{num}.png')
 proc.stdin.close();assert proc.wait()==0;plt.close(fig);print(name,'complete',flush=True)
