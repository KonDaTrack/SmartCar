#!/usr/bin/env python3
import sys
from pathlib import Path
import numpy as np

sys.path.insert(0, '/ws/tools/slam_bench')
from plot_slam_errors import METHODS, REF_PATH, load_tum, evaluate  # noqa: E402
from analyze_error_bias import body_errors, stats  # noqa: E402

DATA = Path('/results/newdata')

def quat_R(q):
    x,y,z,w=q
    return np.array([
        [1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
        [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
        [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])

def load_pose(path):
    a=np.loadtxt(path,comments='#'); t=a[:,0]; xyz=a[:,1:4]; q=a[:,4:8]
    _,idx=np.unique(t,return_index=True); return t[idx],xyz[idx],q[idx]

R_bi=np.diag([1.,-1.,-1.]); t_bi=np.array([0.,0.,0.2])
R_il=np.array([[0.029703175,0.997433796,-0.065142487],
               [0.999393990,-0.030818437,-0.016182613],
               [-0.018148675,-0.064622335,-0.997744747]])
t_il=np.array([1.153771677,0.049744817,-1.263433384])
R_bl=R_bi@R_il; t_bl=t_bi+R_bi@t_il
Tlb=np.linalg.inv(np.block([[R_bl,t_bl[:,None]],[0,0,0,1]]))[:3,3]

t,xyz,q=load_pose(METHODS['kiss_tuned']['path'])
base=np.array([p+quat_R(qi)@Tlb for p,qi in zip(xyz,q)])

for p in [REF_PATH]+sorted(DATA.glob('rtk_lidar_base_*.txt')):
    rt,rx=load_tum(p)
    r=evaluate(t,base,rt,rx)
    b=body_errors(r['t'],r['aligned'],r['ref']); m=b['moving']
    print(f"{p.name:26s} hRMSE={r['rmseh']:.3f} 3D={r['rmse3']:.3f} "
          f"lon={b['longitudinal'][m].mean():+.3f} "
          f"lat={b['lateral'][m].mean():+.3f} vert={b['vertical'][m].mean():+.3f}")