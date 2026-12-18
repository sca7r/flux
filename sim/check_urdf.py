"""The URDF must put the wire tip and the weight exactly where the CAD does."""
import mujoco as mj, numpy as np, kin, ik
from scipy.spatial.transform import Rotation as Rn
rng=np.random.default_rng(1)
for k,(Rb,pb) in dict(mobile=(Rn.from_euler("z",90,degrees=True).as_matrix(),[0,-.18,1.17]),overhead=(Rn.from_euler("x",180,degrees=True).as_matrix(),[0,0,1.4])).items():
    m=mj.MjModel.from_xml_path(f"urdf/flux_{k}.urdf"); d=mj.MjData(m); off=m.nq-6; worst=0; tau=np.zeros(6)
    for _ in range(400):
        q=rng.uniform(ik.LIM[:,0],ik.LIM[:,1]); d.qpos[off:]=q; d.qvel[:]=0; mj.mj_forward(m,d); R,p=kin.fk(q)[-1]
        b=m.body("wire_tip").id; worst=max(worst,np.linalg.norm(d.xpos[b]-(Rb@(R@kin.TIP+p)+pb)),np.linalg.norm(d.xmat[b].reshape(3,3)[:,2]-Rb@R@kin.WIRE)); tau=np.maximum(tau,np.abs(d.qfrc_bias[off:]))
    print(k,"joints",m.nq,"mass %.1f kg"%m.body_mass.sum(),"tip error vs CAD %.1e m"%worst,"holding torque, worst of 400 poses",tau.round(1),"limits",m.jnt_actfrcrange[off:,1])
