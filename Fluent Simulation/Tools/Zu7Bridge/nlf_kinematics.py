"""Independent URDF preflight for NLF experiments. Never sends joint targets."""
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

import nlf_trial as trial

URDF = Path(__file__).resolve().parents[3] / "JAZK Zu7/Assets/JAKA_Zu7/jaka_zu7_visual.urdf"


def chain():
    robot=ET.parse(URDF)
    result=[]
    for i in range(6):
        j=robot.find(f"./joint[@name='joint_{i+1}']")
        if (j is None or j.get("type")!="revolute" or
                j.find("parent").get("link")!=f"Link_{i}" or
                j.find("child").get("link")!=f"Link_{i+1}" or
                not np.array_equal(np.fromstring(j.find("axis").get("xyz"),sep=" "),[0.,0.,1.])):
            raise ValueError("对照实验的关节链与 Zu7 不符")
        origin=j.find("origin")
        result.append((np.fromstring(origin.get("xyz"),sep=" ")*1000,
                       Rotation.from_euler("xyz",np.fromstring(origin.get("rpy"),sep=" ")).as_matrix()))
    return result


def fk(model,q,need_jac=False):
    """Radians in; mm, rotation matrix and geometric Jacobian in base axes out."""
    m=np.broadcast_to(np.eye(3),(len(q),3,3))
    p=np.zeros((len(q),3))
    if need_jac:
        origins,axes=[],[]
    for (offset,local),angle in zip(model,q.T,strict=True):
        p=p+m@offset
        m=m@local
        if need_jac:
            origins.append(p)
            axes.append(m[:,:,2])
        rot=np.zeros_like(m)
        rot[:,0,0]=rot[:,1,1]=np.cos(angle)
        rot[:,1,0]=np.sin(angle)
        rot[:,0,1]=-rot[:,1,0]
        rot[:,2,2]=1
        m=m@rot
    if not need_jac:
        return p,m
    z=np.stack(axes,axis=1)
    linear=np.cross(z,p[:,None,:]-np.stack(origins,axis=1))
    return p,m,np.concatenate((linear,z),axis=2).transpose(0,2,1)


def error(expected,actual):
    return Rotation.from_matrix(expected@actual.transpose(0,2,1)).as_rotvec()


def predict(q_deg,tcp,limits,max_speed):
    """Local IK branch, checked against every planned sample. No controller calls."""
    model=chain()
    q0=np.deg2rad(np.array(q_deg,float))
    p0,m0=fk(model,q0[None,:])
    initial=Rotation.from_euler("xyz",tcp[3:]).as_matrix()[None,:,:]
    if (not np.isfinite(q0).all() or not np.isfinite(tcp).all() or
            np.linalg.norm(p0[0]-tcp[:3])>1 or np.linalg.norm(error(initial,m0))>np.deg2rad(.25)):
        raise ValueError("法兰模型与初始 TCP 不符，取消实验")
    # Apply the same relative offsets about the measured rest posture. The small
    # FK calibration residual at the origin must never become a motion command.
    r0=Rotation.from_matrix(m0[0]).as_euler("xyz")
    targets=np.asarray(trial.targets([*p0[0],*r0]))
    orient=Rotation.from_euler("xyz",targets[:,3:]).as_matrix()
    # Solve every moving point, reusing the solution only on identical holds.
    indices=np.r_[0,1+np.flatnonzero(np.any(np.diff(targets,axis=0)!=0,axis=1))]
    q=np.tile(q0,(len(indices),1))
    for _ in range(12):
        p,m,jac=fk(model,q,True)
        residual=np.column_stack((targets[indices,:3]-p,error(orient[indices],m)))
        if np.max(abs(residual))<1e-7:
            break
        try:
            delta=np.linalg.solve(jac,residual[:,:,None])[:,:,0]
        except np.linalg.LinAlgError as exc:
            raise ValueError("模型逆解奇异，取消实验") from exc
        q+=delta/np.maximum(1.,np.max(np.abs(delta),axis=1,keepdims=True)/.20)
    else:
        raise ValueError("模型无法连续求解实验轨迹")
    whole=q[np.searchsorted(indices,np.arange(trial.N),side="right")-1]
    p,m=fk(model,whole)
    if (not np.isfinite(whole).all() or
            np.max(np.linalg.norm(targets[:,:3]-p,axis=1))>.1 or
            np.max(np.linalg.norm(error(orient,m),axis=1))>np.deg2rad(.05)):
        raise ValueError("实验关节路径复算未通过")
    degrees=np.rad2deg(whole)
    lo,hi=np.asarray(limits).T
    if np.any(degrees<=lo+2) or np.any(degrees>=hi-2):
        raise ValueError("计划轨迹接近关节限位，取消实验")
    if np.max(np.abs(np.diff(degrees,axis=0)))*trial.HZ>max_speed:
        raise ValueError("计划关节速度超过实验上限，取消实验")
    return degrees
