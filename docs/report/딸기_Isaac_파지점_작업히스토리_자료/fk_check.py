import json
import numpy as np, xml.etree.ElementTree as ET, sys
from scipy.spatial.transform import Rotation as R
U = ET.parse(sys.argv[1]).getroot()
J = {j.get("name"): j for j in U.findall("joint")}
child = {j.find("child").get("link"): j for j in U.findall("joint")}
def T(xyz, rpy):
    M = np.eye(4); M[:3,:3] = R.from_euler("xyz", rpy).as_matrix(); M[:3,3] = xyz; return M
def chain(link, q):
    M = np.eye(4); path=[]
    while link in child:
        j = child[link]; path.append(j); link = j.find("parent").get("link")
    for j in reversed(path):
        o = j.find("origin"); xyz = [float(v) for v in (o.get("xyz") or "0 0 0").split()]; rpy=[float(v) for v in (o.get("rpy") or "0 0 0").split()]
        M = M @ T(xyz, rpy)
        if j.get("type") in ("revolute","continuous") and j.get("name") in q:
            ax = np.array([float(v) for v in j.find("axis").get("xyz").split()])
            A = np.eye(4); A[:3,:3] = R.from_rotvec(ax*q[j.get("name")]).as_matrix(); M = M @ A
    return M, link
names = [j.get("name") for j in U.findall("joint")]
print([ (j.get("name"), j.find("parent").get("link"), j.find("child").get("link"), j.get("type")) for j in U.findall("joint")][:12])
for qd in ([0,0,0,0,0,0],[0,0,90,0,0,0]):
    q = {f"joint_{i+1}": np.radians(v) for i,v in enumerate(qd)}
    for l in ("link_6","gripper_center","angle_bracket"):
        try:
            M, root = chain(l, q); print(qd, l, "root", root, np.round(M[:3,3],4), "\n", np.round(M[:3,:3],3))
        except Exception as e: print(l, e)

q = {f"joint_{i+1}": np.radians(v) for i,v in enumerate([0,0,90,0,0,0])}
Tb6,_ = chain("link_6", q)
T = Tb6 @ np.array(json.load(open("usdpart.json"))["rel"]).T @ np.diag([1,-1,-1,1])
print("T_base_opt pos", np.round(T[:3,3],4)); print(np.round(T[:3,:3],3))
print("quat xyzw", np.round(R.from_matrix(T[:3,:3]).as_quat(),5))
f = 1.93/3.896*640  # fx px (aperture=width, 640x640 render, square px)
P = np.array(json.load(open("usdpart.json"))["calyx"]); Pc = (np.linalg.inv(T) @ np.c_[P, np.ones(len(P))].T).T[:,:3]
uv = np.c_[f*Pc[:,0]/Pc[:,2]+320, f*Pc[:,1]/Pc[:,2]+320]
print("fx", round(f,1)); print("cam z", np.round(Pc[:,2],3)); print("uv", np.round(uv).astype(int).tolist())
