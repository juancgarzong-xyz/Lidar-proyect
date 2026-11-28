"""Sample textured points from the scans and compute the alignment between them."""
import numpy as np
from PIL import Image
def load_obj(path):
    V=[];T=[];F=[]
    for l in open(path):
        if l.startswith('v '): V.append(l.split()[1:4])
        elif l.startswith('vt '): T.append(l.split()[1:3])
        elif l.startswith('f '):
            p=[x.split('/') for x in l.split()[1:4]]
            F.append([int(a[0])-1 for a in p]+[int(a[1])-1 for a in p])
    return np.array(V,float),np.array(T,float),np.array(F,int)
def sample(path, tex, n, seed=0):
    V,T,F=load_obj(path); img=np.asarray(Image.open(tex).convert('RGB'))/255.
    rng=np.random.default_rng(seed)
    a,b,c=V[F[:,0]],V[F[:,1]],V[F[:,2]]
    area=np.linalg.norm(np.cross(b-a,c-a),axis=1)/2
    idx=rng.choice(len(F),n,p=area/area.sum())
    r1=np.sqrt(rng.random(n));r2=rng.random(n)
    w=np.stack([1-r1,r1*(1-r2),r1*r2],1)
    P=(V[F[idx,:3]]*w[:,:,None]).sum(1)
    uv=(T[F[idx,3:]]*w[:,:,None]).sum(1)
    h,wd,_=img.shape
    px=np.clip((uv[:,0]*wd).astype(int),0,wd-1); py=np.clip(((1-uv[:,1])*h).astype(int),0,h-1)
    return P,img[py,px]


# ---------------------------------------------------------------------------
# Alignment: skyrock_2 -> skyrock_1 (FPFH + RANSAC global match, colored ICP)
# Requires: pip install numpy pillow open3d
# Usage (repo root): python scripts/align_scans.py
# ---------------------------------------------------------------------------
import json, os
import open3d as o3d

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
M = os.path.join(ROOT, "models")
reg = o3d.pipelines.registration


def cloud(name):
    P, C = sample(f"{M}/{name}/model.obj", f"{M}/{name}/model.jpg", 400000)
    p = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(P))
    p.colors = o3d.utility.Vector3dVector(C)
    return p


def yaw_only(T):
    """Both scans are gravity-aligned (Y up), so keep only rotation about Y."""
    a = np.arctan2(T[0, 2] - T[2, 0], T[0, 0] + T[2, 2])
    out = np.eye(4)
    out[:3, :3] = [[np.cos(a), 0, np.sin(a)], [0, 1, 0], [-np.sin(a), 0, np.cos(a)]]
    out[:3, 3] = T[:3, 3]
    return out


def main():
    src, tgt = cloud("skyrock_2"), cloud("skyrock_1")
    vs = 0.05

    def prep(p):
        d = p.voxel_down_sample(vs)
        d.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=vs * 2, max_nn=30))
        f = reg.compute_fpfh_feature(d, o3d.geometry.KDTreeSearchParamHybrid(radius=vs * 5, max_nn=100))
        return d, f

    sd, sf = prep(src)
    td, tf = prep(tgt)
    best = None
    for seed in range(8):
        o3d.utility.random.seed(seed)
        r = reg.registration_ransac_based_on_feature_matching(
            sd, td, sf, tf, True, vs * 1.5, reg.TransformationEstimationPointToPoint(False), 3,
            [reg.CorrespondenceCheckerBasedOnEdgeLength(0.9), reg.CorrespondenceCheckerBasedOnDistance(vs * 1.5)],
            reg.RANSACConvergenceCriteria(4000000, 0.9999))
        if best is None or r.fitness > best.fitness:
            best = r
    T = yaw_only(best.transformation)
    for v in (0.04, 0.02, 0.01):
        s, t = src.voxel_down_sample(v), tgt.voxel_down_sample(v)
        for p in (s, t):
            p.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=v * 3, max_nn=30))
        r = reg.registration_colored_icp(s, t, v * 1.5, T, reg.TransformationEstimationForColoredICP(),
                                         reg.ICPConvergenceCriteria(max_iteration=60))
        T = yaw_only(r.transformation)
        print(f"ICP voxel {v}: fitness {r.fitness:.3f} rmse {r.inlier_rmse:.4f}")

    y = load_obj(f"{M}/skyrock_1/model.obj")[0][:, 1]
    h, e = np.histogram(y[y < -1.0], 200, range=(-1.45, -1.0))
    floor = float(e[h.argmax()] + (e[1] - e[0]) / 2)
    out = {
        "description": "Rigid transform (OBJ coordinates, Y-up) mapping skyrock_2 into skyrock_1's frame, "
                       "found with FPFH+RANSAC then colored ICP (scripts/align_scans.py).",
        "skyrock_2_to_skyrock_1": np.round(T, 6).tolist(),
        "yaw_deg": float(np.degrees(np.arctan2(T[0, 2], T[0, 0]))),
        "floor_height_obj_y": round(floor, 4),
    }
    with open(f"{M}/alignment.json", "w") as f:
        json.dump(out, f, indent=2)
    print(json.dumps(out, indent=2))


if __name__ == "__main__":
    main()
