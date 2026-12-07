"""CP5 · Thời gian (slide 41–50, 52).

Mỗi điểm LiDAR được đo lúc t_point = scan_stamp − tau + t_rel. Driver gắn scan_stamp lúc nhận dữ liệu,
nên scan_stamp trễ hơn thời điểm bắt đầu thật của vòng quét một khoảng tau; tau là đại lượng cần tìm.
Camera đo lúc t_meas (giữa lúc phơi sáng).
odom: dict các mảng t, x, y, yaw (100 Hz) là pose của {B} trong {W}.
"""
from __future__ import annotations

import numpy as np

from lib.metrics import line_rms
from lib.poles import scan_centers

from . import camera, frames


class ExtrapolationError(ValueError):
    """Thời điểm truy vấn nằm ngoài khoảng có dữ liệu pose (không ngoại suy, giống tf2)."""


def interp_pose(t_query, odom: dict):
    """Pose (x, y, yaw) của robot tại t_query (vô hướng hoặc mảng), nội suy tuyến tính theo timestamp.

    Phải unwrap yaw (np.unwrap) trước khi nội suy, để góc không bị nhảy 2π khi đi qua ±π.
    Ném ExtrapolationError nếu có t_query ngoài [odom["t"][0], odom["t"][-1]].
    Trả ba mảng cùng hình dạng với t_query.
    Ví dụ (slide 45): x = 1,00 tại 2,20 s; 1,30 tại 2,40 s → x(2,30) = 1,15.
    """
    q=np.asarray(t_query,float); ts=np.asarray(odom["t"],float)
    if np.any(q<ts[0]) or np.any(q>ts[-1]): raise ExtrapolationError("Ngoài miền timestamp odom")
    yaw=np.unwrap(np.asarray(odom["yaw"],float))
    return tuple(np.interp(q,ts,np.asarray(odom[k],float)) for k in ("x","y"))+(np.interp(q,ts,yaw),)


def project_center_at_camera_time(c_L, t_point, t_cam, calib: dict, odom: dict) -> np.ndarray:
    """Chuỗi slide 49 cho N tâm cọc: {L} lúc t_point → {B} → {W} (pose lúc t_point) → {B} (pose lúc t_cam)
    → {C} → pixel. Trả uv (N, 2).

    c_L (N, 3); t_point, t_cam (N,). Dùng interp_pose, frames.transform, frames.inv_T, camera.project.
    Pose của {B} trong {W} ở thời điểm t là: p_W = rot_z(yaw)·p_B + (x, y, 0); chiều ngược lại
    p_B = rot_z(yaw)ᵀ·(p_W − (x, y, 0)). Có thể dùng lib_rot_z_batch(yaw) để có (N, 3, 3).
    """
    c=np.atleast_2d(np.asarray(c_L,float)); tp=np.asarray(t_point,float); tc=np.asarray(t_cam,float)
    x,y,yaw=interp_pose(tp,odom); xc,yc,yawc=interp_pose(tc,odom)
    pb=frames.transform(calib["T_B_L"],c); pw=np.einsum('nij,nj->ni',lib_rot_z_batch(yaw),pb)+np.column_stack([x,y,np.zeros_like(x)])
    pcw=np.einsum('nji,nj->ni',lib_rot_z_batch(yawc),pw-np.column_stack([xc,yc,np.zeros_like(xc)]))
    pc=frames.transform(frames.inv_T(calib["T_B_C"]),pcw); return camera.project(calib["K"],pc)[0]


def estimate_tau(log, calib: dict, grid_ms=None, segments=("S1", "S2", "S3")) -> tuple[float, dict]:
    """Ước lượng tau (s).

    Với mỗi tau trên grid_ms (mặc định −50…250 ms, bước 2 ms): gọi tau_cost cho từng đoạn, rồi cộng tổng bình
    phương sai số của mọi đoạn, tức sum(rms² · n). Chọn tau cho tổng này nhỏ nhất. Sau đó quét mịn ±3 ms quanh
    giá trị đó, bước 0,25 ms.

    Trả (tau_s, curves) với curves = {"grid_ms": [...], "<đoạn>": [rms...], "total": [rms...]}
    (đường cost trên lưới thô, rms tính bằng px).
    """
    grid=np.asarray(grid_ms if grid_ms is not None else np.arange(-50,250.001,2),float)
    def calc(g):
        vals={}; total=np.zeros(len(g))
        for seg in segments:
            rr=[]; nn=[]
            for ms in g:
                v,n=tau_cost(log,calib,ms/1000,seg); rr.append(v); nn.append(n)
            vals[seg]=np.asarray(rr); total+=np.nan_to_num(np.asarray(rr)**2)*np.asarray(nn)
        vals["total"]=total; return vals
    c=calc(grid); best=grid[np.nanargmin(c["total"])]
    fine=np.arange(best-3,best+3.0001,.25); cf=calc(fine); b=fine[np.nanargmin(cf["total"])]
    return float(b/1000),{"grid_ms":grid.tolist(),**{k:v.tolist() for k,v in c.items()}}


def world_shift(log, calib: dict, tau: float) -> dict:
    """Đưa tâm cọc sang {W} bằng pose tại t_point = scan_stamp − tau + t_rel, trung bình theo cọc trong mỗi đoạn
    S0, S1, S2; độ dời dọc x của S1 và S2 so với S0 (trung bình trên các cọc có ở cả hai đoạn).

    Cọc đứng yên nên nếu tau đúng thì độ dời ≈ 0. Với tau sai một lượng Δ, độ dời ≈ v·Δ (slide 44).
    Trả {"dx_S1_m", "dx_S2_m", "v_S1", "v_S2" (tốc độ trung bình từ odom = quãng đường đầu–cuối / thời gian), "ratio" = dx_S1/dx_S2,
         "tau_S1_ms" = (tau + dx_S1/v_S1)·1000, "tau_S2_ms" tương tự}.
    """
    cen=scan_centers(log.lidar,calib["pole_radius"]); out={}; worlds={}
    for seg in ("S0","S1","S2"):
        a,b=log.segment(seg); stamps=log.lidar["scan_stamp"][cen["scan_id"]]-tau+cen["t_rel"]
        m=(stamps>=a)&(stamps<=b); x,y,yaw=interp_pose(stamps[m],log.odom)
        pw=np.einsum('nij,nj->ni',lib_rot_z_batch(yaw),frames.transform(calib["T_B_L"],cen["c_L"][m]))+np.column_stack([x,y,np.zeros_like(x)])
        worlds[seg]={int(i):pw[cen["pole_id"][m]==i].mean(axis=0) for i in np.unique(cen["pole_id"][m])}
    xodom=np.asarray(log.odom["x"]); to=np.asarray(log.odom["t"]); vels={}
    for seg in ("S1","S2"):
        a,b=log.segment(seg); v=(np.interp(b,to,xodom)-np.interp(a,to,xodom))/(b-a); vels[seg]=v
        ids=set(worlds[seg])&set(worlds["S0"]); dx=np.mean([worlds[seg][i][0]-worlds["S0"][i][0] for i in ids])
        out[f"dx_{seg}_m"]=float(dx); out[f"v_{seg}"]=float(v); out[f"tau_{seg}_ms"]=float((tau+dx/v)*1000)
    out["ratio"]=out["dx_S1_m"]/out["dx_S2_m"] if out["dx_S2_m"] else float("nan")
    return out


def deskew_scan(points_L, t_rel, t0: float, calib: dict, odom: dict) -> np.ndarray:
    """Đưa mọi điểm của một vòng quét về hệ {B} tại thời điểm t0 (đầu vòng quét thật) (slide 46).

    Điểm i đo lúc t0 + t_rel[i]: {L} → {B} (calib["T_B_L"]) → {W} (pose lúc t0 + t_rel[i]) → {B} (pose lúc t0).
    Trả (N, 3).
    """
    P=np.atleast_2d(np.asarray(points_L,float)); tr=np.asarray(t_rel,float); ti=np.asarray(t0+tr,float)
    x,y,yaw=interp_pose(ti,odom); x0,y0,yaw0=interp_pose(float(t0),odom)
    pb=frames.transform(calib["T_B_L"],P); pw=np.einsum('nij,nj->ni',lib_rot_z_batch(yaw),pb)+np.column_stack([x,y,np.zeros_like(x)])
    return np.einsum('ij,nj->ni',lib_rot_z_batch(yaw0)[0].T,pw-np.array([x0,y0,0.]))


# ---------------------------------------------------------------- cho sẵn
def camera_time(cam: dict) -> np.ndarray:
    """Timestamp dùng để ghép số đo camera: thời điểm đo (giữa phơi sáng), không phải lúc nhận (slide 43). (cho sẵn)"""
    return cam["t_meas"]


def lib_rot_z_batch(yaw) -> np.ndarray:
    """(N, 3, 3) ma trận xoay quanh z cho từng góc. (cho sẵn)"""
    yaw = np.atleast_1d(np.asarray(yaw, float))
    c, s = np.cos(yaw), np.sin(yaw)
    R = np.zeros((yaw.size, 3, 3))
    R[:, 0, 0], R[:, 0, 1], R[:, 1, 0], R[:, 1, 1], R[:, 2, 2] = c, -s, s, c, 1.0
    return R


def pair_frames(log, calib: dict, segment: str) -> dict:
    """Ghép mỗi phát hiện camera trong đoạn với tâm cùng cọc ở vòng quét có (scan_stamp + t_rel) gần t_cam nhất.

    Trả dict: c_L (N, 3), t_point_raw = scan_stamp + t_rel (N,), t_cam (N,), uv_cam (N, 2). Cache trong log.cache.
    """
    key = ("pairs", segment, calib["pole_radius"], id(camera_time))
    if key in log.cache:
        return log.cache[key]
    t0, t1 = log.segment(segment)
    cen = scan_centers(log.lidar, calib["pole_radius"])
    t_raw = log.lidar["scan_stamp"][cen["scan_id"]] + cen["t_rel"]
    cam = log.camera
    tc = camera_time(cam)
    m = (tc >= t0) & (tc <= t1)
    rows = {"c_L": [], "t_point_raw": [], "t_cam": [], "uv_cam": []}
    for k in np.flatnonzero(m):
        idx = np.flatnonzero(cen["pole_id"] == cam["pole_id"][k])
        if idx.size == 0:
            continue
        j = idx[np.argmin(np.abs(t_raw[idx] - tc[k]))]
        if abs(t_raw[j] - tc[k]) > 0.1:
            continue
        rows["c_L"].append(cen["c_L"][j])
        rows["t_point_raw"].append(t_raw[j])
        rows["t_cam"].append(tc[k])
        rows["uv_cam"].append([cam["u"][k], cam["v"][k]])
    out = {k: np.asarray(v, float) for k, v in rows.items()}
    log.cache[key] = out
    return out


def tau_cost(log, calib: dict, tau: float, segment: str) -> tuple[float, int]:
    """RMS pixel (px) giữa LiDAR (đưa về mốc ảnh bằng pose nội suy) và camera trên một đoạn, với tau cho trước.
    Trả (rms, số cặp)."""
    p = pair_frames(log, calib, segment)
    if len(p["t_cam"]) == 0:
        return float("nan"), 0
    uv = project_center_at_camera_time(p["c_L"], p["t_point_raw"] - tau, p["t_cam"], calib, log.odom)
    d = np.sum((uv - p["uv_cam"]) ** 2, axis=1)
    d = d[np.isfinite(d)]
    return float(np.sqrt(np.mean(d))), int(d.size)


def deskew_report(log, calib: dict, tau: float, segment: str = "S3") -> dict:
    """Độ thẳng của tường (RMS khoảng cách tới đường thẳng fit, m) trước và sau deskew, trung vị trên các vòng quét."""
    t0, t1 = log.segment(segment)
    L = log.lidar
    before, after = [], []
    for s in np.flatnonzero((L["scan_stamp"] - tau >= t0) & (L["scan_stamp"] - tau + 0.1 <= t1)):
        m = (L["scan_id"] == s) & (L["label"] == 0)
        if m.sum() < 20:
            continue
        P = L["points"][m]
        naive = frames.transform(calib["T_B_L"], P[:, :3])
        fixed = deskew_scan(P[:, :3], P[:, 3], L["scan_stamp"][s] - tau, calib, log.odom)
        before.append(line_rms(naive[:, :2]))
        after.append(line_rms(fixed[:, :2]))
    return {"segment": segment, "n_scans": len(before),
            "wall_rms_before_m": float(np.median(before)) if before else float("nan"),
            "wall_rms_after_m": float(np.median(after)) if after else float("nan")}
