"""CP4 · Chẩn đoán lệch khi đứng yên (slide 37–39, 52).

Khi robot đứng yên, độ trễ thời gian không gây lệch, nên mọi lệch giữa LiDAR và camera ở đoạn S0 đều do
sai số lắp đặt. Từ dữ liệu chỉ đo được ᶜT_L, nên lab quy ước coi ᴮT_C là đúng và sửa ᴮT_L (docs/FRAMES.md):
    ᴮT_L_mới = make_T(rot_z(theta) @ R_cũ, t_cũ + (0, d, 0))
"""
from __future__ import annotations

import numpy as np

from lib.poles import scan_centers

from . import camera, frames


def pole_residuals(log, calib: dict, segment: str = "S0") -> dict:
    """Độ lệch pixel giữa tâm cọc từ LiDAR (đã chiếu lên ảnh) và vị trí cọc camera phát hiện, trung bình theo từng cọc.

    Các bước:
      1. Lấy tâm cọc trong {L} (lib.poles.scan_centers) ở các vòng quét có scan_stamp thuộc đoạn;
         lấy trung bình theo từng cọc.
      2. Lấy (u, v) của camera có t_meas thuộc đoạn; lấy trung bình theo từng cọc.
      3. Đưa tâm LiDAR sang {C} bằng frames.lidar_to_camera_T(calib["T_B_L"], calib["T_B_C"]).
      4. Chiếu lên ảnh bằng camera.project.
    Chỉ giữ các cọc có ở cả hai nguồn.

    Trả dict các mảng (theo pole_id tăng dần): pole_id, Z (độ sâu trong {C}, m), du, dv (px, LiDAR − camera),
    c_L (n, 3) tâm trung bình trong {L}, uv_cam (n, 2).
    """
    from lib.poles import scan_centers
    t0,t1=log.segment(segment); cen=scan_centers(log.lidar,calib["pole_radius"])
    st=log.lidar["scan_stamp"][cen["scan_id"]]; m=(st>=t0)&(st<=t1)
    cam=log.camera; cm=(cam["t_meas"]>=t0)&(cam["t_meas"]<=t1)
    ids=sorted(set(cen["pole_id"][m].astype(int)) & set(cam["pole_id"][cm].astype(int)))
    if not ids: raise ValueError("Không có cọc ghép được")
    cL=[]; uv=[]
    for i in ids:
        cL.append(cen["c_L"][m & (cen["pole_id"]==i)].mean(axis=0))
        q=cm & (cam["pole_id"]==i); uv.append([cam["u"][q].mean(),cam["v"][q].mean()])
    cL=np.asarray(cL); uv=np.asarray(uv); T=frames.lidar_to_camera_T(calib["T_B_L"],calib["T_B_C"])
    pc=frames.transform(T,cL); proj,_=camera.project(calib["K"],pc)
    return {"pole_id":np.asarray(ids),"Z":pc[:,2],"du":proj[:,0]-uv[:,0],"dv":proj[:,1]-uv[:,1],"c_L":cL,"uv_cam":uv}


def classify_offset(Z, du, f: float) -> dict:
    """Phép thử slide 38: fit du = a + b/Z (bình phương tối thiểu).

    Lệch xoay θ cho Δu ≈ f·tanθ không đổi theo khoảng cách (số hạng a); lệch tịnh tiến d cho Δu ≈ f·d/Z (số hạng b).
    Trả {"a_px", "b_px_m", "theta_deg" = degrees(atan(a/f)), "d_m" = b/f,
         "kind": "rotation" nếu |d| < 0,01 m, "translation" nếu |a| < 1 px, ngược lại "both"}.
    Cần ít nhất 2 khoảng cách khác nhau; ít hơn thì ném ValueError.
    """
    Z,du=np.asarray(Z,float),np.asarray(du,float)
    if np.unique(Z).size<2: raise ValueError("Cần ít nhất hai khoảng cách")
    a,b=np.linalg.lstsq(np.column_stack([np.ones(Z.size),1/Z]),du,rcond=None)[0]
    d=b/f; kind="rotation" if abs(d)<.01 else ("translation" if abs(a)<1 else "both")
    return {"a_px":float(a),"b_px_m":float(b),"theta_deg":float(np.degrees(np.arctan(a/f))),"d_m":float(d),"kind":kind}


def refine_extrinsics(log, calib: dict, init: dict | None = None,
                      span_deg: float = 0.3, span_m: float = 0.03) -> tuple[dict, dict]:
    """Ước lượng (theta, d) bằng quét lưới, cực tiểu RMS pixel trên đoạn S0.

    init: kết quả classify_offset (dùng theta_deg, d_m làm tâm lưới); None thì tự gọi pole_residuals + classify_offset.
    Lưới thô: theta trong [theta_init − span_deg, theta_init + span_deg], d trong [d_init − span_m, d_init + span_m],
    mỗi chiều 31 điểm. Sau đó quét lưới mịn 31×31 quanh điểm tốt nhất, với bước bằng 1/10 bước của lưới thô.
    Trả (calib_mới, info) với calib_mới là bản sao calib có T_B_L đã sửa theo quy ước đầu tệp,
    info = {"theta_deg", "d_m", "rms_before_px", "rms_after_px"}.
    """
    from copy import deepcopy
    r=pole_residuals(log,calib) if init is None else pole_residuals(log,calib)
    est=classify_offset(r["Z"],r["du"],calib["K"][0,0]) if init is None else init
    R=calib["T_B_L"][:3,:3]; t=calib["T_B_L"][:3,3].copy()
    def evaluate(th,d):
        c=deepcopy(calib); c["T_B_L"]=frames.make_T(frames.rot_z(np.radians(th))@R,t+[0,d,0])
        q=pole_residuals(log,c); return camera.reprojection_rmse(q["uv_cam"], q["uv_cam"]+np.column_stack([q["du"],q["dv"]])),c
    before=camera.reprojection_rmse(r["uv_cam"],r["uv_cam"]+np.column_stack([r["du"],r["dv"]]))
    best=(float("inf"),0.,0.,None)
    for ths,ds in [(np.linspace(est["theta_deg"]-span_deg,est["theta_deg"]+span_deg,31),np.linspace(est["d_m"]-span_m,est["d_m"]+span_m,31))]:
        for th in ths:
            for d in ds:
                score,c=evaluate(th,d)
                if score<best[0]: best=(score,th,d,c)
    stepth=span_deg/150; stepd=span_m/150
    for th in np.linspace(best[1]-15*stepth,best[1]+15*stepth,31):
        for d in np.linspace(best[2]-15*stepd,best[2]+15*stepd,31):
            score,c=evaluate(th,d)
            if score<best[0]: best=(score,th,d,c)
    return best[3],{"theta_deg":float(best[1]),"d_m":float(best[2]),"rms_before_px":before,"rms_after_px":float(best[0])}
