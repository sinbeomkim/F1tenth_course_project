#!/usr/bin/env python3
"""카메라-LiDAR extrinsic 보정 (상자 방법). docs/calibration.md 2장.

바닥에 세운 상자의 세로 모서리를 LiDAR가 (x, y)로 재고, 영상에서는 그 모서리의
바닥 접점(과 윗꼭짓점)을 클릭한다. 이 대응점으로 solvePnP를 풀어
'LiDAR 바로 아래 바닥' 기준 카메라 자세를 구한다. LiDAR 높이 가정값은 필요 없다.

  python3 lidar_camera_calib.py capture bg          # 상자 없이 배경 1회
  python3 lidar_camera_calib.py capture p1          # 상자를 놓고 위치마다 (p1, p2, ...)
  python3 lidar_camera_calib.py pick p1 [--box-height 0.32] # 화면에서 클릭 (모니터 필요). 높이를 주면 윗꼭짓점도 쓴다
  python3 lidar_camera_calib.py autocapture 6              # 사람은 상자만 옮긴다: 새 자리에서 2초 멈추면 p<k>로 저장
  python3 lidar_camera_calib.py corners p1                  # 화면 없이: 모서리 번호와 추정 위치를 p1_corners.png로
  python3 lidar_camera_calib.py pick p1 --uv 812,1033 1180,1021  # 화면 없이: 번호 순서대로 바닥 접점 픽셀
  python3 lidar_camera_calib.py solve [--lidar-x 0.275]     # 모든 pN을 모아 계산 + 확인 영상
  python3 lidar_camera_calib.py selftest

파일은 ~/calib_run 에 쌓인다. 내부값은 --intrinsics (기본: 이 패키지의 config/camera_info.yaml).
"""
import argparse, glob, json, math, os, sys
import numpy as np
import cv2
import yaml

RUN = os.path.expanduser("~/calib_run")
OST = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "perception", "f1_perception", "config", "camera_info.yaml")
# 카메라 광학 좌표(x 오른쪽, y 아래, z 앞) -> 몸체 좌표(x 앞, y 왼쪽, z 위)
R_BODY_FROM_OPT = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)


# ---------------------------------------------------------------- capture
def capture(name, n_scans=20):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image, LaserScan
    from cv_bridge import CvBridge
    rclpy.init()
    node = rclpy.create_node("calib_capture")
    img, scans = [], []
    node.create_subscription(Image, "/flir_camera/image_raw", lambda m: img.append(m), qos_profile_sensor_data)
    node.create_subscription(LaserScan, "/scan", lambda m: scans.append(m), qos_profile_sensor_data)
    while len(scans) < n_scans or not img:
        rclpy.spin_once(node, timeout_sec=1.0)
    s = scans[-1]
    stack = np.array([m.ranges for m in scans[-n_scans:]], float)
    stack[~np.isfinite(stack) | (stack <= s.range_min)] = np.nan
    with np.errstate(all="ignore"):
        ranges = np.nanmedian(stack, axis=0)  # 차와 상자가 멈춰 있으니 빔마다 중앙값으로 잡음을 줄인다
    os.makedirs(RUN, exist_ok=True)
    cv2.imwrite(f"{RUN}/{name}.png", CvBridge().imgmsg_to_cv2(img[-1], "bgr8"))
    np.savez(f"{RUN}/{name}.npz", ranges=ranges, angle_min=s.angle_min, angle_inc=s.angle_increment)
    print(f"saved {RUN}/{name}.png/.npz  ({n_scans} scans)")


def autocapture(n, n_scans=20, hold_s=2.0, min_move=0.3, timeout_s=900):
    """상자를 새 자리에 놓고 hold_s 동안 가만히 두면 p<k>로 저장한다. 사람은 상자만 옮긴다."""
    import collections, time
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image, LaserScan
    from cv_bridge import CvBridge
    rb = load_scan("bg")[0]
    rclpy.init()
    node = rclpy.create_node("calib_autocapture")
    img, scans = [None], collections.deque(maxlen=n_scans)
    node.create_subscription(Image, "/flir_camera/image_raw", lambda m: img.__setitem__(0, m), qos_profile_sensor_data)
    node.create_subscription(LaserScan, "/scan", lambda m: scans.append(m), qos_profile_sensor_data)
    k = len(glob.glob(f"{RUN}/p*.npz")) + 1
    taken, last, since, t0, tick = [], None, 0.0, time.time(), 0.0
    print(f"상자를 옮겨 {hold_s:.0f}초 가만히 두면 찍는다. {n}곳, 지금 p{k}부터", flush=True)
    while len(taken) < n and time.time() - t0 < timeout_s:
        rclpy.spin_once(node, timeout_sec=0.1)
        now = time.time()
        if len(scans) < n_scans or img[0] is None or now - tick < 0.5:
            continue
        tick = now
        s = scans[-1]
        stack = np.array([m.ranges for m in scans], float)
        stack[~np.isfinite(stack) | (stack <= s.range_min)] = np.nan
        with np.errstate(all="ignore"):
            ranges = np.nanmedian(stack, axis=0)
        a = s.angle_min + np.arange(len(ranges)) * s.angle_increment
        pts = box_points_from(ranges, a, rb)
        if len(pts) < 8:
            last = None
            continue
        c = pts.mean(axis=0)
        if any(np.linalg.norm(c - t) < min_move for t in taken):
            continue                                  # 이미 찍은 자리
        if last is None or np.linalg.norm(c - last) > 0.02:
            last, since = c, now                      # 움직이는 중
            continue
        if now - since >= hold_s:
            name = f"p{k}"
            cv2.imwrite(f"{RUN}/{name}.png", CvBridge().imgmsg_to_cv2(img[0], "bgr8"))
            np.savez(f"{RUN}/{name}.npz", ranges=ranges, angle_min=s.angle_min, angle_inc=s.angle_increment)
            taken.append(c)
            print(f"saved {name}: 상자 중심 ({c[0]:.2f}, {c[1]:.2f}) m, 점 {len(pts)}개", flush=True)
            k, last = k + 1, None
    print(f"끝: {len(taken)}곳", flush=True)


def load_scan(name):
    d = np.load(f"{RUN}/{name}.npz")
    r = d["ranges"]
    a = d["angle_min"] + np.arange(len(r)) * d["angle_inc"]
    return r, a


# ---------------------------------------------------------------- lidar: box corners
def box_points(name, max_range=4.0):
    r, a = load_scan(name)
    return box_points_from(r, a, load_scan("bg")[0], max_range)


def box_points_from(r, a, rb, max_range=4.0):
    """배경보다 5 cm 이상 가까워진 빔 중 가장 큰 덩어리 = 상자. 멀어진 빔(상자를 치운 자리)은 뺀다."""
    groups = new_groups(r, a, rb, max_range)
    return max(groups, key=len) if groups else np.zeros((0, 2))


def new_groups(r, a, rb, max_range=4.0, min_points=1):
    """배경보다 가까워진 빔을 덩어리(5 cm 넘게 끊기면 다른 덩어리)로 나눈다. 각도 순서."""
    with np.errstate(invalid="ignore"):
        new = np.isfinite(r) & (r < max_range) & ((r < rb - 0.05) | ~np.isfinite(rb)) & (np.cos(a) > 0)
    idx = np.where(new)[0]
    if len(idx) == 0:
        return []
    pts = np.c_[r[idx] * np.cos(a[idx]), r[idx] * np.sin(a[idx])]
    breaks = np.where(np.linalg.norm(np.diff(pts, axis=0), axis=1) > 0.05)[0] + 1
    return [g for g in np.split(pts, breaks) if len(g) >= min_points]


def fit_box(pts, d0=0.01):
    """L-shape 맞춤 (closeness criterion). 상자 사각형의 네 꼭짓점과 각 꼭짓점이 실제 관측됐는지."""
    best = None
    for th in np.radians(np.arange(0, 90, 0.5)):
        e1, e2 = np.array([math.cos(th), math.sin(th)]), np.array([-math.sin(th), math.cos(th)])
        c1, c2 = pts @ e1, pts @ e2
        d1 = np.minimum(c1.max() - c1, c1 - c1.min())
        d2 = np.minimum(c2.max() - c2, c2 - c2.min())
        score = np.sum(1.0 / np.maximum(np.minimum(d1, d2), d0))
        if best is None or score > best[0]:
            best = (score, e1, e2, c1, c2)
    _, e1, e2, c1, c2 = best
    corners = np.array([a * e1 + b * e2 for a, b in
                        [(c1.min(), c2.min()), (c1.max(), c2.min()), (c1.max(), c2.max()), (c1.min(), c2.max())]])
    dist = np.min(np.linalg.norm(corners[:, None] - pts[None], axis=2), axis=1)
    seen = corners[dist < 0.03]
    # 영상의 왼쪽→오른쪽 = LiDAR 각도 큰 쪽→작은 쪽
    seen = seen[np.argsort(-np.arctan2(seen[:, 1], seen[:, 0]))]
    return corners, seen


# ---------------------------------------------------------------- pick (GUI)
def seen_corners(name, all_boxes=False):
    """상자 모서리 (영상 왼쪽→오른쪽 순서). all_boxes면 배경보다 가까워진 덩어리(점 8개 이상)마다 상자 하나."""
    if not all_boxes:
        pts = box_points(name)
        if len(pts) < 5:
            sys.exit("상자 점을 못 찾았다. bg를 찍은 뒤 상자를 옮겼는지, 상자가 LiDAR 높이보다 높은지 확인")
        return pts, fit_box(pts)[1]
    r, a = load_scan(name)
    groups = new_groups(r, a, load_scan("bg")[0], min_points=8)
    if not groups:
        sys.exit("상자 점을 못 찾았다")
    seen = np.vstack([fit_box(g)[1] for g in groups])
    return np.vstack(groups), seen[np.argsort(-np.arctan2(seen[:, 1], seen[:, 0]))]


def corners(name, intr_path, all_boxes=False, guess=(-0.02, 0.0, 0.24, 15.0)):
    """화면 없이 고를 때: 모서리 번호와, 추정 자세(x, y, z, pitch)로 투영한 바닥 접점 위치를 그림으로 남긴다."""
    pts, seen = seen_corners(name, all_boxes)
    K, D, _ = load_intrinsics(intr_path)
    x, y, z, pitch = guess
    cp, sp = math.cos(math.radians(pitch)), math.sin(math.radians(pitch))
    R_cw = (np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]]) @ R_BODY_FROM_OPT).T
    rvec, _ = cv2.Rodrigues(R_cw)
    floor = np.c_[seen, np.zeros(len(seen))]
    uv, _ = cv2.projectPoints(floor, rvec, -R_cw @ np.array([x, y, z]), K, D)
    img = cv2.imread(f"{RUN}/{name}.png")
    for i, (u, v) in enumerate(uv.reshape(-1, 2)):
        cv2.circle(img, (int(u), int(v)), 25, (0, 0, 255), 3)
        cv2.putText(img, str(i + 1), (int(u) + 28, int(v)), 0, 1.5, (0, 0, 255), 3)
        print(f"corner {i + 1}: LiDAR ({seen[i][0]:.3f}, {seen[i][1]:.3f}) m, guess pixel ({u:.0f}, {v:.0f})")
    cv2.imwrite(f"{RUN}/{name}_corners.png", img)
    print(f"{RUN}/{name}_corners.png  (빨간 원 = 추정 자세로 투영한 바닥 접점. 실제 모서리는 근처에 있다)")


def pick(name, box_height, uv=None, all_boxes=False):
    pts, seen = seen_corners(name, all_boxes)
    if uv is not None:      # 화면 없이: 번호 순서대로 바닥 접점 픽셀, 안 보이는 모서리는 -
        if len(uv) != len(seen):
            sys.exit(f"모서리 {len(seen)}개인데 픽셀 {len(uv)}개")
        pairs = [{"xyz": [float(seen[i][0]), float(seen[i][1]), 0.0], "uv": [float(c) for c in t.split(",")]}
                 for i, t in enumerate(uv) if t != "-"]
        json.dump({"pairs": pairs, "box_height": None}, open(f"{RUN}/{name}.json", "w"), indent=1)
        print(f"saved {len(pairs)} pairs -> {RUN}/{name}.json")
        return
    img = cv2.imread(f"{RUN}/{name}.png")
    # 오른쪽 위에 위에서 본 상자 그림 (번호 = 클릭 순서)
    S, W = 300, 260
    inset = np.full((W, W, 3), 255, np.uint8)
    c = pts.mean(axis=0)
    to_px = lambda p: (int(W / 2 - (p[1] - c[1]) * S), int(W / 2 - (p[0] - c[0]) * S))
    for p in pts:
        cv2.circle(inset, to_px(p), 2, (0, 0, 0), -1)
    for i, p in enumerate(seen):
        cv2.circle(inset, to_px(p), 6, (0, 0, 255), 2)
        cv2.putText(inset, str(i + 1), to_px(p), 0, 0.7, (0, 0, 255), 2)
    cv2.putText(inset, "LiDAR top view (up=front)", (5, 15), 0, 0.45, (0, 0, 0), 1)
    clicks = []  # [(edge, 'bottom'|'top', u, v)]
    parts = ("bottom", "top") if box_height else ("bottom",)   # 높이를 모르면 바닥 접점만
    order = [(i, part) for i in range(len(seen)) for part in parts]

    def on_mouse(ev, u, v, *_):
        if len(clicks) >= len(order):
            return
        if ev == cv2.EVENT_LBUTTONDOWN:
            clicks.append((*order[len(clicks)], u, v))
        elif ev == cv2.EVENT_RBUTTONDOWN and order[len(clicks)][1] == "top":
            clicks.append((*order[len(clicks)], None, None))  # 윗꼭짓점이 안 보이면 오른쪽 클릭으로 건너뛴다

    win = "pick: left=click, right=skip top, u=undo, enter=save, q=quit"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    cv2.setMouseCallback(win, on_mouse)
    while True:
        view = img.copy()
        view[10:10 + W, -W - 10:-10] = inset
        for e, part, u, v in clicks:
            if u is not None:
                cv2.drawMarker(view, (u, v), (0, 0, 255) if part == "bottom" else (255, 0, 0), cv2.MARKER_CROSS, 18, 2)
                cv2.putText(view, f"{e + 1}{'b' if part == 'bottom' else 't'}", (u + 6, v - 6), 0, 0.6, (0, 0, 255), 2)
        msg = ("done - press enter" if len(clicks) == len(order) else
               f"edge {order[len(clicks)][0] + 1}: click {order[len(clicks)][1].upper()} of the vertical edge"
               + (" (right-click if hidden)" if order[len(clicks)][1] == "top" else " (where it meets the floor)"))
        cv2.putText(view, msg, (10, 30), 0, 0.8, (0, 255, 255), 2)
        cv2.imshow(win, view)
        k = cv2.waitKey(30) & 0xFF
        if k == ord("u") and clicks:
            clicks.pop()
        elif k in (13, 10) and len(clicks) == len(order):
            break
        elif k == ord("q"):
            sys.exit("저장 안 함")
    cv2.destroyAllWindows()
    pairs = []
    for e, part, u, v in clicks:
        if u is not None:
            x, y = seen[e]
            pairs.append({"xyz": [float(x), float(y), 0.0 if part == "bottom" else box_height], "uv": [u, v]})
    json.dump({"pairs": pairs, "box_height": box_height}, open(f"{RUN}/{name}.json", "w"), indent=1)
    print(f"saved {len(pairs)} pairs -> {RUN}/{name}.json")


# ---------------------------------------------------------------- solve
def load_intrinsics(path):
    c = yaml.safe_load(open(path))
    K = np.array(c["camera_matrix"]["data"], float).reshape(3, 3)
    D = np.array(c["distortion_coefficients"]["data"], float)
    return K, D, (c["image_width"], c["image_height"])


def pose_from_pnp(rvec, tvec):
    """world(=LiDAR 아래 바닥) 기준 카메라 위치와 몸체 roll/pitch/yaw [deg] (pitch + = 아래)."""
    R_cw, _ = cv2.Rodrigues(rvec)
    C = (-R_cw.T @ tvec).ravel()
    R_wb = R_cw.T @ R_BODY_FROM_OPT.T
    yaw = math.degrees(math.atan2(R_wb[1, 0], R_wb[0, 0]))
    pitch = math.degrees(math.asin(-R_wb[2, 0]))
    roll = math.degrees(math.atan2(R_wb[2, 1], R_wb[2, 2]))
    return C, roll, pitch, yaw


def solve_pairs(obj, img_pts, K, D):
    """전체 점으로 풀고, 오차가 중간값의 3배와 15 px를 둘 다 넘는 점을 한 번 빼고 다시 푼다.
    RANSAC은 쓰지 않는다: 점이 적고 LiDAR 모서리 1 cm 오차가 가까운 상자에서 20 px가 넘어 기준을 정하기 어렵다."""
    obj, img_pts = np.asarray(obj, float), np.asarray(img_pts, float)
    flag = cv2.SOLVEPNP_SQPNP if hasattr(cv2, "SOLVEPNP_SQPNP") else cv2.SOLVEPNP_EPNP
    inl = np.arange(len(obj))
    for _ in range(2):
        ok, rvec, tvec = cv2.solvePnP(obj[inl], img_pts[inl], K, D, flags=flag)
        if not ok:
            raise RuntimeError("solvePnP 실패")
        rvec, tvec = cv2.solvePnPRefineLM(obj[inl], img_pts[inl], K, D, rvec, tvec)
        proj, _ = cv2.projectPoints(obj, rvec, tvec, K, D)
        err = np.linalg.norm(proj.reshape(-1, 2) - img_pts, axis=1)
        keep = np.where(err <= max(15.0, 3 * np.median(err[inl])))[0]
        if len(keep) == len(inl) or len(keep) < 6:
            break
        inl = keep
    return rvec, tvec, inl, err


def solve(intr_path, lidar_x, lidar_z):
    K, D, _ = load_intrinsics(intr_path)
    obj, uv, src = [], [], []
    for f in sorted(glob.glob(f"{RUN}/p*.json")):
        for p in json.load(open(f))["pairs"]:
            obj.append(p["xyz"]); uv.append(p["uv"]); src.append(os.path.basename(f)[:-5])
    if len(obj) < 6:
        sys.exit(f"대응점 {len(obj)}개. 상자 위치를 늘려 6개 이상 (권장 15개 이상)")
    rvec, tvec, inl, err = solve_pairs(obj, uv, K, D)
    C, roll, pitch, yaw = pose_from_pnp(rvec, tvec)
    print(f"intrinsics: {intr_path}")
    print(f"pairs {len(obj)}, inliers {len(inl)}, reprojection error median {np.median(err[inl]):.1f}px max {err[inl].max():.1f}px")
    for i, (o, e, s) in enumerate(zip(obj, err, src)):
        print(f"  {s} ({o[0]:.3f},{o[1]:.3f},{o[2]:.3f}) err {e:5.1f}px{'' if i in inl else '  <- outlier'}")
    print("\n카메라 (LiDAR 바로 아래 바닥 기준, x 앞 / y 왼쪽 / z 위):")
    print(f"  x {C[0]:.3f}  y {C[1]:.3f}  z {C[2]:.3f} m   roll {roll:.2f}  pitch {pitch:.2f} (+ = 아래)  yaw {yaw:.2f} deg")
    print(f"LiDAR 기준 (laser 프레임, LiDAR 높이 {lidar_z} 가정): z {C[2] - lidar_z:.3f} m")
    print("\nvehicle.yaml (base_link = 뒷바퀴 축 중심 아래 바닥, lidar_x_m = %.3f):" % lidar_x)
    print(f"    camera_x_m: {lidar_x + C[0]:.3f}\n    camera_y_m: {C[1]:.3f}\n    camera_z_m: {C[2]:.3f}\n"
          f"    camera_roll_deg: {roll:.2f}\n    camera_pitch_deg: {pitch:.2f}\n    camera_yaw_deg: {yaw:.2f}")
    # 확인 영상: 마지막 pN 영상 위에 전체 스캔과 클릭점/재투영점
    last = sorted(glob.glob(f"{RUN}/p*.json"))[-1][:-5]
    img = cv2.imread(last + ".png")
    r, a = load_scan(os.path.basename(last))
    m = np.isfinite(r) & (np.cos(a) > 0.2)
    scan3d = np.c_[r[m] * np.cos(a[m]), r[m] * np.sin(a[m]), np.full(m.sum(), lidar_z)]
    proj, _ = cv2.projectPoints(scan3d, rvec, tvec, K, D)
    for u, v in proj.reshape(-1, 2):
        if 0 <= u < img.shape[1] and 0 <= v < img.shape[0]:
            cv2.circle(img, (int(u), int(v)), 2, (0, 0, 255), -1)
    out = f"{RUN}/solve_check.png"
    cv2.imwrite(out, img)
    print(f"\n확인 영상: {out} (빨간 점 = LiDAR 스캔을 높이 {lidar_z} m로 투영. 상자·벽 위에 얹히면 맞다)")


# ---------------------------------------------------------------- selftest
def selftest():
    # 1) L-shape: 30도 돌린 0.3 x 0.2 상자의 두 면을 LiDAR가 본 경우
    th = math.radians(30)
    Rz = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
    true = (Rz @ np.array([[0, 0], [0.3, 0], [0.3, 0.2], [0, 0.2]]).T).T + [1.5, -0.4]
    face1 = np.linspace(true[0], true[1], 30)
    face2 = np.linspace(true[0], true[3], 20)
    pts = np.vstack([face2[::-1], face1]) + np.random.default_rng(0).normal(0, 0.003, (50, 2))
    corners, seen = fit_box(pts)
    assert len(seen) == 3, seen
    for t in true[[0, 1, 3]]:
        assert np.min(np.linalg.norm(seen - t, axis=1)) < 0.015, (t, seen)
    # 2) PnP: 알려진 자세로 투영한 점에서 자세를 되찾는지
    K = np.array([[830, 0, 640], [0, 830, 360], [0, 0, 1]], float)
    D = np.zeros(5)
    C_true, pitch_true, yaw_true = np.array([-0.02, 0.01, 0.23]), 6.0, 1.5
    cp, sp = math.cos(math.radians(pitch_true)), math.sin(math.radians(pitch_true))
    cy, sy = math.cos(math.radians(yaw_true)), math.sin(math.radians(yaw_true))
    R_wb = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]) @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    R_cw = (R_wb @ R_BODY_FROM_OPT).T
    rvec, _ = cv2.Rodrigues(R_cw)
    tvec = -R_cw @ C_true
    rng = np.random.default_rng(1)
    obj = np.c_[rng.uniform(0.7, 2.5, 16), rng.uniform(-0.6, 0.6, 16), np.tile([0.0, 0.3], 8)]
    uv, _ = cv2.projectPoints(obj, rvec, tvec, K, D)
    uv = uv.reshape(-1, 2) + rng.normal(0, 0.5, (16, 2))
    rv, tv, _, err = solve_pairs(obj, uv, K, D)
    C, roll, pitch, yaw = pose_from_pnp(rv, tv)
    assert np.allclose(C, C_true, atol=0.01), C
    assert abs(pitch - pitch_true) < 0.3 and abs(yaw - yaw_true) < 0.3 and abs(roll) < 0.3, (roll, pitch, yaw)
    print("selftest ok")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", choices=["capture", "autocapture", "corners", "pick", "solve", "selftest"])
    ap.add_argument("name", nargs="?")
    ap.add_argument("--box-height", type=float, help="상자 높이 [m] (줄자 실측). 없으면 바닥 접점만 쓴다")
    ap.add_argument("--all", action="store_true", help="corners/pick: 배경보다 가까워진 덩어리마다 상자 하나 (여러 상자를 한 번에)")
    ap.add_argument("--uv", nargs="+", help="화면 없이 pick: 모서리 번호 순서대로 바닥 접점 픽셀 u,v")
    ap.add_argument("--intrinsics", default=OST)
    ap.add_argument("--lidar-x", type=float, default=0.275, help="vehicle.yaml lidar_x_m")
    ap.add_argument("--lidar-z", type=float, default=0.174, help="vehicle.yaml lidar_z_m (확인 영상과 laser 기준 z에만 쓴다)")
    a = ap.parse_args()
    if a.cmd == "capture":
        capture(a.name)
    elif a.cmd == "autocapture":
        autocapture(int(a.name or 6))
    elif a.cmd == "corners":
        corners(a.name, a.intrinsics, a.all)
    elif a.cmd == "pick":
        pick(a.name, a.box_height, a.uv, a.all)
    elif a.cmd == "solve":
        solve(a.intrinsics, a.lidar_x, a.lidar_z)
    else:
        selftest()
