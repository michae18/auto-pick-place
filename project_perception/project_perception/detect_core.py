"""ROS와 상관없는 순수 계산: 빨간 물체 찾기 + 픽셀 → 3D (optical frame).
ROS 없이 테스트할 수 있게 노드와 분리했습니다 (Android의 UseCase를 ViewModel에서 떼어 두는 것과 같은 이유)."""
import numpy as np
import cv2

# 빨강은 HSV 색상환의 0° 근처라서 양 끝(0~10, 170~180) 두 구간을 합칩니다
RED_RANGES = [((0, 120, 70), (10, 255, 255)), ((170, 120, 70), (180, 255, 255))]


def red_mask(bgr):
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    m = None
    for lo, hi in RED_RANGES:
        part = cv2.inRange(hsv, np.array(lo), np.array(hi))
        m = part if m is None else cv2.bitwise_or(m, part)
    return cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))   # 점 같은 잡음 제거


def find_blob(mask, min_area=30):
    """가장 큰 빨간 덩어리. 반환: (u, v, blob_mask, bbox) 또는 None"""
    n, labels, stats, cents = cv2.connectedComponentsWithStats(mask)
    if n <= 1:
        return None
    i = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    if stats[i, cv2.CC_STAT_AREA] < min_area:
        return None
    x, y, w, h = stats[i, :4]
    return float(cents[i][0]), float(cents[i][1]), labels == i, (int(x), int(y), int(w), int(h))


def blob_depth(depth, blob_mask, near=0.15, far=5.0):
    """덩어리 픽셀들의 깊이 중앙값. 가장자리·배경 섞임에 강하도록 평균 대신 중앙값."""
    d = depth[blob_mask]
    d = d[np.isfinite(d) & (d > near) & (d < far)]
    return float(np.median(d)) if d.size >= 5 else None


def backproject(u, v, Z, K):
    """핀홀 모델 역투영. K = camera_info.k (3x3 행 우선 9개). 결과는 optical frame (x 오른쪽, y 아래, z 앞)."""
    fx, cx, fy, cy = K[0], K[2], K[4], K[5]
    return np.array([(u - cx) * Z / fx, (v - cy) * Z / fy, Z])


def to_center(p_surface, half_size):
    """카메라가 보는 것은 큐브 '앞면'. 광선 방향으로 반 변만큼 더 들어가 중심을 근사."""
    r = np.linalg.norm(p_surface)
    return p_surface * (r + half_size) / r
