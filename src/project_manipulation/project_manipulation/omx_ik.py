"""OpenMANIPULATOR-X(1.3배) 해석적 IK: 손을 수직으로 내린 자세(위에서 집기) 전용.
좌표는 base_footprint 기준. shoulder = joint2 회전축 위치(=link3 원점, TF로 얻음)."""
import math

S = 1.3
UX, UZ = 0.024 * S, 0.128 * S       # joint2 → joint3 (위팔, 꺾인 모양이라 x 성분이 있음)
L1 = math.hypot(UX, UZ)
PHI_U = math.atan2(UZ, UX)            # q2=0일 때 위팔 방향(수평에서 위로 약 79°)
L2 = 0.124 * S                        # joint3 → joint4 (팔뚝)
TOOL = 0.126 * S                      # joint4 → end_effector_link (손목~손끝)
LIMITS = [(-math.pi, math.pi), (-1.5, 1.5), (-1.5, 1.4), (-1.7, 1.97)]


def ik_vertical(x, y, z, shoulder):
    """손끝(end_effector_link)을 (x,y,z)에 수직 하향으로. 반환 [q1..q4] 또는 None(닿지 않음/관절 한계)."""
    sx, sy, sz = shoulder
    q1 = math.atan2(y - sy, x - sx)
    r = math.hypot(x - sx, y - sy)            # 팔이 도는 평면 안에서의 수평 거리
    dx, dz = r, (z + TOOL) - sz               # 손목(joint4) 목표 = 손끝 바로 위 TOOL 만큼
    D = math.hypot(dx, dz)
    c = (L1 * L1 + D * D - L2 * L2) / (2 * L1 * D)
    if not -1.0 <= c <= 1.0:
        return None
    a1 = math.atan2(dz, dx) + math.acos(c)    # 팔꿈치 위로(elbow-up) 해
    ex, ez = L1 * math.cos(a1), L1 * math.sin(a1)
    a2 = math.atan2(dz - ez, dx - ex)
    q2 = PHI_U - a1
    q3 = -a2 - q2
    q4 = math.pi / 2 - q2 - q3                # 손 방향 합계 = 90°(수직 하향)
    q = [q1, q2, q3, q4]
    return q if all(lo <= v <= hi for v, (lo, hi) in zip(q, LIMITS)) else None
