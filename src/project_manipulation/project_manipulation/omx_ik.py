"""OpenMANIPULATOR-X(1.3배) 해석적 IK
좌표는 base_footprint 기준. shoulder = joint2 회전축 위치(=link3 원점, TF로 얻음).
pitch = 손(도구) 방향: 0 = 앞으로 수평(옆에서 집기), pi/2 = 수직 하향(위에서 집기)."""
import math

S = 1.3
UX, UZ = 0.024 * S, 0.128 * S       # joint2 → joint3 (위팔, 꺾인 모양이라 x 성분이 있음)
L1 = math.hypot(UX, UZ)
PHI_U = math.atan2(UZ, UX)            # q2=0일 때 위팔 방향(수평에서 위로 약 79°)
L2 = 0.124 * S                        # joint3 → joint4 (팔뚝)
TOOL = 0.126 * S                      # joint4 → end_effector_link (손목~손끝 기준점)
LIMITS = [(-math.pi, math.pi), (-1.5, 1.5), (-1.5, 1.4), (-1.7, 1.97)]


def ik(x, y, z, shoulder, pitch=math.pi / 2):
    """손끝 기준점(end_effector_link)을 (x,y,z)에, 손 방향을 pitch로. 반환 [q1..q4] 또는 None."""
    sx, sy, sz = shoulder
    q1 = math.atan2(y - sy, x - sx)
    r = math.hypot(x - sx, y - sy)                     # 팔이 도는 평면 안의 수평 거리
    # 손목(joint4) = 손끝에서 도구 방향 반대로 TOOL만큼 (pitch는 아래로 숙일수록 +)
    dx = r - TOOL * math.cos(pitch)
    dz = (z + TOOL * math.sin(pitch)) - sz
    D = math.hypot(dx, dz)
    c = (L1 * L1 + D * D - L2 * L2) / (2 * L1 * D)
    if not -1.0 <= c <= 1.0:
        return None
    a1 = math.atan2(dz, dx) + math.acos(c)             # 팔꿈치가 위로 가는 해
    ex, ez = L1 * math.cos(a1), L1 * math.sin(a1)
    a2 = math.atan2(dz - ez, dx - ex)
    q2 = PHI_U - a1
    q3 = -a2 - q2
    q4 = pitch - q2 - q3                               # 세 관절 합 = 손 방향
    q = [q1, q2, q3, q4]
    return q if all(lo <= v <= hi for v, (lo, hi) in zip(q, LIMITS)) else None


def ik_vertical(x, y, z, shoulder):
    return ik(x, y, z, shoulder, math.pi / 2)


def ik_horizontal(x, y, z, shoulder):
    return ik(x, y, z, shoulder, 0.0)
