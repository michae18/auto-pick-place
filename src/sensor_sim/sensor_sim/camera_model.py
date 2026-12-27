import math


class CameraModel:

    def __init__(self):

        self.width = 640
        self.height = 480

        self.hfov = math.radians(87.0)
        self.vfov = math.radians(58.0)

        # 초점거리
        self.fx = self.width / (
            2 * math.tan(self.hfov / 2)
        )

        self.fy = self.height / (
            2 * math.tan(self.vfov / 2)
        )

        # 주점
        self.cx = self.width / 2
        self.cy = self.height / 2

    def project(self, x, y, z):

        if z <= 0:
            raise ValueError("Depth must be positive")

        u = self.fx * x / z + self.cx
        v = self.fy * y / z + self.cy

        return u, v

    def deproject(self, u, v, z):

        if z <= 0:
            raise ValueError("Depth must be positive")

        x = (u - self.cx) * z / self.fx
        y = (v - self.cy) * z / self.fy

        return x, y, z


if __name__ == '__main__':

    camera = CameraModel()

    print("fx:", camera.fx)
    print("fy:", camera.fy)
    print("cx:", camera.cx)
    print("cy:", camera.cy)

    # 3D -> 2D
    pixel = camera.project(0.5, 0.0, 2.0)

    print("Projection:", pixel)

    # 2D -> 3D
    position = camera.deproject(
        pixel[0],
        pixel[1],
        2.0
    )

    print("Deprojection:", position)