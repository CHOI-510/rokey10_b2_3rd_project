"""Draw visual-only floor lines along the vehicle controller's entry paths."""
import math


def add_vehicle_guides(stage, config):
    from pxr import Gf, Usd, UsdGeom
    from equipment_link import VehicleMotion
    from shop_config import size_m

    vehicle_config = config.get('equipment', {}).get('car_1')
    if not vehicle_config:
        return
    vehicle = VehicleMotion(vehicle_config)
    vehicle.stage = stage
    half_width = float(size_m(vehicle_config['asset'])[1]) / 2
    # Calculate everything before creating prims: missing route points leave the
    # original scene untouched. Both movements use the same entry path in reverse.
    routes = [(name, vehicle._lift_points(name)[0]) for name in vehicle.route_cfg]
    root = '/World/VehicleFloorGuides'
    colors = ((0.92, 0.26, 0.37), (0.12, 0.65, 0.43))
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        if stage.GetPrimAtPath(root):
            stage.RemovePrim(root)
        UsdGeom.Xform.Define(stage, root)
        for index, (name, points) in enumerate(routes):
            vertices = []
            for a, b in zip(points, points[1:]):
                dx, dy = b[0] - a[0], b[1] - a[1]
                length = math.hypot(dx, dy)
                if length < 1e-6:
                    continue
                nx, ny = -dy / length, dx / length
                for side in (-1, 1):
                    inner = side * (half_width - 0.08)
                    outer = side * (half_width + 0.08)
                    z = 0.006 + 0.001 * index
                    vertices.extend([Gf.Vec3f(a[0] + nx * inner, a[1] + ny * inner, z),
                                     Gf.Vec3f(a[0] + nx * outer, a[1] + ny * outer, z),
                                     Gf.Vec3f(b[0] + nx * outer, b[1] + ny * outer, z),
                                     Gf.Vec3f(b[0] + nx * inner, b[1] + ny * inner, z)])
            mesh = UsdGeom.Mesh.Define(stage, f'{root}/{name}')
            mesh.CreatePointsAttr(vertices)
            mesh.CreateFaceVertexCountsAttr([4] * (len(vertices) // 4))
            mesh.CreateFaceVertexIndicesAttr(list(range(len(vertices))))
            mesh.CreateSubdivisionSchemeAttr('none')
            mesh.CreateDoubleSidedAttr(True)
            mesh.CreateDisplayColorAttr([Gf.Vec3f(*colors[index % len(colors)])])
