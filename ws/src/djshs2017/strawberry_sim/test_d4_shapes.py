"""D4 형상·생육 질량 법칙·USD 물리 속성 검증. python3 test_d4_shapes.py"""
from collections import Counter
from dataclasses import asdict
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

from farm_layout import FarmConfig, generate_bed
from growth_model import FlowerState, GrowthConfig
from plant_model import BerrySpec, _fruit_shape
from shape_library import d4_profiles, sample_shape
from strawberry_mesh import (
    PHYSICAL_RES, FruitShape, MeshData, fruit_bound_radius, fruit_mass_properties,
    make_fruit_collision_mesh, make_fruit_mesh, mesh_mass_properties,
)


def flower(size=1.0, fert=0.9):
    return FlowerState(order=1, path=(), stage="fruit", anthesis_gdd=0, final_mass_g=20,
                       size_frac=size, fert=fert, ripeness=0.9)


def closed(mesh):
    edges = Counter()
    start = 0
    for count in mesh.face_vertex_counts:
        face = mesh.face_vertex_indices[start:start + count].tolist()
        for a, b in zip(face, face[1:] + face[:1]):
            edges[tuple(sorted((a, b)))] += 1
        start += count
    return all(v == 2 for v in edges.values())


class D4ShapesTest(unittest.TestCase):
    def test_box_mass_center_inertia_against_analytic_solution(self):
        points = np.array([[-1,-1,-1],[1,-1,-1],[1,1,-1],[-1,1,-1],
                           [-1,-1,1],[1,-1,1],[1,1,1],[-1,1,1]], dtype=float)
        size = np.array([0.02, 0.04, 0.06])
        center = np.array([0.1, -0.2, 0.05])
        points = points * size / 2 + center
        faces = np.array([[0,3,2,1],[4,5,6,7],[0,1,5,4],[1,2,6,5],[2,3,7,6],[3,0,4,7]])
        props = mesh_mass_properties(MeshData(points, np.full(6, 4), faces.ravel()))
        mass = np.prod(size) * 950
        expected = np.diag(mass / 12 * (np.sum(size**2) - size**2))
        self.assertAlmostEqual(props.mass, mass, places=12)
        np.testing.assert_allclose(props.center, center, atol=1e-12)
        np.testing.assert_allclose(props.inertia, expected, atol=1e-14)

    def test_profile_sampling_and_invalid_configuration(self):
        self.assertEqual(len(d4_profiles()), 199)
        a = [asdict(sample_shape(np.random.default_rng(seed))) for seed in range(50)]
        b = [asdict(sample_shape(np.random.default_rng(seed))) for seed in range(50)]
        self.assertEqual(a, b)
        self.assertGreater(len({shape["profile_id"] for shape in a}), 30)
        self.assertEqual(sample_shape(np.random.default_rng(1), "procedural").source, "procedural")
        with self.assertRaises(ValueError):
            sample_shape(np.random.default_rng(1), "unknown")
        for density in (0, -950, float("nan")):
            with self.assertRaises(ValueError):
                FarmConfig(fruit_density=density)

    def test_growth_mass_volume_and_inertia_scaling(self):
        for source in ("d4", "procedural"):
            for fert in (0.5, 0.9):
                shapes = [_fruit_shape(np.random.default_rng(17), flower(s, fert), GrowthConfig(), source)
                          for s in (0.35, 0.65, 1.0)]
                final = fruit_mass_properties(shapes[-1])
                for shape, size in zip(shapes, (0.35, 0.65, 1.0)):
                    props = fruit_mass_properties(shape)
                    self.assertAlmostEqual(props.mass, 0.020 * size**3, places=12)
                    self.assertEqual(shape.profile_id, shapes[-1].profile_id)
                    self.assertAlmostEqual(shape.radius / shapes[-1].radius, size)
                    self.assertAlmostEqual(shape.length / shapes[-1].length, size)
                    np.testing.assert_allclose(props.center, final.center * size, rtol=1e-10, atol=1e-14)
                    np.testing.assert_allclose(props.inertia, final.inertia * size**5, rtol=1e-10, atol=1e-16)
                    direct = mesh_mass_properties(make_fruit_mesh(shape, 0, *PHYSICAL_RES, achenes=False))
                    # float32 정점 두 번의 축척으로 생기는, 0 부근 비대각 성분의 오차도 고려한다.
                    np.testing.assert_allclose(direct.inertia, props.inertia, rtol=3e-6,
                                               atol=np.trace(props.inertia) * 1e-7)
                    self.assertAlmostEqual(direct.mass / props.mass, 1.0, places=6)
                    self.assertAlmostEqual(shape.achene_density * shape.radius * shape.length,
                                           shapes[-1].achene_density * shapes[-1].radius * shapes[-1].length)
        low = _fruit_shape(np.random.default_rng(3), flower(), GrowthConfig(), density=800)
        high = _fruit_shape(np.random.default_rng(3), flower(), GrowthConfig(), density=1100)
        self.assertAlmostEqual(low.radius / high.radius, (1100 / 800)**(1/3))
        self.assertAlmostEqual(fruit_mass_properties(low, 800).mass, 0.020)
        self.assertAlmostEqual(fruit_mass_properties(high, 1100).mass, 0.020)

    def test_all_profiles_have_valid_colliders_and_conservative_bounds(self):
        for profile in d4_profiles():
            shape = FruitShape(radius=.015, length=.03 * profile["aspect"],
                               p=profile["p"], q=profile["q"], lobe_amp=0)
            collider = make_fruit_collision_mesh(shape)
            self.assertLessEqual(len(collider.points), 255)
            self.assertTrue(closed(collider))
            self.assertTrue(np.isfinite(collider.points).all())
            self.assertGreater(mesh_mass_properties(collider).volume, 0)
            props = fruit_mass_properties(shape)
            self.assertTrue((np.linalg.eigvalsh(props.inertia) > 0).all())
            high = make_fruit_mesh(shape, 0.9, 48, 64, achenes=False)
            center = np.array([0, 0, -shape.length / 2])
            self.assertLessEqual(np.linalg.norm(high.points - center, axis=1).max(), fruit_bound_radius(shape))

    def test_same_flowers_keep_shapes_across_growth_days(self):
        def snapshot(day):
            plants = generate_bed(FarmConfig(n_rows=1, row_length=1.0, seed=4, day=day, fruit_mode="growth"), 0)
            return {(p.line, round(float(p.crown[0]), 6), b.truss_index, b.flower_path): b
                    for p in plants for b in p.berries}
        earlier, later = snapshot(60), snapshot(65)
        common = earlier.keys() & later.keys()
        self.assertGreater(len(common), 5)
        for key in common:
            a, b = earlier[key], later[key]
            self.assertEqual(a.shape.profile_id, b.shape.profile_id)
            self.assertEqual((a.shape.p, a.shape.q), (b.shape.p, b.shape.q))
            self.assertGreaterEqual(b.shape.radius, a.shape.radius)
            self.assertGreaterEqual(fruit_mass_properties(b.shape).mass, fruit_mass_properties(a.shape).mass)

    def test_usd_mass_frame_and_detail_independent_colliders(self):
        try:
            from pxr import Gf, Usd, UsdGeom, UsdPhysics
        except ImportError:
            self.skipTest("usd-core/Isaac Sim Python required")
        from build_scene import _materials, build_berry
        previous = {}
        for size in (0.35, 1.0):
            for detail in ("low", "high"):
                shape = _fruit_shape(np.random.default_rng(4), flower(size, 0.7), GrowthConfig())
                spec = BerrySpec(id=0, row=0, plant=0, side=1, truss=0, order=1,
                                 cut_point=[1, 2, 3], calyx_point=[1, 2, 2.985], direction=[0, 0, -1],
                                 stem_len=.05, cut_offset=.015, ripeness=.9, shape=shape, size_frac=size,
                                 final_mass_g=20)
                stage = Usd.Stage.CreateInMemory()
                data = build_berry(stage, spec, _materials(stage, "/Row_00"), np.random.default_rng(0),
                                   True, "/Row_00", "/Row_00", detail)
                rigid = stage.GetPrimAtPath(data["fruit_prim"])
                mass = UsdPhysics.MassAPI(rigid)
                expected = fruit_mass_properties(shape)
                self.assertAlmostEqual(mass.GetMassAttr().Get(), .020 * size**3, places=9)
                self.assertEqual(mass.GetDensityAttr().Get(), 950)
                center = expected.center + [0, 0, -.016]
                np.testing.assert_allclose(mass.GetCenterOfMassAttr().Get(), center, atol=2e-9)
                quat = mass.GetPrincipalAxesAttr().Get()
                rotation = Gf.Rotation(Gf.Quatd(quat))
                matrix = np.array([rotation.TransformDir(Gf.Vec3d(*axis)) for axis in np.eye(3)]).T
                reconstructed = matrix @ np.diag(mass.GetDiagonalInertiaAttr().Get()) @ matrix.T
                np.testing.assert_allclose(reconstructed, expected.inertia, rtol=3e-6, atol=1e-14)
                world_center = UsdGeom.XformCache().GetLocalToWorldTransform(rigid).Transform(Gf.Vec3d(*center))
                np.testing.assert_allclose(world_center, np.array([1, 2, 3]) + center, atol=1e-8)
                collider = stage.GetPrimAtPath(data["collider_prim"])
                self.assertTrue(collider.HasAPI(UsdPhysics.CollisionAPI))
                self.assertFalse(stage.GetPrimAtPath(data["fruit_prim"] + "/Body").HasAPI(UsdPhysics.CollisionAPI))
                self.assertEqual(UsdPhysics.MeshCollisionAPI(collider).GetApproximationAttr().Get(), "convexHull")
                self.assertEqual(collider.GetAttribute("physxConvexHullCollision:hullVertexLimit").Get(), 64)
                offset = collider.GetAttribute("physxCollision:contactOffset").Get()
                self.assertGreater(offset, 0)
                self.assertLessEqual(offset, .0005 + 1e-9)
                self.assertEqual(collider.GetAttribute("physxCollision:restOffset").Get(), 0)
                points = np.array(UsdGeom.Mesh(collider).GetPointsAttr().Get())
                if size in previous:
                    np.testing.assert_array_equal(points, previous[size])
                previous[size] = points
                with tempfile.TemporaryDirectory() as directory:
                    path = str(Path(directory) / "fruit.usda")
                    stage.Export(path)
                    loaded = Usd.Stage.Open(path)
                    self.assertTrue(loaded.GetPrimAtPath(data["collider_prim"]).HasAPI(UsdPhysics.CollisionAPI))
                    self.assertAlmostEqual(UsdPhysics.MassAPI(loaded.GetPrimAtPath(data["fruit_prim"])).GetMassAttr().Get(), .020 * size**3, places=9)
        np.testing.assert_allclose(previous[.35] - [0, 0, -.016],
                                   (previous[1.0] - [0, 0, -.016]) * .35, atol=2e-9)

    def test_tilted_body_uses_actual_calyx_distance_for_mass_frame(self):
        try:
            from pxr import Gf, Usd, UsdGeom, UsdPhysics
        except ImportError:
            self.skipTest("usd-core/Isaac Sim Python required")
        from build_scene import _materials, build_berry
        direction = np.array([.3, -.2, -1.0])
        direction /= np.linalg.norm(direction)
        cut = np.array([.5, -.7, 1.0])
        calyx = cut + direction * .009  # 과경 호 길이 .015 m 와 다른 직선 거리
        shape = _fruit_shape(np.random.default_rng(5), flower(), GrowthConfig())
        spec = BerrySpec(id=0, row=0, plant=0, side=1, truss=0, order=1,
                         cut_point=cut.tolist(), calyx_point=calyx.tolist(), direction=direction.tolist(),
                         stem_len=.05, cut_offset=.015, ripeness=.9, shape=shape)
        stage = Usd.Stage.CreateInMemory()
        data = build_berry(stage, spec, _materials(stage, "/Row_00"), np.random.default_rng(0),
                           True, "/Row_00", "/Row_00")
        rigid = stage.GetPrimAtPath(data["fruit_prim"])
        center = UsdPhysics.MassAPI(rigid).GetCenterOfMassAttr().Get()
        world_center = UsdGeom.XformCache().GetLocalToWorldTransform(rigid).Transform(Gf.Vec3d(center))
        rotation = Gf.Rotation(Gf.Vec3d(0, 0, -1), Gf.Vec3d(*direction))
        expected = calyx + direction * .001 + np.array(rotation.TransformDir(Gf.Vec3d(*fruit_mass_properties(shape).center)))
        np.testing.assert_allclose(world_center, expected, atol=5e-9)


if __name__ == "__main__":
    unittest.main(verbosity=2)
