"""检查场景资源与路径兼容性。"""

from pathlib import Path

import record_truth
from scene_loader import load_scene


ROOT = Path(__file__).resolve().parents[1]


def test_load_model_from_another_directory(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    model = load_scene(ROOT / "model.xml")
    assert model.nmesh == 51
    assert model.camera("dart_fpv").id >= 0
    assert Path.cwd() == tmp_path


def test_recorder_stays_inside_project(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    assert record_truth.OUT == ROOT / "var" / "truth"


def test_scene_with_unicode_directory_and_relative_mesh(tmp_path):
    folder = tmp_path / "仿真 scene"
    mesh = folder / "meshes" / "objects" / "simple.obj"
    mesh.parent.mkdir(parents=True)
    mesh.write_text(
        "v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\nf 1 3 2\nf 1 2 4\nf 2 3 4\nf 3 1 4\n",
        encoding="ascii",
    )
    scene = folder / "model.xml"
    scene.write_text(
        '<mujoco><compiler meshdir="meshes"/>'
        '<asset><mesh name="test" file="objects/simple.obj"/></asset>'
        '<worldbody><geom type="mesh" mesh="test"/></worldbody></mujoco>',
        encoding="utf-8",
    )
    assert load_scene(scene).nmesh == 1
