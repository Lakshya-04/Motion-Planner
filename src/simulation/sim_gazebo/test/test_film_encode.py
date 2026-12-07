"""film_encode.py without ffmpeg or ROS: the gif fallback plan and the missing-input exits."""
import importlib.util
import json
import pathlib

spec = importlib.util.spec_from_file_location(
    'film_encode', pathlib.Path(__file__).resolve().parents[1] / 'scripts' / 'film_encode.py')
fe = importlib.util.module_from_spec(spec)
spec.loader.exec_module(fe)


def test_gif_plan_starts_with_request_and_shrinks():
    plan = fe.gif_plan(6, 560, 96)
    assert plan[0] == (6, 560, 96)
    assert len(plan) == len(set(plan))
    assert plan[-1][1] < 560 and plan[-1][0] < 6


def test_no_frames_exits_2(tmp_path, monkeypatch):
    monkeypatch.setattr(fe.shutil, 'which', lambda _: '/usr/bin/ffmpeg')
    (tmp_path / 'f.json').write_text(json.dumps({'frames_dir': 'f.frames', 'every_sim_s': 2, 'frames': []}))
    assert fe.main([str(tmp_path / 'f.json'), '--out', str(tmp_path / 'o.mp4')]) == 2


def test_no_ffmpeg_exits_2(tmp_path, monkeypatch):
    monkeypatch.setattr(fe.shutil, 'which', lambda _: None)
    assert fe.main([str(tmp_path / 'f.json'), '--out', 'o.mp4']) == 2
