from __future__ import annotations

import json
from pathlib import Path
import subprocess
import sys

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
import upload_slam_maps  # noqa: E402


def _make_bundle(
    runtime_root: Path,
    name: str,
    *,
    consistency_ok: bool | None = True,
    with_manifest: bool = True,
    extra_text: str = "v1",
) -> Path:
    bundle = runtime_root / "maps" / "indoor" / name
    (bundle / "navigation").mkdir(parents=True, exist_ok=True)
    (bundle / "localization" / "patches").mkdir(parents=True, exist_ok=True)
    (bundle / "calibration").mkdir(parents=True, exist_ok=True)

    (bundle / "navigation" / "map.yaml").write_text("image: map.pgm\n", encoding="utf-8")
    (bundle / "localization" / "map_localization.pcd").write_text(extra_text, encoding="utf-8")
    (bundle / "localization" / "patches" / "0.pcd").write_text(extra_text, encoding="utf-8")
    (bundle / "calibration" / "map_3d_to_map_2d.yaml").write_text("accepted: true\n", encoding="utf-8")

    if with_manifest:
        manifest = {
            "schema_version": 1,
            "map_id": name,
            "created_at": "2026-12-09T08:00:00+00:00",
            "consistency_ok": consistency_ok,
            "calibration": {"accepted": bool(consistency_ok)},
        }
        (bundle / "manifest.yaml").write_text(yaml.safe_dump(manifest), encoding="utf-8")

    return bundle


def test_discover_bundles_and_manifest_parsing(tmp_path):
    _make_bundle(tmp_path, "alpha_map", consistency_ok=True)
    _make_bundle(tmp_path, "beta_map", consistency_ok=False)
    _make_bundle(tmp_path, "gamma_map", with_manifest=False)
    (tmp_path / "maps" / "indoor" / ".hidden").mkdir(parents=True)

    bundles = upload_slam_maps.discover_bundles(tmp_path / "maps" / "indoor")

    assert [b.name for b in bundles] == ["alpha_map", "beta_map", "gamma_map"]
    assert bundles[0].has_manifest is True and bundles[0].consistency_ok is True
    assert bundles[1].has_manifest is True and bundles[1].consistency_ok is False
    assert bundles[2].has_manifest is False and bundles[2].consistency_ok is None
    assert all(b.file_count == 5 if b.has_manifest else b.file_count == 4 for b in bundles)


def test_fingerprint_ignores_temp_files_and_detects_edits(tmp_path):
    bundle = _make_bundle(tmp_path, "floor_4", extra_text="initial")
    fp1, count1, _ = upload_slam_maps.compute_bundle_fingerprint(bundle)

    (bundle / "manifest.yaml.tmp").write_text("ignore me", encoding="utf-8")
    (bundle / ".DS_Store").write_text("ignore me", encoding="utf-8")
    fp2, count2, _ = upload_slam_maps.compute_bundle_fingerprint(bundle)
    assert fp2 == fp1
    assert count2 == count1

    (bundle / "localization" / "map_localization.pcd").write_text("modified-cloud", encoding="utf-8")
    fp3, _, _ = upload_slam_maps.compute_bundle_fingerprint(bundle)
    assert fp3 != fp1


def test_incremental_push_state_and_repo_isolation(tmp_path, monkeypatch, capsys):
    bundle = _make_bundle(tmp_path, "survey_01", consistency_ok=True)
    recorded_cmds: list[tuple[list[str], Path | None]] = []

    def fake_run(cmd, **kwargs):
        recorded_cmds.append((cmd, kwargs.get("cwd")))
        return subprocess.CompletedProcess(cmd, 0, stdout="ok", stderr="")

    monkeypatch.setattr(upload_slam_maps, "resolve_hf_binary", lambda: "/usr/local/bin/hf")
    monkeypatch.setattr(upload_slam_maps, "check_hf_auth", lambda *_a: (True, "frogcar"))
    monkeypatch.setattr(upload_slam_maps.subprocess, "run", fake_run)

    # First push uploads
    rc = upload_slam_maps.main(["push", "--runtime-root", str(tmp_path)])
    assert rc == 0
    assert len(recorded_cmds) == 1
    cmd, cwd = recorded_cmds[0]
    assert cwd == (tmp_path / "maps" / "indoor").resolve()
    assert cmd[:6] == [
        "/usr/local/bin/hf",
        "upload",
        "frogcar/slam-data",
        "survey_01",
        "survey_01",
        "--repo-type=dataset",
    ]
    state_path = tmp_path / "maps" / ".hf_upload_state.json"
    assert state_path.is_file()
    assert not (tmp_path / "maps" / "indoor" / ".hf_upload_state.json").exists()

    # Second push is up-to-date
    recorded_cmds.clear()
    rc2 = upload_slam_maps.main(["push", "--runtime-root", str(tmp_path)])
    assert rc2 == 0
    assert recorded_cmds == []
    assert "Everything up-to-date." in capsys.readouterr().out

    # Different repo-id still treats it as new
    rc_other = upload_slam_maps.main(
        ["push", "--runtime-root", str(tmp_path), "--repo-id", "frogcar/other-slam"]
    )
    assert rc_other == 0
    assert len(recorded_cmds) == 1

    # Editing a file marks original repo as modified
    recorded_cmds.clear()
    (bundle / "destinations.yaml").write_text("destinations: {}\n", encoding="utf-8")
    rc3 = upload_slam_maps.main(["push", "--runtime-root", str(tmp_path)])
    assert rc3 == 0
    assert len(recorded_cmds) == 1

    # --force uploads even when up-to-date
    recorded_cmds.clear()
    rc4 = upload_slam_maps.main(["push", "--runtime-root", str(tmp_path), "--force"])
    assert rc4 == 0
    assert len(recorded_cmds) == 1

    state_data = json.loads(state_path.read_text(encoding="utf-8"))
    assert "frogcar/slam-data" in state_data["repos"]
    assert "frogcar/other-slam" in state_data["repos"]


def test_full_dir_command_and_partial_failure_resumability(tmp_path, monkeypatch):
    _make_bundle(tmp_path, "map_a", consistency_ok=True)
    _make_bundle(tmp_path, "map_b", consistency_ok=True)
    calls: list[tuple[list[str], Path | None]] = []

    def fail_on_second(cmd, **kwargs):
        calls.append((cmd, kwargs.get("cwd")))
        if len(calls) == 2:
            return subprocess.CompletedProcess(cmd, 1, stdout="", stderr="network error")
        return subprocess.CompletedProcess(cmd, 0, stdout="", stderr="")

    monkeypatch.setattr(upload_slam_maps, "resolve_hf_binary", lambda: "/usr/local/bin/hf")
    monkeypatch.setattr(upload_slam_maps, "check_hf_auth", lambda *_a: (True, "frogcar"))
    monkeypatch.setattr(upload_slam_maps.subprocess, "run", fail_on_second)

    rc = upload_slam_maps.main(["push", "--runtime-root", str(tmp_path)])
    assert rc == 1
    assert len(calls) == 2

    state = upload_slam_maps.load_upload_state(tmp_path / "maps" / ".hf_upload_state.json")
    repo_state = state["repos"]["frogcar/slam-data"]
    assert "map_a" in repo_state
    assert "map_b" not in repo_state

    # Now test --full-dir uses `hf upload frogcar/slam-data . --repo-type=dataset`
    full_calls: list[tuple[list[str], Path | None]] = []

    def ok_run(cmd, **kwargs):
        full_calls.append((cmd, kwargs.get("cwd")))
        return subprocess.CompletedProcess(cmd, 0, stdout="", stderr="")

    monkeypatch.setattr(upload_slam_maps.subprocess, "run", ok_run)
    rc_full = upload_slam_maps.main(
        ["push", "--runtime-root", str(tmp_path), "--full-dir", "--message", "Batch sync"]
    )
    assert rc_full == 0
    assert len(full_calls) == 1
    cmd, cwd = full_calls[0]
    assert cwd == (tmp_path / "maps" / "indoor").resolve()
    assert cmd == [
        "/usr/local/bin/hf",
        "upload",
        "frogcar/slam-data",
        ".",
        "--repo-type=dataset",
        "--exclude",
        "*.tmp",
        "--commit-message",
        "Batch sync",
    ]


def test_valid_only_vs_default_warning(tmp_path, monkeypatch, capsys):
    _make_bundle(tmp_path, "bad_map", consistency_ok=False)
    _make_bundle(tmp_path, "good_map", consistency_ok=True)
    uploaded: list[str] = []

    def fake_run(cmd, **_kwargs):
        uploaded.append(cmd[3])
        return subprocess.CompletedProcess(cmd, 0)

    monkeypatch.setattr(upload_slam_maps, "resolve_hf_binary", lambda: "/usr/local/bin/hf")
    monkeypatch.setattr(upload_slam_maps, "check_hf_auth", lambda *_a: (True, "frogcar"))
    monkeypatch.setattr(upload_slam_maps.subprocess, "run", fake_run)

    # --valid-only skips bad_map
    rc = upload_slam_maps.main(["push", "--runtime-root", str(tmp_path), "--valid-only"])
    assert rc == 0
    assert uploaded == ["good_map"]

    # Default mode warns and still uploads bad_map
    uploaded.clear()
    rc2 = upload_slam_maps.main(["push", "--runtime-root", str(tmp_path), "--map", "bad_map"])
    assert rc2 == 0
    assert uploaded == ["bad_map"]
    assert "consistency_ok=false" in capsys.readouterr().err


def test_dry_run_does_not_call_subprocess_or_write_state(tmp_path, monkeypatch, capsys):
    _make_bundle(tmp_path, "dry_map", consistency_ok=True)

    def forbid_run(*_args, **_kwargs):
        raise AssertionError("subprocess.run must not be called in --dry-run")

    monkeypatch.setattr(upload_slam_maps, "resolve_hf_binary", lambda: None)
    monkeypatch.setattr(upload_slam_maps.subprocess, "run", forbid_run)

    rc = upload_slam_maps.main(["push", "--runtime-root", str(tmp_path), "--dry-run"])
    assert rc == 0
    out = capsys.readouterr().out
    assert "[dry-run]" in out
    assert "hf upload frogcar/slam-data dry_map dry_map --repo-type=dataset" in out
    assert not (tmp_path / "maps" / ".hf_upload_state.json").exists()


def test_pull_commands(tmp_path, monkeypatch):
    calls: list[list[str]] = []

    def fake_run(cmd, **_kwargs):
        calls.append(cmd)
        return subprocess.CompletedProcess(cmd, 0)

    monkeypatch.setattr(upload_slam_maps, "resolve_hf_binary", lambda: "/usr/local/bin/hf")
    monkeypatch.setattr(upload_slam_maps, "check_hf_auth", lambda *_a: (True, "frogcar"))
    monkeypatch.setattr(upload_slam_maps.subprocess, "run", fake_run)

    rc_all = upload_slam_maps.main(["pull", "--runtime-root", str(tmp_path)])
    assert rc_all == 0
    assert calls[0] == [
        "/usr/local/bin/hf",
        "download",
        "frogcar/slam-data",
        "--repo-type=dataset",
        "--local-dir",
        str((tmp_path / "maps" / "indoor").resolve()),
    ]

    rc_one = upload_slam_maps.main(["pull", "--runtime-root", str(tmp_path), "--map", "floor_4"])
    assert rc_one == 0
    assert calls[1] == [
        "/usr/local/bin/hf",
        "download",
        "frogcar/slam-data",
        "--repo-type=dataset",
        "--include",
        "floor_4/**",
        "--local-dir",
        str((tmp_path / "maps" / "indoor").resolve()),
    ]


def test_preflight_errors_missing_hf_and_unauthenticated(tmp_path, monkeypatch, capsys):
    _make_bundle(tmp_path, "floor_4", consistency_ok=True)

    monkeypatch.setattr(upload_slam_maps, "resolve_hf_binary", lambda: None)
    rc_missing = upload_slam_maps.main(["push", "--runtime-root", str(tmp_path)])
    assert rc_missing == 1
    assert "not found" in capsys.readouterr().err

    monkeypatch.setattr(upload_slam_maps, "resolve_hf_binary", lambda: "/usr/local/bin/hf")
    monkeypatch.setattr(upload_slam_maps, "check_hf_auth", lambda *_a: (False, "Not logged in"))
    rc_auth = upload_slam_maps.main(["push", "--runtime-root", str(tmp_path)])
    assert rc_auth == 1
    assert "not logged in" in capsys.readouterr().err


def test_makefile_contains_maps_targets():
    makefile_path = Path(__file__).resolve().parent.parent / "Makefile"
    text = makefile_path.read_text(encoding="utf-8")

    assert "maps-status" in text
    assert "maps-push" in text
    assert "maps-pull" in text
    assert "scripts/upload_slam_maps.py status" in text
    assert "scripts/upload_slam_maps.py push" in text
    assert "scripts/upload_slam_maps.py pull" in text
    for target in ("maps-status:", "maps-push:", "maps-pull:"):
        idx = text.index(target)
        after = text[idx:].splitlines()[1]
        assert after.startswith("\t"), f"Recipe for {target} must be tab-indented"
