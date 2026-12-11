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


def test_delete_local_map_with_yes_and_state_cleanup(tmp_path):
    bad_bundle = _make_bundle(tmp_path, "bad_survey", consistency_ok=False)
    keep_bundle = _make_bundle(tmp_path, "good_survey", consistency_ok=True)
    state_path = tmp_path / "maps" / ".hf_upload_state.json"
    upload_slam_maps.save_upload_state(
        state_path,
        {
            "schema_version": 1,
            "repos": {
                "frogcar/slam-data": {
                    "bad_survey": {"fingerprint": "fp-bad"},
                    "good_survey": {"fingerprint": "fp-good"},
                }
            },
        },
    )

    rc = upload_slam_maps.main(
        ["delete", "--runtime-root", str(tmp_path), "--map", "bad_survey", "--yes"]
    )
    assert rc == 0
    assert not bad_bundle.exists()
    assert keep_bundle.is_dir()

    state = upload_slam_maps.load_upload_state(state_path)
    repo_state = state["repos"]["frogcar/slam-data"]
    assert "bad_survey" not in repo_state
    assert "good_survey" in repo_state

    # Positional map argument form also works
    rc_pos = upload_slam_maps.main(
        ["delete", "good_survey", "--runtime-root", str(tmp_path), "--yes"]
    )
    assert rc_pos == 0
    assert not keep_bundle.exists()
    state_after = upload_slam_maps.load_upload_state(state_path)
    assert state_after["repos"]["frogcar/slam-data"] == {}


def test_delete_interactive_confirmation(tmp_path, monkeypatch):
    bundle = _make_bundle(tmp_path, "survey_temp", consistency_ok=True)

    monkeypatch.setattr("builtins.input", lambda _prompt: "n")
    rc_abort = upload_slam_maps.main(
        ["delete", "--runtime-root", str(tmp_path), "--map", "survey_temp"]
    )
    assert rc_abort == 0
    assert bundle.is_dir()

    monkeypatch.setattr("builtins.input", lambda _prompt: "y")
    rc_confirm = upload_slam_maps.main(
        ["delete", "--runtime-root", str(tmp_path), "--map", "survey_temp"]
    )
    assert rc_confirm == 0
    assert not bundle.exists()


def test_delete_dry_run_preserves_files_and_state(tmp_path, capsys):
    bundle = _make_bundle(tmp_path, "survey_keep", consistency_ok=True)
    state_path = tmp_path / "maps" / ".hf_upload_state.json"
    upload_slam_maps.save_upload_state(
        state_path,
        {
            "schema_version": 1,
            "repos": {"frogcar/slam-data": {"survey_keep": {"fingerprint": "fp-keep"}}},
        },
    )

    rc = upload_slam_maps.main(
        ["delete", "--runtime-root", str(tmp_path), "--map", "survey_keep", "--dry-run", "--remote"]
    )
    assert rc == 0
    out = capsys.readouterr().out
    assert "[dry-run] Would delete local directory:" in out
    assert "[dry-run] Would delete remote folder 'survey_keep/'" in out
    assert bundle.is_dir()
    state = upload_slam_maps.load_upload_state(state_path)
    assert "survey_keep" in state["repos"]["frogcar/slam-data"]


def test_delete_validation_and_missing_map(tmp_path, capsys):
    _make_bundle(tmp_path, "existing_map", consistency_ok=True)

    rc_no_name = upload_slam_maps.main(["delete", "--runtime-root", str(tmp_path)])
    assert rc_no_name == 2
    captured = capsys.readouterr()
    assert "existing_map" in captured.out
    assert "Usage:" in captured.err

    rc_missing = upload_slam_maps.main(
        ["delete", "--runtime-root", str(tmp_path), "--map", "does_not_exist", "--yes"]
    )
    assert rc_missing == 2
    assert "not found" in capsys.readouterr().err

    for bad_name in ("../maps", "a/b"):
        rc_bad = upload_slam_maps.main(
            ["delete", "--runtime-root", str(tmp_path), "--map", bad_name, "--yes"]
        )
        assert rc_bad == 2
        assert "Invalid map name" in capsys.readouterr().err


def test_delete_remote_success_failure_and_remote_only(tmp_path, monkeypatch):
    bundle = _make_bundle(tmp_path, "survey_remote", consistency_ok=True)
    state_path = tmp_path / "maps" / ".hf_upload_state.json"
    upload_slam_maps.save_upload_state(
        state_path,
        {
            "schema_version": 1,
            "repos": {"frogcar/slam-data": {"survey_remote": {"fingerprint": "fp-r"}}},
        },
    )

    monkeypatch.setattr(upload_slam_maps, "resolve_hf_binary", lambda: "/usr/local/bin/hf")
    monkeypatch.setattr(upload_slam_maps, "check_hf_auth", lambda *_a: (True, "frogcar"))

    # Remote failure preserves local directory and state
    monkeypatch.setattr(
        upload_slam_maps, "delete_remote_bundle", lambda *_a: (False, "500 Server Error")
    )
    rc_fail = upload_slam_maps.main(
        ["delete", "--runtime-root", str(tmp_path), "--map", "survey_remote", "--remote", "--yes"]
    )
    assert rc_fail == 1
    assert bundle.is_dir()
    assert "survey_remote" in upload_slam_maps.load_upload_state(state_path)["repos"]["frogcar/slam-data"]

    # Remote success deletes both remote and local, plus clears state
    remote_calls: list[tuple[str, str, str]] = []

    def fake_delete_remote(repo_id, map_name, commit_msg, _env):
        remote_calls.append((repo_id, map_name, commit_msg))
        return True, "deleted"

    monkeypatch.setattr(upload_slam_maps, "delete_remote_bundle", fake_delete_remote)
    rc_ok = upload_slam_maps.main(
        [
            "delete",
            "--runtime-root",
            str(tmp_path),
            "--map",
            "survey_remote",
            "--remote",
            "--message",
            "Remove bad survey",
            "--yes",
        ]
    )
    assert rc_ok == 0
    assert remote_calls == [("frogcar/slam-data", "survey_remote", "Remove bad survey")]
    assert not bundle.exists()
    assert "survey_remote" not in upload_slam_maps.load_upload_state(state_path)["repos"]["frogcar/slam-data"]

    # Remote-only delete when local directory does not exist
    remote_calls.clear()
    rc_remote_only = upload_slam_maps.main(
        ["delete", "--runtime-root", str(tmp_path), "--map", "only_on_hf", "--remote", "--yes"]
    )
    assert rc_remote_only == 0
    assert remote_calls == [("frogcar/slam-data", "only_on_hf", "Delete SLAM map bundle: only_on_hf")]


def test_rename_local_updates_directory_metadata_and_state(tmp_path):
    old_name = "survey_20261211_100000"
    bundle = _make_bundle(tmp_path, old_name, consistency_ok=True)
    manifest_path = bundle / "manifest.yaml"
    manifest = yaml.safe_load(manifest_path.read_text(encoding="utf-8"))
    manifest["map_name"] = old_name
    manifest["processing_outputs"] = {
        "descriptor_index": {
            "candidate_count": 10,
            "file": str((bundle / "localization" / "descriptor_index" / "scan_context.yaml").resolve()),
        }
    }
    manifest_path.write_text(yaml.safe_dump(manifest, sort_keys=False), encoding="utf-8")
    (bundle / "destinations.yaml").write_text(
        yaml.safe_dump({"schema_version": 1, "map_id": old_name, "destinations": {"a": {}}}),
        encoding="utf-8",
    )
    (bundle / "regions.yaml").write_text(
        yaml.safe_dump({"schema_version": 1, "map_id": old_name, "regions": {"r": {}}}),
        encoding="utf-8",
    )

    state_path = tmp_path / "maps" / ".hf_upload_state.json"
    upload_slam_maps.save_upload_state(
        state_path,
        {
            "schema_version": 1,
            "repos": {"frogcar/slam-data": {old_name: {"fingerprint": "fp-old"}}},
        },
    )

    rc = upload_slam_maps.main(
        ["rename", "--runtime-root", str(tmp_path), "--old", old_name, "--new", "floor_4"]
    )
    assert rc == 0
    assert not bundle.exists()

    new_bundle = tmp_path / "maps" / "indoor" / "floor_4"
    assert new_bundle.is_dir()

    updated_manifest = yaml.safe_load((new_bundle / "manifest.yaml").read_text(encoding="utf-8"))
    assert updated_manifest["map_id"] == "floor_4"
    assert updated_manifest["map_name"] == "floor_4"
    assert updated_manifest["processing_outputs"]["descriptor_index"]["file"] == str(
        (new_bundle / "localization" / "descriptor_index" / "scan_context.yaml").resolve()
    )
    assert yaml.safe_load((new_bundle / "destinations.yaml").read_text(encoding="utf-8"))["map_id"] == "floor_4"
    assert yaml.safe_load((new_bundle / "regions.yaml").read_text(encoding="utf-8"))["map_id"] == "floor_4"

    state = upload_slam_maps.load_upload_state(state_path)
    assert old_name not in state["repos"]["frogcar/slam-data"]

    # Positional argument form also works
    rc_pos = upload_slam_maps.main(
        ["rename", "floor_4", "floor_4_west", "--runtime-root", str(tmp_path)]
    )
    assert rc_pos == 0
    assert not new_bundle.exists()
    west_bundle = tmp_path / "maps" / "indoor" / "floor_4_west"
    assert west_bundle.is_dir()
    assert yaml.safe_load((west_bundle / "manifest.yaml").read_text(encoding="utf-8"))["map_id"] == "floor_4_west"


def test_rename_dry_run_preserves_everything(tmp_path, capsys):
    bundle = _make_bundle(tmp_path, "survey_orig", consistency_ok=True)
    state_path = tmp_path / "maps" / ".hf_upload_state.json"
    upload_slam_maps.save_upload_state(
        state_path,
        {
            "schema_version": 1,
            "repos": {"frogcar/slam-data": {"survey_orig": {"fingerprint": "fp-orig"}}},
        },
    )

    rc = upload_slam_maps.main(
        [
            "rename",
            "--runtime-root",
            str(tmp_path),
            "--old",
            "survey_orig",
            "--new",
            "lobby_main",
            "--dry-run",
            "--remote",
        ]
    )
    assert rc == 0
    out = capsys.readouterr().out
    assert "[dry-run] Would rename local directory:" in out
    assert "[dry-run] Would update map_id/map_name in: manifest.yaml" in out
    assert "[dry-run] Would upload 'lobby_main/' to 'frogcar/slam-data' and delete 'survey_orig/'" in out
    assert bundle.is_dir()
    assert not (tmp_path / "maps" / "indoor" / "lobby_main").exists()
    assert yaml.safe_load((bundle / "manifest.yaml").read_text(encoding="utf-8"))["map_id"] == "survey_orig"
    assert "survey_orig" in upload_slam_maps.load_upload_state(state_path)["repos"]["frogcar/slam-data"]


def test_rename_validation_errors(tmp_path, capsys):
    _make_bundle(tmp_path, "map_a", consistency_ok=True)
    _make_bundle(tmp_path, "map_b", consistency_ok=True)

    # Missing arguments
    rc_missing_args = upload_slam_maps.main(["rename", "--runtime-root", str(tmp_path)])
    assert rc_missing_args == 2
    assert "Usage:" in capsys.readouterr().err

    # Invalid new names (use --new=... so leading '-' is passed as a value rather than an argparse flag)
    for bad_new in ("bad name", "../evil", "-leading", ".leading"):
        rc_bad = upload_slam_maps.main(
            ["rename", "--runtime-root", str(tmp_path), "--old", "map_a", f"--new={bad_new}"]
        )
        assert rc_bad == 2
        assert "Invalid new map name" in capsys.readouterr().err

    # Identical names
    rc_same = upload_slam_maps.main(
        ["rename", "--runtime-root", str(tmp_path), "--old", "map_a", "--new", "map_a"]
    )
    assert rc_same == 2
    assert "identical" in capsys.readouterr().err

    # Missing source
    rc_no_src = upload_slam_maps.main(
        ["rename", "--runtime-root", str(tmp_path), "--old", "missing_map", "--new", "map_c"]
    )
    assert rc_no_src == 2
    assert "not found" in capsys.readouterr().err

    # Colliding destination
    rc_exists = upload_slam_maps.main(
        ["rename", "--runtime-root", str(tmp_path), "--old", "map_a", "--new", "map_b"]
    )
    assert rc_exists == 2
    assert "already exists" in capsys.readouterr().err


def test_rename_remote_success_and_error_paths(tmp_path, monkeypatch):
    state_path = tmp_path / "maps" / ".hf_upload_state.json"

    # 1. Auth failure aborts BEFORE touching local directory
    bundle_auth = _make_bundle(tmp_path, "auth_fail_map", consistency_ok=True)
    monkeypatch.setattr(upload_slam_maps, "resolve_hf_binary", lambda: "/usr/local/bin/hf")
    monkeypatch.setattr(upload_slam_maps, "check_hf_auth", lambda *_a: (False, "Not logged in"))
    rc_auth = upload_slam_maps.main(
        ["rename", "--runtime-root", str(tmp_path), "--old", "auth_fail_map", "--new", "new_auth", "--remote"]
    )
    assert rc_auth == 1
    assert bundle_auth.is_dir()
    assert not (tmp_path / "maps" / "indoor" / "new_auth").exists()

    # 2. Remote upload failure renames locally, does NOT delete old remote
    _make_bundle(tmp_path, "up_fail_map", consistency_ok=True)
    monkeypatch.setattr(upload_slam_maps, "check_hf_auth", lambda *_a: (True, "frogcar"))
    monkeypatch.setattr(
        upload_slam_maps.subprocess,
        "run",
        lambda cmd, **_kw: subprocess.CompletedProcess(cmd, 1),
    )
    delete_calls: list[tuple[str, str, str]] = []
    monkeypatch.setattr(
        upload_slam_maps,
        "delete_remote_bundle",
        lambda repo, name, msg, _env: delete_calls.append((repo, name, msg)) or (True, "deleted"),
    )
    rc_up_fail = upload_slam_maps.main(
        ["rename", "--runtime-root", str(tmp_path), "--old", "up_fail_map", "--new", "up_fail_new", "--remote"]
    )
    assert rc_up_fail == 1
    assert (tmp_path / "maps" / "indoor" / "up_fail_new").is_dir()
    assert delete_calls == []

    # 3. Remote delete failure after upload records new_name in state and returns 1
    _make_bundle(tmp_path, "del_fail_map", consistency_ok=True)
    upload_slam_maps.save_upload_state(
        state_path,
        {"schema_version": 1, "repos": {"frogcar/slam-data": {"del_fail_map": {"fingerprint": "fp-1"}}}},
    )
    monkeypatch.setattr(
        upload_slam_maps.subprocess,
        "run",
        lambda cmd, **_kw: subprocess.CompletedProcess(cmd, 0),
    )
    monkeypatch.setattr(
        upload_slam_maps,
        "delete_remote_bundle",
        lambda *_a: (False, "500 Server Error"),
    )
    rc_del_fail = upload_slam_maps.main(
        ["rename", "--runtime-root", str(tmp_path), "--old", "del_fail_map", "--new", "del_fail_new", "--remote"]
    )
    assert rc_del_fail == 1
    state_mid = upload_slam_maps.load_upload_state(state_path)["repos"]["frogcar/slam-data"]
    assert "del_fail_new" in state_mid
    assert "del_fail_map" in state_mid

    # 4. Full remote rename succeeds
    _make_bundle(tmp_path, "survey_ok", consistency_ok=True)
    upload_slam_maps.save_upload_state(
        state_path,
        {"schema_version": 1, "repos": {"frogcar/slam-data": {"survey_ok": {"fingerprint": "fp-ok"}}}},
    )
    upload_cmds: list[list[str]] = []

    def ok_run(cmd, **_kw):
        upload_cmds.append(cmd)
        return subprocess.CompletedProcess(cmd, 0)

    delete_calls.clear()
    monkeypatch.setattr(upload_slam_maps.subprocess, "run", ok_run)
    monkeypatch.setattr(
        upload_slam_maps,
        "delete_remote_bundle",
        lambda repo, name, msg, _env: delete_calls.append((repo, name, msg)) or (True, "deleted"),
    )
    rc_ok = upload_slam_maps.main(
        [
            "rename",
            "--runtime-root",
            str(tmp_path),
            "--old",
            "survey_ok",
            "--new",
            "lab_corridor",
            "--remote",
            "--message",
            "Rename survey to lab_corridor",
        ]
    )
    assert rc_ok == 0
    assert len(upload_cmds) == 1
    assert upload_cmds[0][:6] == [
        "/usr/local/bin/hf",
        "upload",
        "frogcar/slam-data",
        "lab_corridor",
        "lab_corridor",
        "--repo-type=dataset",
    ]
    assert delete_calls == [("frogcar/slam-data", "survey_ok", "Rename survey to lab_corridor")]
    final_state = upload_slam_maps.load_upload_state(state_path)["repos"]["frogcar/slam-data"]
    assert "survey_ok" not in final_state
    assert "lab_corridor" in final_state


def test_makefile_contains_maps_targets():
    makefile_path = Path(__file__).resolve().parent.parent / "Makefile"
    text = makefile_path.read_text(encoding="utf-8")

    assert "maps-status" in text
    assert "maps-push" in text
    assert "maps-pull" in text
    assert "maps-delete" in text
    assert "maps-rename" in text
    assert "scripts/upload_slam_maps.py status" in text
    assert "scripts/upload_slam_maps.py push" in text
    assert "scripts/upload_slam_maps.py pull" in text
    assert "scripts/upload_slam_maps.py delete" in text
    assert "scripts/upload_slam_maps.py rename" in text
    for target in ("maps-status:", "maps-push:", "maps-pull:", "maps-delete:", "maps-rename:"):
        idx = text.index(target)
        after = text[idx:].splitlines()[1]
        assert after.startswith("\t"), f"Recipe for {target} must be tab-indented"
