#!/usr/bin/env python3
"""Sync saved indoor SLAM map bundles with a Hugging Face dataset repository."""

from __future__ import annotations

import argparse
from dataclasses import dataclass, field
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
from typing import Any

import yaml

DEFAULT_REPO_ID = "frogcar/slam-data"
DEFAULT_HF_ENDPOINT = "https://hf-mirror.com"

IGNORED_NAMES = {".DS_Store"}
IGNORED_SUFFIXES = (".tmp", ":Zone.Identifier")
IGNORED_DIRS = {"__pycache__"}


@dataclass
class MapBundleInfo:
    """Metadata and deterministic fingerprint for a saved indoor map bundle."""

    name: str
    path: Path
    file_count: int
    total_bytes: int
    fingerprint: str
    has_manifest: bool
    consistency_ok: bool | None
    calibration_accepted: bool | None
    created_at: str
    errors: list[str] = field(default_factory=list)


def runtime_root_from_env() -> Path:
    """Return the runtime-data root directory from FYP_RUNTIME_ROOT or default."""
    env_root = os.environ.get("FYP_RUNTIME_ROOT", "").strip()
    if env_root:
        return Path(env_root).expanduser()
    return Path.home() / "frogbot2026" / "runtime-data"


def indoor_maps_dir(runtime_root: Path) -> Path:
    """Return the directory holding saved indoor SLAM map bundles."""
    return runtime_root / "maps" / "indoor"


def state_file_path(runtime_root: Path) -> Path:
    """Return the local HF upload state file path (kept outside maps/indoor/)."""
    return runtime_root / "maps" / ".hf_upload_state.json"


def resolve_hf_binary() -> str | None:
    """Find the Hugging Face CLI (`hf`) on PATH or in ~/.local/bin."""
    found = shutil.which("hf")
    if found:
        return found
    fallback = Path.home() / ".local" / "bin" / "hf"
    if fallback.is_file() and os.access(fallback, os.X_OK):
        return str(fallback)
    return None


def build_hf_env(hf_endpoint: str | None = None, hf_bin: str | None = None) -> dict[str, str]:
    """Build subprocess environment with HF_ENDPOINT and hf binary directory on PATH."""
    env = os.environ.copy()
    endpoint = (hf_endpoint or "").strip() or env.get("HF_ENDPOINT", "").strip() or DEFAULT_HF_ENDPOINT
    env["HF_ENDPOINT"] = endpoint
    if hf_bin:
        bin_dir = str(Path(hf_bin).parent)
        current_path = env.get("PATH", "")
        path_parts = current_path.split(os.pathsep) if current_path else []
        if bin_dir and bin_dir not in path_parts:
            env["PATH"] = f"{bin_dir}{os.pathsep}{current_path}" if current_path else bin_dir
    return env


def _is_ignored_file(path: Path) -> bool:
    name = path.name
    if name in IGNORED_NAMES:
        return True
    return any(name.endswith(suffix) for suffix in IGNORED_SUFFIXES)


def compute_bundle_fingerprint(bundle_dir: Path) -> tuple[str, int, int]:
    """Compute a deterministic SHA-256 fingerprint, file count, and byte total."""
    digest = hashlib.sha256()
    file_entries: list[tuple[str, Path]] = []

    for root, dirnames, filenames in os.walk(bundle_dir):
        dirnames[:] = sorted(d for d in dirnames if d not in IGNORED_DIRS and not d.startswith("."))
        root_path = Path(root)
        for filename in sorted(filenames):
            file_path = root_path / filename
            if _is_ignored_file(file_path):
                continue
            rel_posix = file_path.relative_to(bundle_dir).as_posix()
            file_entries.append((rel_posix, file_path))

    file_entries.sort(key=lambda item: item[0])
    total_bytes = 0
    for rel_posix, file_path in file_entries:
        stat = file_path.stat()
        total_bytes += stat.st_size
        digest.update(f"{rel_posix}\0{stat.st_size}\0{stat.st_mtime_ns}\n".encode("utf-8"))

    return digest.hexdigest(), len(file_entries), total_bytes


def inspect_bundle(bundle_dir: Path) -> MapBundleInfo:
    """Inspect a single indoor map bundle directory and its manifest.yaml."""
    fingerprint, file_count, total_bytes = compute_bundle_fingerprint(bundle_dir)
    manifest_path = bundle_dir / "manifest.yaml"
    has_manifest = manifest_path.is_file()
    consistency_ok: bool | None = None
    calibration_accepted: bool | None = None
    created_at = ""
    errors: list[str] = []

    if has_manifest:
        try:
            manifest = yaml.safe_load(manifest_path.read_text(encoding="utf-8"))
        except (OSError, yaml.YAMLError):
            manifest = None
            has_manifest = False
            errors.append("invalid manifest.yaml")

        if isinstance(manifest, dict):
            if "consistency_ok" in manifest:
                consistency_ok = bool(manifest.get("consistency_ok"))
            calibration = manifest.get("calibration")
            if isinstance(calibration, dict) and "accepted" in calibration:
                calibration_accepted = bool(calibration.get("accepted"))
            created_at = str(manifest.get("created_at") or "")
            raw_errors = manifest.get("errors")
            if isinstance(raw_errors, list):
                errors = [str(err) for err in raw_errors]
        elif has_manifest:
            has_manifest = False
            errors.append("invalid manifest.yaml")

    return MapBundleInfo(
        name=bundle_dir.name,
        path=bundle_dir,
        file_count=file_count,
        total_bytes=total_bytes,
        fingerprint=fingerprint,
        has_manifest=has_manifest,
        consistency_ok=consistency_ok,
        calibration_accepted=calibration_accepted,
        created_at=created_at,
        errors=errors,
    )


def discover_bundles(maps_dir: Path) -> list[MapBundleInfo]:
    """Discover and inspect all non-hidden map bundle subdirectories under maps_dir."""
    if not maps_dir.is_dir():
        return []
    bundles: list[MapBundleInfo] = []
    for child in sorted(maps_dir.iterdir(), key=lambda p: p.name):
        if not child.is_dir() or child.name.startswith("."):
            continue
        bundles.append(inspect_bundle(child))
    return bundles


def format_bytes(num_bytes: int) -> str:
    """Format byte counts into a compact human-readable string."""
    size = float(num_bytes)
    for unit in ("B", "KB", "MB", "GB", "TB"):
        if size < 1024.0 or unit == "TB":
            if unit == "B":
                return f"{int(size)} B"
            return f"{size:.1f} {unit}"
        size /= 1024.0
    return f"{num_bytes} B"


def load_upload_state(path: Path) -> dict[str, Any]:
    """Load persisted upload state, returning an empty schema on missing or corrupt files."""
    empty: dict[str, Any] = {"schema_version": 1, "repos": {}}
    if not path.is_file():
        return empty
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return empty
    if not isinstance(data, dict) or not isinstance(data.get("repos"), dict):
        return empty
    return data


def save_upload_state(path: Path, state: dict[str, Any]) -> None:
    """Atomically write upload state JSON to disk."""
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp_path = path.with_name(f"{path.name}.tmp")
    tmp_path.write_text(json.dumps(state, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    tmp_path.replace(path)


def bundle_sync_status(bundle: MapBundleInfo, repo_state: dict[str, Any]) -> str:
    """Return 'new', 'up-to-date', or 'modified' for a bundle relative to saved state."""
    entry = repo_state.get(bundle.name)
    if not isinstance(entry, dict):
        return "new"
    if entry.get("fingerprint") == bundle.fingerprint:
        return "up-to-date"
    return "modified"


def _bundle_health_label(bundle: MapBundleInfo) -> str:
    if not bundle.has_manifest:
        return "no-manifest"
    if bundle.consistency_ok is True:
        return "ok"
    return "invalid"


def _validate_map_arg(map_name: str) -> str:
    cleaned = map_name.strip()
    if not cleaned or cleaned in {".", ".."} or "/" in cleaned or "\\" in cleaned:
        raise ValueError(f"Invalid map name '{map_name}': must be a single bundle directory name.")
    return cleaned


def check_hf_auth(hf_bin: str, env: dict[str, str]) -> tuple[bool, str]:
    """Verify Hugging Face CLI authentication via `hf auth whoami`."""
    try:
        result = subprocess.run(
            [hf_bin, "auth", "whoami"],
            env=env,
            capture_output=True,
            text=True,
            timeout=15,
            check=False,
        )
    except (OSError, subprocess.SubprocessError) as exc:
        return False, str(exc)

    output = (result.stdout or result.stderr or "").strip()
    if result.returncode == 0:
        return True, output or "authenticated"
    return False, output or f"exit code {result.returncode}"


def build_push_bundle_command(
    hf_bin: str,
    repo_id: str,
    map_name: str,
    commit_message: str,
) -> list[str]:
    """Build the `hf upload` command for a single map bundle."""
    return [
        hf_bin,
        "upload",
        repo_id,
        map_name,
        map_name,
        "--repo-type=dataset",
        "--exclude",
        "*.tmp",
        "--commit-message",
        commit_message,
    ]


def build_push_full_dir_command(
    hf_bin: str,
    repo_id: str,
    commit_message: str,
) -> list[str]:
    """Build the full-directory `hf upload` command rooted at maps/indoor/."""
    return [
        hf_bin,
        "upload",
        repo_id,
        ".",
        "--repo-type=dataset",
        "--exclude",
        "*.tmp",
        "--commit-message",
        commit_message,
    ]


def build_pull_command(
    hf_bin: str,
    repo_id: str,
    local_dir: Path,
    map_name: str | None = None,
) -> list[str]:
    """Build the `hf download` command for all maps or one map bundle."""
    cmd = [
        hf_bin,
        "download",
        repo_id,
        "--repo-type=dataset",
    ]
    if map_name:
        cmd.extend(["--include", f"{map_name}/**"])
    cmd.extend(["--local-dir", str(local_dir)])
    return cmd


def delete_remote_bundle(
    repo_id: str,
    map_name: str,
    commit_message: str,
    env: dict[str, str],
) -> tuple[bool, str]:
    """Delete a map bundle folder from a Hugging Face dataset repository."""
    try:
        from huggingface_hub import HfApi
    except ImportError:
        return (
            False,
            'huggingface_hub Python package not installed; install via: pip install -U "huggingface_hub[cli]"',
        )

    try:
        api = HfApi(endpoint=env["HF_ENDPOINT"])
        api.delete_folder(
            path_in_repo=map_name,
            repo_id=repo_id,
            repo_type="dataset",
            commit_message=commit_message,
        )
        return True, "deleted"
    except Exception as exc:  # noqa: BLE001 - surface Hugging Face API/network errors cleanly
        return False, str(exc)


def _record_bundle_uploaded(
    repo_state: dict[str, Any],
    bundle: MapBundleInfo,
    commit_message: str,
) -> None:
    repo_state[bundle.name] = {
        "fingerprint": bundle.fingerprint,
        "file_count": bundle.file_count,
        "total_bytes": bundle.total_bytes,
        "consistency_ok": bundle.consistency_ok,
        "commit_message": commit_message,
        "uploaded_at": datetime.now(timezone.utc).isoformat(),
    }


def _print_bundle_table(
    bundles: list[MapBundleInfo],
    repo_state: dict[str, Any],
) -> None:
    if not bundles:
        print("No local map bundles found.")
        return

    name_width = max(len("MAP"), *(len(b.name) for b in bundles))
    header = (
        f"{'MAP':<{name_width}}  {'SYNC':<10}  {'HEALTH':<11}  "
        f"{'FILES':>5}  {'SIZE':>9}  CREATED_AT"
    )
    print(header)
    print("-" * len(header))
    for bundle in bundles:
        sync = bundle_sync_status(bundle, repo_state)
        health = _bundle_health_label(bundle)
        created = bundle.created_at or "-"
        print(
            f"{bundle.name:<{name_width}}  {sync:<10}  {health:<11}  "
            f"{bundle.file_count:>5}  {format_bytes(bundle.total_bytes):>9}  {created}"
        )


def _require_hf_ready(hf_bin: str | None, env: dict[str, str]) -> str | None:
    if not hf_bin:
        print(
            "Error: Hugging Face CLI (`hf`) not found.\n"
            'Install it with: pip install -U "huggingface_hub[cli]"',
            file=sys.stderr,
        )
        return None
    authed, auth_msg = check_hf_auth(hf_bin, env)
    if not authed:
        print(
            f"Error: Hugging Face CLI is not logged in ({auth_msg}).\n"
            f"Run: HF_ENDPOINT={env['HF_ENDPOINT']} hf auth login",
            file=sys.stderr,
        )
        return None
    return hf_bin


def cmd_status(args: argparse.Namespace) -> int:
    """Handle the `status` subcommand."""
    runtime_root = args.runtime_root.expanduser().resolve()
    maps_dir = indoor_maps_dir(runtime_root)
    state_path = state_file_path(runtime_root)
    hf_bin = resolve_hf_binary()
    env = build_hf_env(args.hf_endpoint, hf_bin)

    print(f"Dataset repo: {args.repo_id}")
    print(f"HF_ENDPOINT:  {env['HF_ENDPOINT']}")
    print(f"Maps dir:     {maps_dir}")
    print(f"State file:   {state_path}")
    if hf_bin:
        authed, auth_msg = check_hf_auth(hf_bin, env)
        auth_line = f"logged in ({auth_msg.splitlines()[0]})" if authed else f"not logged in ({auth_msg})"
        print(f"HF CLI:       {hf_bin} [{auth_line}]")
    else:
        print('HF CLI:       not found (install via: pip install -U "huggingface_hub[cli]")')
    print()

    state = load_upload_state(state_path)
    repo_state = state.get("repos", {}).get(args.repo_id, {})
    bundles = discover_bundles(maps_dir)
    _print_bundle_table(bundles, repo_state)
    return 0


def cmd_push(args: argparse.Namespace) -> int:
    """Handle the `push` subcommand."""
    runtime_root = args.runtime_root.expanduser().resolve()
    maps_dir = indoor_maps_dir(runtime_root)
    state_path = state_file_path(runtime_root)
    hf_bin = resolve_hf_binary()
    env = build_hf_env(args.hf_endpoint, hf_bin)

    if args.map:
        try:
            map_name = _validate_map_arg(args.map)
        except ValueError as exc:
            print(f"Error: {exc}", file=sys.stderr)
            return 2
        target_dir = maps_dir / map_name
        if not target_dir.is_dir():
            print(f"Error: map bundle not found: {target_dir}", file=sys.stderr)
            return 2
        candidates = [inspect_bundle(target_dir)]
    else:
        candidates = discover_bundles(maps_dir)

    if not candidates:
        print(f"Error: no map bundles found under {maps_dir}", file=sys.stderr)
        return 1

    state = load_upload_state(state_path)
    repos = state.setdefault("repos", {})
    repo_state = repos.setdefault(args.repo_id, {})

    if args.valid_only:
        skipped_invalid = [b for b in candidates if b.consistency_ok is not True]
        for bundle in skipped_invalid:
            print(f"Skipping invalid/unverified bundle (--valid-only): {bundle.name}")
        candidates = [b for b in candidates if b.consistency_ok is True]
        if not candidates:
            print("Error: no valid map bundles remain after --valid-only filtering.", file=sys.stderr)
            return 1
    else:
        for bundle in candidates:
            if not bundle.has_manifest:
                print(
                    f"Warning: '{bundle.name}' has no manifest.yaml; uploading anyway.",
                    file=sys.stderr,
                )
            elif bundle.consistency_ok is False:
                print(
                    f"Warning: '{bundle.name}' has consistency_ok=false; uploading anyway.",
                    file=sys.stderr,
                )

    if args.force or args.full_dir:
        selected = candidates
    else:
        selected = [b for b in candidates if bundle_sync_status(b, repo_state) != "up-to-date"]
        if not selected:
            print("Everything up-to-date. (Use --force / FORCE=1 to re-upload unchanged maps.)")
            return 0

    print(f"Target dataset: {args.repo_id} (HF_ENDPOINT={env['HF_ENDPOINT']})")
    print(f"Source dir:     {maps_dir}")
    print()
    _print_bundle_table(selected, repo_state)
    print()

    effective_hf = hf_bin or "hf"
    if args.dry_run:
        if not hf_bin:
            print("Note: `hf` CLI is not currently installed; showing command preview only.")
        if args.full_dir:
            commit_msg = args.message or f"Upload SLAM map bundles ({len(selected)} bundles)"
            cmd = build_push_full_dir_command(effective_hf, args.repo_id, commit_msg)
            print(f"[dry-run] (cwd={maps_dir}) {' '.join(cmd)}")
        else:
            for bundle in selected:
                commit_msg = args.message or f"Upload SLAM map bundle: {bundle.name}"
                cmd = build_push_bundle_command(effective_hf, args.repo_id, bundle.name, commit_msg)
                print(f"[dry-run] (cwd={maps_dir}) {' '.join(cmd)}")
        return 0

    ready_hf = _require_hf_ready(hf_bin, env)
    if not ready_hf:
        return 1

    if args.full_dir:
        commit_msg = args.message or f"Upload SLAM map bundles ({len(selected)} bundles)"
        cmd = build_push_full_dir_command(ready_hf, args.repo_id, commit_msg)
        print("+ " + " ".join(cmd), flush=True)
        result = subprocess.run(cmd, cwd=maps_dir, env=env, check=False)
        if result.returncode != 0:
            print(f"Error: full-directory upload failed with exit code {result.returncode}", file=sys.stderr)
            return 1
        for bundle in selected:
            _record_bundle_uploaded(repo_state, bundle, commit_msg)
        save_upload_state(state_path, state)
        print(f"Uploaded {len(selected)} map bundle(s) to https://huggingface.co/datasets/{args.repo_id}/tree/main")
        return 0

    succeeded: list[str] = []
    for bundle in selected:
        commit_msg = args.message or f"Upload SLAM map bundle: {bundle.name}"
        cmd = build_push_bundle_command(ready_hf, args.repo_id, bundle.name, commit_msg)
        print("+ " + " ".join(cmd), flush=True)
        result = subprocess.run(cmd, cwd=maps_dir, env=env, check=False)
        if result.returncode != 0:
            print(
                f"Error: upload failed for '{bundle.name}' (exit code {result.returncode}). "
                f"Completed before failure: {len(succeeded)}/{len(selected)}.",
                file=sys.stderr,
            )
            return 1
        _record_bundle_uploaded(repo_state, bundle, commit_msg)
        save_upload_state(state_path, state)
        succeeded.append(bundle.name)

    print(
        f"Uploaded {len(succeeded)} map bundle(s) ({', '.join(succeeded)}) to "
        f"https://huggingface.co/datasets/{args.repo_id}/tree/main"
    )
    return 0


def cmd_pull(args: argparse.Namespace) -> int:
    """Handle the `pull` subcommand."""
    runtime_root = args.runtime_root.expanduser().resolve()
    maps_dir = indoor_maps_dir(runtime_root)
    hf_bin = resolve_hf_binary()
    env = build_hf_env(args.hf_endpoint, hf_bin)

    map_name: str | None = None
    if args.map:
        try:
            map_name = _validate_map_arg(args.map)
        except ValueError as exc:
            print(f"Error: {exc}", file=sys.stderr)
            return 2

    effective_hf = hf_bin or "hf"
    cmd = build_pull_command(effective_hf, args.repo_id, maps_dir, map_name=map_name)
    if args.dry_run:
        if not hf_bin:
            print("Note: `hf` CLI is not currently installed; showing command preview only.")
        print(f"[dry-run] {' '.join(cmd)}")
        return 0

    ready_hf = _require_hf_ready(hf_bin, env)
    if not ready_hf:
        return 1

    maps_dir.mkdir(parents=True, exist_ok=True)
    cmd = build_pull_command(ready_hf, args.repo_id, maps_dir, map_name=map_name)
    print("+ " + " ".join(cmd), flush=True)
    result = subprocess.run(cmd, env=env, check=False)
    if result.returncode != 0:
        print(f"Error: pull failed with exit code {result.returncode}", file=sys.stderr)
        return 1
    print(f"Downloaded maps into {maps_dir}")
    return 0


def cmd_delete(args: argparse.Namespace) -> int:
    """Handle the `delete` subcommand."""
    runtime_root = args.runtime_root.expanduser().resolve()
    maps_dir = indoor_maps_dir(runtime_root)
    state_path = state_file_path(runtime_root)
    hf_bin = resolve_hf_binary()
    env = build_hf_env(args.hf_endpoint, hf_bin)

    state = load_upload_state(state_path)
    repos = state.setdefault("repos", {})
    repo_state = repos.setdefault(args.repo_id, {})

    raw_name = args.map or args.map_name_pos
    if not raw_name:
        _print_bundle_table(discover_bundles(maps_dir), repo_state)
        print(
            "\nUsage: make maps-delete MAP=<map_name> [YES=1] [REMOTE=1] [DRY_RUN=1]",
            file=sys.stderr,
        )
        return 2

    try:
        map_name = _validate_map_arg(raw_name)
    except ValueError as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 2

    target_dir = maps_dir / map_name
    if target_dir.is_symlink():
        print(f"Error: refusing to delete symlinked map path: {target_dir}", file=sys.stderr)
        return 2
    if target_dir.exists() and target_dir.resolve().parent != maps_dir.resolve():
        print(f"Error: resolved target escapes maps directory: {target_dir}", file=sys.stderr)
        return 2

    local_exists = target_dir.is_dir()
    if not local_exists and not args.remote:
        print(f"Error: map bundle not found: {target_dir}", file=sys.stderr)
        available = discover_bundles(maps_dir)
        if available:
            print()
            _print_bundle_table(available, repo_state)
        return 2

    bundle = inspect_bundle(target_dir) if local_exists else None
    sync_status = bundle_sync_status(bundle, repo_state) if bundle is not None else "missing-local"

    if bundle is not None:
        print(f"Map bundle:  {bundle.name}")
        print(f"Local path:  {bundle.path}")
        print(f"Contents:    {bundle.file_count} files ({format_bytes(bundle.total_bytes)})")
        print(f"Health/Sync: {_bundle_health_label(bundle)} / {sync_status}")
        if not args.remote and sync_status in {"up-to-date", "modified"}:
            print(
                f"Note: deleting only the local copy; use --remote / REMOTE=1 to also delete it from {args.repo_id}."
            )
    else:
        print(f"Map bundle:  {map_name} (not present locally under {maps_dir})")

    if args.remote:
        print(
            f"Remote:      will delete '{map_name}/' from dataset {args.repo_id} (HF_ENDPOINT={env['HF_ENDPOINT']})"
        )

    commit_msg = args.message or f"Delete SLAM map bundle: {map_name}"

    if args.dry_run:
        if local_exists:
            print(f"[dry-run] Would delete local directory: {target_dir}")
        if args.remote:
            print(
                f"[dry-run] Would delete remote folder '{map_name}/' from dataset "
                f"'{args.repo_id}' (commit: \"{commit_msg}\")"
            )
        return 0

    if not args.yes:
        try:
            answer = input("Proceed with deletion? [y/N]: ")
        except (EOFError, KeyboardInterrupt):
            print("\nAborted.")
            return 0
        if answer.strip().lower() not in {"y", "yes"}:
            print("Aborted.")
            return 0

    if args.remote:
        ready_hf = _require_hf_ready(hf_bin, env)
        if not ready_hf:
            return 1
        ok, msg = delete_remote_bundle(args.repo_id, map_name, commit_msg, env)
        if not ok:
            print(
                f"Error: failed to delete remote map '{map_name}' from {args.repo_id}: {msg}",
                file=sys.stderr,
            )
            return 1
        print(
            f"Deleted remote folder '{map_name}/' from https://huggingface.co/datasets/{args.repo_id}/tree/main"
        )

    if local_exists:
        shutil.rmtree(target_dir)
        print(f"Deleted local map bundle: {target_dir}")

    if map_name in repo_state:
        del repo_state[map_name]
        save_upload_state(state_path, state)

    return 0


def build_parser() -> argparse.ArgumentParser:
    """Build the CLI argument parser for upload_slam_maps.py."""
    default_repo = os.environ.get("HF_SLAM_REPO", "").strip() or DEFAULT_REPO_ID

    common = argparse.ArgumentParser(add_help=False)
    common.add_argument(
        "--runtime-root",
        type=Path,
        default=runtime_root_from_env(),
        help="Runtime data root. Defaults to FYP_RUNTIME_ROOT or ~/frogbot2026/runtime-data.",
    )
    common.add_argument(
        "--repo-id",
        default=default_repo,
        help=f"Target Hugging Face dataset repository ID (default: {default_repo}).",
    )
    common.add_argument(
        "--hf-endpoint",
        default=None,
        help=f"Override HF_ENDPOINT (defaults to env HF_ENDPOINT or {DEFAULT_HF_ENDPOINT}).",
    )

    parser = argparse.ArgumentParser(description=__doc__)
    subparsers = parser.add_subparsers(dest="command", required=True)

    subparsers.add_parser(
        "status",
        parents=[common],
        help="Show HF CLI status and local map bundle sync state.",
    )

    push_parser = subparsers.add_parser(
        "push",
        parents=[common],
        help="Upload new or modified indoor map bundles to Hugging Face.",
    )
    push_parser.add_argument("--map", default="", help="Upload only the specified map bundle name.")
    push_parser.add_argument("--message", "-m", default="", help="Custom Hugging Face commit message.")
    push_parser.add_argument("--dry-run", action="store_true", help="Preview commands without uploading.")
    push_parser.add_argument("--force", action="store_true", help="Re-upload bundles even if up-to-date.")
    push_parser.add_argument(
        "--valid-only",
        action="store_true",
        help="Upload only bundles with manifest consistency_ok=true.",
    )
    push_parser.add_argument(
        "--full-dir",
        action="store_true",
        help="Upload the entire maps/indoor directory in one commit (`hf upload <repo> . --repo-type=dataset`).",
    )

    pull_parser = subparsers.add_parser(
        "pull",
        parents=[common],
        help="Download indoor map bundles from Hugging Face into maps/indoor/.",
    )
    pull_parser.add_argument("--map", default="", help="Download only the specified map bundle name.")
    pull_parser.add_argument("--dry-run", action="store_true", help="Preview command without downloading.")

    delete_parser = subparsers.add_parser(
        "delete",
        parents=[common],
        help="Delete a specific saved indoor map bundle locally (and optionally on Hugging Face).",
    )
    delete_parser.add_argument(
        "map_name_pos",
        nargs="?",
        default="",
        help="Map bundle name to delete (alternative to --map).",
    )
    delete_parser.add_argument("--map", default="", help="Map bundle name to delete.")
    delete_parser.add_argument(
        "--remote",
        action="store_true",
        help="Also delete the map folder from the Hugging Face dataset repository.",
    )
    delete_parser.add_argument(
        "--message",
        "-m",
        default="",
        help="Custom commit message when deleting from Hugging Face (--remote).",
    )
    delete_parser.add_argument("--yes", "-y", action="store_true", help="Skip confirmation prompt.")
    delete_parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Preview what would be deleted without removing files.",
    )

    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    if args.command == "status":
        return cmd_status(args)
    if args.command == "push":
        return cmd_push(args)
    if args.command == "pull":
        return cmd_pull(args)
    if args.command == "delete":
        return cmd_delete(args)
    parser.error(f"Unknown command: {args.command}")
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
