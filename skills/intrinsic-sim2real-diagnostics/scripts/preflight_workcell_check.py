#!/usr/bin/env python3
"""Preflight Workcell, Service, Skill & ICON Force-Torque Health Check.

Runs read-only `inctl` and HTTP health probes against an Intrinsic Core cluster
gateway (default `localhost:17080`) before executing visuoforce Behavior Trees
or real-hardware operations. Safe to run in `--dry-run` mode offline.
"""

from __future__ import annotations

import argparse
import dataclasses
import json
import shutil
import subprocess
import sys
import urllib.error
import urllib.request
from typing import Sequence


@dataclasses.dataclass(frozen=True)
class CheckItem:
  name: str
  ok: bool
  detail: str


def probe_http_healthz(address: str, timeout_s: float = 3.0) -> CheckItem:
  url = f"http://{address}/healthz"
  try:
    req = urllib.request.Request(url, method="GET")
    with urllib.request.urlopen(req, timeout=timeout_s) as resp:
      status = resp.status
      return CheckItem(
          name="gateway_healthz",
          ok=(200 <= status < 400),
          detail=f"HTTP {status} from {url}",
      )
  except (urllib.error.URLError, TimeoutError, OSError) as exc:
    return CheckItem(
        name="gateway_healthz",
        ok=False,
        detail=f"Unreachable ({url}): {exc}",
    )


def run_inctl(args: Sequence[str], timeout_s: float = 10.0) -> tuple[bool, str]:
  inctl_bin = shutil.which("inctl")
  if not inctl_bin:
    return False, "inctl binary not found on PATH."
  try:
    proc = subprocess.run(
        [inctl_bin, *args],
        capture_output=True,
        text=True,
        timeout=timeout_s,
        check=False,
    )
    out = (proc.stdout or "").strip()
    err = (proc.stderr or "").strip()
    combined = "\n".join(p for p in (out, err) if p)
    return (proc.returncode == 0), combined
  except (subprocess.TimeoutExpired, OSError) as exc:
    return False, str(exc)


def run_preflight_checks(
    address: str = "localhost:17080",
    icon_instance: str = "icon",
    required_skills: Sequence[str] = (
        "move_robot",
        "move_to_contact",
        "capture_images",
    ),
    dry_run: bool = False,
) -> list[CheckItem]:
  """Executes read-only cluster, service, skill, and ICON controller checks."""
  if dry_run:
    return [
        CheckItem(
            name="dry_run",
            ok=True,
            detail=(
                f"Would check http://{address}/healthz, "
                f"`inctl service state list --address={address} --output=json`, "
                f"`inctl skill list --address={address}`, and "
                f"`inctl icon status --instance_name={icon_instance} --address={address}`."
            ),
        )
    ]

  results: list[CheckItem] = [probe_http_healthz(address)]

  ok_srv, srv_out = run_inctl(
      ["service", "state", "list", f"--address={address}", "--output=json"]
  )
  if ok_srv:
    has_error = "STATE_CODE_ERROR" in srv_out
    results.append(
        CheckItem(
            name="service_states",
            ok=not has_error,
            detail=(
                "One or more services in STATE_CODE_ERROR"
                if has_error
                else "All reported services healthy"
            ),
        )
    )
  else:
    results.append(CheckItem(name="service_states", ok=False, detail=srv_out[:300]))

  ok_icon, icon_out = run_inctl(
      ["icon", "status", f"--instance_name={icon_instance}", f"--address={address}"]
  )
  if ok_icon:
    faulted = "FAULTED" in icon_out.upper() or "SAFE_STOP" in icon_out.upper()
    results.append(
        CheckItem(
            name="icon_status",
            ok=not faulted,
            detail=(
                f"ICON reports fault or safe stop: {icon_out[:240]}"
                if faulted
                else "ICON operational and free of active safe-stop flags"
            ),
        )
    )
  else:
    results.append(CheckItem(name="icon_status", ok=False, detail=icon_out[:300]))

  ok_sk, sk_out = run_inctl(["skill", "list", f"--address={address}"])
  if ok_sk:
    missing = [s for s in required_skills if s not in sk_out]
    results.append(
        CheckItem(
            name="required_skills",
            ok=(len(missing) == 0),
            detail=(
                f"Missing skills: {missing}"
                if missing
                else f"Verified skills present: {list(required_skills)}"
            ),
        )
    )
  else:
    results.append(CheckItem(name="required_skills", ok=False, detail=sk_out[:300]))

  return results


def main(argv: Sequence[str] | None = None) -> int:
  parser = argparse.ArgumentParser(
      description="Run read-only preflight diagnostics on an Intrinsic Core workcell."
  )
  parser.add_argument("--address", default="localhost:17080", help="Cluster gateway address")
  parser.add_argument("--instance-name", default="icon", help="ICON instance name")
  parser.add_argument(
      "--require-skill",
      action="append",
      default=None,
      help="Skill substring to verify in `inctl skill list` (repeatable)",
  )
  parser.add_argument("--dry-run", action="store_true", help="Print planned checks without network/CLI calls")
  args = parser.parse_args(argv)

  req_skills = (
      tuple(args.require_skill)
      if args.require_skill
      else ("move_robot", "move_to_contact", "capture_images")
  )
  checks = run_preflight_checks(
      address=args.address,
      icon_instance=args.instance_name,
      required_skills=req_skills,
      dry_run=args.dry_run,
  )
  all_ok = all(c.ok for c in checks)
  payload = {
      "address": args.address,
      "overall_ok": all_ok,
      "checks": [dataclasses.asdict(c) for c in checks],
  }
  print(json.dumps(payload, indent=2))
  return 0 if all_ok else 1


if __name__ == "__main__":
  sys.exit(main())
