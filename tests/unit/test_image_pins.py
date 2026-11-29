"""What the release needs of the image the tag workflow builds (build-and-push.yml: Dockerfile.jazzy, 29 Nov 2026):
the base pinned by its multi-platform index digest, and every LIDAR_MODEL the contract takes named in the
com.metrolla.driver.models label (read by metrolla-edge). The Noetic-era Dockerfile is not what a tag builds."""

from __future__ import annotations

import importlib.util
import re
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
DOCKERFILE = (REPO / "Dockerfile.jazzy").read_text()


def test_the_tag_workflow_builds_dockerfile_jazzy_for_both_platforms():
    workflow = (REPO / ".github" / "workflows" / "build-and-push.yml").read_text()
    assert workflow.count("file: Dockerfile.jazzy") == 2
    assert "platforms: linux/amd64,linux/arm64" in workflow


def test_the_base_is_pinned_by_its_index_digest():
    assert re.findall(r"^FROM (\S+)", DOCKERFILE, re.M) == [
        "ros:jazzy-ros-base@sha256:5147d3ae250ce754afd399f6bfec15b33dd4e473ca357e30432a3182031bfad6"]


def test_the_models_label_names_every_model_the_contract_takes():
    label = re.search(r'^LABEL com\.metrolla\.driver\.models="([^"]*)"', DOCKERFILE, re.M).group(1)
    spec = importlib.util.spec_from_file_location("ouster_env_models", REPO / "docker" / "ouster_env.py")
    env = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = env
    spec.loader.exec_module(env)
    assert label.split(",") == sorted(env.MODELS)
