"""Fuel models used by the course load from the build-time cache without internet.

A world <include>s Ground Plane, Sun, Construction Cone and Fire Hydrant by their
(unversioned) Fuel URIs. Every network access is forced to fail via a dead proxy, so the
test passes only if the pre-warmed ~/.gz/fuel cache (docker/prewarm-fuel.sh) is used.
"""
import os
import subprocess

import pytest

pytestmark = [pytest.mark.sim, pytest.mark.timeout(240)]

BASE = "https://fuel.gazebosim.org/1.0/OpenRobotics/models"
WORLD = f"""<?xml version="1.0"?>
<sdf version="1.9">
  <world name="wsu_fuel_offline">
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <include><uri>{BASE}/Ground Plane</uri></include>
    <include><uri>{BASE}/Sun</uri></include>
    <include><uri>{BASE}/Construction Cone</uri><name>cone</name><pose>1 0 0 0 0 0</pose></include>
    <include><uri>{BASE}/Fire Hydrant</uri><name>hydrant</name><pose>2 0 0 0 0 0</pose></include>
  </world>
</sdf>
"""


def test_course_fuel_models_load_offline(tmp_path):
    world = tmp_path / "fuel.sdf"
    world.write_text(WORLD)
    env = os.environ.copy()
    for var in ("http_proxy", "https_proxy", "HTTP_PROXY", "HTTPS_PROXY", "all_proxy", "ALL_PROXY"):
        env[var] = "http://127.0.0.1:9"     # nothing listens there: any download attempt fails
    env["no_proxy"] = env["NO_PROXY"] = ""
    out = subprocess.run(["gz", "sim", "-s", "-r", "--iterations", "20", "-v", "4", str(world)],
                         capture_output=True, text=True, env=env, timeout=200)
    text = out.stdout + out.stderr
    assert out.returncode == 0, text[-2000:]
    for bad in ("Unable to download", "Failed to download", "Unable to find", "Failed to load", "Error"):
        assert bad not in text, f"'{bad}' in gz sim output:\n{text[-2500:]}"
