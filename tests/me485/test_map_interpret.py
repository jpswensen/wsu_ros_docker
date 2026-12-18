"""map_interpret offline scripts (cv2 / scikit-learn): run on the bundled map from an unrelated directory."""

import re
import subprocess
import sys

import pytest

from me485_support import ME485

MAP_DIR = ME485 / 'map_interpret'


def run_script(name, tmp_path, *extra):
    out = tmp_path / f'{name}.png'
    result = subprocess.run(
        [sys.executable, str(MAP_DIR / name), '--no-show', '--out', str(out), *extra],
        cwd=tmp_path, capture_output=True, text=True, timeout=300,
        env={'MPLBACKEND': 'Agg', 'PATH': '/usr/bin:/bin', 'HOME': str(tmp_path)})
    return result, out


@pytest.mark.unit
def test_find_edges_runs_from_any_directory(tmp_path):
    result, out = run_script('find_edges.py', tmp_path)
    assert result.returncode == 0, result.stderr
    count = int(re.search(r'Edge pixels found: (\d+)', result.stdout).group(1))
    assert count > 100            # the bundled map has long grey/white boundaries
    assert out.stat().st_size > 10_000


@pytest.mark.unit
def test_cluster_edges_runs_from_any_directory(tmp_path):
    result, out = run_script('cluster_edges.py', tmp_path)
    assert result.returncode == 0, result.stderr
    assert 'K-Means Cluster Statistics' in result.stdout
    clusters = int(re.search(r'HDBSCAN clusters: (\d+)', result.stdout).group(1))
    assert clusters >= 1
    assert out.stat().st_size > 10_000


@pytest.mark.unit
def test_missing_map_is_reported(tmp_path):
    result, _ = run_script('find_edges.py', tmp_path, '--map', str(tmp_path / 'nope.pgm'))
    assert result.returncode != 0
    assert 'Could not read map image' in result.stderr
