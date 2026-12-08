"""Check fault isolation for the OCM shadow optical observer."""

from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import ocm_dual_view as dual
import ocm_mujoco as ocm


def test_calibration_bias_is_local_to_the_selected_view():
    clean = dict(ocm.CALIBRATION)
    transform, axes = clean[dual.PRIMARY]
    shifted = dual.biased_calibration(clean, dual.PRIMARY, dual.LARGE_BIAS_M)
    assert shifted[dual.ORIGINAL_TOP] is clean[dual.ORIGINAL_TOP]
    np.testing.assert_array_equal(clean[dual.PRIMARY][0], transform)
    assert shifted[dual.PRIMARY][1] == axes
    expected = transform.copy()
    expected[0, 3] += dual.LARGE_BIAS_M
    np.testing.assert_array_equal(shifted[dual.PRIMARY][0], expected)


def test_shadow_camera_restores_controller_views_when_rendering_fails(monkeypatch):
    shadow_views = {dual.ORIGINAL_TOP: ocm.CALIBRATION[dual.ORIGINAL_TOP]}
    camera = SimpleNamespace(calibration=ocm.CALIBRATION)

    def fail_render(_plant, _source, tested_camera, *, fault):
        assert tested_camera.calibration is shadow_views
        raise RuntimeError("rendering failed")

    monkeypatch.setattr(ocm, "observe", fail_render)
    with pytest.raises(RuntimeError, match="rendering failed"):
        dual.observation(None, camera, shadow_views, {})
    assert camera.calibration is ocm.CALIBRATION


def test_confirmation_case_must_reach_every_station():
    import ocm_dual_view_analysis as analysis

    stations = [{"station_mm": value} for value in analysis.STATION_MM]
    assert analysis.complete_stations({"stations": stations})
    assert not analysis.complete_stations({"stations": stations[:2]})
    assert not analysis.complete_stations({"stations": []})
    assert not analysis.complete_stations({"stations": list(reversed(stations))})


def test_camera_config_must_match_on_the_retained_mounts():
    import ocm_dual_view_analysis as analysis

    retained = (dual.PRIMARY, dual.ORIGINAL_TOP, "east_low")
    screen_layout = {**ocm.CAMERAS, **dual.CANDIDATES}
    confirm_layout = {name: screen_layout[name] for name in retained}
    screen = {"camera_layout": screen_layout, "camera_fovy_deg": ocm.FOVY}
    confirm = {"camera_layout": confirm_layout, "camera_fovy_deg": ocm.FOVY}
    # Screening keeps every candidate, confirmation only the retained mounts.
    assert analysis.camera_config(screen, retained) == analysis.camera_config(confirm, retained)

    moved = dict(confirm_layout)
    moved["east_low"] = ((0.7, 0.1, 0.4), moved["east_low"][1])
    moved_manifest = {"camera_layout": moved, "camera_fovy_deg": ocm.FOVY}
    assert analysis.camera_config(screen, retained) != analysis.camera_config(moved_manifest, retained)

    zoomed = {"camera_layout": confirm_layout, "camera_fovy_deg": ocm.FOVY + 1.0}
    assert analysis.camera_config(screen, retained) != analysis.camera_config(zoomed, retained)

    with pytest.raises(ValueError):
        analysis.camera_config({"camera_layout": screen_layout})
    with pytest.raises(ValueError):
        analysis.camera_config(confirm, (*retained, "south_west"))


def test_retained_mounts_match_in_the_committed_evidence():
    import json
    import ocm_dual_view_analysis as analysis

    path = Path(__file__).resolve().parents[1] / "evidence/20261208_ocm_dual_view/summary.json"
    if not path.is_file():
        pytest.skip("dual-view evidence not present")
    summary = json.loads(path.read_text())
    selected = summary["development_only_selection"]["selected"]
    retained = (dual.PRIMARY, dual.ORIGINAL_TOP, selected)
    assert analysis.camera_config(summary["screen_manifest"], retained) == analysis.camera_config(
        summary["confirmation_manifest"], retained
    )
