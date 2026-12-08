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


def test_camera_config_must_match_across_campaigns():
    import ocm_dual_view_analysis as analysis

    layout = dict(ocm.CAMERAS)
    screen = {"camera_layout": layout, "camera_fovy_deg": ocm.FOVY}
    moved = dict(layout)
    name = next(iter(dict(ocm.CAMERAS)))
    moved[name] = ((0.7, 0.1, 0.4), moved[name][1])
    confirm = {"camera_layout": moved, "camera_fovy_deg": ocm.FOVY}
    assert analysis.camera_config(screen) == analysis.camera_config(dict(screen))
    assert analysis.camera_config(screen) != analysis.camera_config(confirm)
    zoomed = {"camera_layout": layout, "camera_fovy_deg": ocm.FOVY + 1.0}
    assert analysis.camera_config(screen) != analysis.camera_config(zoomed)
    with pytest.raises(ValueError):
        analysis.camera_config({"camera_layout": layout})
