"""Tests for tools/gen_ikalibr_config.py — iKalibr config generator.

The first block of assertions follows the task brief's mandated list (yaml
parses, absolute BagPath, LiDAR type, two GS cameras, temporal params off,
empty prior path, the ``timestamp_convention: exposure_start`` comment line
and the cereal intrinsics layout with the authoritative focal length).

The remaining tests pin the generator's design decisions:

* segment id parsed from the mcap filename -> ``<out_dir>/00047/ikalibr/``
* ``LIN_POS_SPLINE`` scale spline for both cameras (the bag's cameras run at
  10 Hz, below iKalibr's 29 Hz hard gate for velocity-spline cameras — the
  program itself prescribes LIN_POS_SPLINE as the fallback; recorded as
  deviation D1 in the Task 7 report, mirrored by the golden hand-written
  config)
* distortion model selection per the task brief: front_narrow takes brown5
  (``pinhole_brown_t2``), front_wide takes equi4 (``pinhole_fisheye``) when
  its ``p95_px`` < 0.3 px — matching the MINS generator's family choice on
  this camera (equidistant), keeping both estimators in the same model family
* key values must equal the Task 7 golden hand-written config
  (``configs/00047/ikalibr/ikalibr-config.yaml``) apart from paths
* ``distortion_fit.json`` is written with per-model residuals and the
  selection conclusion
"""

from pathlib import Path

import pytest
import yaml

from tools.calib_io import fit_all, load_intrinsics
from tools.gen_ikalibr_config import generate

CALIB = Path("calib/calibration/sensing")
MCAP = Path("data/hg_data_00047_LAAAVEDJ5S1001711_20261210130456.mcap")
GOLDEN = Path("configs/00047/ikalibr/ikalibr-config.yaml")


@pytest.fixture(scope="module")
def gen(tmp_path_factory):
    out_dir = tmp_path_factory.mktemp("configs")
    paths = generate(MCAP, CALIB, out_dir)
    folder = out_dir / "00047" / "ikalibr"
    return paths, folder


def _cereal(path):
    return yaml.safe_load(path.read_text())["Intrinsics"]["ptr_wrapper"]["data"]


def test_files_written(gen):
    paths, folder = gen
    assert set(paths) >= {"config", "front_wide_intri", "front_narrow_intri", "distortion_fit"}
    assert paths["config"] == folder / "ikalibr-config.yaml"
    assert (folder / "ikalibr-config.yaml").is_file()
    assert (folder / "front_wide-intri.yaml").is_file()
    assert (folder / "front_narrow-intri.yaml").is_file()


def test_main_config_basics(gen):
    _, folder = gen
    cfg = yaml.safe_load((folder / "ikalibr-config.yaml").read_text())["Configor"]
    ds = cfg["DataStream"]

    # absolute .mcap BagPath
    bag = Path(ds["BagPath"])
    assert bag.is_absolute() and bag.suffix == ".mcap" and bag == MCAP.resolve()

    # single front lidar, PandarXT
    lidars = ds["LiDARTopics"]
    assert len(lidars) == 1
    assert lidars[0]["key"] == "/sensing/lidar/front/pointcloud_raw"
    assert lidars[0]["value"]["Type"] == "PANDAR_XT_POINTS"

    # two GS cameras with LIN_POS_SPLINE (see module docstring)
    cams = ds["CameraTopics"]
    assert len(cams) == 2
    for cam, topic in zip(cams, ("/sensing/camera/front_wide/image_compressed",
                                 "/sensing/camera/front_narrow/image_compressed")):
        assert cam["key"] == topic
        assert cam["value"]["Type"] == "SENSOR_IMAGE_COMP_GS"
        assert cam["value"]["ScaleSplineType"] == "LIN_POS_SPLINE"

    # temporal params off, prior path empty, refer imu
    assert cfg["Prior"]["OptTemporalParams"] is False
    assert cfg["Prior"]["SpatTempPrioriPath"] == ""
    assert ds["ReferIMU"] == "/imu/data"

    # empty optional sections still present (cereal requires all sections)
    assert ds["RadarTopics"] == []
    assert ds["RGBDTopics"] == []
    assert ds["EventTopics"] == []

    # all generated paths absolute
    assert Path(ds["OutputPath"]).is_absolute()
    for cam in cams:
        assert Path(cam["value"]["Intrinsics"]).is_absolute()


def test_timestamp_convention_comment(gen):
    _, folder = gen
    text = (folder / "ikalibr-config.yaml").read_text()
    assert "timestamp_convention: exposure_start" in text


def test_cereal_intrinsics_layout(gen):
    _, folder = gen
    wide_text = (folder / "front_wide-intri.yaml").read_text()
    narrow_text = (folder / "front_narrow-intri.yaml").read_text()
    assert "polymorphic_name: pinhole_" in wide_text
    assert "polymorphic_name: pinhole_" in narrow_text

    wide = _cereal(folder / "front_wide-intri.yaml")
    narrow = _cereal(folder / "front_narrow-intri.yaml")
    assert wide["focal_length"][0] == pytest.approx(1187.2850070342, rel=0.0)
    assert narrow["focal_length"][0] == pytest.approx(1938.406839089, rel=0.0)
    assert wide["img_width"] == 1920 and wide["img_height"] == 1536
    assert narrow["img_width"] == 1920 and narrow["img_height"] == 1536


def test_distortion_model_selection(gen):
    """front_narrow -> brown5; front_wide -> equi4 iff p95 < 0.3 px (same family as MINS)."""
    _, folder = gen
    wide = yaml.safe_load((folder / "front_wide-intri.yaml").read_text())["Intrinsics"]
    narrow = yaml.safe_load((folder / "front_narrow-intri.yaml").read_text())["Intrinsics"]

    assert narrow["polymorphic_name"] == "pinhole_brown_t2"
    assert len(narrow["ptr_wrapper"]["data"]["disto_param"]) == 5

    fits = fit_all(load_intrinsics(CALIB, "cam_front_wide"))
    if fits["equi4"].p95_px < 0.3:
        assert wide["polymorphic_name"] == "pinhole_fisheye"
        assert len(wide["ptr_wrapper"]["data"]["disto_param"]) == 4
    else:
        assert wide["polymorphic_name"] == "pinhole_brown_t2"
        assert len(wide["ptr_wrapper"]["data"]["disto_param"]) == 5


def test_key_values_match_golden(gen):
    """Apart from paths, generated key values equal the Task 7 golden config."""
    _, folder = gen
    cfg = yaml.safe_load((folder / "ikalibr-config.yaml").read_text())["Configor"]
    gold = yaml.safe_load(GOLDEN.read_text())["Configor"]

    assert cfg["Prior"] == gold["Prior"]
    assert cfg["Preference"] == gold["Preference"]
    # IMU topic block matches the golden apart from the (absolute) intrinsics path
    gen_imu = cfg["DataStream"]["IMUTopics"][0]
    gold_imu = gold["DataStream"]["IMUTopics"][0]
    assert gen_imu["key"] == gold_imu["key"]
    assert gen_imu["value"]["Type"] == gold_imu["value"]["Type"]
    assert gen_imu["value"]["AcceWeight"] == gold_imu["value"]["AcceWeight"]
    assert gen_imu["value"]["GyroWeight"] == gold_imu["value"]["GyroWeight"]
    assert cfg["DataStream"]["LiDARTopics"] == gold["DataStream"]["LiDARTopics"]
    assert cfg["DataStream"]["ReferIMU"] == gold["DataStream"]["ReferIMU"]
    assert cfg["DataStream"]["BeginTime"] == gold["DataStream"]["BeginTime"]
    assert cfg["DataStream"]["Duration"] == gold["DataStream"]["Duration"]
    for gen_cam, gold_cam in zip(cfg["DataStream"]["CameraTopics"],
                                 gold["DataStream"]["CameraTopics"]):
        assert gen_cam["key"] == gold_cam["key"]
        assert gen_cam["value"]["Type"] == gold_cam["value"]["Type"]
        assert gen_cam["value"]["Weight"] == gold_cam["value"]["Weight"]
        assert gen_cam["value"]["TrackLengthMin"] == gold_cam["value"]["TrackLengthMin"]
        assert gen_cam["value"]["ScaleSplineType"] == gold_cam["value"]["ScaleSplineType"]


def test_distortion_fit_json(gen):
    import json

    paths, _ = gen
    fit_path = Path(paths["distortion_fit"])
    assert fit_path.is_file()
    data = json.loads(fit_path.read_text())
    # residuals per camera per model + the selection conclusion
    for cam in ("cam_front_wide", "cam_front_narrow"):
        assert cam in data
        for model in ("brown5", "radtan4", "equi4"):
            entry = data[cam][model]
            assert set(entry) == {"params", "p95_px", "max_px", "roi80_max_px"}
            assert len(entry["params"]) == {"brown5": 5, "radtan4": 4, "equi4": 4}[model]
    assert "selection" in data
    assert data["selection"]["cam_front_narrow"] == "brown5"
    assert data["selection"]["cam_front_wide"] in ("brown5", "equi4")
