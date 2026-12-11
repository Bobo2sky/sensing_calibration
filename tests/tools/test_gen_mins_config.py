"""Tests for tools/gen_mins_config.py — MINS subscribe-mode config generator.

The first block of assertions is the task brief's mandated list (lidar/cam
calibration flags, topics, prior round-trip, IMU noise, gravity, no GPS, no
surround).  The remaining tests pin the generator's design decisions:

* segment id parsed from the mcap filename -> ``<out_dir>/00047/mins/`` layout
* distortion model selection between the two MINS families (radtan4 / equi4)
  by the lower ``p95_px`` of the ``calib_io`` fit
* ``compressed: true`` on both cameras (topics carry CompressedImage)
* readback through ``cv2.FileStorage`` — the same parser the real MINS node
  uses — to machine-verify the generated files beyond pyyaml
"""

from pathlib import Path

import numpy as np
import pytest
import yaml

from tools.calib_io import load_extrinsics, load_intrinsics
from tools.gen_mins_config import generate

CALIB = Path("calib/calibration/sensing")
MCAP = Path("data/hg_data_00047_LAAAVEDJ5S1001711_20261210130456.mcap")

SUBFILES = (
    "config_system.yaml",
    "config_imu.yaml",
    "config_camera.yaml",
    "config_lidar.yaml",
    "config_estimator.yaml",
    "config_init.yaml",
)
ALL_FILES = ("config.yaml",) + SUBFILES


@pytest.fixture(scope="module")
def gen(tmp_path_factory):
    out_dir = tmp_path_factory.mktemp("configs")
    paths = generate(MCAP, CALIB, out_dir)
    folder = out_dir / "00047" / "mins"
    return paths, folder


def _load(path):
    """Strip the OpenCV FileStorage header line and parse with pyyaml."""
    first, rest = path.read_text().split("\n", 1)
    assert first == "%YAML:1.0"
    return yaml.safe_load(rest)


def test_file_group_and_opencv_header(gen):
    paths, folder = gen
    assert set(paths) == {
        "config",
        "config_system",
        "config_estimator",
        "config_camera",
        "config_imu",
        "config_lidar",
        "config_init",
    }
    for name in ALL_FILES:
        assert (folder / name).is_file(), name
    assert paths["config"] == folder / "config.yaml"
    for name in ALL_FILES:
        assert isinstance(_load(folder / name), dict)


def test_main_config_references_subfiles_no_gps(gen):
    _, folder = gen
    main = _load(folder / "config.yaml")
    assert set(main) == {
        "config_system",
        "config_estimator",
        "config_camera",
        "config_imu",
        "config_lidar",
        "config_init",
    }
    assert main["config_lidar"] == "config_lidar.yaml"
    # no gps / wheel / vicon / simulation config anywhere
    assert "config_gps" not in main and "gps" not in main
    assert not (folder / "config_gps.yaml").exists()


def test_lidar_block(gen):
    _, folder = gen
    lidar = _load(folder / "config_lidar.yaml")["lidar"]
    assert lidar["max_n"] == 1
    assert lidar["do_calib_ext"] is True
    assert lidar["do_calib_dt"] is False
    assert lidar["init_cov_ex_o"] == 1e-6
    assert lidar["init_cov_ex_p"] == 1e-6
    assert lidar["min_range"] == 1.5
    assert lidar["max_range"] == 80
    assert lidar["raw_do_downsample"] is True
    assert lidar["raw_downsample_size"] == 2.0
    assert lidar["raw_remove_motion_blur"] is False


def test_lidar0_topic_and_prior(gen):
    _, folder = gen
    lidar0 = _load(folder / "config_lidar.yaml")["lidar0"]
    assert lidar0["topic"] == "/sensing/lidar/front/pointcloud_raw"
    assert lidar0["timeoffset"] == 0.0
    # prior round-trip: config 4x4 must equal the EOL T_base_lidar elementwise
    prior = load_extrinsics(CALIB, "lidar_front").to_matrix4()
    T = np.asarray(lidar0["T_imu_lidar"], dtype=float)
    assert T.shape == (4, 4)
    np.testing.assert_allclose(T, prior, rtol=0.0, atol=1e-9)


def test_cam_block_flags(gen):
    _, folder = gen
    cam = _load(folder / "config_camera.yaml")["cam"]
    assert cam["max_n"] == 2
    assert cam["do_calib_ext"] is True
    assert cam["do_calib_int"] is False
    assert cam["do_calib_dt"] is False
    assert cam["init_cov_ex_o"] == 1e-6
    assert cam["init_cov_ex_p"] == 1e-6
    assert cam["use_stereo"] is False
    assert cam["downsample"] is False


def test_cam0_cam1_blocks(gen):
    _, folder = gen
    data = _load(folder / "config_camera.yaml")
    wide = load_intrinsics(CALIB, "cam_front_wide")
    narrow = load_intrinsics(CALIB, "cam_front_narrow")

    assert data["cam0"]["topic"] == "/sensing/camera/front_wide/image_compressed"
    assert data["cam1"]["topic"] == "/sensing/camera/front_narrow/image_compressed"
    for i, intr in ((0, wide), (1, narrow)):
        block = data[f"cam{i}"]
        assert block["timeoffset"] == 0.0
        assert block["compressed"] is True
        assert block["intrinsics"] == [intr.fx, intr.fy, intr.cx, intr.cy]
        assert block["resolution"] == [intr.width, intr.height]
        assert len(block["distortion_coeffs"]) == 4
        assert block["distortion_model"] in ("radtan", "equidistant")

    # model selection: lower p95_px of the calib_io fit wins
    #   front_wide : radtan4 p95 ~1.49 px (max ~11 px, unusable) vs equi4 ~0.28 px
    #   front_narrow: radtan4 p95 ~0.20 px vs equi4 ~0.62 px
    assert data["cam0"]["distortion_model"] == "equidistant"
    assert data["cam1"]["distortion_model"] == "radtan"
    np.testing.assert_allclose(
        data["cam0"]["distortion_coeffs"],
        [-0.0919545236549268, -0.006345846021292111, 0.01394188307500949, -0.01114557606263389],
        rtol=1e-6,
        atol=0.0,
    )
    np.testing.assert_allclose(
        data["cam1"]["distortion_coeffs"],
        [-0.5390182982146063, 0.26389956562412786, 0.0005402774646308961, 4.9771516529983765e-05],
        rtol=1e-6,
        atol=0.0,
    )


def test_cam_priors_roundtrip(gen):
    _, folder = gen
    data = _load(folder / "config_camera.yaml")
    for i, frame in ((0, "cam_front_wide"), (1, "cam_front_narrow")):
        prior = load_extrinsics(CALIB, frame).to_matrix4()
        T = np.asarray(data[f"cam{i}"]["T_imu_cam"], dtype=float)
        assert T.shape == (4, 4)
        np.testing.assert_allclose(T, prior, rtol=0.0, atol=1e-9)


def test_imu_block(gen):
    _, folder = gen
    imu = _load(folder / "config_imu.yaml")["imu"]
    assert imu["gyro_noise"] == 1.7e-3
    assert imu["accel_noise"] == 0.02
    # bias terms copied from the euroc_mav template
    assert imu["gyro_bias"] == 1.9393e-05
    assert imu["accel_bias"] == 3.0000e-03
    assert imu["topic"] == "/imu/data"


def test_estimator_and_init(gen):
    _, folder = gen
    est = _load(folder / "config_estimator.yaml")["est"]
    assert est["gravity_mag"] == 9.79
    assert est["use_imu_res"] is True
    assert est["use_imu_cov"] is False
    assert est["use_pol_cov"] is True
    init = _load(folder / "config_init.yaml")["init"]
    assert init["imu_only_init"] is True
    assert init["use_gt"] is False


def test_system_block_subscribe_mode(gen):
    _, folder = gen
    sys = _load(folder / "config_system.yaml")["sys"]
    # subscribe mode: no bag replay, data from live topics.  MINS's
    # OptionsSystem still requires the path_bag key to be present, so it is
    # filled with the segment mcap (absolute) — unused by `mins subscribe`.
    assert sys["path_bag"] == str(MCAP.resolve())
    assert sys["bag_start"] == 0
    assert sys["bag_durr"] == -1
    assert sys["verbosity"] == 1


def test_no_surround_topic_string(gen):
    _, folder = gen
    for name in ALL_FILES:
        text = (folder / name).read_text()
        assert "surround" not in text, name
        assert "/sensing/lidar/surround" not in text, name


def test_opencv_filestorage_readback(gen):
    """Machine-verify with OpenCV's own parser (the one MINS uses)."""
    cv2 = pytest.importorskip("cv2")
    _, folder = gen
    fs = cv2.FileStorage(str(folder / "config_lidar.yaml"), cv2.FILE_STORAGE_READ)
    assert fs.isOpened()
    T = fs.getNode("lidar0").getNode("T_imu_lidar")
    assert T.size() == 4
    mat = [[T.at(r).at(c).real() for c in range(4)] for r in range(4)]
    topic = fs.getNode("lidar0").getNode("topic").string()
    fs.release()
    assert topic == "/sensing/lidar/front/pointcloud_raw"
    prior = load_extrinsics(CALIB, "lidar_front").to_matrix4()
    np.testing.assert_allclose(np.asarray(mat), prior, rtol=0.0, atol=1e-9)
