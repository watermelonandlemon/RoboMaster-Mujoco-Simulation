import sys
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from vision_imu import VisualInertialEstimator, qrot, detect_green_target
from guidance import VisualGuidanceController, ALGORITHMS, DEFAULTS

def test_camera_forward_maps_to_flight_x():
    from vision_imu import CAMERA_TO_FLIGHT
    ray=qrot(CAMERA_TO_FLIGHT,(0,0,-1))
    assert np.allclose(ray,(1,0,0),atol=1e-8)

def test_green_detector_finds_synthetic_green_feature():
    image=np.zeros((240,320,3),dtype=np.uint8)
    image[116:124,157:163]=[0,255,0]
    result=detect_green_target(image)
    assert result is not None
    assert abs(result["u"]-159.5)<1.0
    assert abs(result["v"]-119.5)<1.0

def test_imu_initialization_and_integration_finite():
    cfg=dict(DEFAULTS)
    est=VisualInertialEstimator(cfg)
    p={"time_s":0.0,"data":{"angular_velocity_body_rad_s":[0,0,0],
       "acceleration_body_mps2":[0,0,0],"acceleration_valid":True}}
    est.update_imu(p)
    p["time_s"]=1/30
    est.update_imu(p)
    assert np.isfinite(est.velocity_world).all()
    assert np.isclose(np.linalg.norm(est.velocity_world),cfg["launch_speed_mps"],atol=1e-6)

def test_only_pure_pursuit_is_available_and_returns_finite_wrench():
    cfg=dict(DEFAULTS)
    est=VisualInertialEstimator(cfg)
    obs={"bearing_body":np.array([0.98,0.1,0.12]),
         "los_rate_body":np.array([0.01,-0.02,0.0]),
         "range_m":5.0,"range_rate_mps":-10.0,"range_rate_valid":True,
         "pixel":(170,110),"bbox":(160,100,10,12)}
    assert set(ALGORITHMS) == {"pure_pursuit"}
    controller = VisualGuidanceController("pure_pursuit", cfg)
    wrench, _ = controller.compute(obs, est, 0.1)
    assert len(wrench) == 6
    assert np.isfinite(wrench).all()
    assert np.linalg.norm(wrench[:3]) <= cfg["mass_kg_reference"] * cfg["max_accel_mps2"] + 1e-8

def test_control_code_has_no_truth_topic_subscription():
    """在线控制器只能从相机图像和 IMU 获取观测。"""
    root=Path(__file__).resolve().parents[1]
    source=(root/"active.py").read_text(encoding="utf-8")
    link=(root/"simulator_link.py").read_text(encoding="utf-8")
    assert "TOPIC_STATE" not in source and "TOPIC_STATE" not in link
    assert "TOPIC_VISION_GT" not in source
    assert '"dart/state"' not in link
    assert "TOPIC_VISION_GT" not in link
    assert "TOPIC_IMAGE" in link and "dart/image" in link
    assert "TOPIC_IMU" in link and "dart/imu" in link


def test_visual_observation_produces_bearing_and_scale_range():
    cfg=dict(DEFAULTS)
    est=VisualInertialEstimator(cfg)
    image=np.zeros((240,320,3),dtype=np.uint8)
    image[116:124,157:163]=[0,255,0]
    obs=est.observe_image(image,0.0)
    assert obs is not None
    assert np.isfinite(obs["bearing_body"]).all()
    assert abs(np.linalg.norm(obs["bearing_body"])-1.0)<1e-8
    assert obs["range_m"]>0.3

def test_estimator_has_only_launch_position_prior():
    cfg=dict(DEFAULTS)
    assert "target_base_world_m" not in cfg
    assert "use_launch_position" in cfg
    estimator=VisualInertialEstimator(cfg)
    assert not hasattr(estimator,"target_base_world")
    assert np.allclose(estimator.position_world,cfg["launch_position_world_m"])
