"""The guided experiments of the Engineering Lab, in teaching order."""

from .agile_flight import EXPERIMENT as AGILE
from .airspace import EXPERIMENT as AIRSPACE
from .attitude import EXPERIMENT as ATTITUDE
from .base import Experiment, ExperimentError
from .crop_health import EXPERIMENT as CROP_HEALTH
from .depth_camera import EXPERIMENT as DEPTH_CAMERA
from .estimators import EXPERIMENT as ESTIMATORS
from .gps_spoofing import EXPERIMENT as GPS_SPOOFING
from .exploration import EXPERIMENT as EXPLORATION
from .fc_timing import EXPERIMENT as FC_TIMING
from .fixed_wing import EXPERIMENT as FIXED_WING
from .mass_thrust import EXPERIMENT as MASS_THRUST
from .missions import EXPERIMENT as MISSIONS
from .mpc_corners import EXPERIMENT as MPC_CORNERS
from .photogrammetry import EXPERIMENT as PHOTOGRAMMETRY
from .visual_odometry import EXPERIMENT as VISUAL_ODOMETRY
from .loop_closure import EXPERIMENT as LOOP_CLOSURE
from .system_id import EXPERIMENT as SYSTEM_ID
from .swarm_assignment import EXPERIMENT as SWARM_ASSIGNMENT
from .target_tracking import EXPERIMENT as TARGET_TRACKING
from .sense_avoid import EXPERIMENT as SENSE_AVOID
from .sensor_calibration import EXPERIMENT as SENSOR_CALIBRATION
from .weather_sensors import EXPERIMENT as WEATHER_SENSORS
from .pid_tuning import EXPERIMENT as PID_TUNING
from .radio_link import EXPERIMENT as RADIO_LINK
from .robustness import EXPERIMENT as ROBUSTNESS
from .precision_landing import EXPERIMENT as PRECISION_LANDING
from .sensor_noise import EXPERIMENT as SENSOR_NOISE
from .survey_mapping import EXPERIMENT as SURVEY
from .thrust_takeoff import EXPERIMENT as THRUST_TAKEOFF
from .wind import EXPERIMENT as WIND

EXPERIMENTS: dict[str, Experiment] = {
    e.id: e for e in (THRUST_TAKEOFF, MASS_THRUST, ATTITUDE, PID_TUNING, WIND, SENSOR_NOISE, MISSIONS, SURVEY, PRECISION_LANDING, CROP_HEALTH,
                 AGILE, ESTIMATORS, EXPLORATION, DEPTH_CAMERA, PHOTOGRAMMETRY, VISUAL_ODOMETRY, LOOP_CLOSURE, SWARM_ASSIGNMENT, WEATHER_SENSORS,
                 TARGET_TRACKING, SENSE_AVOID, SENSOR_CALIBRATION, RADIO_LINK, ROBUSTNESS, GPS_SPOOFING, SYSTEM_ID,
                 MPC_CORNERS, FC_TIMING, AIRSPACE, FIXED_WING)
}


def get_experiment(experiment_id: str) -> Experiment:
    try:
        return EXPERIMENTS[experiment_id]
    except KeyError:
        raise ExperimentError(f"Unknown experiment '{experiment_id}'.") from None


__all__ = ["EXPERIMENTS", "Experiment", "ExperimentError", "get_experiment"]
