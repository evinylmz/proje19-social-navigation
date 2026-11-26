"""Core algorithms for Human-Aware Campus Service Robotics & Social Navigation."""

from .tracking import (
    MultiHumanTracker,
    detect_f_formations,
    extract_lidar_person_clusters,
)
from .prediction import BayesianIntentInferencer, predict_sfm_trajectories
from .proxemics import (
    asymmetric_gaussian_cost,
    isotropic_proxemics_cost,
    group_o_space_cost,
    total_social_cost,
    compute_social_velocity_scale,
)
from .behavior_tree import (
    Status,
    Selector,
    Sequence,
    Condition,
    Action,
    CampusDeliveryBlackboard,
    build_campus_behavior_tree,
)
from .metrics import EpisodeMetricsTracker
from .rvo import compute_rvo_velocity

