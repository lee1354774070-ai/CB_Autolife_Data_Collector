"""LeRobot dataset labels, independent of ROS routing and DAgger control profiles."""

S2_LABEL = "autolife_s2"
S3_LABEL = "autolife_s3"
ROBOT_TYPES = (S2_LABEL, S3_LABEL)
DEFAULT_RECORDING_ROBOT_TYPE = S3_LABEL


def check_robot_type(label: str) -> None:
    if label not in ROBOT_TYPES:
        raise ValueError(f"Unsupported ROBOT_TYPE={label!r}; use {S2_LABEL} or {S3_LABEL} for the actual chassis.")
