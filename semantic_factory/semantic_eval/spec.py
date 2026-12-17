"""Frozen parameters of the metric specification (see ../METRICS.md). Changing any value changes SPEC_VERSION."""
SPEC_VERSION = "metrics-spec/1.0"

CLASSES = ("machine", "rack", "pallet", "door", "forklift", "workbench", "barrier", "obstacle")

IOU_THRESHOLDS = (0.25, 0.50)   # 3D IoU thresholds for P/R/AP; the first is primary
PRIMARY_IOU = 0.25
MATCH_GATE_M = 2.0              # centre-distance gate for localisation, coverage, association (M2, M3)
RASTER_RES_M = 0.05             # mIoU raster resolution
RASTER_X = (-0.5, 48.5)         # raster extent covers the wall plane so doors are inside
RASTER_Y = (-0.5, 30.5)
YAW_MIN_ASPECT = 1.2            # orientation error only for GT objects with max(sx,sy)/min(sx,sy) >= this
RAY_MIN_RADIUS_M = 0.5          # M3 ray gate: GT object is a candidate if the viewing ray passes within max(this, half BEV diagonal) of its centre
MIN_RANGE_M = 0.5               # scale ratio undefined below this true camera-object range
RATE_FRACTION = 0.95            # sustained iff rate >= RATE_FRACTION * target and no scheduled frame dropped
PERCENTILES = (50, 90, 95)      # numpy 'linear' interpolation
EXAMPLES_MAX = 10
