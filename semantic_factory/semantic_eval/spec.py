"""Frozen parameters of the metric specification (see ../METRICS.md). Changing any value changes SPEC_VERSION."""
SPEC_VERSION = "metrics-spec/1.1"

CLASSES = ("machine", "rack", "pallet", "door", "forklift", "workbench", "barrier", "obstacle")

IOU_THRESHOLDS = (0.25, 0.50)   # 3D IoU thresholds for P/R/AP; the first is primary
PRIMARY_IOU = 0.25
GATE_FLOOR_M = 0.5              # 1.1: M2 gate and M3 ray gate = max(GATE_FLOOR_M, half BEV diagonal of the ground-truth box)
REF_GATE_M = 0.5                # 1.1: M3 reference-point gate: distance from the reference surface point to the GT box
RASTER_RES_M = 0.05             # mIoU raster resolution
RASTER_X = (-0.5, 48.5)         # raster extent covers the wall plane so doors are inside
RASTER_Y = (-0.5, 30.5)
YAW_MIN_ASPECT = 1.2            # orientation error only for GT objects with max(sx,sy)/min(sx,sy) >= this
MIN_RANGE_M = 0.5               # scale ratio undefined below this true camera-object range
RATE_FRACTION = 0.95            # sustained iff rate >= RATE_FRACTION * target and no scheduled frame dropped
PERCENTILES = (50, 90, 95)      # numpy 'linear' interpolation
EXAMPLES_MAX = 10
