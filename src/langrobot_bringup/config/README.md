No parameter files are stored here on purpose: controller, SLAM and Nav2 parameters are
generated at launch time from the existing `ackermann_bringup/config/*.yaml`
(see `langrobot_formation/config_gen.py`), so the upstream tuning is reused, not copied.
Formation parameters live in `langrobot_formation/config/formation.yaml`.
