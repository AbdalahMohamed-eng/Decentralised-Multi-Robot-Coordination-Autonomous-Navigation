# One world-frame 3D detection (the record `semantic_pipeline.association.associate` consumes). Ground truth never appears here.
string detection_id
string robot
uint32 frame_id
float64 t_s
string class_name            # `class` in the Python dicts
float32 confidence
geometry_msgs/Point position           # box centre, map frame
float32 yaw_rad                        # heading mod pi
geometry_msgs/Vector3 dimensions       # sx, sy, sz (m)
geometry_msgs/Point camera_position    # camera origin, map frame
float32 depth_est_m                    # range along the viewing ray used for this detection (NaN if unknown); NOT a z-depth
float32 depth_ref_m                    # reference range along the ray (NaN if none); logged for the evaluator only, stripped before association
