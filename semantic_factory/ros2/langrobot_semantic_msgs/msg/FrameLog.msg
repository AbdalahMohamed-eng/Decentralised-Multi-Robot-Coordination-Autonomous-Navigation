# One scheduled detection tick (METRICS.md section 8 frame_log): every tick is logged, including dropped ones.
string robot
uint32 frame_id
float64 t_capture_s
float64 t_done_s            # NaN if dropped
bool dropped
