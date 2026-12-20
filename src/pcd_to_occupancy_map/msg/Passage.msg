# Passage IDs are 1-based indices in Topology.passages.
uint32 lower_region
uint32 upper_region
uint8 type  # 2 ramp, 3 stairs
bool allow_up
bool allow_down
# Centres of approach gates in map metres, ordered uphill.
float64 lower_x
float64 lower_y
float64 upper_x
float64 upper_y
float64 width
