std_msgs/Header header
nav_msgs/MapMetaData info
# Row-major, zero means no region/passage. A cell cannot belong to both.
uint32[] region
uint32[] passage
float32[] confidence
# Indexed by region ID, index zero is reserved (-1).
int8[] region_level
float64[] level_heights
Passage[] passages
