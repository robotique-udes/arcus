# Published by arcus_sysid on /sysid/marker to label the recording for offline processing.

# Event enum
uint8 RUN_START = 0
uint8 SEGMENT_START = 1
uint8 SEGMENT_END = 2
uint8 SEGMENT_ABORT = 3
uint8 RUN_END = 4

std_msgs/Header header
uint8 event
string test_id          # e.g. T08
string profile_name     # profile file name without extension
string profile_hash     # first 12 hex characters of the profile file's SHA-256
string run_id           # unique per run, e.g. 20261210-143205
int32 segment_index     # -1 for RUN_START and RUN_END
string segment_name
float64 segment_duration
string params_json      # the segment's expanded parameters, as JSON
