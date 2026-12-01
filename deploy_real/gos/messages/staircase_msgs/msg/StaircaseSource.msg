# Atomic estimator output; acquisition stamp is retained from PointCloud2.
# An empty estimate list means unknown/no detection, never verified flat.
std_msgs/Header header
uint64 source_seq
string epoch
geometry_msgs/Pose pose
builtin_interfaces/Time pose_stamp
builtin_interfaces/Time cloud_window_start
bool current_scan_only
StaircaseMsg[] estimates
