std_msgs/Header header
bool valid
uint32 downsampled_points
uint32 effct_feat_num
uint16 eskf_iterations
float64 res_mean

# Ascending spectra. Pose combines position in camera_init and rotation in body.
float64[6] eig_pose
float64[3] eig_trans
float64[3] eig_rot
float64 min_eig_pose
float64 min_eig_trans
float64 min_eig_rot
float64 min_eig_trans_ratio
float64 cond_pose
float64 cond_trans
float64 cond_rot

# Eigenvectors represent unsigned axes. Translation is in camera_init, rotation in body.
float64[6] degen_vec_pose
geometry_msgs/Vector3 degen_dir_trans
geometry_msgs/Vector3 degen_dir_rot

float64 eig_threshold_trans
float64 eig_threshold_rot
bool degenerate_trans
bool degenerate_rot
bool is_degenerate

# Row-major upper triangle of H_pose^T H_pose.
float64[21] hth_upper
