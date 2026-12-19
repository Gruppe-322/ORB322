READING GUIDE: test_1_main CSV OUTPUT
=====================================

Each run of test_1_main writes two files:

  --csv FILE            results file:   one row per image
  --landmarks-csv FILE  landmarks file: one row per landmark per image (8 per image)

Defaults are results.csv and landmarks.csv in the folder you run from.


RESULTS FILE (one row per image)
--------------------------------

Image and true pose (from the simulator's sim_metadata_*.json)
  image            image filename
  pose_tag         pose part of the name, e.g. nadir20_az72_roll24
  mode             hw = FPGA, sw = software only (--sw)
  nadir_true_deg   true angle between camera direction and straight down
  azimuth_deg      true direction the camera is tilted towards
  roll_deg         true rotation of the camera around its own axis

What the algorithm found
  n_keypoints      FAST keypoints used (capped at MAX_KEYPOINTS = 30000)
  n_in_frame       landmarks actually in the image (out of 8)
  n_found          landmarks reported as found
  n_correct        found landmarks at the right position
  n_inliers        landmarks RANSAC used to compute the attitude

Result and error
  ok               1 = attitude computed, 0 = failed
  error            why it failed: fewer_than_2_landmarks / ransac_failed /
                   no_keypoints / cannot_read_image / wrong_size /
                   dma_timeout / too_many_keypoints. Empty when ok=1.
                   Error columns below are nan when ok=0.
  nadir_est_deg    estimated nadir angle
  nadir_err_deg    estimated - true nadir angle. Only the SIZE of the tilt,
                   not its direction: the real pointing error is
                   sqrt(err_x_deg^2 + err_y_deg^2), which is never smaller
  att_err_deg      TOTAL ATTITUDE ERROR: size of the rotation between the
                   estimated and the true orientation. Main error measure.
  err_x_deg        error split into axes: x and y = tilt,
  err_y_deg          roll = rotation around the camera axis
  err_roll_deg       (in practice most of the error is in roll)

Timing (milliseconds)
  t_fast_ms        FAST + border filter + keeping the strongest 30000 (ARM)
  t_ofast_ms       oFAST: orientation of each keypoint (ARM)
  t_match_ms       rBRIEF + matching, incl. copying image/keypoints to the
                   FPGA, DMA and reading results back (or software, --sw)
  t_total_ms       whole image, start to finish. Also covers what the three
                   timers above do not: loading the PNG, landmark projection,
                   Gaussian blur, finding landmarks, RANSAC

Landmark lists (names separated by ;)
  found            landmarks reported as found
  correct          landmarks found at the right position
  in_frame         landmarks actually in the image


LANDMARKS FILE (one row per landmark per image)
-----------------------------------------------

  image, pose_tag, nadir_true_deg, roll_deg   which image the row belongs to
  template         landmark name (borreholm, dory, hals, Kridt,
                   frederikshavn, lundoe, testcenter, mariager_fjord)
  in_frame         1 = landmark is actually in the image
  true_x, true_y   true position in the image (pixels)
  found            1 = reported as found
  center_x,        where the program thinks the landmark is (pixels)
  center_y
  px_err           distance between found and true position (pixels)
  correct          1 = px_err <= half the template size (83-178 px)
  inlier           1 = used by RANSAC in the attitude calculation
  n_matches        keypoints whose descriptor matched this template
                   (anywhere in the image, Hamming distance <= MAX_DISTANCE)
  n_kept           matches inside the densest 3x3 block of 256x256 px cells.
                   Landmark counts as found if n_kept >= MIN_MATCHES (5);
                   its position is the median of these points.

USEFUL COMBINATIONS
-------------------

  found=1,    correct=0   false detection (landmark reported in wrong place)
  inlier=1,   correct=0   wrong landmark used for the attitude
                          (cause of the large errors)
  in_frame=1, found=0     landmark in the image but missed
  ok=1 with n_inliers=2   attitude from only 2 landmarks: not reliable,
                          can be wrong by up to 150+ degrees
