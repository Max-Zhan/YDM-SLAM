#ifndef LK_FLOW_UTIL_H
#define LK_FLOW_UTIL_H

#include <opencv2/opencv.hpp>

namespace ORB_SLAM3 {

struct LKFlowResult {
    cv::Mat flow_lr;        // CV_32FC2 at low-res (320x240)
    cv::Mat valid_mask_lr;  // CV_8UC1 at low-res (255 if valid)
    int num_tracked = 0;
    int num_inliers = 0;
    bool ok = false;
};

// Compute sparse LK flow at low resolution, then interpolate to dense.
// prev_gray / cur_gray: full-resolution CV_8UC1 images.
// lr_width / lr_height: low-res target size (default 320x240).
// max_corners: max GFTT corners to detect (default 1200).
LKFlowResult ComputeLKDenseFlowLR(const cv::Mat &prev_gray,
                                   const cv::Mat &cur_gray,
                                   int lr_width  = 320,
                                   int lr_height = 240,
                                   int max_corners = 1200);

} // namespace ORB_SLAM3

#endif // LK_FLOW_UTIL_H
