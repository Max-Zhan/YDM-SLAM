#include "DynamicProb/LKFlowUtil.h"

#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>
#include <opencv2/calib3d.hpp>
#include <cmath>
#include <algorithm>
#include <vector>

namespace ORB_SLAM3 {

LKFlowResult ComputeLKDenseFlowLR(const cv::Mat &prev_gray,
                                   const cv::Mat &cur_gray,
                                   int lr_width,
                                   int lr_height,
                                   int max_corners)
{
    LKFlowResult result;
    if (prev_gray.empty() || cur_gray.empty())
        return result;

    // 1. Downsample to low-res
    cv::Mat prev_lr, cur_lr;
    cv::resize(prev_gray, prev_lr, cv::Size(lr_width, lr_height), 0, 0, cv::INTER_AREA);
    cv::resize(cur_gray, cur_lr, cv::Size(lr_width, lr_height), 0, 0, cv::INTER_AREA);

    // 2. Detect GFTT corners in prev_lr
    std::vector<cv::Point2f> corners;
    cv::goodFeaturesToTrack(prev_lr, corners, max_corners,
                            0.01, 5.0, cv::noArray(), 3, false, 0.04);
    if (corners.size() < 8)
        return result;

    // 3. LK track to cur_lr
    std::vector<cv::Point2f> tracked;
    std::vector<uchar> status;
    std::vector<float> err;
    cv::calcOpticalFlowPyrLK(prev_lr, cur_lr, corners, tracked,
                              status, err, cv::Size(21, 21), 3);

    // Collect tracked pairs
    std::vector<cv::Point2f> pts_prev, pts_cur;
    pts_prev.reserve(corners.size());
    pts_cur.reserve(corners.size());
    for (size_t i = 0; i < corners.size(); ++i)
    {
        if (!status[i]) continue;
        pts_prev.push_back(corners[i]);
        pts_cur.push_back(tracked[i]);
    }
    result.num_tracked = static_cast<int>(pts_prev.size());
    if (pts_prev.size() < 8)
        return result;

    // 4. RANSAC F estimation to filter outliers
    cv::Mat inlier_mask;
    cv::Mat F = cv::findFundamentalMat(pts_prev, pts_cur, cv::FM_RANSAC, 1.0, 0.99, inlier_mask);
    if (F.empty())
        return result;

    // Collect inlier displacements
    std::vector<cv::Point2f> inl_pts;
    std::vector<cv::Vec2f> inl_disp;
    for (int i = 0; i < inlier_mask.rows; ++i)
    {
        if (!inlier_mask.at<uchar>(i)) continue;
        inl_pts.push_back(pts_prev[i]);
        inl_disp.push_back(cv::Vec2f(pts_cur[i].x - pts_prev[i].x,
                                      pts_cur[i].y - pts_prev[i].y));
    }
    result.num_inliers = static_cast<int>(inl_pts.size());
    if (inl_pts.size() < 4)
        return result;

    // 5-6. IDW interpolation → dense flow_lr
    const float kRadius = 40.0f;
    const float kRadiusSq = kRadius * kRadius;
    result.flow_lr = cv::Mat::zeros(lr_height, lr_width, CV_32FC2);
    result.valid_mask_lr = cv::Mat::zeros(lr_height, lr_width, CV_8UC1);

    cv::parallel_for_(cv::Range(0, lr_height), [&](const cv::Range &range) {
        for (int y = range.start; y < range.end; ++y)
        {
            cv::Vec2f *frow = result.flow_lr.ptr<cv::Vec2f>(y);
            uchar *vrow = result.valid_mask_lr.ptr<uchar>(y);
            for (int x = 0; x < lr_width; ++x)
            {
                float wsum = 0.0f;
                float fx = 0.0f, fy = 0.0f;
                float min_dist_sq = kRadiusSq + 1.0f;
                for (size_t k = 0; k < inl_pts.size(); ++k)
                {
                    const float dx = static_cast<float>(x) - inl_pts[k].x;
                    const float dy = static_cast<float>(y) - inl_pts[k].y;
                    const float d2 = dx * dx + dy * dy;
                    if (d2 < min_dist_sq) min_dist_sq = d2;
                    if (d2 > kRadiusSq) continue;
                    const float w = 1.0f / (d2 + 1.0f);
                    fx += w * inl_disp[k][0];
                    fy += w * inl_disp[k][1];
                    wsum += w;
                }
                if (wsum > 1e-6f)
                {
                    frow[x] = cv::Vec2f(fx / wsum, fy / wsum);
                }
                if (min_dist_sq <= kRadiusSq)
                    vrow[x] = 255;
            }
        }
    });

    result.ok = true;
    return result;
}

} // namespace ORB_SLAM3
