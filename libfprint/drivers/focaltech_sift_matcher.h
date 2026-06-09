#pragma once

#include <opencv2/core.hpp>
#include <opencv2/features2d.hpp>
#include <cstdint>
#include <vector>

struct SiftFrame
{
  std::vector<cv::KeyPoint> keypoints;
  cv::Mat descriptors;
};

struct SiftTemplate
{
  uint32_t version = 1;
  int image_width = 640;
  int image_height = 800;
  std::vector<SiftFrame> frames;
};

cv::Mat preprocess_16bit(const uint16_t *raw, int width, int height,
                         int upscale = 10,
                         int bilateral_d = 7, double bilateral_sigma_color = 50,
                         double clahe_clip = 4.0, int clahe_tile = 8,
                         int box_ksize = 31);

SiftFrame extract_sift(const cv::Mat &img);

int match_sift(const SiftFrame &probe, const SiftFrame &enrolled,
               double ratio_thresh = 0.8, double ransac_thresh = 5.0);

std::vector<uint8_t> serialize_template(const SiftTemplate &tmpl);

SiftTemplate deserialize_template(const uint8_t *data, size_t len);