#include "focaltech_sift_matcher.h"
#include <opencv2/imgproc.hpp>
#include <opencv2/calib3d.hpp>
#include <cstring>
#include <stdexcept>
#include <algorithm>

cv::Mat
preprocess_16bit(const uint16_t *raw, int width, int height,
                 int upscale,
                 int bilateral_d, double bilateral_sigma_color,
                 double clahe_clip, int clahe_tile,
                 int box_ksize)
{
  cv::Mat img(height, width, CV_32F);
  for (int y = 0; y < height; y++)
    for (int x = 0; x < width; x++)
      img.at<float>(y, x) = static_cast<float>(raw[y * width + x]);

  cv::resize(img, img, cv::Size(), upscale, upscale, cv::INTER_CUBIC);

  cv::bilateralFilter(img, img, bilateral_d, bilateral_sigma_color, bilateral_sigma_color);

  cv::Mat bg;
  cv::boxFilter(img, bg, -1, cv::Size(box_ksize, box_ksize));
  img = img - bg;

  double mn, mx;
  cv::minMaxLoc(img, &mn, &mx);
  if (mx - mn > 1e-6f)
    img = (img - mn) * (255.0 / (mx - mn));
  else
    img = cv::Mat::zeros(img.size(), CV_32F);

  img.convertTo(img, CV_8U);
  cv::Ptr<cv::CLAHE> clahe = cv::createCLAHE(clahe_clip, cv::Size(clahe_tile, clahe_tile));
  clahe->apply(img, img);

  return img;
}

static void
sift_frame_deep_copy(SiftFrame &dst, const SiftFrame &src)
{
  dst.keypoints = src.keypoints;
  dst.descriptors = src.descriptors.clone();
}

SiftFrame
extract_sift(const cv::Mat &img)
{
  SiftFrame frame;
  cv::Ptr<cv::SIFT> sift = cv::SIFT::create();
  sift->detectAndCompute(img, cv::noArray(), frame.keypoints, frame.descriptors);
  return frame;
}

int
match_sift(const SiftFrame &probe, const SiftFrame &enrolled,
           double ratio_thresh, double ransac_thresh)
{
  if (probe.descriptors.empty() || enrolled.descriptors.empty())
    return 0;
  if (probe.descriptors.rows < 2 || enrolled.descriptors.rows < 2)
    return 0;

  cv::Ptr<cv::BFMatcher> matcher = cv::BFMatcher::create();
  std::vector<std::vector<cv::DMatch>> knn_matches;
  matcher->knnMatch(probe.descriptors, enrolled.descriptors, knn_matches, 2);

  std::vector<cv::DMatch> good;
  for (auto &m : knn_matches)
  {
    if (m.size() < 2)
      continue;
    if (m[0].distance < ratio_thresh * m[1].distance)
      good.push_back(m[0]);
  }

  if (good.size() < 4)
    return static_cast<int>(good.size());

  std::vector<cv::Point2f> src_pts, dst_pts;
  src_pts.reserve(good.size());
  dst_pts.reserve(good.size());
  for (auto &m : good)
  {
    src_pts.push_back(probe.keypoints[m.queryIdx].pt);
    dst_pts.push_back(enrolled.keypoints[m.trainIdx].pt);
  }

  cv::Mat mask;
  cv::findHomography(src_pts, dst_pts, cv::RANSAC, ransac_thresh, mask);

  if (mask.empty())
    return 0;

  return cv::countNonZero(mask);
}

static void
write_u32_le(std::vector<uint8_t> &buf, uint32_t v)
{
  buf.push_back(static_cast<uint8_t>(v & 0xFF));
  buf.push_back(static_cast<uint8_t>((v >> 8) & 0xFF));
  buf.push_back(static_cast<uint8_t>((v >> 16) & 0xFF));
  buf.push_back(static_cast<uint8_t>((v >> 24) & 0xFF));
}

static uint32_t
read_u32_le(const uint8_t *&p)
{
  uint32_t v = p[0] | (static_cast<uint32_t>(p[1]) << 8) |
               (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
  p += 4;
  return v;
}

static void
write_f32_le(std::vector<uint8_t> &buf, float v)
{
  uint32_t iv;
  memcpy(&iv, &v, sizeof(iv));
  write_u32_le(buf, iv);
}

static float
read_f32_le(const uint8_t *&p)
{
  uint32_t iv = read_u32_le(p);
  float v;
  memcpy(&v, &iv, sizeof(v));
  return v;
}

std::vector<uint8_t>
serialize_template(const SiftTemplate &tmpl)
{
  std::vector<uint8_t> buf;
  buf.reserve(64 * 1024);

  write_u32_le(buf, 0x46534654);
  write_u32_le(buf, tmpl.version);
  write_u32_le(buf, static_cast<uint32_t>(tmpl.frames.size()));
  write_u32_le(buf, static_cast<uint32_t>(tmpl.image_width));
  write_u32_le(buf, static_cast<uint32_t>(tmpl.image_height));

  for (auto &frame : tmpl.frames)
  {
    write_u32_le(buf, static_cast<uint32_t>(frame.keypoints.size()));

    for (size_t i = 0; i < frame.keypoints.size(); i++)
    {
      auto &kp = frame.keypoints[i];
      write_f32_le(buf, kp.pt.x);
      write_f32_le(buf, kp.pt.y);
      write_f32_le(buf, kp.size);
      write_f32_le(buf, kp.angle);

      if (i < static_cast<size_t>(frame.descriptors.rows))
      {
        const uint8_t *desc = frame.descriptors.ptr<uint8_t>(static_cast<int>(i));
        buf.insert(buf.end(), desc, desc + 128);
      }
      else
      {
        buf.insert(buf.end(), 128, 0);
      }
    }
  }

  return buf;
}

SiftTemplate
deserialize_template(const uint8_t *data, size_t len)
{
  SiftTemplate tmpl;
  if (!data || len < 20)
    return tmpl;

  const uint8_t *p = data;
  uint32_t magic = read_u32_le(p);
  if (magic != 0x46534654)
    return tmpl;

  tmpl.version = read_u32_le(p);
  uint32_t num_frames = read_u32_le(p);
  tmpl.image_width = static_cast<int>(read_u32_le(p));
  tmpl.image_height = static_cast<int>(read_u32_le(p));

  tmpl.frames.reserve(num_frames);

  for (uint32_t f = 0; f < num_frames; f++)
  {
    if (p + 4 > data + len)
      break;
    uint32_t num_kp = read_u32_le(p);

    SiftFrame frame;
    frame.keypoints.reserve(num_kp);

    std::vector<cv::Mat> desc_rows;
    desc_rows.reserve(num_kp);

    for (uint32_t i = 0; i < num_kp; i++)
    {
      if (p + 16 + 128 > data + len)
        break;

      float x = read_f32_le(p);
      float y = read_f32_le(p);
      float size = read_f32_le(p);
      float angle = read_f32_le(p);

      frame.keypoints.push_back(cv::KeyPoint(x, y, size, angle));

      cv::Mat row(1, 128, CV_8U);
      memcpy(row.data, p, 128);
      p += 128;
      desc_rows.push_back(row);
    }

    if (!desc_rows.empty())
    {
      cv::vconcat(desc_rows, frame.descriptors);
      frame.descriptors.convertTo(frame.descriptors, CV_32F);
    }

    tmpl.frames.push_back(std::move(frame));
  }

  return tmpl;
}