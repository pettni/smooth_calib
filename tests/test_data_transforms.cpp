// Copyright (C) 2022 Petter Nilsson. MIT License.

#include <gtest/gtest.h>

#include "smooth/calib/data/transforms/frame.hpp"
#include "smooth/calib/data/transforms/smoothen.hpp"
#include "smooth/calib/data/transforms/subsample.hpp"

using namespace smooth;
using namespace smooth::calib;
using namespace std::chrono_literals;

class TransformTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    std::srand(5);

    data_vec3 = std::vector<TypedSample<Vec3d>>{
      TypedSample<Vec3d>{
        .t_S = 100ms,
        .y   = {1, 2, 1},
      },
      TypedSample<Vec3d>{
        .t_S = 200ms,
        .y   = {2, 2, 2},
      },
      TypedSample<Vec3d>{
        .t_S = 300ms,
        .y   = {3, 2, 2},
      },
      TypedSample<Vec3d>{
        .t_S = 400ms,
        .y   = {4, 2, 2},
      },
      TypedSample<Vec3d>{
        .t_S = 1500ms,
        .y   = {5, 2, 2},
      },
      TypedSample<Vec3d>{
        .t_S = 1600ms,
        .y   = {6, 2, 2},
      },
      TypedSample<Vec3d>{
        .t_S = 1700ms,
        .y   = {7, 2, 2},
      },
      TypedSample<Vec3d>{
        .t_S = 2200ms,
        .y   = {8, 2, 2},
      },
      TypedSample<Vec3d>{
        .t_S = 2201ms,
        .y   = {9, 2, 2},
      },
    };

    data_se3 = std::vector<TypedSample<SE3d>>{
      TypedSample<SE3d>{
        .t_S = 100ms,
        .y   = SE3d::Random(),
      },
      TypedSample<SE3d>{
        .t_S = 200ms,
        .y   = SE3d::Random(),
      },
      TypedSample<SE3d>{
        .t_S = 300ms,
        .y   = SE3d::Random(),
      },
    };
  }

  const TypedTimeSeries<Vec3d> & ts_vec3() const { return std::get<TypedTimeSeries<Vec3d>>(data_vec3); }

  const TypedTimeSeries<SE3d> & ts_se3() const { return std::get<TypedTimeSeries<SE3d>>(data_se3); }

  Dataset data_vec3;
  Dataset data_se3;
};

TEST_F(TransformTest, SubsampleTotal)
{
  Subsample::Config config{
    .type = Subsample::Config::Type::TOTAL,
    .k    = 4,
  };

  const std::shared_ptr<const Transform> tf = std::make_shared<const Subsample>(config);

  auto result            = tf->apply(data_vec3);
  const auto result_vec3 = std::get<TypedTimeSeries<Vec3d>>(result);

  ASSERT_EQ(result_vec3.size(), 4);
  ASSERT_EQ(result_vec3[0].t_S, 100ms);
  ASSERT_EQ(result_vec3[1].t_S, 400ms);
  ASSERT_EQ(result_vec3[2].t_S, 1600ms);
  ASSERT_EQ(result_vec3[3].t_S, 2201ms);
}

TEST_F(TransformTest, SubsampleDt)
{
  Subsample::Config config{
    .type = Subsample::Config::Type::DT,
    .dt   = 400ms,
  };

  const std::shared_ptr<const Transform> tf = std::make_shared<const Subsample>(config);

  auto result            = tf->apply(data_vec3);
  const auto result_vec3 = std::get<TypedTimeSeries<Vec3d>>(result);

  ASSERT_EQ(result_vec3.size(), 3);
  ASSERT_EQ(result_vec3[0].t_S, 100ms);
  ASSERT_EQ(result_vec3[1].t_S, 1500ms);
  ASSERT_EQ(result_vec3[2].t_S, 2200ms);
}

TEST_F(TransformTest, SubsampleDk)
{
  Subsample::Config config{
    .type = Subsample::Config::Type::DK,
    .k    = 3,
  };

  const std::shared_ptr<const Transform> tf = std::make_shared<const Subsample>(config);

  auto result            = tf->apply(data_vec3);
  const auto result_vec3 = std::get<TypedTimeSeries<Vec3d>>(result);

  ASSERT_EQ(result_vec3.size(), 3);
  ASSERT_EQ(result_vec3[0].t_S, 100ms);
  ASSERT_EQ(result_vec3[1].t_S, 400ms);
  ASSERT_EQ(result_vec3[2].t_S, 1700ms);
}

TEST_F(TransformTest, FrameVec3)
{
  smooth::SE3d T_left = smooth::SE3d::Random();

  Frame::Config config{
    .T_left  = T_left,
    .T_right = std::nullopt,
  };

  const std::shared_ptr<const Transform> tf = std::make_shared<const Frame>(config);

  auto result            = tf->apply(data_vec3);
  const auto result_vec3 = std::get<TypedTimeSeries<Vec3d>>(result);

  ASSERT_EQ(result_vec3.size(), 9);
  ASSERT_TRUE(result_vec3[0].y.isApprox(T_left * Vec3d{1, 2, 1}));
  ASSERT_TRUE(result_vec3[3].y.isApprox(T_left * Vec3d{4, 2, 2}));
  ASSERT_TRUE(result_vec3[6].y.isApprox(T_left * Vec3d{7, 2, 2}));
}

TEST_F(TransformTest, FrameVec3None)
{
  Frame::Config config{
    .T_left  = std::nullopt,
    .T_right = std::nullopt,
  };

  const std::shared_ptr<const Transform> tf = std::make_shared<const Frame>(config);
  ASSERT_THROW(tf->apply(data_vec3), std::invalid_argument);
}

TEST_F(TransformTest, FrameVec3Right)
{
  Frame::Config config{
    .T_left  = smooth::SE3d::Identity(),
    .T_right = smooth::SE3d::Identity(),
  };

  const std::shared_ptr<const Transform> tf = std::make_shared<const Frame>(config);
  ASSERT_THROW(tf->apply(data_vec3), std::invalid_argument);
}

TEST_F(TransformTest, FrameSE3)
{
  std::srand(15);

  smooth::SE3d T_left = smooth::SE3d::Random();
  smooth::SE3d T_rght = smooth::SE3d::Random();

  Frame::Config config{
    .T_left  = T_left,
    .T_right = T_rght,
  };

  const std::shared_ptr<const Transform> tf = std::make_shared<const Frame>(config);

  auto result           = tf->apply(data_se3);
  const auto result_se3 = std::get<TypedTimeSeries<SE3d>>(result);

  ASSERT_EQ(result_se3.size(), ts_se3().size());
  for (auto i = 0u; i < ts_se3().size(); ++i) {
    ASSERT_EQ(result_se3[i].t_S, ts_se3()[i].t_S);
    ASSERT_TRUE(result_se3[i].y.isApprox(T_left * ts_se3()[i].y * T_rght));
  }
}

TEST_F(TransformTest, SmoothenVec3)
{
  Smoothen::Config config{
    .k = 2,
    .n = 2,
  };

  const std::shared_ptr<const Transform> tf = std::make_shared<const Smoothen>(config);

  auto result            = tf->apply(data_vec3);
  const auto result_vec3 = std::get<TypedTimeSeries<Vec3d>>(result);

  ASSERT_EQ(result_vec3.size(), ts_vec3().size() - 2 * 2);
  ASSERT_NEAR(result_vec3[0].y(0), 3.0617, 1e-3);
  ASSERT_NEAR(result_vec3[0].y(2), 1.9325, 1e-3);
}
