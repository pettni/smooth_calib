// Copyright (C) 2022 Petter Nilsson. MIT License.

#include <gtest/gtest.h>

#include "smooth/calib/data/transforms/frame.hpp"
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

  tf->apply(data_vec3);

  ASSERT_EQ(ts_vec3().size(), 4);
  ASSERT_EQ(ts_vec3()[0].t_S, 100ms);
  ASSERT_EQ(ts_vec3()[1].t_S, 400ms);
  ASSERT_EQ(ts_vec3()[2].t_S, 1600ms);
  ASSERT_EQ(ts_vec3()[3].t_S, 2201ms);
}

TEST_F(TransformTest, SubsampleDt)
{
  Subsample::Config config{
    .type = Subsample::Config::Type::DT,
    .dt   = 400ms,
  };

  const std::shared_ptr<const Transform> tf = std::make_shared<const Subsample>(config);

  tf->apply(data_vec3);

  ASSERT_EQ(ts_vec3().size(), 3);
  ASSERT_EQ(ts_vec3()[0].t_S, 100ms);
  ASSERT_EQ(ts_vec3()[1].t_S, 1500ms);
  ASSERT_EQ(ts_vec3()[2].t_S, 2200ms);
}

TEST_F(TransformTest, SubsampleDk)
{
  Subsample::Config config{
    .type = Subsample::Config::Type::DK,
    .k    = 3,
  };

  const std::shared_ptr<const Transform> tf = std::make_shared<const Subsample>(config);

  tf->apply(data_vec3);

  ASSERT_EQ(ts_vec3().size(), 3);
  ASSERT_EQ(ts_vec3()[0].t_S, 100ms);
  ASSERT_EQ(ts_vec3()[1].t_S, 400ms);
  ASSERT_EQ(ts_vec3()[2].t_S, 1700ms);
}

TEST_F(TransformTest, FrameVec3)
{
  smooth::SE3d T_left = smooth::SE3d::Random();

  Frame::Config config{
    .T_left  = T_left,
    .T_right = std::nullopt,
  };

  const std::shared_ptr<const Transform> tf = std::make_shared<const Frame>(config);

  tf->apply(data_vec3);

  ASSERT_EQ(ts_vec3().size(), 9);
  ASSERT_TRUE(ts_vec3()[0].y.isApprox(T_left * Vec3d{1, 2, 1}));
  ASSERT_TRUE(ts_vec3()[3].y.isApprox(T_left * Vec3d{4, 2, 2}));
  ASSERT_TRUE(ts_vec3()[6].y.isApprox(T_left * Vec3d{7, 2, 2}));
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

  const auto data_pre = ts_se3();

  tf->apply(data_se3);

  ASSERT_EQ(ts_se3().size(), data_pre.size());
  for (auto i = 0u; i < data_pre.size(); ++i) {
    ASSERT_EQ(ts_se3()[i].t_S, data_pre[i].t_S);
    ASSERT_TRUE(ts_se3()[i].y.isApprox(T_left * data_pre[i].y * T_rght));
  }
}
