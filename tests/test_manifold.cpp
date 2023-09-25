// Copyright (C) 2023 Petter Nilsson. MIT License.

#include <gtest/gtest.h>
#include <smooth/calib/manifolds/any.hpp>
#include <smooth/calib/manifolds/submanifold.hpp>
#include <smooth/manifolds.hpp>
#include <smooth/so3.hpp>

using namespace smooth;
using namespace smooth::calib;

TEST(SubManifold, SO3plus)
{
  std::srand(42);
  smooth::SO3d x = smooth::SO3d::Random();

  smooth::calib::SubManifold<smooth::SO3d> sm(x, Eigen::VectorXi{{1}});

  static_assert(smooth::Manifold<decltype(sm)>);

  ASSERT_EQ(x.dof(), 3);
  ASSERT_EQ(sm.dof(), 2);
  ASSERT_TRUE(sm.fixed_dims().isApprox(Eigen::VectorXi{{1}}));

  const Eigen::Vector2d a = Eigen::Vector2d::Random();
  Eigen::Vector3d alift;
  alift(0) = a(0);
  alift(1) = 0;
  alift(2) = a(1);

  const SubManifold<SO3<double>> sm_p = smooth::rplus(sm, a);
  const auto m_p  = smooth::rplus(x, alift);

  ASSERT_TRUE(m_p.isApprox(sm_p.m()));

  const auto diff = smooth::rminus(sm_p, sm);
  ASSERT_TRUE(diff.isApprox(a));
}

TEST(AnyManifold, SO3)
{
  std::srand(42);
  const smooth::SO3d x = smooth::SO3d::Random();
  AnyManifold xa(x);

  static_assert(smooth::Manifold<decltype(xa)>);

  ASSERT_TRUE(xa.get<SO3d>().isApprox(x));
  ASSERT_EQ(xa.dof(), 3);
}

TEST(AnyManifold, Copy)
{
  std::srand(42);
  const smooth::SO3d x = smooth::SO3d::Random();
  AnyManifold xa(x);

  AnyManifold m_copy1(xa);

  ASSERT_TRUE(m_copy1.get<SO3d>().isApprox(x));
}

TEST(AnyManifold, rplus)
{
  std::srand(42);
  const smooth::SO3d x    = smooth::SO3d::Random();
  const Eigen::Vector3d a = Eigen::Vector3d::Random();

  AnyManifold xa(x);
  auto mp = ::smooth::rplus(xa, a);

  ASSERT_TRUE(mp.get<SO3d>().isApprox(x + a));
}

TEST(AnyManifold, rminus)
{
  std::srand(42);
  const smooth::SO3d x1 = smooth::SO3d::Random();
  const smooth::SO3d x2 = smooth::SO3d::Random();

  AnyManifold xa1(x1), xa2(x2);
  auto d = ::smooth::rminus(xa1, xa2);

  ASSERT_TRUE(d.isApprox(x1 - x2));
}
