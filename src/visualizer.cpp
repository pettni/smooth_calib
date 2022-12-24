// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/visualizer.hpp"

#include <condition_variable>
#include <iostream>
#include <ranges>
#include <thread>

#include <fmt/ostream.h>
#include <open3d/geometry/LineSet.h>
#include <open3d/geometry/TriangleMesh.h>
#include <open3d/visualization/visualizer/VisualizerWithKeyCallback.h>
#include <spdlog/spdlog.h>

#include "utils.hpp"

using namespace std::chrono_literals;

namespace smooth::calib {

enum class VizState {
  Closed,
  Running,
  Paused,
  Canceled,
};

struct Visualizer::Impl
{
  std::vector<std::shared_ptr<const Sensor>> sensors{};
  std::vector<std::shared_ptr<const Residual>> residuals{};

  std::shared_ptr<open3d::geometry::LineSet> traj_geom{};

  std::shared_ptr<open3d::geometry::LineSet> sensortree_geom{};
  std::vector<std::shared_ptr<open3d::geometry::TriangleMesh>> sensor_geom{};

  std::thread viz_thread;
  std::atomic<VizState> state;
  std::atomic<bool> new_geometry;

  std::mutex cv_mtx;
  std::condition_variable cv;

  open3d::visualization::VisualizerWithKeyCallback viz;
};

Visualizer::Visualizer(
  const std::vector<std::shared_ptr<const Sensor>> & sensors,
  const std::vector<std::shared_ptr<const Residual>> & residuals,
  const Config & config)
    : m_impl(std::make_unique<Impl>()), m_config(config)
{
  m_impl->state = VizState::Closed;

  m_impl->sensors   = sensors;
  m_impl->residuals = residuals;

  // // build trajectory geometry
  // if (m_config.num_traj_pts > 1) {
  //   m_impl->traj_geom = std::make_shared<open3d::geometry::LineSet>();
  //   m_impl->traj_geom->points_.resize(m_config.num_traj_pts, Eigen::Vector3d::Zero());
  //   m_impl->traj_geom->lines_.resize(m_config.num_traj_pts - 1);
  //   for (auto i = 0u; i + 1 < m_config.num_traj_pts; ++i) { m_impl->traj_geom->lines_[i] = {i, i + 1}; }
  //   m_impl->traj_geom->PaintUniformColor({0., 0., 0.});
  //   // start is green, end is red
  //   for (auto i = 0u; i < (m_config.num_traj_pts - 1) / 10; ++i) {
  //     m_impl->traj_geom->colors_[i]                             = {0., 1., 0.};
  //     m_impl->traj_geom->colors_[m_config.num_traj_pts - 2 - i] = {1., 0., 0.};
  //   }
  // }

  // build sensor tree geometry
  if (!m_impl->sensors.empty()) {
    const auto N_sensors    = m_impl->sensors.size();
    m_impl->sensortree_geom = std::make_shared<open3d::geometry::LineSet>();
    m_impl->sensortree_geom->points_.resize(1 + N_sensors, Eigen::Vector3d::Zero());
    m_impl->sensortree_geom->lines_.resize(N_sensors);
    for (auto i = 0u; i < N_sensors; ++i) { m_impl->sensortree_geom->lines_[i] = {0, i}; }
    m_impl->sensortree_geom->PaintUniformColor({0.5, 0., 0.5});
  }

  // // build sensor frame geometries
  // for (auto i = 0u; i < m_impl->sensors.size(); ++i) {
  //   m_impl->sensor_geom.push_back(open3d::geometry::TriangleMesh::CreateCoordinateFrame());
  // }

  viz_init();

  m_impl->viz_thread = std::thread([this] {
    m_impl->viz.Run();  // blocking
    m_impl->state = VizState::Canceled;
    m_impl->cv.notify_all();
  });
}

Visualizer::Visualizer(
  const std::vector<std::shared_ptr<Sensor>> & sensors,
  const std::vector<std::shared_ptr<Residual>> & residuals,
  const Config & config)
    : Visualizer(to_const_vector(sensors), to_const_vector(residuals), config)
{}

Visualizer::~Visualizer()
{
  m_impl->viz.Close();

  if (m_impl->viz_thread.joinable()) { m_impl->viz_thread.join(); }

  if (m_impl->state != VizState::Closed) { m_impl->viz.DestroyVisualizerWindow(); }
}

void Visualizer::add_geometries(const std::vector<std::shared_ptr<const open3d::geometry::Geometry>> & geometries)
{
  for (const auto & geometry : geometries) { m_impl->viz.AddGeometry(geometry); }
}

bool Visualizer::update(const VariableManager & vm)
{
  // // update trajectory geometry
  // if (m_impl->traj_geom) {
  //   const double t0  = vm.t_min();
  //   const double t1  = vm.t_max();
  //   const double eps = 1e-8;
  //   const double dt  = (t1 - t0) / static_cast<double>(m_config.num_traj_pts - 1);
  //   for (auto i = 0u; i < m_config.num_traj_pts; ++i) {
  //     const double t_i              = std::clamp(t0 + dt * i, t0 + eps, t1 - eps);
  //     const auto & P_WB_i           = std::get<0>(vm.P_WB(t_i));
  //     m_impl->traj_geom->points_[i] = P_WB_i.r3();
  //   }
  // }

  // update residual geometries
  for (const auto & residual : m_impl->residuals) { residual->update_geometry(vm); }

  // // update sensor geometries
  // auto id_frame       = open3d::geometry::TriangleMesh::CreateCoordinateFrame();
  // const auto & P_WB_0 = std::get<0>(vm.P_WB(vm.t_min() + 1e-8));
  // for (auto i = 0u; auto & sensor : m_impl->sensors) {
  //   if (vm.has_variable(sensor->P_BS().get())) {
  //     const auto & P_BS                       = vm.get_val<smooth::SE3d>(sensor->P_BS().get());
  //     const auto & P_WS                       = P_WB_0 * P_BS;
  //     m_impl->sensortree_geom->points_[i + 1] = P_WS.r3();
  //     // set transformation to zero, then apply transformation
  //     *(m_impl->sensor_geom[i]) = *id_frame;
  //     m_impl->sensor_geom[i]->Transform(P_WS.matrix());
  //   } else {
  //     spdlog::warn("Viz: Pose for {} not managed by VariableManager, can not update", sensor->name());
  //   }
  //   ++i;
  // }

  m_impl->new_geometry = true;

  if (m_impl->state == VizState::Canceled) {
    m_impl->viz.DestroyVisualizerWindow();
    m_impl->state = VizState::Closed;
  }

  if (m_impl->state == VizState::Running && m_config.wait_for_keypress) {
    std::cout << "[Paused] Press SPACE in viz window to continue... ";
    std::cout.flush();
    {
      std::unique_lock lock(m_impl->cv_mtx);
      m_impl->state = VizState::Paused;
      m_impl->cv.wait(lock, [this] { return m_impl->state != VizState::Paused; });
    }
    std::cout << "OK" << std::endl;
  }

  return m_impl->state == VizState::Running;
}

void Visualizer::viz_init()
{
  m_impl->viz.CreateVisualizerWindow("Calibration");
  m_impl->state = VizState::Running;

  // build and add geometry to show origin
  auto axes     = std::make_shared<open3d::geometry::LineSet>();
  axes->points_ = {{0., 0., 0.}, {10., 0., 0.}, {0., 10., 0.}, {0., 0., 10.}};
  axes->lines_  = {{0, 1}, {0, 2}, {0, 3}};
  axes->colors_ = {{1., 0., 0.}, {0., 1., 0.}, {0., 0., 1.}};
  m_impl->viz.AddGeometry(axes);

  // add all geometries
  if (m_impl->traj_geom) { m_impl->viz.AddGeometry(m_impl->traj_geom); };
  if (m_impl->sensortree_geom) { m_impl->viz.AddGeometry(m_impl->sensortree_geom); }
  for (const auto & x : m_impl->sensor_geom) { m_impl->viz.AddGeometry(x); }
  for (const auto & residual : m_impl->residuals) {
    auto residual_geom = residual->get_geometry();
    if (residual_geom) { m_impl->viz.AddGeometry(residual_geom); }
  }

  m_impl->viz.GetViewControl().SetUp({0., 0., 1.});
  m_impl->viz.GetViewControl().SetFront({1, 1, 1});
  m_impl->viz.GetViewControl().SetLookat({10, 10, 10});

  const auto f_cb = [this](open3d::visualization::Visualizer *) {
    {
      std::unique_lock lock(m_impl->cv_mtx);
      m_impl->state = VizState::Running;
    }

    m_impl->cv.notify_all();
    return false;
  };

  m_impl->viz.RegisterKeyCallback(GLFW_KEY_SPACE, f_cb);
  m_impl->viz.RegisterAnimationCallback(
    [this](open3d::visualization::Visualizer *) -> bool { return m_impl->new_geometry.exchange(false); });
}

std::vector<std::shared_ptr<const open3d::geometry::Geometry>>
create_pose_trajectory_geometry(const std::function<SE3d(double)> & traj, double t0, double t1, std::size_t N)
{
  // trajectory as line
  auto traj_geom = std::make_shared<open3d::geometry::LineSet>();
  traj_geom->points_.resize(N, Eigen::Vector3d::Zero());
  traj_geom->lines_.resize(N - 1);
  for (auto i = 0u; i + 1 < N; ++i) { traj_geom->lines_[i] = {i, i + 1}; }
  traj_geom->PaintUniformColor({0., 0., 0.});

  const double dt_short = (t1 - t0) / static_cast<double>(N - 1);
  for (auto i = 0u; i < N; ++i) {
    const double t_i      = std::clamp(t0 + dt_short * i, t0, t1);
    traj_geom->points_[i] = traj(t_i).r3();
  }

  std::vector<std::shared_ptr<const open3d::geometry::Geometry>> ret{traj_geom};

  // frames
  const double dt_long = (t1 - t0) / static_cast<double>(N / 10 - 1);
  for (auto i = 0u; i < N / 10; ++i) {
    const double t_i         = std::clamp(t0 + dt_long * i, t0, t1);
    const SE3d P_i           = traj(t_i);
    const Eigen::Vector3d ex = P_i * Eigen::Vector3d::UnitX();
    const Eigen::Vector3d ey = P_i * Eigen::Vector3d::UnitY();
    const Eigen::Vector3d ez = P_i * Eigen::Vector3d::UnitZ();

    auto frame_geom     = std::make_shared<open3d::geometry::LineSet>();
    frame_geom->points_ = {P_i.r3(), ex, ey, ez};
    frame_geom->lines_  = {{0., 1.}, {0., 2.}, {0., 3.}};
    frame_geom->colors_ = {{1., 0., 0.}, {0., 1., 0.}, {0., 0., 1.}};
    ret.push_back(std::move(frame_geom));
  }

  // green ball at start
  auto ball = open3d::geometry::TriangleMesh::CreateSphere(0.1);
  ball->PaintUniformColor({0., 1., 0.});
  ball->Transform(traj(t0).matrix());
  ret.push_back(ball);

  return ret;
}

}  // namespace smooth::calib
