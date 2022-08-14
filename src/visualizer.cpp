// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/visualizer.hpp"

#include <ranges>

#include <fmt/ostream.h>
#include <open3d/geometry/LineSet.h>
#include <open3d/geometry/TriangleMesh.h>
#include <open3d/visualization/visualizer/VisualizerWithKeyCallback.h>

namespace smooth::calib {

struct Visualizer::Impl
{
  std::vector<std::shared_ptr<const Sensor>> sensors{};
  std::vector<std::shared_ptr<const Residual>> residuals{};

  double traj_t0{};
  std::shared_ptr<open3d::geometry::LineSet> traj_geom{};

  std::shared_ptr<open3d::geometry::LineSet> sensortree_geom{};
  std::vector<std::shared_ptr<open3d::geometry::TriangleMesh>> sensor_geom{};

  open3d::visualization::VisualizerWithKeyCallback viz;
};

Visualizer::Visualizer(
  const std::vector<std::shared_ptr<const Sensor>> & sensors,
  const std::vector<std::shared_ptr<const Residual>> & residuals,
  const Config & config)
    : m_impl(std::make_unique<Impl>()), m_config(config)
{
  m_impl->sensors   = sensors;
  m_impl->residuals = residuals;

  m_impl->viz.CreateVisualizerWindow("Calibration");

  // figure relevant time interval for residuals
  // TODO this should probably come from variable manager
  const auto get_tmin = [](const auto & x) { return x->t_lim().first; };
  const auto get_tmax = [](const auto & x) { return x->t_lim().second; };
  m_impl->traj_t0     = std::ranges::min(std::views::transform(m_impl->residuals, get_tmin));
  const auto tmax     = std::ranges::max(std::views::transform(m_impl->residuals, get_tmax));

  const auto N_points =
    static_cast<std::size_t>((tmax - m_impl->traj_t0 + m_config.dt) / m_config.dt);
  const auto N_sensors = m_impl->sensors.size();

  // build and add trajectory geometry
  if (N_points > 1) {
    m_impl->traj_geom = std::make_shared<open3d::geometry::LineSet>();
    m_impl->traj_geom->points_.resize(N_points, Eigen::Vector3d::Zero());
    m_impl->traj_geom->lines_.resize(N_points - 1);
    for (auto i = 0u; i + 1 < N_points; ++i) { m_impl->traj_geom->lines_[i] = {i, i + 1}; }
    m_impl->traj_geom->PaintUniformColor({0., 0., 0.});
    m_impl->viz.AddGeometry(m_impl->traj_geom);
  }

  // add residual geometries
  for (const auto & residual : m_impl->residuals) {
    auto residual_geom = residual->get_geometry();
    if (residual_geom) { m_impl->viz.AddGeometry(residual_geom); }
  }

  // build and add sensor tree geometry
  if (N_sensors > 0) {
    m_impl->sensortree_geom = std::make_shared<open3d::geometry::LineSet>();
    m_impl->sensortree_geom->points_.resize(1 + N_sensors, Eigen::Vector3d::Zero());
    m_impl->sensortree_geom->lines_.resize(N_sensors);
    for (auto i = 0u; i < N_sensors; ++i) { m_impl->sensortree_geom->lines_[i] = {0, i}; }
    m_impl->sensortree_geom->PaintUniformColor({0.5, 0., 0.5});
    m_impl->viz.AddGeometry(m_impl->sensortree_geom);
  }

  // build and add sensor frame geometries
  for (auto i = 0u; i < N_sensors; ++i) {
    m_impl->sensor_geom.push_back(open3d::geometry::TriangleMesh::CreateCoordinateFrame());
    m_impl->viz.AddGeometry(m_impl->sensor_geom.back());
  }

  // build and add geometry to show origin
  auto axes     = std::make_shared<open3d::geometry::LineSet>();
  axes->points_ = {{0., 0., 0.}, {10., 0., 0.}, {0., 10., 0.}, {0., 0., 10.}};
  axes->lines_  = {{0, 1}, {0, 2}, {0, 3}};
  axes->colors_ = {{1., 0., 0.}, {0., 1., 0.}, {0., 0., 1.}};
  m_impl->viz.AddGeometry(axes);
}

Visualizer::~Visualizer() { m_impl->viz.DestroyVisualizerWindow(); }

bool Visualizer::update(const VariableManager & vm)
{
  const auto & P_WB_0 = std::get<0>(vm.P_WB(m_impl->traj_t0));

  // update trajectory geometry
  if (m_impl->traj_geom) {
    for (auto i = 0u; i < m_impl->traj_geom->points_.size(); ++i) {
      const double t_i              = m_impl->traj_t0 + i * m_config.dt;
      const auto & P_WB_i           = std::get<0>(vm.P_WB(t_i));
      m_impl->traj_geom->points_[i] = P_WB_i.r3();
    }
  }

  // update residual geometries
  for (const auto & residual : m_impl->residuals) { residual->update_geometry(vm); }

  // update sensor geometries
  auto id_frame = open3d::geometry::TriangleMesh::CreateCoordinateFrame();
  for (auto i = 0u; auto & sensor : m_impl->sensors) {
    const auto & P_BS                       = vm.get_val<smooth::SE3d>(sensor->P_BS().get());
    const auto & P_WS                       = P_WB_0 * P_BS;
    m_impl->sensortree_geom->points_[i + 1] = P_WS.r3();
    // set transformation to zero, then apply transformation
    *(m_impl->sensor_geom[i]) = *id_frame;
    m_impl->sensor_geom[i]->Transform(P_WS.matrix());
  }

  m_impl->viz.UpdateGeometry();

  if (m_config.wait_for_keypress) {

    std::atomic<bool> key_pressed = false;
    const auto f_cb               = [&key_pressed](open3d::visualization::Visualizer *) {
      key_pressed = true;
      return false;
    };

    m_impl->viz.RegisterKeyCallback(GLFW_KEY_SPACE, f_cb);

    while (!key_pressed) { m_impl->viz.WaitEvents(); }
  } else {
    return m_impl->viz.WaitEvents();
  }

  return true;
}

}  // namespace smooth::calib
