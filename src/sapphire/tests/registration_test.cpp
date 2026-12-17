#include <sapphire/backend/archive.hpp>
#include <sapphire/frontend/registration.hpp>

#include <cmath>
#include <optional>
#include <stdexcept>

namespace sapphire {
struct RegistrationTestAccess {
  static void checkMapProbeAdmission() {
    RevisitExchange exchange;
    LocalPlaneExchange planes;
    Config config;
    config.odometry.voxel_size = .01;
    Registration reg(config, exchange, planes);
    // Six scan-grid representatives. Two share a map subvoxel at this pose.
    const FilterPose pose(Eigen::Matrix3f::Identity(), Eigen::Vector3f(.125f, 0.f, 0.f));
    const std::array<Eigen::Vector3f, 6> positions{{
        {-.01f, .02f, .02f}, {.01f, .02f, .02f}, {.26f, .02f, .02f},
        {-.10f, .27f, .02f}, {.16f, .27f, .02f}, {-.10f, .02f, .27f}}};
    PointCloud scan;
    for (int i = 0; i < 50000; ++i) {
      Point point{};
      point.getVector3fMap() = positions[i % positions.size()];
      scan.push_back(point);
    }
    if (!reg.prepareMapProbes(scan, FilterPose{}))
      throw std::runtime_error("untranslated scan should reach six map slots");
    auto check = [&](std::size_t map_slots) {
      const bool admitted = reg.prepareMapProbes(scan, pose);
      if (reg.sampled_->size() < 6) throw std::runtime_error("fixture must have six scan representatives");
      decltype(reg.map_)::Points world;
      for (const auto& p : *reg.sampled_) world.push_back(pose * p.getVector3fMap());
      reg.map_.insert(world);
      std::vector<float> xyz;
      reg.map_.getMap(xyz);
      if (xyz.size() != 3 * map_slots || admitted != (map_slots >= 6))
        throw std::runtime_error("probe admission disagrees with occupied map insertion slots");
    };
    check(5);
    Point sixth{};
    sixth.getVector3fMap() = Eigen::Vector3f(.16f, .02f, .27f);
    scan.push_back(sixth);
    check(6);
    check(6);  // Revisiting the same six slots still supplies six probes.
    config.odometry.min_prob_num = 7;
    Registration seven(config, exchange, planes);
    if (seven.prepareMapProbes(scan, pose)) throw std::runtime_error("six slots passed a seven-probe requirement");
    Point seventh{};
    seventh.getVector3fMap() = Eigen::Vector3f(.8f, .02f, .27f);
    scan.push_back(seventh);
    if (!seven.prepareMapProbes(scan, pose)) throw std::runtime_error("seven slots did not pass at the configured boundary");
  }

  static void checkOverlappingPacket(Registration& reg) {
    const Eigen::Vector3f gravity(0.f, 0.f, -9.8f);
    const FilterImuSample sample{1., {0.f, 0.f, 11.8f}, {0.f, 0.f, 2.f}};
    reg.filter_.SetInitialConditions({}, Eigen::Vector3f::Zero(), Eigen::Vector3f::Zero(), 1.f, gravity);
    reg.filter_.StartTracking(sample);
    reg.lidar_to_imu_ = FilterPose();
    auto cloud = std::make_shared<PointCloud>();
    const Eigen::Vector3f landmark(4.f, 2.f, -1.f);
    for (double t : {.94, .8, 1., .87}) {
      const double dt = t - 1.;
      Point point{};
      point.timestamp = t;
      const Eigen::Vector3f position(0.f, 0.f, dt * dt);
      point.getVector3fMap() = Eigen::AngleAxisf(-2.f * dt, Eigen::Vector3f::UnitZ()) * (landmark - position);
      cloud->push_back(point);
    }
    reg.measures_.lidar = {.8, 1., cloud};
    reg.measures_.end_imu = sample;
    for (double t : {.8, .85, .9, .95, 1.}) {
      reg.measures_.prior_imu.push_back(sample);
      reg.measures_.prior_imu.back().secs = t;
    }
    reg.deskew();
    for (const auto& point : *reg.deskewed_)
      if (!point.getVector3fMap().isApprox(landmark, 1.e-5f))
        throw std::runtime_error("overlapping rays failed to recover a fixed landmark under rotation and acceleration");
    if (reg.filter_.GetTime() != 1.) throw std::runtime_error("historical deskew changed the filter epoch");
  }

  static auto fitPlane(const std::array<Eigen::Vector3f, 5>& points, int size) {
    Registration::Plane plane{};
    return Registration::fitPlane(size, points, plane) ? std::optional{plane} : std::nullopt;
  }

  static const GaussianVoxelMap* update(Registration& registration, double stamp, const Isometry3d& pose,
                                         const std::vector<Eigen::Vector3f, Eigen::aligned_allocator<Eigen::Vector3f>>& scan) {
    return registration.updateRevisit(stamp, pose, scan);
  }
};
}  // namespace sapphire

namespace {

using namespace sapphire;

void testRollingPlaneUncertainty() {
  std::array<Eigen::Vector3f, 5> support{Eigen::Vector3f(-.4f,.01f,-.12f),
      Eigen::Vector3f(.4f,-.02f,-.12f), Eigen::Vector3f(-.4f,-.01f,.12f),
      Eigen::Vector3f(.4f,.02f,.12f), Eigen::Vector3f(0,0,0)};
  const Eigen::Vector3f query(.16f,.04f,.25f);
  const auto nominal = RegistrationTestAccess::fitPlane(support, support.size());
  if (!nominal)
    throw std::runtime_error("test plane should fit");
  const Eigen::Vector3d normal = Eigen::Map<const Eigen::Vector3d>(nominal->coefficients.data());
  const auto residual = [&](const auto& points) {
    const auto p = RegistrationTestAccess::fitPlane(points, points.size());
    if (!p) throw std::runtime_error("perturbed plane should fit");
    const Eigen::Vector3d n = Eigen::Map<const Eigen::Vector3d>(p->coefficients.data());
    return std::copysign(1., n.dot(normal)) * (n.dot(query.cast<double>()) + p->coefficients[3]);
  };
  double numeric = 0.;
  for (std::size_t i=0; i<support.size(); ++i) {
    for (int k=0; k<3; ++k) {
      auto a=support, b=support;
      a[i][k] += .001f;
      b[i][k] -= .001f;
      const double jacobian=(residual(a)-residual(b)) / (a[i][k]-b[i][k]);
      numeric += jacobian*jacobian;
    }
  }

  // This well-supported near-plane has residual variance below the observation floor.
  constexpr double residual_variance = 1. / 1000.;
  numeric *= residual_variance;
  const double analytic = 1. / nominal->weight(query) - residual_variance;
  if (std::abs(numeric-analytic) > 2.e-6)
    throw std::runtime_error("plane covariance fails finite differences");
  const Eigen::Vector3f offset(32.f,-25.f,12.f);
  for (auto& x : support) x += offset;
  const auto shifted = RegistrationTestAccess::fitPlane(support, support.size());
  if (!shifted || std::abs(shifted->weight(query+offset)-nominal->weight(query)) > .01)
    throw std::runtime_error("weight changes with the coordinate origin");
  if (nominal->weight(query) >= nominal->weight(nominal->center.cast<float>()))
    throw std::runtime_error("tangential extrapolation should reduce weight");
  for (int i=0;i<5;++i) support[i] = Eigen::Vector3f(i,0,0);
  if (RegistrationTestAccess::fitPlane(support, support.size()))
    throw std::runtime_error("collinear points cannot constrain a plane normal");
}

void testPosteriorCovarianceIsSymmetric() {
  iEskf filter;
  filter.SetInitialConditions({}, Eigen::Vector3f::Zero(), Eigen::Vector3f::Zero(), 1.f, Eigen::Vector3f(0.f, 0.f, -9.8f));
  // Prior covariance of the error state.
  auto prior = Eigen::Matrix<float, 18, 18>::Identity().eval();
  // Matrix inversion can leave slightly different upper and lower entries.
  prior(0, 3) = .2f;
  prior(3, 0) = .2001f;
  filter.SetCov(prior);
  filter.UpdateObserve([](const iEskf::KFState&, Eigen::Matrix<float, 6, 6>& h, Eigen::Matrix<float, 6, 1>& r) {
    h.setIdentity();
    r.setZero();
  });
  const auto covariance = filter.GetCov();
  if (covariance != covariance.transpose()) {
    throw std::runtime_error("the observation update must leave a symmetric covariance");
  }
}

void testLostPlaneSupport() {
  iEskf filter;
  filter.SetInitialConditions({}, Eigen::Vector3f::Zero(), Eigen::Vector3f::Zero(), 1.f, {0.f, 0.f, -9.8f});
  const auto predicted = filter.GetSysState();
  const auto covariance = filter.GetCov();
  int iterations = 0;
  const bool corrected = filter.UpdateObserve([&](const auto&, auto& info, auto& residual) {
    info.setZero();
    residual.setZero();
    if (iterations++ == 0) {
      info(3, 3) = 100.f;
      residual(3) = 1.f;
    }
  });
  if (corrected || iterations != 2 || filter.GetSysState().p != predicted.p || filter.GetCov() != covariance)
    throw std::runtime_error("loss of plane support must restore the IMU prediction");
  const bool planar = filter.UpdateObserve([](const auto&, auto& info, auto& residual) {
    info.setZero();
    info(3, 3) = 100.f;
    residual.setZero();
  });
  if (!planar || filter.GetCov()(3, 3) >= covariance(3, 3) || filter.GetCov()(4, 4) != covariance(4, 4))
    throw std::runtime_error("a perfect plane match must retain its normal constraint");
}

struct RevisitFixture {
  RevisitExchange exchange;
  LocalPlaneExchange local_planes;
  Registration tracking{Config{}, exchange, local_planes};
  std::vector<Eigen::Vector3f, Eigen::aligned_allocator<Eigen::Vector3f>> scanner;
  std::unique_ptr<GaussianVoxelMap> map = std::make_unique<GaussianVoxelMap>();

  RevisitFixture() {
    // Three mutually orthogonal planes constrain all six pose directions.
    for (int normal = 0; normal < 3; ++normal) {
      for (int a = -3; a <= 3; ++a) {
        for (int b = -3; b <= 3; ++b) {
          Eigen::Vector3f center;
          center[normal] = -4.5f;
          center[(normal + 1) % 3] = a + .5f;
          center[(normal + 2) % 3] = b + .5f;
          scanner.push_back(center);
          if (!map->insert(key(center), {{center, Eigen::Vector3f::Unit(normal), .45f, .05f}, {}})) {
            throw std::runtime_error("test planes overlap");
          }
        }
      }
    }
    tracking.rememberKeyframe(10., Isometry3d::Identity());
  }

  void publish() {
    exchange.publish(std::make_unique<RevisitTarget>(RevisitTarget{std::move(map), 10., Isometry3d::Identity(), Isometry3d::Identity(), 1, 0, 0, 1}));
  }
};

}  // namespace

int main() {
  RegistrationTestAccess::checkMapProbeAdmission();
  testRollingPlaneUncertainty();
  testLostPlaneSupport();
  testPosteriorCovarianceIsSymmetric();
  const auto identity = sapphire::Isometry3d::Identity();
  RevisitFixture immediate;
  { RevisitFixture motion; RegistrationTestAccess::checkOverlappingPacket(motion.tracking); }
  immediate.publish();
  if (!sapphire::RegistrationTestAccess::update(immediate.tracking, 10.1, identity, immediate.scanner)) {
    throw std::runtime_error("first independent scan should verify the map");
  }

  RevisitFixture delayed;
  sapphire::RegistrationTestAccess::update(delayed.tracking, 10.1, identity, delayed.scanner);
  delayed.publish();
  auto moved = identity;
  moved.translation().x() = 2.;
  if (!sapphire::RegistrationTestAccess::update(delayed.tracking, 11., moved, {})) {
    throw std::runtime_error("late delivery must use the recorded scan");
  }
  if (!immediate.tracking.globalFromOdom().matrix().isApprox(delayed.tracking.globalFromOdom().matrix(), 1e-12)) {
    throw std::runtime_error("delivery time changed the alignment");
  }

  RevisitFixture expired;
  sapphire::RegistrationTestAccess::update(expired.tracking, 10.1, identity, expired.scanner);
  expired.publish();
  if (sapphire::RegistrationTestAccess::update(expired.tracking, 41., identity, expired.scanner)) {
    throw std::runtime_error("expired scan must not activate historical geometry");
  }
}
