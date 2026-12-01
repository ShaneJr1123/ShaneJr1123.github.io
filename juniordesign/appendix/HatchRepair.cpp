// Robot_Arm_JRDSGN: continuous 3D LERP path at commanded Cartesian speed (Webots R2025a)
// Uses the exact saved hinge/endpoint transforms in that world file.
// IMPORTANT: If you change translations, rotations, anchors, or capsule size,
// these calibration values must be regenerated.
// Traces a varying-height seam using short Cartesian segments.
// The GPS must be placed at the physical nozzle tip, not at the wrist center.
// This is geometric inverse kinematics; it is NOT a collision-aware path planner.
// Use this whole file as the ONLY .cpp controller translation unit (one main()).

#include <webots/Supervisor.hpp>
#include <webots/Node.hpp>
#include <webots/Field.hpp>
#include <webots/Motor.hpp>
#include <webots/GPS.hpp>
#include <webots/PositionSensor.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <fstream>
#include <sstream>
#include <ctime>
#include <string>
#include <iostream>
#include <limits>
#include <vector>

using namespace webots;

constexpr double PI = 3.14159265358979323846;
constexpr double DEG = 180.0 / PI;

struct Vec3 {
  double x, y, z;
};

Vec3 operator+(Vec3 a, Vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
Vec3 operator-(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
Vec3 operator*(Vec3 a, double k) { return {a.x * k, a.y * k, a.z * k}; }
double norm(Vec3 a) { return std::sqrt(a.x * a.x + a.y * a.y + a.z * a.z); }

struct Mat3 { double m[3][3]; };

Mat3 identity() { return {{{1,0,0}, {0,1,0}, {0,0,1}}}; }

Mat3 rotateY(double a) {
  double c = std::cos(a), s = std::sin(a);
  return {{{c,0,s}, {0,1,0}, {-s,0,c}}};
}
Mat3 rotateZ(double a) {
  double c = std::cos(a), s = std::sin(a);
  return {{{c,-s,0}, {s,c,0}, {0,0,1}}};
}
Mat3 operator*(const Mat3& a, const Mat3& b) {
  Mat3 out = {};
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j)
      for (int k = 0; k < 3; ++k)
        out.m[i][j] += a.m[i][k] * b.m[k][j];
  return out;
}
Vec3 operator*(const Mat3& a, Vec3 v) {
  return {
    a.m[0][0]*v.x + a.m[0][1]*v.y + a.m[0][2]*v.z,
    a.m[1][0]*v.x + a.m[1][1]*v.y + a.m[1][2]*v.z,
    a.m[2][0]*v.x + a.m[2][1]*v.y + a.m[2][2]*v.z
  };
}

struct Pose { Vec3 p; Mat3 R; };
using Angles = std::array<double, 4>; // yaw, shoulder, elbow, wrist

// Calibration extracted directly from the uploaded v1(2).wbt.
const Angles SAVED_ANGLES = {{
  0.47241754261270014, -0.21243692892539817,
  0.13347644291382915, 0.07896048601156902
}};
const Vec3 ANCHOR[4] = {
  {0.0, 0.0, 0.10},
  {0.0, 0.0, 0.05},
  {0.0, 0.0, 0.15},
  {0.0, 0.0, 0.15}
};
const Vec3 REST_TRANSLATION[4] = {
  {0.0, 0.0, 0.0},
  {-0.0420849120531163, 0.0, 0.1873753981258794},
  {-0.13005249713086958, 0.0, 0.15074608245198642},
  {0.0023663538498274826, 0.0, 0.17990652720489972}
};

Mat3 restRotation(int joint) {
  switch (joint) {
    case 0: return rotateZ(0.23809203402156873);
    case 1: return rotateY(-0.2145613491801033);
    case 2: return rotateY(-1.4373188642657573);
    default: return rotateY(0.07896048601156626);
  }
}

// Returns the world XYZ of the LOWER end of the capsule (along capsule +Z).
// Capsule is 0.1m high with 0.025m hemispherical caps, hence 0.075m
// from the capsule center to the outermost tip.
Vec3 nozzleTipXYZ(const Angles& q) {
  Pose parent = {{0.0, 0.0, 0.025}, identity()};

  for (int i = 0; i < 4; ++i) {
    double delta = q[i] - SAVED_ANGLES[i];
    Mat3 turn = (i == 0) ? rotateZ(delta) : rotateY(delta);
    // Rotate this endpoint around its parent's hinge anchor.
    Vec3 offset = ANCHOR[i] + turn * (REST_TRANSLATION[i] - ANCHOR[i]);
    Pose child = {parent.p + parent.R * offset,
                  parent.R * turn * restRotation(i)};
    parent = child;
  }

  // Wrist has a child Solid at (-0.06,0,0), rotated -90deg about Y.
  Vec3 capsuleCenter = parent.p + parent.R * Vec3{-0.06, 0.0, 0.0};
  Vec3 tipDirection = parent.R * (rotateY(-1.5707953071795862) * Vec3{0.0, 0.0, 1.0});
  return capsuleCenter + tipDirection * 0.075;
}

Angles compensated(double yaw, double shoulder, double elbow) {
  // With this uploaded model, a sum of zero keeps the capsule pointing down.
  return {{yaw, shoulder, elbow, -shoulder - elbow}};
}

// Solve a 3x3 linear system with pivoting (returns false if singular).
bool solve3(double A[3][3], double b[3], double x[3]) {
  for (int c = 0; c < 3; ++c) {
    int best = c;
    for (int r = c + 1; r < 3; ++r)
      if (std::fabs(A[r][c]) > std::fabs(A[best][c])) best = r;
    if (std::fabs(A[best][c]) < 1e-12) return false;
    for (int j = c; j < 3; ++j) std::swap(A[c][j], A[best][j]);
    std::swap(b[c], b[best]);
    for (int r = c + 1; r < 3; ++r) {
      double scale = A[r][c] / A[c][c];
      for (int j = c; j < 3; ++j) A[r][j] -= scale * A[c][j];
      b[r] -= scale * b[c];
    }
  }
  for (int r = 2; r >= 0; --r) {
    double v = b[r];
    for (int j = r + 1; j < 3; ++j) v -= A[r][j] * x[j];
    x[r] = v / A[r][r];
  }
  return true;
}

bool inverseKinematics(Vec3 target, Angles start, Angles& result) {
  double x[3] = {start[0], start[1], start[2]};
  const double h = 1e-5;
  const double damping = 0.01; // meters, regularizes near-singular targets

  for (int iteration = 0; iteration < 250; ++iteration) {
    Angles q = compensated(x[0], x[1], x[2]);
    Vec3 point = nozzleTipXYZ(q);
    Vec3 error = target - point;
    if (norm(error) < 0.0001) { // 0.1 mm modeled positional tolerance
      result = q;
      return true;
    }

    double J[3][3] = {};
    for (int j = 0; j < 3; ++j) {
      double xp[3] = {x[0], x[1], x[2]};
      xp[j] += h;
      Vec3 next = nozzleTipXYZ(compensated(xp[0], xp[1], xp[2]));
      Vec3 slope = (next - point) * (1.0 / h);
      J[0][j] = slope.x;
      J[1][j] = slope.y;
      J[2][j] = slope.z;
    }

    double e[3] = {error.x, error.y, error.z};
    double A[3][3] = {}, b[3] = {}, dx[3] = {};
    for (int i = 0; i < 3; ++i) {
      for (int k = 0; k < 3; ++k) {
        b[i] += J[k][i] * e[k];
        for (int j = 0; j < 3; ++j)
          A[i][j] += J[k][i] * J[k][j];
      }
      A[i][i] += damping * damping;
    }
    if (!solve3(A, b, dx)) return false;

    for (int j = 0; j < 3; ++j)
      x[j] += std::max(-0.12, std::min(0.12, dx[j]));

    // Conservative software limits for this visualization, not physical limits.
    x[0] = std::max(-3.0, std::min(3.0, x[0]));
    x[1] = std::max(-2.0, std::min(2.0, x[1]));
    x[2] = std::max(-2.0, std::min(2.0, x[2]));
    if (std::fabs(x[1] + x[2]) > 2.5) return false;
  }
  return false;
}

// Distance from point p to the finite segment [a, b], meters.
double distanceToSegment(Vec3 p, Vec3 a, Vec3 b) {
  Vec3 d = b - a;
  double length2 = d.x*d.x + d.y*d.y + d.z*d.z;
  if (length2 <= 1e-15) return norm(p - a);
  Vec3 ap = p - a;
  double u = (ap.x*d.x + ap.y*d.y + ap.z*d.z) / length2;
  u = std::max(0.0, std::min(1.0, u));
  return norm(p - (a + d*u));
}

bool finiteVec(Vec3 v) {
  return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

void setShot(Node *camera, int shot) {
  const double eyes[][3] = {{-0.74000000,-0.73000000,0.57000000},{-0.45500000,-0.24500000,0.31200000},{-0.33200000,-0.10700000,0.49200000}};
  const double rotations[][4] = {{-0.16403740,0.35322070,0.92104661,0.93402665},{-0.17555570,0.42185864,0.88950294,0.87518620},{-0.30421666,0.89122736,0.33640158,1.58538605}};
  camera->getField("position")->setSFVec3f(eyes[shot]);
  camera->getField("orientation")->setSFRotation(rotations[shot]);
}

int main() {
  Supervisor robot;
  Node *camera = robot.getFromDef("SHOT");
  if (!camera) return 1;
  std::array<Field*,384> stamps;
  for (size_t i=0;i<stamps.size();++i) {
    Node *drop=robot.getFromDef("DROP_"+std::to_string(i));
    if (!drop) return 1;
    stamps[i]=drop->getField("translation");
  }
  size_t used=0;
  Vec3 lastStamp{};
  double passPeak=0;
  bool closeShot=false;
  setShot(camera,0);
  robot.setLabel(0,"HABITAT MAINTENANCE  /  HATCH SEAM",0.025,0.025,0.044,0xffffff,0,"Arial");
  robot.setLabel(1,"Positioning the applicator",0.025,0.08,0.035,0xffdc99,0,"Arial");
  const int timeStep = static_cast<int>(robot.getBasicTimeStep());
  if (timeStep <= 0) {
    std::cerr << "ERROR: Invalid simulation timestep.\n";
    return 1;
  }

  // === PARAMETERS YOU CAN EDIT ===
  constexpr double DESIRED_SPEED_MPS = 0.050;    // 50 mm/s nominal Cartesian speed
  constexpr double MOTOR_SPEED_LIMIT = 1.20;     // rad/s, per motor
  constexpr double MAX_PATH_SPACING = 0.001;     // 1 mm maximum sample spacing
  constexpr double ARRIVAL_TOLERANCE = 0.002;    // GPS must be within 2 mm at corners
  constexpr double TRACKING_PAUSE_ERROR = 0.005; // hold path clock if GPS lags >5 mm
  constexpr double CORNER_SETTLE_TIME = 0.25;    // seconds stopped at each corner

  // Closed panel seam with two crests and two troughs. Coordinates in meters.
  const std::array<Vec3, 32> TARGETS = {{
    {-0.26300000, -0.09000000, 0.22200000},
    {-0.26390309, -0.08102585, 0.22888830},
    {-0.26657766, -0.07239656, 0.23472792},
    {-0.27092093, -0.06444377, 0.23862983},
    {-0.27676598, -0.05747309, 0.24000000},
    {-0.28388820, -0.05175240, 0.23862983},
    {-0.29201388, -0.04750154, 0.23472792},
    {-0.30083075, -0.04488388, 0.22888830},
    {-0.31000000, -0.04400000, 0.22200000},
    {-0.31916925, -0.04488388, 0.21511170},
    {-0.32798612, -0.04750154, 0.20927208},
    {-0.33611180, -0.05175240, 0.20537017},
    {-0.34323402, -0.05747309, 0.20400000},
    {-0.34907907, -0.06444377, 0.20537017},
    {-0.35342234, -0.07239656, 0.20927208},
    {-0.35609691, -0.08102585, 0.21511170},
    {-0.35700000, -0.09000000, 0.22200000},
    {-0.35609691, -0.09897415, 0.22888830},
    {-0.35342234, -0.10760344, 0.23472792},
    {-0.34907907, -0.11555623, 0.23862983},
    {-0.34323402, -0.12252691, 0.24000000},
    {-0.33611180, -0.12824760, 0.23862983},
    {-0.32798612, -0.13249846, 0.23472792},
    {-0.31916925, -0.13511612, 0.22888830},
    {-0.31000000, -0.13600000, 0.22200000},
    {-0.30083075, -0.13511612, 0.21511170},
    {-0.29201388, -0.13249846, 0.20927208},
    {-0.28388820, -0.12824760, 0.20537017},
    {-0.27676598, -0.12252691, 0.20400000},
    {-0.27092093, -0.11555623, 0.20537017},
    {-0.26657766, -0.10760344, 0.20927208},
    {-0.26390309, -0.09897415, 0.21511170}
  }};
  const int edgeCount = static_cast<int>(TARGETS.size());

  // === WEBOTS DEVICES ===
  const char* motorNames[4] = {"yaw", "joint1", "joint2", "joint3"};
  const char* sensorNames[4] = {
    "yaw_sensor", "joint1_sensor", "joint2_sensor", "joint3_sensor"
  };
  Motor* motors[4] = {};
  PositionSensor* sensors[4] = {};
  for (int i = 0; i < 4; ++i) {
    motors[i] = robot.getMotor(motorNames[i]);
    sensors[i] = robot.getPositionSensor(sensorNames[i]);
    if (!motors[i] || !sensors[i]) {
      std::cerr << "ERROR: Missing device: " << motorNames[i]
                << " or " << sensorNames[i] << "\n";
      return 1;
    }
    motors[i]->setVelocity(MOTOR_SPEED_LIMIT);
    sensors[i]->enable(timeStep);
  }
  GPS* gps = robot.getGPS("nozzle_gps");
  if (!gps) {
    std::cerr << "ERROR: GPS named 'nozzle_gps' is missing.\n";
    return 1;
  }
  gps->enable(timeStep);
  if (robot.step(timeStep) == -1) return 0;

  auto readAngles = [&]() -> Angles {
    Angles q;
    for (int i = 0; i < 4; ++i) q[i] = sensors[i]->getValue();
    return q;
  };
  auto readGPS = [&]() -> Vec3 {
    const double* p = gps->getValues();
    return {p[0], p[1], p[2]};
  };
  auto sendAngles = [&](const Angles& targetQ, const Angles& measuredQ) {
    motors[0]->setPosition(targetQ[0]);
    motors[1]->setPosition(targetQ[1]);
    motors[2]->setPosition(targetQ[2]);
    // Use ACTUAL shoulder/elbow positions for nozzle pitch compensation.
    motors[3]->setPosition(-measuredQ[1] - measuredQ[2]);
  };

  Angles initial = readAngles();
  Vec3 initialGPS = readGPS();
  const double initialGPSDifference = norm(initialGPS - nozzleTipXYZ(initial));
  if (!finiteVec(initialGPS) || !std::isfinite(initialGPSDifference) ||
      initialGPSDifference > 0.020) {
    std::cerr << "ERROR: nozzle_gps differs from model by >20 mm at startup.\n"
              << "Check GPS translation and any changes to link geometry.\n";
    return 1;
  }

  // Precompute IK solutions at <=1 mm intervals across every 3D edge.
  // Unlike the original flat-square code, edges may have ANY length.
  // Sequential IK seeds keep us on the same joint configuration branch.
  struct EdgePath {
    double length = 0.0;
    std::vector<Angles> poses;
  };
  std::vector<EdgePath> edges(edgeCount);
  Angles seed = initial;
  double maximumJointSlope = 0.0; // rad of joint change per meter
  int totalSamples = 0;
  for (int e = 0; e < edgeCount; ++e) {
    const Vec3 a = TARGETS[e];
    const Vec3 b = TARGETS[(e + 1) % edgeCount];
    EdgePath& ep = edges[e];
    ep.length = norm(b - a);
    if (ep.length < 1e-6) {
      std::cerr << "ERROR: Points " << e+1 << " and " << (e+1)%edgeCount+1
                << " are identical.\n";
      return 1;
    }
    const int intervals = static_cast<int>(std::ceil(ep.length / MAX_PATH_SPACING));
    const double segmentSpacing = ep.length / intervals;
    ep.poses.reserve(intervals + 1);

    for (int j = 0; j <= intervals; ++j) {
      const double u = static_cast<double>(j) / intervals;
      const Vec3 target = a + (b - a) * u; // LERP in Cartesian XYZ
      Angles solution;
      if (!inverseKinematics(target, seed, solution)) {
        std::cerr << "ERROR: IK cannot reach segment " << (e + 1)
                  << " at " << (100.0*u) << "%: XYZ ("
                  << target.x << ", " << target.y << ", " << target.z
                  << "). No movement started.\n";
        return 1;
      }
      if (!ep.poses.empty()) {
        for (int k = 0; k < 4; ++k) {
          const double step = std::fabs(solution[k] - ep.poses.back()[k]);
          if (step > 0.08) {
            std::cerr << "ERROR: IK joint discontinuity on segment " << e+1
                      << "; refusing to command a sudden jump.\n";
            return 1;
          }
          maximumJointSlope = std::max(maximumJointSlope, step / segmentSpacing);
        }
      } else if (e > 0) {
        for (int k = 0; k < 4; ++k) {
          if (std::fabs(solution[k] - edges[e-1].poses.back()[k]) > 0.03) {
            std::cerr << "ERROR: IK joint discontinuity at corner " << e+1 << "\n";
            return 1;
          }
        }
      }
      ep.poses.push_back(solution);
      seed = solution;
    }
    totalSamples += static_cast<int>(ep.poses.size());
  }
  // Complete a loop without snapping to a different IK solution.
  for (int k = 0; k < 4; ++k) {
    if (std::fabs(edges.back().poses.back()[k] - edges[0].poses.front()[k]) > 0.03) {
      std::cerr << "ERROR: IK path does not close smoothly at point 1.\n";
      return 1;
    }
  }

  // Respect joint velocity constraints, including the wrist's ideal movement.
  double pathSpeed = DESIRED_SPEED_MPS;
  if (maximumJointSlope > 0.0)
    pathSpeed = std::min(pathSpeed, 0.75*MOTOR_SPEED_LIMIT/maximumJointSlope);
  if (!std::isfinite(pathSpeed) || pathSpeed <= 0.0) {
    std::cerr << "ERROR: Invalid calculated path speed.\n";
    return 1;
  }

  // Interpolate between adjacent precomputed IK poses, indexed by distance.
  auto anglesAlong = [&](int edge, double along) -> Angles {
    const EdgePath& ep = edges[edge];
    const double s = std::max(0.0, std::min(ep.length, along));
    const int intervals = static_cast<int>(ep.poses.size()) - 1;
    const double u = s / ep.length * intervals;
    const int i = std::min(intervals-1, static_cast<int>(std::floor(u)));
    const double frac = std::max(0.0, std::min(1.0, u - i));
    Angles q;
    for (int k = 0; k < 4; ++k)
      q[k] = ep.poses[i][k]*(1.0-frac) + ep.poses[i+1][k]*frac;
    return q;
  };

  std::cout << std::fixed << std::setprecision(3);
  std::cout << "\n3D CARTESIAN LERP LOOP: profiled panel seam\n"
            << "Straight-line commanded speed: " << 1000.0*pathSpeed << " mm/s";
  if (pathSpeed < DESIRED_SPEED_MPS - 1e-9)
    std::cout << " (reduced from 50 mm/s to respect motor speed limits)";
  std::cout << "\nPrecomputed " << totalSamples << " IK poses at <=1 mm spacing.\n"
            << "GPS tracking, wrist pitch compensation ON.\n"
            << "Moving to point 1 before tracing the loop.\n";
  for (int e = 0; e < edgeCount; ++e)
    std::cout << "Segment " << e+1 << " -> " << (e+1)%edgeCount+1
              << " length: " << 1000.0*edges[e].length << " mm\n";

  enum class Mode { HOME, TRACE };
  Mode mode = Mode::HOME;
  int edge = 0;
  const int lap = 0;
  double progress = 0.0;
  double inToleranceSince = -1.0;
  double lagSince = -1.0;
  double maxCrossTrack = 0.0;
  double lastTime = robot.getTime();
  double lastLog = lastTime;
  double traveledSinceLog = 0.0;
  Vec3 lastGPS = initialGPS;
  Vec3 commanded = TARGETS[0];
  bool warnedLag = false;

  std::ofstream telemetry("seam_telemetry.csv");
  if (!telemetry) { std::cerr << "Cannot open seam_telemetry.csv\n"; return 1; }
  telemetry << "simulation_s,lap,segment,target_x_m,target_y_m,target_z_m,gps_x_m,gps_y_m,gps_z_m,tracking_mm,cross_track_mm\n";
  telemetry << std::fixed << std::setprecision(7);
  const std::string moviePath = robot.getProjectPath()+"/HatchRepair-"+std::to_string(std::time(nullptr))+".mp4";
  bool recording=robot.movieIsReady();
  if (recording) robot.movieStartRecording(moviePath,1280,720,0,90,1,false);
  while (robot.step(timeStep) != -1) {
    const double t = robot.getTime();
    const double dt = std::max(0.0, std::min(0.1, t - lastTime));
    lastTime = t;
    const Angles measured = readAngles();
    const Vec3 gpsXYZ = readGPS();
    if (!finiteVec(gpsXYZ)) {
      std::cerr << "ERROR: Invalid GPS XYZ. Stopping.\n";
      return 1;
    }
    traveledSinceLog += norm(gpsXYZ - lastGPS);
    lastGPS = gpsXYZ;
    const double gpsFkError = norm(gpsXYZ - nozzleTipXYZ(measured));
    if (!std::isfinite(gpsFkError) || gpsFkError > 0.020) {
      std::cerr << "ERROR: GPS and FK diverged by >20 mm. Stopping.\n";
      return 1;
    }

    if (mode == Mode::HOME) {
      commanded = TARGETS[0];
      sendAngles(edges[0].poses.front(), measured);
      if (norm(gpsXYZ - commanded) <= ARRIVAL_TOLERANCE) {
        if (inToleranceSince < 0.0) inToleranceSince = t;
        if (t - inToleranceSince >= CORNER_SETTLE_TIME && t >= 2.0) {
          mode = Mode::TRACE;
          robot.setLabel(1,"Visualized foam deposition  /  nozzle GPS",0.025,0.08,0.035,0xffdc99,0,"Arial");
          edge = 0;
          progress = 0.0;
          inToleranceSince = -1.0;
          std::cout << "At point 1; tracing segment 1 -> 2.\n";
        }
      } else {
        inToleranceSince = -1.0;
      }
    } else {
      // Advance the target distance using real simulation dt and commanded m/s.
      // If GPS is significantly behind the previous target, pause the clock.
      if (!closeShot && edge >= 2) {
        setShot(camera,1);
        closeShot=true;
      }
      // A fixed vertical standoff maps the measured tip to the deposition footprint.
      // Do not snap misaligned samples to the intended hatch.
      const double spacing=0.0016;
      if (used==0 || norm(gpsXYZ-lastStamp)>=spacing) {
        const Vec3 from=used ? lastStamp : gpsXYZ;
        const int count=std::max(1,static_cast<int>(std::ceil(norm(gpsXYZ-from)/spacing)));
        if (used+count>stamps.size()) {
          std::cerr<<"Deposition sample capacity exceeded. Replay is incomplete.\n";
          return 1;
        }
        for (int k=1;k<=count;++k) {
          Vec3 p=from+(gpsXYZ-from)*(double(k)/count);
          double center[]={p.x,p.y,p.z-0.0024};
          stamps[used++]->setSFVec3f(center);
        }
        lastStamp=gpsXYZ;
      }
      passPeak=std::max(passPeak,distanceToSegment(gpsXYZ,TARGETS[edge],TARGETS[(edge+1)%edgeCount]));
      // GPS is sampled before sending the next command. Pair it with the previous command.
      telemetry << t << ',' << lap+1 << ',' << edge+1 << ',' << commanded.x << ',' << commanded.y << ',' << commanded.z << ','
                << gpsXYZ.x << ',' << gpsXYZ.y << ',' << gpsXYZ.z << ',' << 1000*norm(gpsXYZ-commanded) << ','
                << 1000*distanceToSegment(gpsXYZ,TARGETS[edge],TARGETS[(edge+1)%edgeCount]) << '\n';
      const bool behind = norm(gpsXYZ - commanded) > TRACKING_PAUSE_ERROR;
      if (!behind)
        progress = std::min(edges[edge].length, progress + pathSpeed*dt);
      else if (lagSince < 0.0)
        lagSince = t;
      if (!behind) {
        lagSince = -1.0;
        warnedLag = false;
      } else if (!warnedLag && lagSince >= 0.0 && t - lagSince > 3.0) {
        std::cerr << "WARNING: GPS is >5 mm behind commanded position for 3 s; "
                  << "holding path progress until robot catches up.\n";
        warnedLag = true;
      }

      const double alpha = progress / edges[edge].length;
      commanded = TARGETS[edge] +
                  (TARGETS[(edge+1)%edgeCount] - TARGETS[edge])*alpha;
      sendAngles(anglesAlong(edge, progress), measured);
      maxCrossTrack = std::max(maxCrossTrack,
          distanceToSegment(gpsXYZ, TARGETS[edge], TARGETS[(edge+1)%edgeCount]));

      const Vec3 destination = TARGETS[(edge+1)%edgeCount];
      if (progress >= edges[edge].length - 1e-12 &&
          norm(gpsXYZ - destination) <= ARRIVAL_TOLERANCE) {
        if (inToleranceSince < 0.0) inToleranceSince = t;
        if (edge != edgeCount - 1 || t - inToleranceSince >= CORNER_SETTLE_TIME) {
          std::cout << "Completed segment " << edge+1 << " -> "
                    << ((edge+1)%edgeCount)+1 << "; GPS endpoint error "
                    << 1000.0*norm(gpsXYZ - destination)
                    << " mm; maximum straight-line deviation "
                    << 1000.0*maxCrossTrack << " mm\n";
          edge = (edge + 1) % edgeCount;
          if (edge == 0) {
            telemetry.flush();
            setShot(camera,2);
            std::ostringstream result;
            result<<std::fixed<<std::setprecision(2)<<"Peak cross-track error: "<<1000*passPeak<<" mm  |  simulated GPS";
            robot.setLabel(0,"PASS COMPLETE  /  VISUALIZED FOAM",0.025,0.025,0.044,0xffffff,0,"Arial");
            robot.setLabel(1,result.str(),0.025,0.08,0.036,0xffdc99,0,"Arial");
            std::cout<<result.str()<<std::endl;
            // Lift vertically, then swing away so the overhead inspection view is clear.
            Angles raised;
            const Vec3 lift=TARGETS[0]+Vec3{0,0,0.045};
            const bool canLift=inverseKinematics(lift,measured,raised);
            const double start=robot.getTime();
            bool waitingForMovie=false;
            while (robot.step(timeStep)!=-1) {
              const double elapsed=robot.getTime()-start;
              if (canLift) {
                if (elapsed>1.5) raised[0]=edges[0].poses.front()[0]-0.65;
                sendAngles(raised,readAngles());
              }
              if (recording && elapsed>=4.5) {
                robot.movieStopRecording();
                recording=false;
                waitingForMovie=true;
              } else if (waitingForMovie && (robot.movieIsReady() || robot.movieFailed())) {
                if (robot.movieFailed()) std::cerr<<"Movie export failed: "<<moviePath<<std::endl;
                else std::cout<<"Movie saved: "<<moviePath<<std::endl;
                waitingForMovie=false;
              }
            }
            return 0;
          }
          progress = 0.0;
          commanded = TARGETS[edge];
          inToleranceSince = -1.0;
          lagSince = -1.0;
          warnedLag = false;
          maxCrossTrack = 0.0;
          std::cout << "Starting segment " << edge+1
                    << " -> " << ((edge+1)%edgeCount)+1 << "\n";
        }
      } else {
        inToleranceSince = -1.0;
      }
    }

    if (t - lastLog >= 1.0) {
      const double elapsed = t - lastLog;
      std::cout << (mode == Mode::HOME ? "HOMING" : "EDGE")
                << " " << edge+1
                << " | Target XYZ: " << commanded.x << ", "
                << commanded.y << ", " << commanded.z
                << " | GPS XYZ: " << gpsXYZ.x << ", "
                << gpsXYZ.y << ", " << gpsXYZ.z
                << " | Tracking error: " << 1000.0*norm(gpsXYZ-commanded) << " mm"
                << " | GPS path speed: " << 1000.0*traveledSinceLog/elapsed << " mm/s"
                << " | GPS-FK: " << 1000.0*gpsFkError << " mm\n";
      lastLog = t;
      traveledSinceLog = 0.0;
    }
  }
  return 0;
}
