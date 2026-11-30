// Unit + integration tests for the communication library.
// Dependency-free on purpose (no gtest needed): run `ctest` or the binary.
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iterator>
#include <functional>
#include <iostream>
#include <random>
#include <string>
#include <thread>
#include <vector>

#include "kuka_bridge/config.hpp"
#include "kuka_bridge/kinematics.hpp"
#include "kuka_bridge/kuka_client.hpp"
#include "kuka_bridge/kuka_math.hpp"
#include "kuka_bridge/messages.hpp"
#include "kuka_bridge/xml.hpp"
#include "robot_simulator.hpp"

using namespace kuka_bridge;
using namespace std::chrono_literals;

namespace {

int g_failures = 0;
int g_checks = 0;

#define CHECK(cond)                                                                  \
  do {                                                                               \
    ++g_checks;                                                                      \
    if (!(cond)) {                                                                   \
      ++g_failures;                                                                  \
      std::cerr << "  FAILED: " #cond " (" << __FILE__ << ":" << __LINE__ << ")\n"; \
    }                                                                                \
  } while (0)

#define CHECK_NEAR(a, b, eps) CHECK(std::abs((a) - (b)) <= (eps))

struct TestCase {
  const char* name;
  std::function<void()> fn;
};

std::vector<TestCase>& registry() {
  static std::vector<TestCase> r;
  return r;
}

struct Register {
  Register(const char* name, std::function<void()> fn) { registry().push_back({name, std::move(fn)}); }
};

#define TEST(name)                                  \
  void name();                                      \
  const Register register_##name(#name, &name);     \
  void name()

bool waitFor(const std::function<bool()>& pred, std::chrono::milliseconds timeout) {
  const auto end = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < end) {
    if (pred()) return true;
    std::this_thread::sleep_for(5ms);
  }
  return pred();
}

std::optional<CommandStatus> statusOf(const KukaClient& c, int id) {
  for (const auto& r : c.recentCommands(1000)) {
    if (r.command.id == id) return r.status;
  }
  return std::nullopt;
}

}  // namespace

// ===================================================================== XML

TEST(xml_parse_basic) {
  const auto e = xml::parse(
      "<?xml version=\"1.0\"?><!-- c --><Root A=\"1\" B='x &amp; y'>"
      "<Child>  hello &lt;world&gt; </Child><Empty/><![CDATA[raw <txt>]]></Root>");
  CHECK(e.name == "Root");
  CHECK(e.attribute("A") && *e.attribute("A") == "1");
  CHECK(e.attribute("B") && *e.attribute("B") == "x & y");
  CHECK(e.child("Child") && e.child("Child")->text == "hello <world>");
  CHECK(e.child("Empty") && e.child("Empty")->children.empty());
  CHECK(e.text == "raw <txt>");
  CHECK(e.value("Child") == std::optional<std::string>("hello <world>"));
  CHECK(e.value("@A") == std::optional<std::string>("1"));
  CHECK(!e.value("Missing").has_value());
  CHECK(!e.value("Child/@Nope").has_value());
}

TEST(xml_numeric_entities) {
  const auto e = xml::parse("<R>&#65;&#x42;&#x20AC;&unknown;</R>");
  CHECK(e.text == "AB\xE2\x82\xAC&unknown;");
}

TEST(xml_parse_errors) {
  const char* bad[] = {"", "<A>", "<A></B>", "<A x=1/>", "<A x=\"1\"", "<A/><B/>", "text"};
  for (const char* doc : bad) {
    bool threw = false;
    try {
      xml::parse(doc);
    } catch (const xml::ParseError&) {
      threw = true;
    }
    CHECK(threw);
  }
}

TEST(xml_serialize_roundtrip) {
  xml::Element root("Root");
  root.setAttribute("q", "a\"b<c");
  root.addChild("T").setText("1 & 2");
  root.addChild("E");
  const std::string s = xml::serialize(root);
  CHECK(s == "<Root q=\"a&quot;b&lt;c\"><T>1 &amp; 2</T><E/></Root>");
  const auto back = xml::parse(s);
  CHECK(*back.attribute("q") == "a\"b<c");
  CHECK(back.value("T") == std::optional<std::string>("1 & 2"));
}

TEST(framer_byte_by_byte) {
  const std::string stream =
      "\r\n<?xml version=\"1.0\"?>\n<A x=\"a>b\"><B>1</B><!-- </A> --></A>\r\n<C/>junk<D><E/></D>";
  xml::StreamFramer f;
  std::vector<std::string> docs;
  for (char c : stream) {
    f.feed(&c, 1);
    while (auto d = f.next()) docs.push_back(*d);
  }
  CHECK(docs.size() == 3);
  if (docs.size() == 3) {
    CHECK(docs[0] == "<A x=\"a>b\"><B>1</B><!-- </A> --></A>");
    CHECK(docs[1] == "<C/>");
    CHECK(docs[2] == "<D><E/></D>");
  }
  CHECK(f.buffered() == 0);
}

TEST(framer_many_in_one_chunk) {
  xml::StreamFramer f;
  std::string chunk;
  for (int i = 0; i < 50; ++i) chunk += "<M><I>" + std::to_string(i) + "</I></M>";
  chunk += "<M><I>partial";
  f.feed(chunk);
  int count = 0;
  while (auto d = f.next()) {
    CHECK(xml::parse(*d).value("I") == std::optional<std::string>(std::to_string(count)));
    ++count;
  }
  CHECK(count == 50);
  f.feed("</I></M>");
  CHECK(f.next().has_value());
}

TEST(framer_overflow) {
  xml::StreamFramer f(64);
  f.feed(std::string(100, 'x').insert(0, "<A>"));
  CHECK(f.overflowed());
  CHECK(f.buffered() == 0);
}

// ================================================================ messages

TEST(command_roundtrip) {
  RobotCommand c;
  c.id = 42;
  c.type = CommandType::LinCart;
  c.velocity = 123.5;
  c.tool = 3;
  c.base = 2;
  c.axes = {1, -2, 3.25, -4, 5, -6};
  c.pose = Frame{100.5, -200.25, 300, 10, -20, 30};
  const std::string s = protocol::serialize(c);
  const auto back = protocol::parseRobotCommand(xml::parse(s));
  CHECK(back.has_value());
  if (back) {
    CHECK(back->id == 42);
    CHECK(back->type == CommandType::LinCart);
    CHECK_NEAR(back->velocity, 123.5, 1e-9);
    CHECK(back->tool == 3 && back->base == 2);
    CHECK_NEAR(back->axes[2], 3.25, 1e-9);
    CHECK_NEAR(back->pose.y, -200.25, 1e-9);
    CHECK_NEAR(back->pose.c, 30.0, 1e-9);
  }
  // all elements must always be present (FIFO alignment on the robot)
  for (const char* tag : {"<Id>", "<Type>", "<Vel>", "<Tool>", "<Base>", "<Axis ", "<Pos "}) {
    CHECK(s.find(tag) != std::string::npos);
  }
}

TEST(state_parse_kuka_style) {
  // whitespace, boolean as TRUE, integer printed as real - as a KRC might do
  const char* doc =
      "<RobotState>\r\n <Pos X=\"455.12\" Y=\"0.0\" Z=\"905.5\" A=\"-180.0\" B=\"89.9\" C=\"0.1\"/>"
      "<Axis A1=\"1.5\" A2=\"-90\" A3=\"90\" A4=\"0\" A5=\"0\" A6=\"-0.25\"></Axis>"
      "<Status Mode=\"1\" Ov=\"50\" Tool=\"1\" Base=\"0\" Peri=\"TRUE\" Busy=\"0\" CmdId=\"7.0\" Seq=\"12\"/>"
      "</RobotState>";
  const auto s = protocol::parseRobotState(xml::parse(doc));
  CHECK(s.has_value());
  if (s) {
    CHECK_NEAR(s->tcp.x, 455.12, 1e-9);
    CHECK_NEAR(s->axes[5], -0.25, 1e-9);
    CHECK(s->mode == OperationMode::T1);
    CHECK(s->override_percent == 50);
    CHECK(s->drives_ready);
    CHECK(!s->busy);
    CHECK(s->active_command_id == 7);
    CHECK(s->sequence == 12);
  }
  CHECK(!protocol::parseRobotState(xml::parse("<RobotState><Pos X=\"1\"/></RobotState>")).has_value());
  CHECK(!protocol::parseRobotState(xml::parse("<Other/>")).has_value());
}

TEST(ack_and_control) {
  const auto ack = protocol::parseRobotAck(xml::parse(protocol::serialize(RobotAck{9, AckStatus::Aborted})));
  CHECK(ack && ack->id == 9 && ack->status == AckStatus::Aborted);
  CHECK(!protocol::parseRobotAck(xml::parse("<RobotAck><Id>1</Id><Status>5</Status></RobotAck>")));

  RobotControl ov;
  ov.override_percent = 30;
  CHECK(protocol::serialize(ov) == "<RobotControl><Ov>30</Ov></RobotControl>");
  RobotControl ab;
  ab.abort = true;
  CHECK(protocol::serialize(ab) == "<RobotControl><Abort>1</Abort></RobotControl>");
  const auto back = protocol::parseRobotControl(xml::parse(protocol::serialize(ab)));
  CHECK(back && back->abort && !back->override_percent);
}

TEST(format_real_is_krl_safe) {
  CHECK(protocol::formatReal(1e-9) == "0.0000");
  CHECK(protocol::formatReal(-12345.678912) == "-12345.6789");
  CHECK(protocol::formatReal(std::nan("")) == "0.0000");
}

// ==================================================================== math

TEST(abc_quaternion_known_values) {
  const auto q = abcToQuaternion(90, 0, 0);
  CHECK_NEAR(q.w, std::sqrt(0.5), 1e-12);
  CHECK_NEAR(q.z, std::sqrt(0.5), 1e-12);
  CHECK_NEAR(q.x, 0.0, 1e-12);
  const auto q2 = abcToQuaternion(0, 0, 90);  // roll about X
  CHECK_NEAR(q2.x, std::sqrt(0.5), 1e-12);
}

TEST(abc_quaternion_roundtrip) {
  std::mt19937 rng(1234);
  std::uniform_real_distribution<double> ang(-179.0, 179.0);
  std::uniform_real_distribution<double> pitch(-89.0, 89.0);
  for (int i = 0; i < 1000; ++i) {
    const double a = ang(rng), b = pitch(rng), c = ang(rng);
    double a2, b2, c2;
    quaternionToAbc(abcToQuaternion(a, b, c), a2, b2, c2);
    CHECK_NEAR(a, a2, 1e-7);
    CHECK_NEAR(b, b2, 1e-7);
    CHECK_NEAR(c, c2, 1e-7);
  }
  // gimbal lock: orientation must be preserved even if angles differ
  double a2, b2, c2;
  quaternionToAbc(abcToQuaternion(30, 90, 0), a2, b2, c2);
  CHECK_NEAR(a2, 30.0, 1e-6);
  CHECK_NEAR(b2, 90.0, 1e-6);
}

TEST(frame_pose_units) {
  const Pose p = frameToPose(Frame{1000, -500, 250, 0, 0, 0});
  CHECK_NEAR(p.x, 1.0, 1e-12);
  CHECK_NEAR(p.y, -0.5, 1e-12);
  const Frame f = poseToFrame(p);
  CHECK_NEAR(f.z, 250.0, 1e-9);
}


// ============================================================== kinematics

namespace {

double poseError(const Frame& a, const Frame& b) {
  const double dp = std::sqrt((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y) + (a.z - b.z) * (a.z - b.z));
  const double da = angularDistanceDeg(abcToQuaternion(a.a, a.b, a.c), abcToQuaternion(b.a, b.b, b.c));
  return dp + da;  // mm + deg, fine for tests
}

AxisArray randomAxes(std::mt19937& rng, const KinematicModel& m) {
  AxisArray q{};
  for (std::size_t i = 0; i < kNumAxes; ++i) {
    std::uniform_real_distribution<double> d(m.joints[i].lower_deg + 1.0, m.joints[i].upper_deg - 1.0);
    q[i] = d(rng);
  }
  return q;
}

}  // namespace

TEST(kinematics_home_position) {
  const auto m = KinematicModel::kr6R900Sixx();
  const Frame f = forwardKinematics(m, {0, -90, 90, 0, 0, 0});
  // A1 height 400 + upper arm 455 + offset 35 = 890; reach 25 + 420 + 80 = 525
  CHECK_NEAR(f.x, 525.0, 1e-9);
  CHECK_NEAR(f.y, 0.0, 1e-9);
  CHECK_NEAR(f.z, 890.0, 1e-9);
  CHECK_NEAR(f.a, 0.0, 1e-9);
  CHECK_NEAR(f.b, 0.0, 1e-9);
  CHECK_NEAR(f.c, 0.0, 1e-9);
  // A5 = +90 points the flange down: B = +90
  const Frame down = forwardKinematics(m, {0, -90, 90, 0, 90, 0});
  CHECK_NEAR(down.b, 90.0, 1e-6);
  CHECK_NEAR(down.x, 445.0, 1e-6);
  CHECK_NEAR(down.z, 810.0, 1e-6);
  // A1 rotates about -Z (KUKA convention): positive A1 moves the arm to -Y
  CHECK(forwardKinematics(m, {30, -90, 90, 0, 0, 0}).y < 0.0);
}

TEST(kinematics_matches_urdf_file) {
#ifdef KUKA_BRIDGE_SOURCE_URDF
  std::ifstream in(KUKA_BRIDGE_SOURCE_URDF);
  CHECK(in.good());
  const std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  const auto robot = xml::parse(text);

  auto vec = [](const std::string* s) {
    Vec3 v;
    if (s) std::sscanf(s->c_str(), "%lf %lf %lf", &v.x, &v.y, &v.z);
    return v;
  };
  KinematicModel from_urdf;
  std::size_t n = 0;
  for (const auto& e : robot.children) {
    if (e.name != "joint" || !e.attribute("type") || *e.attribute("type") != "revolute") continue;
    CHECK(n < kNumAxes);
    if (n >= kNumAxes) break;
    JointDef& j = from_urdf.joints[n++];
    j.name = *e.attribute("name");
    j.origin_xyz = vec(e.child("origin")->attribute("xyz"));
    j.origin_rpy = vec(e.child("origin")->attribute("rpy"));
    j.axis = vec(e.child("axis")->attribute("xyz"));
    j.lower_deg = rad2deg(std::stod(*e.child("limit")->attribute("lower")));
    j.upper_deg = rad2deg(std::stod(*e.child("limit")->attribute("upper")));
  }
  CHECK(n == kNumAxes);

  const auto model = KinematicModel::kr6R900Sixx();
  const BridgeConfig cfg;
  for (std::size_t i = 0; i < kNumAxes; ++i) {
    CHECK(from_urdf.joints[i].name == cfg.joint_names[i]);  // /joint_states names must match the URDF
    CHECK_NEAR(from_urdf.joints[i].lower_deg, model.joints[i].lower_deg, 1e-6);
    CHECK_NEAR(from_urdf.joints[i].upper_deg, model.joints[i].upper_deg, 1e-6);
  }
  std::mt19937 rng(7);
  for (int k = 0; k < 500; ++k) {
    const AxisArray q = randomAxes(rng, model);
    CHECK(poseError(forwardKinematics(from_urdf, q), forwardKinematics(model, q)) < 1e-9);
  }
#endif
}

TEST(kinematics_ik_roundtrip) {
  const auto m = KinematicModel::kr6R900Sixx();
  CHECK(m.supportsAnalyticIk());
  std::mt19937 rng(99);
  int tested = 0;
  int recovered = 0;
  for (int k = 0; k < 2000; ++k) {
    const AxisArray q = randomAxes(rng, m);
    if (std::abs(q[4]) < 2.0) continue;  // skip wrist singularity
    const Frame f = forwardKinematics(m, q);
    const auto sols = inverseKinematics(m, f);
    ++tested;
    bool all_ok = !sols.empty();
    for (const auto& s : sols) {
      if (poseError(forwardKinematics(m, s), f) > 1e-6 || !m.withinLimits(s)) all_ok = false;
    }
    CHECK(all_ok);
    const auto nearest = inverseKinematicsNearest(m, f, q);
    if (nearest) {
      double diff = 0.0;
      for (std::size_t i = 0; i < kNumAxes; ++i) diff = std::max(diff, std::abs((*nearest)[i] - q[i]));
      if (diff < 1e-6) ++recovered;
    }
  }
  CHECK(tested > 1000);
  CHECK(recovered == tested);  // the original configuration is always among the solutions
}

TEST(kinematics_singular_and_unreachable) {
  const auto m = KinematicModel::kr6R900Sixx();
  // wrist singularity A5 = 0: A4 taken from the seed, A4 + A6 preserved
  const AxisArray q{10, -80, 85, 30, 0, -20};
  const auto s = inverseKinematicsNearest(m, forwardKinematics(m, q), q);
  CHECK(s.has_value());
  if (s) CHECK(poseError(forwardKinematics(m, *s), forwardKinematics(m, q)) < 1e-6);
  // far outside the workspace
  CHECK(inverseKinematics(m, Frame{3000, 0, 500, 0, 0, 0}).empty());
}

TEST(integration_sim_cartesian_motion) {
  sim::RobotSimulator::Options o;
  o.state_port = 0;
  o.command_port = 0;
  o.state_period_ms = 10;
  o.max_axis_speed_deg_s = 1000.0;
  sim::RobotSimulator sim(o);
  std::string error;
  CHECK(sim.start(&error));
  BridgeConfig cfg;
  cfg.robot_ip = "127.0.0.1";
  cfg.state_port = sim.statePort();
  cfg.command_port = sim.commandPort();
  cfg.max_lin_velocity_mm_s = 2000.0;
  cfg.max_ptp_velocity_percent = 100.0;
  KukaClient client(cfg);
  client.connect();
  CHECK(waitFor([&] { return client.isConnected() && client.latestState(); }, 3s));

  const auto model = KinematicModel::kr6R900Sixx();
  // PTP to a Cartesian pose: the axes must end where the pose is
  const Frame target = forwardKinematics(model, {20, -70, 80, 10, 40, -15});
  const auto r1 = client.moveCartPtp(target, 100.0, 0, 0);
  CHECK(waitFor([&] { return statusOf(client, r1.id) == CommandStatus::Done; }, 3s));
  std::this_thread::sleep_for(50ms);
  auto st = client.latestState();
  CHECK(st && poseError(forwardKinematics(model, st->axes), target) < 1e-3);
  CHECK(st && poseError(st->tcp, target) < 1e-2);

  // LIN 100 mm down, orientation kept
  Frame lin = target;
  lin.z -= 100.0;
  const auto r2 = client.moveCartLin(lin, 1000.0, 0, 0);
  CHECK(waitFor([&] { return statusOf(client, r2.id) == CommandStatus::Done; }, 3s));
  std::this_thread::sleep_for(50ms);
  st = client.latestState();
  CHECK(st && poseError(st->tcp, lin) < 1e-2);

  // unreachable targets are rejected, the robot does not move
  const auto r3 = client.moveCartPtp(Frame{2000, 0, 500, 0, 0, 0}, 50.0, 0, 0);
  const auto r4 = client.moveCartLin(Frame{2000, 0, 500, 0, 0, 0}, 100.0, 0, 0);
  CHECK(waitFor([&] { return statusOf(client, r3.id) == CommandStatus::Rejected; }, 2s));
  CHECK(waitFor([&] { return statusOf(client, r4.id) == CommandStatus::Rejected; }, 2s));

  client.disconnect();
  sim.stop();
}

// ================================================================== config

TEST(config_load) {
  const std::string path = "kuka_bridge_test_config.yaml";
  {
    std::ofstream out(path);
    out << "kuka_bridge:\n  ros__parameters:\n"
           "    robot_ip: \"10.0.0.5\"   # comment\n"
           "    state_port: 55000\n"
           "    command_port: 55001\n"
           "    max_lin_velocity_mm_s: 120.5\n"
           "    accept_motion_commands: true\n"
           "    joint_names: [\"j1\", 'j2', j3, j4, j5, j6]\n"
           "    something_new: 1\n";
  }
  BridgeConfig cfg;
  std::string error;
  std::vector<std::string> warnings;
  CHECK(loadConfigFile(path, cfg, &error, &warnings));
  CHECK(cfg.robot_ip == "10.0.0.5");
  CHECK(cfg.state_port == 55000 && cfg.command_port == 55001);
  CHECK_NEAR(cfg.max_lin_velocity_mm_s, 120.5, 1e-12);
  CHECK(cfg.accept_motion_commands);
  CHECK(cfg.joint_names.size() == 6 && cfg.joint_names[1] == "j2" && cfg.joint_names[2] == "j3");
  CHECK(warnings.size() == 1);
  CHECK(validate(cfg).empty());

  {
    std::ofstream out(path);
    out << "state_port: abc\n";
  }
  CHECK(!loadConfigFile(path, cfg, &error));
  CHECK(error.find("state_port") != std::string::npos);
  std::remove(path.c_str());

  BridgeConfig bad;
  bad.command_port = bad.state_port;
  CHECK(!validate(bad).empty());
}

TEST(repo_config_is_valid) {
#ifdef KUKA_BRIDGE_SOURCE_CONFIG
  BridgeConfig cfg;
  std::string error;
  std::vector<std::string> warnings;
  CHECK(loadConfigFile(KUKA_BRIDGE_SOURCE_CONFIG, cfg, &error, &warnings));
  CHECK(warnings.empty());
  CHECK(validate(cfg).empty());
  for (const auto& w : warnings) std::cerr << "  " << w << "\n";
#endif
}

// ============================================================= integration

namespace {

struct Fixture {
  sim::RobotSimulator sim;
  std::unique_ptr<KukaClient> client;

  Fixture() : sim(makeOptions()) {
    std::string error;
    if (!sim.start(&error)) throw std::runtime_error(error);
    BridgeConfig cfg;
    cfg.robot_ip = "127.0.0.1";
    cfg.state_port = sim.statePort();
    cfg.command_port = sim.commandPort();
    cfg.reconnect_interval_ms = 100;
    cfg.max_ptp_velocity_percent = 100.0;
    client = std::make_unique<KukaClient>(cfg);
    client->connect();
  }
  ~Fixture() {
    client->disconnect();
    sim.stop();
  }

  static sim::RobotSimulator::Options makeOptions() {
    sim::RobotSimulator::Options o;
    o.state_port = 0;
    o.command_port = 0;
    o.state_period_ms = 10;
    o.max_axis_speed_deg_s = 1000.0;
    return o;
  }
};

}  // namespace

TEST(integration_state_and_ptp) {
  Fixture fx;
  CHECK(waitFor([&] { return fx.client->isConnected() && fx.client->latestState(); }, 3s));
  CHECK(fx.client->isStateFresh());

  const AxisArray target{10, -80, 80, 5, 10, 15};
  const auto r = fx.client->moveAxisPtp(target, 100.0);
  CHECK(r.ok);
  CHECK(waitFor([&] { return statusOf(*fx.client, r.id) == CommandStatus::Done; }, 3s));
  CHECK(waitFor([&] {
    const auto s = fx.client->latestState();
    return s && std::abs(s->axes[5] - 15.0) < 1e-3 && !s->busy;
  }, 1s));
  CHECK(fx.client->stateRateHz() > 20.0);
}

TEST(integration_reject_and_queue) {
  Fixture fx;
  CHECK(waitFor([&] { return fx.client->isConnected(); }, 3s));

  // A2 = +100 deg is outside the simulated software limit
  const auto bad = fx.client->moveAxisPtp({0, 100, 90, 0, 0, 0}, 50.0);
  CHECK(bad.ok);
  CHECK(waitFor([&] { return statusOf(*fx.client, bad.id) == CommandStatus::Rejected; }, 2s));

  // several commands are queued and executed in order
  std::vector<int> ids;
  for (int i = 1; i <= 4; ++i) {
    const auto r = fx.client->moveAxisPtp({double(i), -90, 90, 0, 0, 0}, 100.0);
    CHECK(r.ok);
    ids.push_back(r.id);
  }
  CHECK(waitFor([&] { return statusOf(*fx.client, ids.back()) == CommandStatus::Done; }, 5s));
  for (int id : ids) CHECK(statusOf(*fx.client, id) == CommandStatus::Done);

  // client-side validation
  CHECK(!fx.client->moveAxisPtp({0, 0, 0, 0, 0, std::nan("")}, 10.0).ok);
  CHECK(!fx.client->moveCartLin(Frame{}, -1.0).ok);
  CHECK(!fx.client->moveAxisPtp({0, -90, 90, 0, 0, 0}, 10.0, 17).ok);
}

TEST(integration_override_and_abort) {
  Fixture fx;
  CHECK(waitFor([&] { return fx.client->isConnected(); }, 3s));

  CHECK(fx.client->setOverride(5));
  CHECK(waitFor([&] { return fx.sim.state().override_percent == 5; }, 1s));
  CHECK(!fx.client->setOverride(101));

  // long motion (slow because of 5 % override), then abort
  const auto r1 = fx.client->moveAxisPtp({150, -90, 90, 0, 0, 0}, 10.0);
  const auto r2 = fx.client->moveAxisPtp({0, -90, 90, 0, 0, 0}, 10.0);
  CHECK(r1.ok && r2.ok);
  CHECK(waitFor([&] { return statusOf(*fx.client, r1.id) == CommandStatus::Accepted; }, 2s));
  CHECK(fx.client->abort());
  CHECK(waitFor([&] { return statusOf(*fx.client, r1.id) == CommandStatus::Aborted; }, 2s));
  CHECK(statusOf(*fx.client, r2.id) == CommandStatus::Aborted);
  CHECK(waitFor([&] { return fx.client->inflightCount() == 0; }, 1s));
  std::this_thread::sleep_for(100ms);
  CHECK(!fx.sim.state().busy);
}

TEST(integration_reconnect_marks_lost) {
  auto opts = Fixture::makeOptions();
  sim::RobotSimulator sim(opts);
  std::string error;
  CHECK(sim.start(&error));

  BridgeConfig cfg;
  cfg.robot_ip = "127.0.0.1";
  cfg.state_port = sim.statePort();
  cfg.command_port = sim.commandPort();
  cfg.reconnect_interval_ms = 100;
  KukaClient client(cfg);
  client.connect();
  CHECK(waitFor([&] { return client.isConnected(); }, 3s));

  CHECK(client.setOverride(1));
  CHECK(waitFor([&] { return sim.state().override_percent == 1; }, 1s));
  const auto r = client.moveAxisPtp({100, -90, 90, 0, 0, 0}, 1.0);
  CHECK(r.ok);
  CHECK(waitFor([&] { return statusOf(client, r.id) == CommandStatus::Accepted; }, 2s));

  // simulate the KRC disappearing, then coming back on the same ports
  const auto state_port = sim.statePort();
  const auto cmd_port = sim.commandPort();
  sim.stop();
  CHECK(waitFor([&] { return statusOf(client, r.id) == CommandStatus::Lost; }, 3s));
  CHECK(!client.isConnected());

  opts.state_port = state_port;
  opts.command_port = cmd_port;
  sim::RobotSimulator sim2(opts);
  CHECK(sim2.start(&error));
  CHECK(waitFor([&] { return client.isConnected(); }, 5s));
  client.disconnect();
  sim2.stop();
}

TEST(not_connected_errors) {
  KukaClient client;
  CHECK(!client.moveAxisPtp({}, 10.0).ok);
  std::string err;
  CHECK(!client.abort(&err));
  CHECK(!err.empty());
  CHECK(client.stateAge() == std::chrono::milliseconds::max());
}

// ==================================================================== main

int main(int argc, char** argv) {
  const std::string filter = argc > 1 ? argv[1] : "";
  int failed_tests = 0;
  int run = 0;
  for (const auto& t : registry()) {
    if (!filter.empty() && std::string(t.name).find(filter) == std::string::npos) continue;
    ++run;
    const int before = g_failures;
    const auto start = std::chrono::steady_clock::now();
    try {
      t.fn();
    } catch (const std::exception& e) {
      ++g_failures;
      std::cerr << "  EXCEPTION: " << e.what() << "\n";
    }
    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start);
    const bool ok = g_failures == before;
    if (!ok) ++failed_tests;
    std::cout << (ok ? "[ OK ] " : "[FAIL] ") << t.name << " (" << ms.count() << " ms)\n";
  }
  std::cout << "\n" << run - failed_tests << "/" << run << " tests passed, " << g_checks << " checks\n";
  return failed_tests == 0 ? 0 : 1;
}
