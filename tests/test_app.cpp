#include <atomic>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>

#include "imu/app.hpp"
#include "imu/cli.hpp"
#include "test_framework.hpp"

using namespace imu;

namespace {

ParseResult parse(std::initializer_list<const char*> args) {
  return parseArgs(std::vector<std::string>(args.begin(), args.end()));
}

struct Outcome {
  int code;
  std::string out;
  std::string err;
};

Outcome runWith(const Options& o) {
  std::ostringstream out, err;
  const std::atomic<bool> stop{false};
  const int code = run(o, out, err, stop);
  return {code, out.str(), err.str()};
}

std::string tempPath(const char* name) { return std::string("imu_test_") + name; }

}  // namespace

TEST(cli_defaults_and_overrides) {
  const ParseResult def = parse({});
  CHECK(def.error.empty());
  CHECK(def.options.source == SourceKind::Sim);
  CHECK(!def.options.httpPort.has_value());
  CHECK(!def.options.noZupt);

  const ParseResult zupt = parse({"--no-zupt", "--quiet"});
  CHECK(zupt.error.empty());
  CHECK(zupt.options.noZupt);
  CHECK(zupt.options.quiet);

  const ParseResult r = parse({"--source", "udp", "--port", "6000", "--http", "8080", "--show", "mahony",
                               "--gyro-bias", "0.1,0.2,0.3", "--gyro-deg", "--duration", "0"});
  CHECK(r.error.empty());
  CHECK(r.options.source == SourceKind::Udp);
  CHECK(r.options.udpPort == 6000);
  CHECK(*r.options.httpPort == 8080);
  CHECK(r.options.show == FilterKind::Mahony);
  CHECK_NEAR(r.options.gyroBias.z, 0.3, 1e-12);
  CHECK(r.options.gyroDegrees);
  CHECK(parse({"--help"}).options.help);
}

TEST(cli_rejects_bad_input) {
  CHECK(!parse({"--bogus"}).error.empty());
  CHECK(!parse({"--rate"}).error.empty());
  CHECK(!parse({"--rate", "abc"}).error.empty());
  CHECK(!parse({"--rate", "0"}).error.empty());
  CHECK(!parse({"--port", "70000"}).error.empty());
  CHECK(!parse({"--source", "serial"}).error.empty());
  CHECK(!parse({"--gyro-bias", "1,2"}).error.empty());
  CHECK(!parse({"--source", "file"}).error.empty());
  CHECK(!parse({"--profile", "wild"}).error.empty());
  CHECK(!parse({"--calibrate-mag", ""}).error.empty());
  CHECK(!parse({"--mag-cal", ""}).error.empty());
  CHECK(!parse({"--calibrate-mag", "a", "--mag-cal", "b"}).error.empty());
  CHECK(!parse({"--calibrate-mag", "a", "--no-mag"}).error.empty());
}

TEST(run_simulation_prints_accuracy_table) {
  Options o;
  o.duration = 20.0;
  o.printHz = 1.0;
  const Outcome r = runWith(o);
  CHECK(r.code == 0);
  CHECK(r.out.find("roll") != std::string::npos);
  CHECK(r.out.find("error vs ground truth") != std::string::npos);
  CHECK(r.out.find("complementary") != std::string::npos);
  CHECK(r.out.find("processed 2001 samples") != std::string::npos);
}

TEST(run_writes_log_and_replays_it_from_file) {
  const std::string csv = tempPath("replay.csv");
  const std::string log = tempPath("log.csv");

  // Record a simulated stream in the phone CSV layout, then replay it through the file source.
  {
    std::ofstream f(csv);
    f << "timestamp_ms,ax,ay,az,gx,gy,gz\n";
    for (int i = 0; i < 300; ++i) f << i * 10 << ",0,0,9.81,0,0,0.5\n";
  }
  Options o;
  o.source = SourceKind::File;
  o.file = csv;
  o.columns = "tms,ax,ay,az,gx,gy,gz";
  o.logPath = log;
  o.quiet = true;
  const Outcome r = runWith(o);
  CHECK(r.code == 0);
  CHECK(r.out.find("processed 300 samples (1 unparsable lines skipped)") != std::string::npos);
  CHECK(r.out.find("error vs ground truth") == std::string::npos);

  std::ifstream in(log);
  std::string header, firstRow;
  std::getline(in, header);
  std::getline(in, firstRow);
  CHECK(header.rfind("t,truth_roll", 0) == 0);
  CHECK(firstRow.rfind("0.0000,,,,", 0) == 0);
  static_cast<void>(std::remove(csv.c_str()));
  static_cast<void>(std::remove(log.c_str()));
}

TEST(run_calibrates_the_magnetometer_and_applies_the_result) {
  const std::string tumble = tempPath("tumble.csv");
  const std::string level = tempPath("level.csv");
  const std::string cal = tempPath("app_mag.cal");
  const std::string log = tempPath("mag_log.csv");
  static_cast<void>(std::remove(cal.c_str()));

  // Field of 50 uT with a hard-iron offset of (30, 40, -10), seen from evenly spread directions.
  {
    std::ofstream f(tumble);
    for (int i = 0; i < 400; ++i) {
      const double z = -1.0 + 2.0 * (i + 0.5) / 400.0;
      const double r = std::sqrt(1.0 - z * z);
      const double a = 2.4 * i;
      f << "0,0,9.81,0,0,0," << 30.0 + 50.0 * r * std::cos(a) << ',' << 40.0 + 50.0 * r * std::sin(a) << ','
        << -10.0 + 50.0 * z << '\n';
    }
  }
  // Lying flat with x towards magnetic north: field (30, 0, -40), so yaw is 0.
  {
    std::ofstream f(level);
    for (int i = 0; i < 100; ++i) f << "0,0,9.81,0,0,0,60,40,-50\n";
  }

  Options o;
  o.source = SourceKind::File;
  o.columns = "ax,ay,az,gx,gy,gz,mx,my,mz";
  o.quiet = true;
  o.file = level;
  o.calibrateMagPath = cal;
  Outcome r = runWith(o);
  CHECK(r.code == 1);
  CHECK(r.err.find("poor coverage") != std::string::npos);
  CHECK(!std::ifstream(cal).good());

  o.file = tumble;
  r = runWith(o);
  CHECK(r.code == 0);
  CHECK(r.out.find("calibration from 400 samples") != std::string::npos);
  CHECK(r.out.find("field strength     50.000") != std::string::npos);
  CHECK(std::ifstream(cal).good());

  const auto loggedYaw = [&](const std::string& calibration) {
    Options replay = o;
    replay.file = level;
    replay.calibrateMagPath.clear();
    replay.magCalPath = calibration;
    replay.logPath = log;
    CHECK(runWith(replay).code == 0);
    std::ifstream in(log);
    std::string line, last;
    while (std::getline(in, line)) last = line;
    return std::stod(last.substr(last.rfind(',') + 1));
  };
  // Uncalibrated the horizontal reading is (60, 40): yaw is off by atan2(40, 60) = 33.7 deg.
  CHECK_NEAR(std::abs(loggedYaw("")), 33.7, 0.5);
  CHECK_NEAR(loggedYaw(cal), 0.0, 0.05);

  o.columns = "ax,ay,az,gx,gy,gz";
  r = runWith(o);
  CHECK(r.code == 1);
  CHECK(r.err.find("no magnetometer data") != std::string::npos);

  o.calibrateMagPath.clear();
  o.magCalPath = tempPath("missing.cal");
  CHECK(runWith(o).code == 1);
  for (const std::string& path : {tumble, level, cal, log}) static_cast<void>(std::remove(path.c_str()));
}

TEST(run_reports_errors) {
  Options o;
  o.source = SourceKind::File;
  o.file = tempPath("missing.csv");
  Outcome r = runWith(o);
  CHECK(r.code == 1);
  CHECK(r.err.find("cannot open") != std::string::npos);

  o.file = "x";
  o.columns = "ax,ay";
  r = runWith(o);
  CHECK(r.code == 1);
  CHECK(r.err.find("--columns") != std::string::npos);

  Options sim;
  sim.duration = 1.0;
  sim.logPath = "/nonexistent-dir/log.csv";
  CHECK(runWith(sim).code == 1);
}

TEST(run_serves_viewer_state_while_running) {
  Options o;
  o.duration = 2.0;
  o.quiet = true;
  o.httpPort = 0;
  o.rateHz = 200.0;
  const Outcome r = runWith(o);
  CHECK(r.code == 0);
  CHECK(r.out.find("viewer: http://127.0.0.1:") != std::string::npos);
}
