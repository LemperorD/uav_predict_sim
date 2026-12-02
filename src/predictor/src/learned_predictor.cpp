#include "predictor/learned_predictor.hpp"
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>
#include <poll.h>
#include <signal.h>
#include <sstream>
#include <iomanip>
#include <cerrno>

namespace predictor {
LearnedPredictor::LearnedPredictor(const std::string &algorithm, const LearningSettings &s) : settings_(s) {
  validateHorizon(s.step, s.count);
  if (s.python.empty() || s.worker.empty() || s.checkpoint.empty())
    throw std::invalid_argument("Learning requires learning_python, learning_worker and learning_checkpoint");
  int fds[2];
  if (socketpair(AF_UNIX, SOCK_STREAM, 0, fds)) throw std::runtime_error("socketpair failed");
  const auto step = std::to_string(s.step), count = std::to_string(s.count);
  pid_ = fork();
  if (pid_ == 0) {
    close(fds[0]);
    dup2(fds[1], STDIN_FILENO); dup2(fds[1], STDOUT_FILENO); close(fds[1]);
    execl(s.python.c_str(), s.python.c_str(), "-u", s.worker.c_str(), algorithm.c_str(),
          s.checkpoint.c_str(), step.c_str(), count.c_str(), static_cast<char *>(nullptr));
    _exit(127);
  }
  close(fds[1]); socket_ = fds[0];
  if (pid_ < 0) { closeWorker(); throw std::runtime_error("fork failed"); }
  try {
    if (readLine() != "READY") throw std::runtime_error("Learning worker initialization failed");
  } catch (...) { closeWorker(); throw; }
}
LearnedPredictor::~LearnedPredictor() { closeWorker(); }
void LearnedPredictor::closeWorker() {
  if (socket_ >= 0) { close(socket_); socket_ = -1; }
  if (pid_ > 0) { kill(pid_, SIGTERM); while (waitpid(pid_, nullptr, 0) < 0 && errno == EINTR) {} pid_ = -1; }
}
std::string LearnedPredictor::readLine() {
  std::string line;
  while (line.size() < 2000000) {
    pollfd descriptor{socket_, POLLIN, 0};
    const int result = poll(&descriptor, 1, 30000);
    if (result < 0 && errno == EINTR) continue;
    if (result <= 0) throw std::runtime_error("Learning worker timed out");
    char c;
    if (recv(socket_, &c, 1, 0) != 1) throw std::runtime_error("Learning worker exited; inspect Python error in launch.log");
    if (c == '\n') return line;
    line += c;
  }
  throw std::runtime_error("Learning worker response too large");
}
std::string LearnedPredictor::exchange(const std::string &request) {
  size_t sent = 0;
  while (sent < request.size()) {
    const auto n = send(socket_, request.data()+sent, request.size()-sent, MSG_NOSIGNAL);
    if (n < 0 && errno == EINTR) continue;
    if (n <= 0) throw std::runtime_error("Learning worker disconnected");
    sent += n;
  }
  return readLine();
}
void LearnedPredictor::update(const Observation &o) {
  o.validate();
  const auto q = o.orientation.value_or(Eigen::Quaterniond::Identity());
  std::ostringstream request;
  request << std::setprecision(17) << o.timestamp << ' ' << o.position.transpose() << ' '
          << q.w() << ' ' << q.x() << ' ' << q.y() << ' ' << q.z() << '\n';
  std::istringstream response(exchange(request.str()));
  int count = -1; response >> count;
  if (count != 0 && count != settings_.count) throw std::runtime_error("Invalid learned trajectory length");
  future_.clear();
  for (int i = 0; i < count; ++i) {
    Eigen::Vector3d p;
    if (!(response >> p.x() >> p.y() >> p.z()) || !p.allFinite()) throw std::runtime_error("Invalid learned XYZ");
    future_.push_back(p);
  }
}
PositionTrajectory LearnedPredictor::predict(double step, int count) const {
  validateHorizon(step, count);
  if (std::abs(step-settings_.step) > 1e-9 || count != settings_.count)
    throw std::invalid_argument("Learning horizon differs from configured horizon");
  if (!ready()) throw std::runtime_error("Learning predictor has no new forecast (sampling/warmup)");
  return future_;
}
void LearnedPredictor::reset() {
  future_.clear();
  if (exchange("RESET\n") != "OK") throw std::runtime_error("Learning reset failed");
}
}
