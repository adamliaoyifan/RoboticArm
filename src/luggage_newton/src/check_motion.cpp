#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>

#include <moveit/planning_scene/planning_scene.h>
#include <srdfdom/model.h>
#include <urdf_parser/urdf_parser.h>

std::string read_file(const char * path) {
  std::ifstream stream(path);
  if (!stream) throw std::runtime_error(path);
  return {std::istreambuf_iterator<char>(stream), {}};
}

int main(int argc, char ** argv) try {
  if (argc != 5) {
    std::cerr << "Usage: check_motion scene.urdf scene.srdf samples.txt frames.txt\n";
    return argc == 2 && std::string(argv[1]) == "--help" ? 0 : 2;
  }
  auto urdf = urdf::parseURDF(read_file(argv[1]));
  auto srdf = std::make_shared<srdf::Model>();
  if (!urdf || !srdf->initString(*urdf, read_file(argv[2])))
    throw std::runtime_error("Invalid S20 description");
  auto model = std::make_shared<moveit::core::RobotModel>(urdf, srdf);
  planning_scene::PlanningScene scene(model);
  const auto & acm = scene.getAllowedCollisionMatrix();
  std::ifstream samples(argv[3]);
  std::ofstream output(argv[4]);
  output << std::setprecision(17);
  for (const auto & link : model->getLinkModelNames()) output << link << ' ';
  output << '\n';
  size_t pairs;
  if (!(samples >> pairs) || pairs != 24) throw std::runtime_error("Incomplete tool policy");
  for (size_t i = 0; i < pairs; ++i) {
    std::string tool, arm;
    collision_detection::AllowedCollision::Type allowed;
    if (!(samples >> tool >> arm) || !model->hasLinkModel(tool) || !model->hasLinkModel(arm) ||
        (acm.getAllowedCollision(tool, arm, allowed) && allowed != collision_detection::AllowedCollision::NEVER))
      throw std::runtime_error("Unchecked tool pair " + tool + "/" + arm);
  }
  auto & state = scene.getCurrentStateNonConst();
  size_t expected = 1, seq;
  while (samples >> seq) {
    if (seq != expected++) throw std::runtime_error("Noncontiguous state");
    for (int j = 1; j <= 6; ++j) {
      double q;
      if (!(samples >> q) || !std::isfinite(q)) throw std::runtime_error("Invalid joint sample");
      state.setVariablePosition("elfin_joint" + std::to_string(j), q);
    }
    state.update();
    if (!state.satisfiesBounds()) throw std::runtime_error("Joint out of bounds");
    collision_detection::CollisionRequest request;
    collision_detection::CollisionResult result;
    request.contacts = true;
    scene.checkSelfCollision(request, result, state);
    if (result.collision) {
      std::cerr << "Self collision at step " << seq;
      for (const auto & pair : result.contacts)
        std::cerr << " " << pair.first.first << "/" << pair.first.second;
      std::cerr << '\n';
      return 1;
    }
    output << seq;
    for (const auto & link : model->getLinkModelNames()) {
      const auto & transform = state.getGlobalLinkTransform(link);
      for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 4; ++j) output << ' ' << transform(i,j);
    }
    output << '\n';
  }
  output.flush();
  return expected > 1 && samples.eof() && output ? 0 : 2;
} catch (const std::exception & e) {
  std::cerr << e.what() << '\n';
  return 2;
}
