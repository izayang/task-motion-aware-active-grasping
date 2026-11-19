// Offline triangle-mesh collision check, without convexification or margins.
// Input per file: vertex_count triangle_count, vertex xyz rows, triangle ijk rows.
#include <fcl/fcl.h>
#include <fstream>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <vector>

std::shared_ptr<fcl::BVHModel<fcl::OBBRSSd>> read_mesh(const char* path) {
  std::ifstream file(path);
  size_t nv, nt;
  if (!(file >> nv >> nt)) throw std::runtime_error("invalid mesh header");
  std::vector<fcl::Vector3d> vertices(nv);
  std::vector<fcl::Triangle> triangles;
  for (auto& vertex : vertices) file >> vertex[0] >> vertex[1] >> vertex[2];
  for (size_t i = 0; i < nt; ++i) {
    int a, b, c;
    file >> a >> b >> c;
    triangles.emplace_back(a, b, c);
  }
  if (!file) throw std::runtime_error("invalid mesh data");
  auto model = std::make_shared<fcl::BVHModel<fcl::OBBRSSd>>();
  model->beginModel();
  model->addSubModel(vertices, triangles);
  model->endModel();
  return model;
}

int main(int argc, char** argv) {
  if (argc != 3) return 2;
  try {
    fcl::CollisionObjectd first(read_mesh(argv[1]));
    fcl::CollisionObjectd second(read_mesh(argv[2]));
    fcl::CollisionRequestd request(20, true);
    fcl::CollisionResultd result;
    fcl::collide(&first, &second, request, result);
    std::cout << "{\"intersects\":" << (result.isCollision() ? "true" : "false")
              << ",\"surface_contacts\":" << result.numContacts() << "}\n";
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
