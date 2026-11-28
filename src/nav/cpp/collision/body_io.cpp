#include "collision/body_io.hpp"

#include <sstream>
#include <stdexcept>

#include "lingtu_nav_core.h"

namespace lingtu::nav::collision {

std::shared_ptr<Body> readBody(std::istream &input) {
  std::string header;
  std::size_t count = 0;
  if (!(input >> header)) throw std::runtime_error("missing body header");
  const bool typed = header == "BODY2";
  if (typed) {
    input >> count;
  } else {
    std::istringstream number(header);
    char extra;
    if (!(number >> count) || number >> extra) throw std::runtime_error("invalid body count");
  }
  if (!input || count == 0) throw std::runtime_error("invalid body count");
  auto body = std::make_shared<Body>();
  for (std::size_t i = 0; i < count; ++i) {
    Part p;
    input >> p.link >> p.center.x >> p.center.y >> p.center.z;
    for (auto &value : p.rotation) input >> value;
    input >> p.half_size.x >> p.half_size.y >> p.half_size.z;
    if (typed) {
      std::string shape;
      bool reserved = false;
      input >> shape >> p.radius_m >> p.half_length_m >> p.support_contact >> reserved;
      if (shape == "box") p.shape = Shape::Box;
      else if (shape == "sphere") p.shape = Shape::Sphere;
      else if (shape == "cylinder") p.shape = Shape::Cylinder;
      else if (shape == "capsule") p.shape = Shape::Capsule;
      else throw std::runtime_error("unknown body shape");
    }
    if (!input || p.link.empty()) throw std::runtime_error("incomplete body part");
    LtNavBodyPart lt_part{};
    lt_part.center = {p.center.x, p.center.y, p.center.z};
    for (std::size_t k = 0; k < 9; ++k) lt_part.rotation[k] = p.rotation[k];
    lt_part.half_size = {p.half_size.x, p.half_size.y, p.half_size.z};
    lt_part.radius_m = p.radius_m;
    lt_part.half_length_m = p.half_length_m;
    lt_part.shape = static_cast<int32_t>(p.shape);
    lt_part.support_contact = p.support_contact ? 1U : 0U;
    const int32_t rc = lt_nav_body_validate_part(&lt_part);
    if (rc == 1) throw std::runtime_error("nonfinite body part");
    if (rc == 2) throw std::runtime_error("invalid body geometry");
    if (rc == 3) throw std::runtime_error("body rotation is not orthonormal");
    if (rc != 0) throw std::runtime_error("unknown body shape");
    body->parts.push_back(p);
  }
  std::string extra;
  if (input >> extra) throw std::runtime_error("unexpected body data");
  return body;
}

}  // namespace lingtu::nav::collision
