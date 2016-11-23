#pragma once

#include <Common/Math/Vec3.hpp>

namespace Simulation {

//A class that all simulated objects *must* inherit, to make the simulator's life easier.
class SimulationObject {
 public:
  SimulationObject() {
  }
  ~SimulationObject() {
  }

  virtual void Run(double dt) = 0;
};
}
