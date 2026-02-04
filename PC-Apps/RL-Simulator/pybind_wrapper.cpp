#include <pybind11/pybind11.h>
#include <pybind11/eigen.h>
#include <vector>
#include "QuadSimEnv.hpp"
#include "Common/Math/Vec3.hpp"

namespace py = pybind11;

PYBIND11_MODULE(pybind_wrapper, m)
{
    py::class_<Vec3d>(m, "Vec3d")
        .def(py::init<double, double, double>())
        .def_readwrite("x", &Vec3d::x)
        .def_readwrite("y", &Vec3d::y)
        .def_readwrite("z", &Vec3d::z);

    py::class_<QuadSimEnv>(m, "QuadSimEnv")
        .def(py::init<>())
        .def("initialize", &QuadSimEnv::initialize,
            py::arg("max_time") = 10.0,
            py::arg("vehicle_id") = 119)
        .def("reset", &QuadSimEnv::reset,
            py::arg("init_pos") = Vec3d(0, 0, 0),
            py::arg("init_yaw") = 0.0)
        .def("step", &QuadSimEnv::step,
             py::arg("des_pos") = Vec3d(0, 0, 0),
             py::arg("des_vel") = Vec3d(0, 0, 0),
             py::arg("des_yaw") = 0.0,
             py::arg("world_wind_velo") = Vec3d(0, 0, 0),
             py::arg("external_force") = Vec3d(0, 0, 0),
             py::arg("external_torque") = Vec3d(0, 0, 0))
        .def("done", &QuadSimEnv::done)
        .def("getObservation", &QuadSimEnv::getObservation)
        .def("getVehicleState", &QuadSimEnv::getVehicleState);
}