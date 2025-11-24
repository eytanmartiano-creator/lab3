#include <pybind11/functional.h>
#include <pybind11/pybind11.h>

namespace py = pybind11;

namespace {

class ExampleCppModule {
 public:
  void Reset(double /*current_sim_nanos*/) { reset_called_ = true; }

  void UpdateState(double /*current_sim_nanos*/, double /*call_time*/) {
    update_called_ = true;
  }

  bool reset_called() const { return reset_called_; }
  bool update_called() const { return update_called_; }

 private:
  bool reset_called_ = false;
  bool update_called_ = false;
};

}  // namespace

PYBIND11_MODULE(_example_cpp, m) {
  py::class_<ExampleCppModule>(m, "ExampleCppModule")
      .def(py::init<>())
      .def("Reset", &ExampleCppModule::Reset)
      .def("UpdateState", &ExampleCppModule::UpdateState)
      .def_property_readonly("reset_called", &ExampleCppModule::reset_called)
      .def_property_readonly("update_called", &ExampleCppModule::update_called);

  m.def(
      "create_factory",
      []() {
        return py::cpp_function([]() { return ExampleCppModule(); });
      },
      "Return a callable factory that creates ExampleCppModule instances.");
}
