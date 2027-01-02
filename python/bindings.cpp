// Python bindings for vdsim_core (subset).
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <pybind11/eigen.h>
#include <pybind11/numpy.h>
#include <pybind11/functional.h>

#include <unordered_map>
#include <unordered_set>

#include "vdsim/aero.hpp"
#include "vdsim/contact.hpp"
#include "vdsim/control.hpp"
#include "vdsim/control_converter.hpp"
#include "vdsim/coordinate.hpp"
#include "vdsim/default_subsystems.hpp"
#include "vdsim/interfaces.hpp"
#include "vdsim/magic_formula.hpp"
#include "vdsim/params.hpp"
#include "vdsim/realtime_runner.hpp"
#include "vdsim/sim_session.hpp"
#include "vdsim/module_guard.hpp"
#include "vdsim/vec_session.hpp"
#include "vdsim/scenario.hpp"
#include "vdsim/state.hpp"
#include "vdsim/multibody.hpp"
#include "vdsim/suspension.hpp"
#include "vdsim_git_info.h"

namespace py = pybind11;

// ---- User-defined subsystem modules: trampolines so Python can subclass the
// C++ interfaces (vdsim/subsystems.hpp) and the model can call back into them.

// 51b: a Python module's exception leaves the trampoline as std::runtime_error carrying
// the Python error text, read while the GIL is held (the error object is released by
// pybind11 under the GIL too).
#define VDSIM_PY_GUARDED(...)                                                    \
    try {                                                                        \
        __VA_ARGS__                                                              \
    } catch (py::error_already_set & e) {                                        \
        std::string vdsim_py_msg;                                                \
        {                                                                        \
            py::gil_scoped_acquire vdsim_py_gil;                                 \
            vdsim_py_msg = e.what();                                             \
        }                                                                        \
        throw std::runtime_error(vdsim_py_msg);                                  \
    }

namespace {
using WheelArray = std::array<double, vdsim::NUM_WHEELS>;
using PairDD     = std::pair<double, double>;

struct PyBrakeSystem : vdsim::IBrakeSystem {
    using vdsim::IBrakeSystem::IBrakeSystem;
    WheelArray wheel_torque(const vdsim::SubsystemContext& ctx) override {
        VDSIM_PY_GUARDED(PYBIND11_OVERRIDE_PURE(WheelArray, vdsim::IBrakeSystem, wheel_torque, ctx);)
    }
    void begin_step(const vdsim::SubsystemContext& ctx, double dt) override {
        VDSIM_PY_GUARDED(PYBIND11_OVERRIDE(void, vdsim::IBrakeSystem, begin_step, ctx, dt);)
    }
    void reset() override { VDSIM_PY_GUARDED(PYBIND11_OVERRIDE(void, vdsim::IBrakeSystem, reset, );) }
};

struct PyAeroModel : vdsim::IAeroModel {
    using vdsim::IAeroModel::IAeroModel;
    std::vector<vdsim::AeroForce> compute(const vdsim::SubsystemContext& ctx,
                                          const vdsim::AeroInput& in) override {
        VDSIM_PY_GUARDED(PYBIND11_OVERRIDE_PURE(std::vector<vdsim::AeroForce>, vdsim::IAeroModel, compute, ctx, in);)
    }
    void begin_step(const vdsim::SubsystemContext& ctx, double dt) override {
        VDSIM_PY_GUARDED(PYBIND11_OVERRIDE(void, vdsim::IAeroModel, begin_step, ctx, dt);)
    }
    void reset() override { VDSIM_PY_GUARDED(PYBIND11_OVERRIDE(void, vdsim::IAeroModel, reset, );) }
};

struct PySteeringSystem : vdsim::ISteeringSystem {
    using vdsim::ISteeringSystem::ISteeringSystem;
    vdsim::SteeringOutput apply(const vdsim::SubsystemContext& ctx) override {
        VDSIM_PY_GUARDED(PYBIND11_OVERRIDE_PURE(vdsim::SteeringOutput, vdsim::ISteeringSystem, apply, ctx);)
    }
    void begin_step(const vdsim::SubsystemContext& ctx, double dt) override {
        VDSIM_PY_GUARDED(PYBIND11_OVERRIDE(void, vdsim::ISteeringSystem, begin_step, ctx, dt);)
    }
    void reset() override { VDSIM_PY_GUARDED(PYBIND11_OVERRIDE(void, vdsim::ISteeringSystem, reset, );) }
};

struct PyDrivetrain : vdsim::IDrivetrain {
    using vdsim::IDrivetrain::IDrivetrain;
    vdsim::DrivetrainOutput apply(const vdsim::SubsystemContext& ctx) override {
        VDSIM_PY_GUARDED(PYBIND11_OVERRIDE_PURE(vdsim::DrivetrainOutput, vdsim::IDrivetrain, apply, ctx);)
    }
    void begin_step(const vdsim::SubsystemContext& ctx, double dt) override {
        VDSIM_PY_GUARDED(PYBIND11_OVERRIDE(void, vdsim::IDrivetrain, begin_step, ctx, dt);)
    }
    void reset() override { VDSIM_PY_GUARDED(PYBIND11_OVERRIDE(void, vdsim::IDrivetrain, reset, );) }
    double engine_rpm()   const override { VDSIM_PY_GUARDED(PYBIND11_OVERRIDE(double, vdsim::IDrivetrain, engine_rpm, );) }
    int    current_gear() const override { VDSIM_PY_GUARDED(PYBIND11_OVERRIDE(int,    vdsim::IDrivetrain, current_gear, );) }
};

struct PySuspension : vdsim::ISuspension {
    using vdsim::ISuspension::ISuspension;
    double force(const vdsim::SubsystemContext& ctx, const vdsim::CornerInput& c) override {
        VDSIM_PY_GUARDED(PYBIND11_OVERRIDE_PURE(double, vdsim::ISuspension, force, ctx, c);)
    }
    void reset() override { VDSIM_PY_GUARDED(PYBIND11_OVERRIDE(void, vdsim::ISuspension, reset, );) }
};

struct PyAntiRollBar : vdsim::IAntiRollBar {
    using vdsim::IAntiRollBar::IAntiRollBar;
    PairDD force(const vdsim::SubsystemContext& ctx, const vdsim::AxleDefl& d) override {
        VDSIM_PY_GUARDED(PYBIND11_OVERRIDE_PURE(PairDD, vdsim::IAntiRollBar, force, ctx, d);)
    }
    void reset() override { VDSIM_PY_GUARDED(PYBIND11_OVERRIDE(void, vdsim::IAntiRollBar, reset, );) }
};

/// @brief Cast a Python user module to its C++ interface and tie the Python object's
///        lifetime to the C++ owner (work order 51c K1, PROP-2796).
/// @details The trampolines find the Python overrides through the Python instance. A plain
///          cast keeps only the C++ side, so a module attached without a user reference
///          lost its overrides once the Python object was collected ("Tried to call pure
///          virtual function"). The returned pointer aliases the same C++ object and owns
///          one reference to the Python object; the reference is dropped under the GIL
///          when the model releases the module (replacement or destruction). After
///          interpreter shutdown the reference is left in place instead of released.
/// @tparam T module interface (IBrakeSystem, ISteeringSystem, ...)
/// @param obj Python module object, not None
/// @return shared_ptr<T> that keeps @p obj alive while any copy of it exists
template <class T>
std::shared_ptr<T> hold_python_module(const py::object& obj) {
    struct Release {
        std::shared_ptr<T> cpp;
        py::object* ref;
        void operator()(T*) {
            if (ref == nullptr) return;
            if (!Py_IsInitialized()) { ref = nullptr; return; }
            py::gil_scoped_acquire gil;
            cpp.reset();
            delete ref;
            ref = nullptr;
        }
    };
    auto cpp = obj.cast<std::shared_ptr<T>>();
    T* raw = cpp.get();
    return std::shared_ptr<T>(raw, Release{std::move(cpp), new py::object(obj)});
}

// std::array<double,4> via def_readwrite copies on read — element __setitem__ is a no-op.
class MutableWheelArray {
public:
    explicit MutableWheelArray(WheelArray* data) : data_(data) {}

    double get_item(int i) const {
        if (i < 0) i += vdsim::NUM_WHEELS;
        if (i < 0 || i >= vdsim::NUM_WHEELS) throw py::index_error();
        return (*data_)[static_cast<size_t>(i)];
    }

    void set_item(int i, double v) {
        if (i < 0) i += vdsim::NUM_WHEELS;
        if (i < 0 || i >= vdsim::NUM_WHEELS) throw py::index_error();
        (*data_)[static_cast<size_t>(i)] = v;
    }

    WheelArray::iterator begin() { return data_->begin(); }
    WheelArray::iterator end() { return data_->end(); }

private:
    WheelArray* data_;
};

void assign_wheel_array(WheelArray& arr, const py::object& seq) {
    if (!py::isinstance<py::sequence>(seq))
        throw py::type_error("expected a sequence of length 4");
    if (py::len(seq) != vdsim::NUM_WHEELS)
        throw py::value_error("wheel array must have length 4");
    for (py::ssize_t i = 0; i < vdsim::NUM_WHEELS; ++i)
        arr[static_cast<size_t>(i)] = seq[py::cast(i)].cast<double>();
}

template <typename T>
void def_wheel_array_rw(py::class_<T>& c, const char* name, WheelArray T::*member) {
    c.def_property(
        name,
        [member](T& self) { return MutableWheelArray(&(self.*member)); },
        [member](T& self, py::object seq) { assign_wheel_array(self.*member, seq); },
        py::return_value_policy::reference_internal);
}

void bind_wheel_array_type(py::module& m) {
    py::class_<MutableWheelArray>(m, "WheelTorqueArray", py::module_local())
        .def("__len__", [](const MutableWheelArray&) { return vdsim::NUM_WHEELS; })
        .def("__getitem__", &MutableWheelArray::get_item)
        .def("__setitem__", &MutableWheelArray::set_item)
        .def("__iter__", [](MutableWheelArray& self) {
            return py::make_iterator(self.begin(), self.end());
        })
        .def("__repr__", [](MutableWheelArray& self) {
            py::list vals;
            for (auto it = self.begin(); it != self.end(); ++it) vals.append(*it);
            return py::repr(vals);
        });
}

}  // namespace

/**
 * @brief Python view of per-wheel hardpoints: 4 lists of (x, y, z) float tuples [m],
 *        each holding the wheel's `count` points (empty for an invalid wheel).
 * @param hp per-wheel hardpoints (vehicle design frame).
 * @return Python list; doubles are passed through unchanged (bit-exact).
 */
static py::list hardpoints_to_py(const std::array<vdsim::WheelHardpoints, vdsim::NUM_WHEELS>& hp) {
    py::list out;
    for (const auto& w : hp) {
        py::list pts;
        for (int j = 0; j < w.count; ++j)
            pts.append(py::make_tuple(w.p[j].x(), w.p[j].y(), w.p[j].z()));
        out.append(pts);
    }
    return out;
}

// Flat / split-mu / inclined / rough / ISO-8608 ground session builder, shared
// by make_sim_session() and the RL vector factory make_vec_session() so the two
// cannot drift apart.
static std::unique_ptr<vdsim::SimSession> build_ground_session(
    const vdsim::VehicleParams& vp, const vdsim::TireSetup& tp,
    const std::string& level, double sensor_delay_s, double mu,
    double nominal_dt, const vdsim::ActuatorParams& actuator,
    const vdsim::SolverParams& solver, const vdsim::SensorParams& sensors,
    double mu_right, double mu_boundary_y, double grade, double bank,
    double rough_amp, double rough_wavelength, int iso_class,
    unsigned ground_seed = 1u, double psd_gd_n0 = -1.0,
    double psd_waviness = 2.0, double psd_n_break = 0.0,
    double psd_waviness_high = 2.0, double psd_n_min = 0.011,
    double psd_n_max = 4.0, std::vector<double> psd_n = {},
    std::vector<double> psd_gd = {}) {
    // A half-given or mismatched table would fall through to the next road
    // kind below without a word; refuse it instead.
    if (psd_n.size() != psd_gd.size())
        throw std::invalid_argument(
            "psd_n and psd_gd must have the same length (both empty = no table), got " +
            std::to_string(psd_n.size()) + " and " + std::to_string(psd_gd.size()));
    std::unique_ptr<vdsim::IVehicleDynamics> dyn =
        vdsim::create_dynamics_for_level(level);
    vdsim::SimConfig cfg;
    cfg.actuator       = actuator;
    cfg.sensors        = sensors;
    cfg.sensor_delay_s = sensor_delay_s;
    cfg.nominal_dt     = nominal_dt;
    // psd_n/psd_gd table or psd_gd_n0>0 -> general PSD (same grounds as
    // make_sim_session_psd); iso_class>=0 -> ISO 8608; rough_amp>0 -> two-tone
    // rough; grade/bank -> inclined; mu_right>=0 -> split; else flat.
    std::unique_ptr<vdsim::IContactProvider> ground;
    if (!psd_n.empty() && psd_n.size() == psd_gd.size())
        ground = vdsim::create_psd_ground_table(0.0, mu, std::move(psd_n),
                                                std::move(psd_gd), psd_n_min,
                                                psd_n_max, ground_seed);
    else if (psd_gd_n0 > 0.0)
        ground = vdsim::create_psd_ground(0.0, mu, psd_gd_n0, psd_waviness,
                                          psd_n_break, psd_waviness_high,
                                          psd_n_min, psd_n_max, ground_seed);
    else if (iso_class >= 0)
        ground = vdsim::create_iso8608_ground(0.0, mu, iso_class, ground_seed);
    else if (rough_amp > 0.0)
        ground = vdsim::create_rough_ground(0.0, mu, rough_amp, rough_wavelength);
    else if (grade != 0.0 || bank != 0.0)
        ground = vdsim::create_inclined_ground(0.0, grade, bank, mu);
    else if (mu_right >= 0.0)
        ground = vdsim::create_split_mu_ground(0.0, mu, mu_right, mu_boundary_y);
    else
        ground = vdsim::create_flat_ground(0.0, mu);
    return std::make_unique<vdsim::SimSession>(
        std::move(dyn), std::move(ground), vp, tp, solver, cfg);
}

namespace {

// Duck-typed Python object as a user channel stage: step(u, dt) -> float,
// optional reset(), get_state() -> list[float], set_state(list).  The object
// passed in is only a prototype; each ActuatorModel deep-copies its own.
class PyChannelModel final : public vdsim::IChannelModel {
public:
    explicit PyChannelModel(py::object o) : obj_(std::move(o)) {}
    ~PyChannelModel() override {
        if (Py_IsInitialized()) {
            py::gil_scoped_acquire g;
            obj_ = py::object();
        }
    }
    double step(double u, double dt) override {
        py::gil_scoped_acquire g;
        return obj_.attr("step")(u, dt).cast<double>();
    }
    void reset() override {
        py::gil_scoped_acquire g;
        if (py::hasattr(obj_, "reset")) obj_.attr("reset")();
    }
    std::unique_ptr<vdsim::IChannelModel> clone() const override {
        py::gil_scoped_acquire g;
        py::object c = py::module_::import("copy").attr("deepcopy")(obj_);
        return std::make_unique<PyChannelModel>(std::move(c));
    }
    std::vector<double> get_state() const override {
        py::gil_scoped_acquire g;
        if (!py::hasattr(obj_, "get_state")) return {};
        return obj_.attr("get_state")().cast<std::vector<double>>();
    }
    void set_state(const std::vector<double>& v) override {
        py::gil_scoped_acquire g;
        if (py::hasattr(obj_, "set_state")) obj_.attr("set_state")(v);
    }
    py::object object() const { return obj_; }

private:
    py::object obj_;
};

py::object channel_user_get(const vdsim::ChannelActuator& c) {
    const auto* a = dynamic_cast<const PyChannelModel*>(c.user.get());
    return a ? a->object() : py::none();
}

void channel_user_set(vdsim::ChannelActuator& c, py::object o) {
    if (o.is_none()) { c.user.reset(); return; }
    if (!py::hasattr(o, "step"))
        throw py::type_error("user channel model needs a step(u, dt) -> float method");
    c.user = std::make_shared<PyChannelModel>(std::move(o));
}

}  // namespace

PYBIND11_MODULE(vdsim, m) {
    m.doc() = "VDSim core Python bindings";

    // Provenance baked at build time (cmake/vdsim_git_info.cmake): the git
    // HEAD of the source tree, whether tracked files differed from it, and
    // the package version of a wheel build ("source" for an in-tree build).
    m.attr("__git_sha__")   = VDSIM_GIT_SHA;
    m.attr("__git_dirty__") = (VDSIM_GIT_DIRTY < 0) ? py::object(py::none())
                                                    : py::object(py::bool_(VDSIM_GIT_DIRTY == 1));
    m.attr("__version__")   = VDSIM_PY_VERSION;

    bind_wheel_array_type(m);

    // -------- Types --------
    py::enum_<vdsim::VehicleParams::Drive>(m, "Drive")
        .value("FWD", vdsim::VehicleParams::Drive::FWD)
        .value("RWD", vdsim::VehicleParams::Drive::RWD)
        .value("AWD", vdsim::VehicleParams::Drive::AWD)
        .export_values();
    py::enum_<vdsim::VehicleParams::Differential>(m, "Differential")
        .value("Open", vdsim::VehicleParams::Differential::Open)
        .value("Locked", vdsim::VehicleParams::Differential::Locked)
        .value("LSD", vdsim::VehicleParams::Differential::LSD)
        .export_values();
    py::enum_<vdsim::SolverParams::Integrator>(m, "Integrator")
        .value("Euler", vdsim::SolverParams::Integrator::Euler)
        .value("RK4",   vdsim::SolverParams::Integrator::RK4)
        .export_values();
    py::enum_<vdsim::IVehicleDynamics::Level>(m, "Level")
        .value("L1_Bicycle",     vdsim::IVehicleDynamics::Level::L1_Bicycle)
        .value("L2_SevenDOF",    vdsim::IVehicleDynamics::Level::L2_SevenDOF)
        .value("L3_FourteenDOF", vdsim::IVehicleDynamics::Level::L3_FourteenDOF)
        .value("L4_Kinematic",   vdsim::IVehicleDynamics::Level::L4_Kinematic)
        .value("L5_Stunt",       vdsim::IVehicleDynamics::Level::L5_Stunt)
        .value("Lk_Kinematic",   vdsim::IVehicleDynamics::Level::Lk_Kinematic)
        .export_values();
    py::enum_<vdsim::IVehicleDynamics::ModeledChannel>(m, "ModeledChannel")
        .value("RollPitchRate", vdsim::IVehicleDynamics::ModeledChannel::RollPitchRate)
        .value("WheelTravel",   vdsim::IVehicleDynamics::ModeledChannel::WheelTravel);

    // -------- Aero --------
    py::class_<vdsim::AeroElement>(m, "AeroElement",
        "One aero element. ISO 8855 body axes, origin on the ground below the "
        "front axle [m]; ClA > 0 is downforce [m^2], CdA >= 0 [m^2].")
        .def(py::init<>())
        .def(py::init([](std::string name, double ClA, double CdA,
                         double x, double z, double y, std::optional<double> h_ref,
                         std::optional<double> dClA_dh, std::optional<double> dClA_dpitch) {
                 vdsim::AeroElement e;
                 e.name = std::move(name); e.ClA = ClA; e.CdA = CdA;
                 e.x = x; e.y = y; e.z = z;
                 e.h_ref = h_ref; e.dClA_dh = dClA_dh; e.dClA_dpitch = dClA_dpitch;
                 return e;
             }),
             py::arg("name"), py::arg("ClA"), py::arg("CdA"),
             py::arg("x"), py::arg("z"), py::arg("y") = 0.0,
             py::arg("h_ref") = py::none(), py::arg("dClA_dh") = py::none(),
             py::arg("dClA_dpitch") = py::none())
        .def_readwrite("name", &vdsim::AeroElement::name)
        .def_readwrite("ClA",  &vdsim::AeroElement::ClA)
        .def_readwrite("CdA",  &vdsim::AeroElement::CdA)
        .def_readwrite("x",    &vdsim::AeroElement::x)
        .def_readwrite("y",    &vdsim::AeroElement::y)
        .def_readwrite("z",    &vdsim::AeroElement::z)
        .def_readwrite("h_ref",       &vdsim::AeroElement::h_ref,
                       "static reference height [m] (None = no ride slopes)")
        .def_readwrite("dClA_dh",     &vdsim::AeroElement::dClA_dh, "dClA/dh [m^2/m] or None")
        .def_readwrite("dClA_dpitch", &vdsim::AeroElement::dClA_dpitch,
                       "dClA/dtheta [m^2/rad] (ISO + nose down) or None")
        .def("__repr__", [](const vdsim::AeroElement& e) {
            return "AeroElement(name='" + e.name + "', ClA=" + std::to_string(e.ClA) +
                   ", CdA=" + std::to_string(e.CdA) + ", x=" + std::to_string(e.x) +
                   ", y=" + std::to_string(e.y) + ", z=" + std::to_string(e.z) + ")";
        });
    py::class_<vdsim::AeroState>(m, "AeroState")
        .def(py::init<>())
        .def(py::init([](double vx, double dz, double pitch, double roll) {
                 vdsim::AeroState s;
                 s.vx = vx; s.dz = dz; s.pitch = pitch; s.roll = roll;
                 return s;
             }),
             py::arg("vx"), py::arg("dz") = 0.0, py::arg("pitch") = 0.0,
             py::arg("roll") = 0.0)
        .def_readwrite("vx", &vdsim::AeroState::vx)
        .def_readwrite("dz", &vdsim::AeroState::dz, "heave vs the static reference [m], + up")
        .def_readwrite("pitch", &vdsim::AeroState::pitch,
                       "pitch vs the static reference [rad], ISO + nose down")
        .def_readwrite("roll", &vdsim::AeroState::roll, "roll vs the static reference [rad]");
    py::class_<vdsim::AeroElementLoad>(m, "AeroElementLoad")
        .def_readonly("fz", &vdsim::AeroElementLoad::fz)
        .def_readonly("fx", &vdsim::AeroElementLoad::fx)
        .def_readonly("h", &vdsim::AeroElementLoad::h, "element height above ground [m]");
    py::class_<vdsim::AeroLoads>(m, "AeroLoads")
        .def_readonly("elements",          &vdsim::AeroLoads::elements)
        .def_readonly("fz_total",          &vdsim::AeroLoads::fz_total)
        .def_readonly("fx_total",          &vdsim::AeroLoads::fx_total)
        .def_readonly("drag_pitch_moment", &vdsim::AeroLoads::drag_pitch_moment)
        .def_readonly("fz_front",          &vdsim::AeroLoads::fz_front)
        .def_readonly("fz_rear",           &vdsim::AeroLoads::fz_rear)
        .def_readonly("fz_wheel_split",    &vdsim::AeroLoads::fz_wheel_split)
        .def_readonly("fz_wheel_roll",     &vdsim::AeroLoads::fz_wheel_roll)
        .def_readonly("force_body",        &vdsim::AeroLoads::force_body)
        .def_readonly("torque_body",       &vdsim::AeroLoads::torque_body)
        .def_readonly("balance_front",     &vdsim::AeroLoads::balance_front)
        .def_readonly("ld",                &vdsim::AeroLoads::ld);
    m.def("compute_aero_loads", &vdsim::compute_aero_loads,
          py::arg("vp"), py::arg("state"),
          "Aero loads of `vp` at `state` (AeroState). Downforce ~ vx^2, drag ~ sign(vx) vx^2.");
    m.def("validate_aero_params", &vdsim::validate_aero_params, py::arg("vp"),
          "Raise ValueError if the aero inputs of `vp` are inconsistent.");
    m.def("aero_uses_element_path", &vdsim::aero_uses_element_path, py::arg("vp"));

    // -------- VehicleParams --------
    // Torque-reaction fields as str | None ('sprung' / 'unsprung'); other strings raise
    // ValueError through parse_torque_reaction's std::invalid_argument.
    using ReactionSlot = std::optional<vdsim::VehicleParams::TorqueReaction> vdsim::VehicleParams::*;
    auto reaction_getter = [](ReactionSlot f) {
        return [f](const vdsim::VehicleParams& p) -> std::optional<std::string> {
            if (!(p.*f)) return std::nullopt;
            return std::string(vdsim::torque_reaction_name(*(p.*f)));
        };
    };
    auto reaction_setter = [](ReactionSlot f, const char* key) {
        return [f, key](vdsim::VehicleParams& p, const std::optional<std::string>& v) {
            if (!v) { p.*f = std::nullopt; return; }
            p.*f = vdsim::parse_torque_reaction(*v, key);
        };
    };
    py::class_<vdsim::VehicleParams>(m, "VehicleParams")
        .def(py::init<>())
        .def_readwrite("mass",                 &vdsim::VehicleParams::mass)
        .def_readwrite("mass_sprung",          &vdsim::VehicleParams::mass_sprung)
        .def_readwrite("wheelbase",            &vdsim::VehicleParams::wheelbase)
        .def_readwrite("cg_to_front",          &vdsim::VehicleParams::cg_to_front)
        .def_readwrite("cg_to_rear",           &vdsim::VehicleParams::cg_to_rear)
        .def_readwrite("track_front",          &vdsim::VehicleParams::track_front)
        .def_readwrite("track_rear",           &vdsim::VehicleParams::track_rear)
        .def_readwrite("cg_height",            &vdsim::VehicleParams::cg_height,
                       "Whole-vehicle CG height above ground (sprung + unsprung) [m].")
        .def_readwrite("wheel_radius_nominal", &vdsim::VehicleParams::wheel_radius_nominal)
        .def_readwrite("cg_height_ref",        &vdsim::VehicleParams::cg_height_ref,
                       "L5 strut / DAE meaning of cg_height: '' or 'vehicle' (whole "
                       "vehicle, default) or 'sprung' (0.8.1 body height). Other "
                       "values raise ValueError when a session is built.")
        .def_readwrite("arb_stiffness_front",  &vdsim::VehicleParams::arb_stiffness_front)
        .def_readwrite("arb_stiffness_rear",   &vdsim::VehicleParams::arb_stiffness_rear)
        .def_readwrite("roll_center_height_front", &vdsim::VehicleParams::roll_center_height_front)
        .def_readwrite("roll_center_height_rear",  &vdsim::VehicleParams::roll_center_height_rear)
        // Sprung-mass inertia tensor diagonal (Ixx roll, Iyy pitch, Izz yaw).
        .def_property("ixx",
            [](const vdsim::VehicleParams& p) { return p.inertia_diag.x(); },
            [](vdsim::VehicleParams& p, double v) { p.inertia_diag.x() = v; })
        .def_property("iyy",
            [](const vdsim::VehicleParams& p) { return p.inertia_diag.y(); },
            [](vdsim::VehicleParams& p, double v) { p.inertia_diag.y() = v; })
        .def_property("izz",
            [](const vdsim::VehicleParams& p) { return p.inertia_diag.z(); },
            [](vdsim::VehicleParams& p, double v) { p.inertia_diag.z() = v; })
        .def_readwrite("spring_stiffness",     &vdsim::VehicleParams::spring_stiffness)
        .def_readwrite("damper_coefficient",   &vdsim::VehicleParams::damper_coefficient)
        .def_readwrite("unsprung_mass",        &vdsim::VehicleParams::unsprung_mass)
        .def_readwrite("wheel_inertia",        &vdsim::VehicleParams::wheel_inertia)
        .def_readwrite("camber_per_roll",      &vdsim::VehicleParams::camber_per_roll)
        .def_readwrite("drive_type",           &vdsim::VehicleParams::drive_type)
        .def_readwrite("drive_split_front",    &vdsim::VehicleParams::drive_split_front)
        .def_readwrite("plant_path",           &vdsim::VehicleParams::plant_path)
        .def_readwrite("differential",         &vdsim::VehicleParams::differential)
        .def_readwrite("lsd_preload",          &vdsim::VehicleParams::lsd_preload)
        .def_readwrite("lsd_ramp",             &vdsim::VehicleParams::lsd_ramp)
        .def_readwrite("max_motor_torque",     &vdsim::VehicleParams::max_motor_torque)
        .def_readwrite("final_drive_ratio",    &vdsim::VehicleParams::final_drive_ratio)
        .def_readwrite("engine_rotational_inertia",
                       &vdsim::VehicleParams::engine_rotational_inertia)
        .def_readwrite("max_brake_torque",     &vdsim::VehicleParams::max_brake_torque)
        .def_readwrite("brake_bias_front",     &vdsim::VehicleParams::brake_bias_front)
        .def_readwrite("brake_ebd_enabled",    &vdsim::VehicleParams::brake_ebd_enabled)
        .def_readwrite("brake_deadtime_s",     &vdsim::VehicleParams::brake_deadtime_s)
        .def_readwrite("drive_deadtime_s",     &vdsim::VehicleParams::drive_deadtime_s)
        .def_readwrite("steer_deadtime_s",     &vdsim::VehicleParams::steer_deadtime_s)
        .def_readwrite("steering_ratio",       &vdsim::VehicleParams::steering_ratio)
        .def_readwrite("max_steer_angle_wheel",&vdsim::VehicleParams::max_steer_angle_wheel)
        .def_readwrite("ackerman_percent",     &vdsim::VehicleParams::ackerman_percent)
        .def_readwrite("steer_input",          &vdsim::VehicleParams::steer_input)
        .def_readwrite("wheel_gyro",           &vdsim::VehicleParams::wheel_gyro)
        .def_readwrite("rotor_axis",           &vdsim::VehicleParams::rotor_axis,
             "none | +x | -x | +y | -y (body axes): L5 rotor gyroscope axis (work order 52).")
        .def_property("rotor_inertia",
             [](const vdsim::VehicleParams& v) { return v.engine_rotational_inertia; },
             [](vdsim::VehicleParams& v, double x) {
                 if (!(x >= 0.0))
                     throw std::invalid_argument("rotor_inertia: must be >= 0");
                 v.engine_rotational_inertia = x;
                 v.rotor_inertia_named = true;
             },
             "Alias of engine_rotational_inertia [kg m^2] (same storage); to_yaml keeps "
             "this name once it is set.")
        .def_property("rotor_ratio",
             [](const vdsim::VehicleParams& v) { return v.final_drive_ratio; },
             [](vdsim::VehicleParams& v, double x) {
                 if (!(x > 0.0))
                     throw std::invalid_argument("rotor_ratio: must be > 0");
                 v.final_drive_ratio = x;
                 v.rotor_ratio_named = true;
             },
             "Alias of final_drive_ratio [-] (same storage); to_yaml keeps this name once "
             "it is set.")
        .def_readwrite("tire_low_speed",       &vdsim::VehicleParams::tire_low_speed)
        .def_readwrite("rack_per_rad",         &vdsim::VehicleParams::rack_per_rad)
        .def_readwrite("steering_dynamic",     &vdsim::VehicleParams::steering_dynamic)
        .def_readwrite("rack_mass",            &vdsim::VehicleParams::rack_mass)
        .def_readwrite("rack_damping",         &vdsim::VehicleParams::rack_damping)
        .def_readwrite("pinion_radius",        &vdsim::VehicleParams::pinion_radius)
        .def_readwrite("caster_trail",         &vdsim::VehicleParams::caster_trail)
        .def_readwrite("aero_drag_coeff",      &vdsim::VehicleParams::aero_drag_coeff)
        .def_readwrite("frontal_area",         &vdsim::VehicleParams::frontal_area)
        .def_readwrite("aero_lift_front",      &vdsim::VehicleParams::aero_lift_front)
        .def_readwrite("aero_lift_rear",       &vdsim::VehicleParams::aero_lift_rear)
        .def_readwrite("air_density",          &vdsim::VehicleParams::air_density)
        .def_readwrite("aero_drag_height",     &vdsim::VehicleParams::aero_drag_height,
                       "Drag height [m] for the four-key path; None = legacy per level")
        .def_readwrite("aero_elements",        &vdsim::VehicleParams::aero_elements,
                       "List[AeroElement]; assign a whole list (element edits on the "
                       "returned copy do not write back)")
        .def_readwrite("anti_dive_front",      &vdsim::VehicleParams::anti_dive_front)
        .def_readwrite("anti_squat_rear",      &vdsim::VehicleParams::anti_squat_rear)
        .def_property("drive_reaction_front",
                      reaction_getter(&vdsim::VehicleParams::drive_reaction_front),
                      reaction_setter(&vdsim::VehicleParams::drive_reaction_front,
                                      "drive_reaction_front"),
                      "L5 drive torque reaction, front axle: 'sprung' | 'unsprung' | None")
        .def_property("drive_reaction_rear",
                      reaction_getter(&vdsim::VehicleParams::drive_reaction_rear),
                      reaction_setter(&vdsim::VehicleParams::drive_reaction_rear,
                                      "drive_reaction_rear"),
                      "L5 drive torque reaction, rear axle: 'sprung' | 'unsprung' | None")
        .def_property("brake_reaction_front",
                      reaction_getter(&vdsim::VehicleParams::brake_reaction_front),
                      reaction_setter(&vdsim::VehicleParams::brake_reaction_front,
                                      "brake_reaction_front"),
                      "L5 brake torque reaction, front axle: 'sprung' | 'unsprung' | None")
        .def_property("brake_reaction_rear",
                      reaction_getter(&vdsim::VehicleParams::brake_reaction_rear),
                      reaction_setter(&vdsim::VehicleParams::brake_reaction_rear,
                                      "brake_reaction_rear"),
                      "L5 brake torque reaction, rear axle: 'sprung' | 'unsprung' | None")
        .def_static("from_yaml", &vdsim::VehicleParams::from_yaml)
        .def("to_yaml",          &vdsim::VehicleParams::to_yaml);

    py::class_<vdsim::LuGreTireParams>(m, "LuGreTireParams")
        .def(py::init<>())
        .def_readwrite("enabled", &vdsim::LuGreTireParams::enabled)
        .def_readwrite("sigma0",  &vdsim::LuGreTireParams::sigma0)
        .def_readwrite("sigma1",  &vdsim::LuGreTireParams::sigma1)
        .def_readwrite("sigma2",  &vdsim::LuGreTireParams::sigma2)
        .def_readwrite("m_eff",   &vdsim::LuGreTireParams::m_eff);

    py::enum_<vdsim::LowSpeedMode>(m, "LowSpeedMode")
        .value("KinematicBlend", vdsim::LowSpeedMode::KinematicBlend)
        .value("TireVlowOnly", vdsim::LowSpeedMode::TireVlowOnly);

    // -------- TireParams --------
    py::class_<vdsim::TireParams>(m, "TireParams")
        .def(py::init<>())
        .def_readwrite("B_long", &vdsim::TireParams::B_long)
        .def_readwrite("C_long", &vdsim::TireParams::C_long)
        .def_readwrite("D_long", &vdsim::TireParams::D_long)
        .def_readwrite("E_long", &vdsim::TireParams::E_long)
        .def_readwrite("B_lat",  &vdsim::TireParams::B_lat)
        .def_readwrite("C_lat",  &vdsim::TireParams::C_lat)
        .def_readwrite("D_lat",  &vdsim::TireParams::D_lat)
        .def_readwrite("E_lat",  &vdsim::TireParams::E_lat)
        .def_readwrite("mu_nominal",          &vdsim::TireParams::mu_nominal)
        .def_readwrite("Fz_nominal",          &vdsim::TireParams::Fz_nominal)
        .def_readwrite("cornering_stiffness", &vdsim::TireParams::cornering_stiffness)
        .def_readwrite("rolling_resistance",  &vdsim::TireParams::rolling_resistance)
        .def_readwrite("combined_slip_enabled", &vdsim::TireParams::combined_slip_enabled)
        .def_readwrite("pneumatic_trail",     &vdsim::TireParams::pneumatic_trail)
        .def_readwrite("trail_falloff_alpha", &vdsim::TireParams::trail_falloff_alpha)
        .def_readwrite("camber_stiffness",    &vdsim::TireParams::camber_stiffness)
        .def_readwrite("load_sensitivity",    &vdsim::TireParams::load_sensitivity)
        .def_readwrite("relaxation_length_lat",  &vdsim::TireParams::relaxation_length_lat)
        .def_readwrite("relaxation_length_long", &vdsim::TireParams::relaxation_length_long)
        .def_readwrite("tire_vertical_stiffness", &vdsim::TireParams::tire_vertical_stiffness)
        .def_readwrite("reff_breff", &vdsim::TireParams::reff_breff)
        .def_readwrite("reff_dreff", &vdsim::TireParams::reff_dreff)
        .def_readwrite("reff_freff", &vdsim::TireParams::reff_freff)
        .def_readwrite("crown_radius", &vdsim::TireParams::crown_radius)
        .def_readwrite("backend", &vdsim::TireParams::backend)
        .def_readwrite("tir_path", &vdsim::TireParams::tir_path)
        .def_readwrite("lugre", &vdsim::TireParams::lugre)
        .def_readwrite("vlow_speed_eps", &vdsim::TireParams::vlow_speed_eps)
        .def_readwrite("low_speed_mode", &vdsim::TireParams::low_speed_mode)
        .def_static("from_yaml", &vdsim::TireParams::from_yaml)
        .def("to_yaml",          &vdsim::TireParams::to_yaml);

    py::class_<vdsim::TireSetup>(m, "TireSetup")
        .def(py::init<>())
        .def(py::init<const vdsim::TireParams&>())
        .def(py::init<const vdsim::TireParams&, const vdsim::TireParams&>())
        .def(py::init<const vdsim::TireParams&, const vdsim::TireParams&,
                      const vdsim::TireParams&, const vdsim::TireParams&>())
        .def_readwrite("wheel", &vdsim::TireSetup::wheel)
        .def("for_wheel", &vdsim::TireSetup::for_wheel, py::arg("wheel"))
        .def("for_axle", &vdsim::TireSetup::for_axle, py::arg("axle"))
        .def_property(
            "front",
            [](const vdsim::TireSetup& ts) { return ts.for_axle(0); },
            [](vdsim::TireSetup& ts, const vdsim::TireParams& p) {
                ts.wheel[vdsim::WHEEL_FL] = ts.wheel[vdsim::WHEEL_FR] = p;
            })
        .def_property(
            "rear",
            [](const vdsim::TireSetup& ts) { return ts.for_axle(1); },
            [](vdsim::TireSetup& ts, const vdsim::TireParams& p) {
                ts.wheel[vdsim::WHEEL_RL] = ts.wheel[vdsim::WHEEL_RR] = p;
            })
        .def_static("from_yaml_paths", &vdsim::TireSetup::from_yaml_paths,
                    py::arg("front_path"), py::arg("rear_path") = std::string{})
        .def_static("from_corner_yaml_paths", &vdsim::TireSetup::from_corner_yaml_paths,
                    py::arg("fl_path"), py::arg("fr_path") = std::string{},
                    py::arg("rl_path") = std::string{}, py::arg("rr_path") = std::string{});

    // -------- ITireModel (stand-alone tire query) --------
    py::class_<vdsim::ITireModel::Input>(m, "TireInput")
        .def(py::init<>())
        .def_readwrite("Fz",       &vdsim::ITireModel::Input::Fz)
        .def_readwrite("kappa",    &vdsim::ITireModel::Input::kappa)
        .def_readwrite("alpha",    &vdsim::ITireModel::Input::alpha)
        .def_readwrite("mu_long",  &vdsim::ITireModel::Input::mu_long)
        .def_readwrite("mu_lat",   &vdsim::ITireModel::Input::mu_lat)
        .def_readwrite("Vx_wheel", &vdsim::ITireModel::Input::Vx_wheel)
        .def_readwrite("gamma",    &vdsim::ITireModel::Input::gamma);
    py::class_<vdsim::ITireModel::Output>(m, "TireOutput")
        .def_readonly("Fx", &vdsim::ITireModel::Output::Fx)
        .def_readonly("Fy", &vdsim::ITireModel::Output::Fy)
        .def_readonly("Mz", &vdsim::ITireModel::Output::Mz)
        .def_readonly("mu_peak",    &vdsim::ITireModel::Output::mu_peak)
        .def_readonly("alpha_peak", &vdsim::ITireModel::Output::alpha_peak)
        .def_readonly("kappa_peak", &vdsim::ITireModel::Output::kappa_peak);
    py::class_<vdsim::ITireModel>(m, "ITireModel")
        .def("initialize", &vdsim::ITireModel::initialize)
        .def("compute",    &vdsim::ITireModel::compute);
    m.def("create_pacejka_mf96", &vdsim::create_pacejka_mf96);
    m.def("create_linear_tire",  &vdsim::create_linear_tire);
    m.def("create_magic_formula_tire_from_tir",
          &vdsim::create_magic_formula_tire_from_tir,
          py::arg("tir_path"),
          "Load MF2002 tire evaluator from a .tir file. Returns ITireModel.");

    // -------- ISuspensionKinematics (Ld4) --------
    py::class_<vdsim::ISuspensionKinematics::Output>(m, "KinematicsOutput")
        .def_readonly("camber",       &vdsim::ISuspensionKinematics::Output::camber)
        .def_readonly("toe",          &vdsim::ISuspensionKinematics::Output::toe)
        .def_readonly("track_change", &vdsim::ISuspensionKinematics::Output::track_change)
        .def_readonly("caster",       &vdsim::ISuspensionKinematics::Output::caster);
    py::class_<vdsim::ISuspensionKinematics>(m, "ISuspensionKinematics")
        .def("compute", &vdsim::ISuspensionKinematics::compute,
             py::arg("wheel_travel"), py::arg("steer_input") = 0.0);
    m.def("create_lookup_kinematics",
          [](const std::string& csv_path) {
              return vdsim::create_lookup_kinematics(csv_path);
          });
    m.def("create_dw_native_kinematics",
          [](const std::string& yaml_path) {
              return vdsim::create_dw_native_kinematics(yaml_path);
          });
    m.def("create_ta_native_kinematics",
          [](const std::string& yaml_path) {
              return vdsim::create_ta_native_kinematics(yaml_path);
          });
    m.def("create_mp_native_kinematics",
          [](const std::string& yaml_path) {
              return vdsim::create_mp_native_kinematics(yaml_path);
          });
    m.def("create_5link_native_kinematics",
          [](const std::string& yaml_path) {
              return vdsim::create_5link_native_kinematics(yaml_path);
          });
    m.def("free_3d_strut_force",
          [](const vdsim::IVehicleDynamics& dyn) { return vdsim::free_3d_strut_force(dyn); },
          py::arg("dyn"),
          "L5 spatial-strut spring + stop force per wheel [N] (compression +, damper "
          "excluded); NaN on any other model or path");
    m.def("free_3d_wheel_camber",
          [](const vdsim::IVehicleDynamics& dyn) { return vdsim::free_3d_wheel_camber(dyn); },
          py::arg("dyn"),
          "L5 per-wheel suspension camber [rad] last applied to the tire; zeros elsewhere");
    m.def("free_3d_wheel_toe",
          [](const vdsim::IVehicleDynamics& dyn) { return vdsim::free_3d_wheel_toe(dyn); },
          py::arg("dyn"),
          "L5 per-wheel suspension toe [rad] (product toe sign); zeros elsewhere");
    m.def("free_3d_wheel_kin_valid",
          [](const vdsim::IVehicleDynamics& dyn) { return vdsim::free_3d_wheel_kin_valid(dyn); },
          py::arg("dyn"),
          "Per wheel: True when the L5 strut path runs a corner model on that axle");
    m.def("free_3d_wheel_hardpoints",
          [](const vdsim::IVehicleDynamics& dyn) {
              return hardpoints_to_py(vdsim::free_3d_wheel_hardpoints(dyn));
          },
          py::arg("dyn"),
          "Per-wheel hardpoints [m], vehicle design frame: 4 lists of (x, y, z)");
    m.def("free_3d_rack_dy",
          [](const vdsim::IVehicleDynamics& dyn) { return vdsim::free_3d_rack_dy(dyn); },
          py::arg("dyn"),
          "Rack input [m] last fed to each L5 corner model (part-YAML frame)");
    py::class_<vdsim::HardpointLayout>(m, "HardpointLayout")
        .def_readonly("names", &vdsim::HardpointLayout::names)
        .def_readonly("axle_offset_x", &vdsim::HardpointLayout::axle_offset_x)
        .def_readonly("wheel_center_dy", &vdsim::HardpointLayout::wheel_center_dy)
        .def_readonly("excluded", &vdsim::HardpointLayout::excluded);
    m.def("free_3d_hardpoint_layout",
          [](const vdsim::IVehicleDynamics& dyn) { return vdsim::free_3d_hardpoint_layout(dyn); },
          py::arg("dyn"),
          "Exported hardpoint names [front, rear], axle x offsets, wheel-centre y gaps [m]\n"
          "and per-axle exclusion reason (non-empty: corner model present, no points exported)");
    // L5 hardpoints (48c C4): the L3/L4 attach above keeps returning False on L5.
    m.def("attach_l5_hardpoints",
          [](vdsim::IVehicleDynamics& dyn, py::object front_yaml, py::object rear_yaml,
             bool enable_dynamics) {
              if (front_yaml.is_none() && rear_yaml.is_none())
                  throw std::invalid_argument(
                      "attach_l5_hardpoints: give front_yaml and/or rear_yaml");
              const std::pair<bool, py::object> sides[2] = {{true, front_yaml},
                                                            {false, rear_yaml}};
              for (const auto& [front, ref] : sides) {
                  if (ref.is_none()) continue;
                  const auto path = py::str(ref).cast<std::string>();
                  if (!vdsim::free_3d_attach_multibody(
                          dyn, front, vdsim::mb::SuspensionTopology::from_yaml(path),
                          enable_dynamics))
                      return false;
              }
              return true;
          },
          py::arg("dyn"), py::arg("front_yaml") = py::none(),
          py::arg("rear_yaml") = py::none(), py::arg("enable_dynamics") = true,
          "Attach per-axle part YAML hardpoints to an L5 plant (corner model on the "
          "strut path). Returns False on any other model.");
    m.def("free_3d_torque_reaction_targets",
          [](const vdsim::IVehicleDynamics& dyn) {
              return vdsim::free_3d_torque_reaction_targets(dyn);
          },
          py::arg("dyn"),
          "Effective L5 torque-reaction target [drive_front, drive_rear, brake_front, "
          "brake_rear]: 'sprung' | 'unsprung' | 'equivalent'; empty strings off L5");
    m.def("attach_front_kinematics",
          [](vdsim::IVehicleDynamics& dyn, const std::string& csv_path) {
              auto k = vdsim::create_lookup_kinematics(csv_path);
              return vdsim::attach_front_kinematics(dyn, std::move(k));
          });
    m.def("attach_rear_kinematics",
          [](vdsim::IVehicleDynamics& dyn, const std::string& csv_path) {
              auto k = vdsim::create_lookup_kinematics(csv_path);
              return vdsim::attach_rear_kinematics(dyn, std::move(k));
          });
    // Native hardpoint YAML (double_wishbone / macpherson / trailing_arm /
    // 5link) instead of a lookup CSV.  Same dispatch the co-sim server uses in
    // attach_susp_parts(), so the Python lab path and the realtime path resolve
    // the same file to the same mechanism.
    m.def("attach_front_kinematics_from_yaml",
          [](vdsim::IVehicleDynamics& dyn, const std::string& yaml_path) {
              return vdsim::attach_front_kinematics(
                  dyn, vdsim::create_native_kinematics_from_yaml(yaml_path));
          },
          py::arg("dyn"), py::arg("yaml_path"));
    m.def("attach_rear_kinematics_from_yaml",
          [](vdsim::IVehicleDynamics& dyn, const std::string& yaml_path) {
              return vdsim::attach_rear_kinematics(
                  dyn, vdsim::create_native_kinematics_from_yaml(yaml_path));
          },
          py::arg("dyn"), py::arg("yaml_path"));

    py::class_<vdsim::mb::KcSweepSample>(m, "KcSweepSample")
        .def_readonly("abscissa", &vdsim::mb::KcSweepSample::abscissa)
        .def_readonly("toe_deg", &vdsim::mb::KcSweepSample::toe_deg)
        .def_readonly("camber_deg", &vdsim::mb::KcSweepSample::camber_deg)
        .def_readonly("caster_deg", &vdsim::mb::KcSweepSample::caster_deg)
        .def_readonly("track_mm", &vdsim::mb::KcSweepSample::track_mm)
        .def_readonly("compliance_toe_deg",
                       &vdsim::mb::KcSweepSample::compliance_toe_deg)
        .def_readonly("compliance_camber_deg",
                       &vdsim::mb::KcSweepSample::compliance_camber_deg);
    py::class_<vdsim::mb::KcSweepResult>(m, "KcSweepResult")
        .def_readonly("travel", &vdsim::mb::KcSweepResult::travel)
        .def_readonly("steer", &vdsim::mb::KcSweepResult::steer)
        .def_readonly("compliance_fy", &vdsim::mb::KcSweepResult::compliance_fy);
    m.def("run_kc_sweep",
          [](const std::string& kin_yaml_path) {
              auto topo = vdsim::mb::SuspensionTopology::from_yaml(kin_yaml_path);
              return vdsim::mb::run_kc_sweep(topo);
          },
          py::arg("kin_yaml_path"));
    py::class_<vdsim::mb::KcMetrics>(m, "KcMetrics")
        .def_readonly("toe_gain_travel_deg_per_mm",
                       &vdsim::mb::KcMetrics::toe_gain_travel_deg_per_mm)
        .def_readonly("camber_gain_travel_deg_per_mm",
                       &vdsim::mb::KcMetrics::camber_gain_travel_deg_per_mm)
        .def_readonly("track_gain_travel_mm_per_mm",
                       &vdsim::mb::KcMetrics::track_gain_travel_mm_per_mm)
        .def_readonly("toe_gain_steer_deg_per_mm",
                       &vdsim::mb::KcMetrics::toe_gain_steer_deg_per_mm)
        .def_readonly("caster_gain_steer_deg_per_mm",
                       &vdsim::mb::KcMetrics::caster_gain_steer_deg_per_mm);
    py::class_<vdsim::mb::KcMetricDelta>(m, "KcMetricDelta")
        .def_readonly("name", &vdsim::mb::KcMetricDelta::name)
        .def_readonly("reference", &vdsim::mb::KcMetricDelta::reference)
        .def_readonly("candidate", &vdsim::mb::KcMetricDelta::candidate)
        .def_readonly("rel_error", &vdsim::mb::KcMetricDelta::rel_error)
        .def_readonly("ok", &vdsim::mb::KcMetricDelta::ok);
    py::class_<vdsim::mb::KcXcheckReport>(m, "KcXcheckReport")
        .def_readonly("all_ok", &vdsim::mb::KcXcheckReport::all_ok)
        .def_readonly("deltas", &vdsim::mb::KcXcheckReport::deltas);
    m.def("compute_kc_metrics", &vdsim::mb::compute_kc_metrics);
    m.def("compare_kc_metrics", &vdsim::mb::compare_kc_metrics,
          py::arg("reference"), py::arg("candidate"), py::arg("rtol") = 0.05,
          py::arg("atol") = 1e-4);
    m.def("run_kc_xcheck",
          [](const std::string& reference_yaml, const std::string& candidate_yaml,
             double rtol) {
              return vdsim::mb::run_kc_xcheck(reference_yaml, candidate_yaml, rtol);
          },
          py::arg("reference_yaml"), py::arg("candidate_yaml"),
          py::arg("rtol") = 0.05);

    // -------- SolverParams --------
    py::class_<vdsim::SolverParams>(m, "SolverParams")
        .def(py::init<>())
        .def_readwrite("integrator",     &vdsim::SolverParams::integrator)
        .def_readwrite("max_substep_dt", &vdsim::SolverParams::max_substep_dt)
        .def_readwrite("max_substeps",   &vdsim::SolverParams::max_substeps)
        .def_readwrite("stunt_physics",  &vdsim::SolverParams::stunt_physics)
        .def_readwrite("l5_spatial_suspension", &vdsim::SolverParams::l5_spatial_suspension)
        .def_static("from_yaml", &vdsim::SolverParams::from_yaml)
        .def("to_yaml",          &vdsim::SolverParams::to_yaml);

    // -------- State --------
    py::class_<vdsim::State>(m, "State")
        .def(py::init<>())
        .def_readwrite("position",         &vdsim::State::position)
        .def_readwrite("orientation",      &vdsim::State::orientation)
        .def_readwrite("velocity",         &vdsim::State::velocity)
        .def_readwrite("angular_velocity", &vdsim::State::angular_velocity)
        .def_readwrite("wheel_spin",       &vdsim::State::wheel_spin)
        .def_readwrite("susp_compression", &vdsim::State::susp_compression)
        .def_readwrite("susp_velocity",    &vdsim::State::susp_velocity)
        .def_readwrite("unsprung_pos",     &vdsim::State::unsprung_pos)
        .def_readwrite("unsprung_vel",     &vdsim::State::unsprung_vel)
        .def_readwrite("rack_travel",      &vdsim::State::rack_travel)
        .def_readwrite("rack_velocity",    &vdsim::State::rack_velocity)
        .def("yaw",        &vdsim::State::yaw)
        .def("yaw_rate",   &vdsim::State::yaw_rate)
        .def("vx",         &vdsim::State::vx)
        .def("vy",         &vdsim::State::vy)
        .def("beta",       &vdsim::State::beta);

    // Build an initial State from pose + speed (handles the yaw->quaternion).
    m.def("make_init_state",
          [](double x, double y, double yaw, double v, double wheel_radius) {
              vdsim::State s;
              s.position = vdsim::Vec3(x, y, 0.0);
              s.orientation = vdsim::quat_from_euler(vdsim::Euler{0.0, 0.0, yaw});
              s.velocity = vdsim::Vec3(v, 0.0, 0.0);
              const double w = (wheel_radius > 1e-6) ? v / wheel_radius : 0.0;
              s.wheel_spin = {{w, w, w, w}};
              return s;
          },
          py::arg("x") = 0.0, py::arg("y") = 0.0, py::arg("yaw") = 0.0,
          py::arg("v") = 0.0, py::arg("wheel_radius") = 0.32);

    // Re-consistent overload: per-wheel wheel_spin = v/Re(static Fz) so a free-rolling
    // tire reports slip=0. Identical to the radius
    // overload when the tire has no Re coefficients (reff_*=0).
    m.def("make_init_state",
          [](const vdsim::VehicleParams& vp, const vdsim::TireParams& tp,
             double x, double y, double yaw, double v) {
              vdsim::State s;
              s.position = vdsim::Vec3(x, y, 0.0);
              s.orientation = vdsim::quat_from_euler(vdsim::Euler{0.0, 0.0, yaw});
              s.velocity = vdsim::Vec3(v, 0.0, 0.0);
              s.wheel_spin = vdsim::free_roll_wheel_spin(vp, tp, v);
              return s;
          },
          py::arg("vp"), py::arg("tp"), py::arg("x") = 0.0, py::arg("y") = 0.0,
          py::arg("yaw") = 0.0, py::arg("v") = 0.0);

    m.def("make_init_state_6dof",
          [](const vdsim::VehicleParams& vp, const vdsim::TireParams& tp,
             double x, double y, double yaw, double vx, double vy, double r) {
              vdsim::State s;
              s.position = vdsim::Vec3(x, y, 0.0);
              s.orientation = vdsim::quat_from_euler(vdsim::Euler{0.0, 0.0, yaw});
              s.velocity = vdsim::Vec3(vx, vy, 0.0);
              s.angular_velocity = vdsim::Vec3(0.0, 0.0, r);
              s.wheel_spin = vdsim::free_roll_wheel_spin(vp, tp, vx);
              return s;
          },
          py::arg("vp"), py::arg("tp"),
          py::arg("x") = 0.0, py::arg("y") = 0.0, py::arg("yaw") = 0.0,
          py::arg("vx") = 0.0, py::arg("vy") = 0.0, py::arg("r") = 0.0);

    m.def("free_roll_wheel_spin",
          [](const vdsim::VehicleParams& vp, const vdsim::TireParams& tp, double vx) {
              const auto w = vdsim::free_roll_wheel_spin(vp, tp, vx);
              return std::vector<double>(w.begin(), w.end());
          },
          py::arg("vp"), py::arg("tp"), py::arg("vx"),
          "Per-wheel free-rolling wheel spin [rad/s] (FL,FR,RL,RR) using Re(Fz).");

    // Linearize the planar vehicle map about an operating point via central
    // finite differences. State x=[X,Y,psi,vx,vy,r], input u=[steer, pedal]
    // (pedal>0 -> throttle, <0 -> brake). Returns the discrete one-step Jacobian
    // (A,B) at dt: x_{k+1} ~= A x_k + B u_k around the trim. Continuous-time
    // approx: A_c=(A-I)/dt, B_c=B/dt.
    m.def("linearize",
          [](const vdsim::VehicleParams& vp, const vdsim::TireParams& tp,
             const std::string& level, std::vector<double> x0,
             std::vector<double> u0, double dt, double mu) {
              // The planar state map below has never been checked against the
              // free-3D state (quaternion, world z); refuse L5 by name rather
              // than return a Jacobian nobody has validated.
              if (level == "L5")
                  throw std::invalid_argument(
                      "L5 linearization is not supported yet (the planar "
                      "[X,Y,psi,vx,vy,r] map is not validated on the free-3D state)");
              auto dyn = vdsim::create_dynamics_for_level(level);
              vdsim::SolverParams sp;
              dyn->initialize(vp, tp, sp);
              auto ground = vdsim::create_flat_ground(0.0, mu);
              x0.resize(6, 0.0); u0.resize(2, 0.0);

              auto f = [&](std::vector<double> x, std::vector<double> u) {
                  vdsim::State s;
                  s.position = vdsim::Vec3(x[0], x[1], 0.0);
                  s.orientation = vdsim::quat_from_euler(vdsim::Euler{0.0, 0.0, x[2]});
                  s.velocity = vdsim::Vec3(x[3], x[4], 0.0);
                  s.angular_velocity = vdsim::Vec3(0.0, 0.0, x[5]);
                  s.wheel_spin = vdsim::free_roll_wheel_spin(vp, tp, x[3]);
                  dyn->reset(s);
                  vdsim::CmdL4 c; c.steer_angle_wheel = u[0];
                  if (u[1] >= 0.0) { c.throttle = u[1]; } else { c.brake = -u[1]; }
                  vdsim::ContactArray contacts;
                  ground->query(dyn->state(), vp, contacts);
                  dyn->step(vdsim::ControlInput(c), contacts, dt);
                  const vdsim::State& o = dyn->state();
                  return std::vector<double>{o.position.x(), o.position.y(),
                      vdsim::yaw_from_quat(o.orientation), o.velocity.x(),
                      o.velocity.y(), o.angular_velocity.z()};
              };

              const std::vector<double> ex{0.5, 0.5, 0.01, 0.1, 0.1, 0.02};
              const std::vector<double> eu{0.002, 0.02};
              std::vector<std::vector<double>> A(6, std::vector<double>(6, 0.0));
              std::vector<std::vector<double>> B(6, std::vector<double>(2, 0.0));
              for (int j = 0; j < 6; ++j) {
                  auto xp = x0, xm = x0; xp[j] += ex[j]; xm[j] -= ex[j];
                  const auto fp = f(xp, u0), fm = f(xm, u0);
                  for (int i = 0; i < 6; ++i) A[i][j] = (fp[i] - fm[i]) / (2.0 * ex[j]);
              }
              for (int j = 0; j < 2; ++j) {
                  auto up = u0, um = u0; up[j] += eu[j]; um[j] -= eu[j];
                  const auto fp = f(x0, up), fm = f(x0, um);
                  for (int i = 0; i < 6; ++i) B[i][j] = (fp[i] - fm[i]) / (2.0 * eu[j]);
              }
              py::dict r;
              r["A"] = A; r["B"] = B; r["dt"] = dt;
              r["state_names"] = std::vector<std::string>{"X","Y","psi","vx","vy","r"};
              r["input_names"] = std::vector<std::string>{"steer","pedal"};
              return r;
          },
          py::arg("vehicle"), py::arg("tire"), py::arg("level") = "L2",
          py::arg("x0"), py::arg("u0"), py::arg("dt") = 0.01, py::arg("mu") = 1.0);

    // -------- ContactPoint --------
    py::class_<vdsim::ContactPoint>(m, "ContactPoint")
        .def(py::init<>())
        .def_readwrite("position",  &vdsim::ContactPoint::position)
        .def_readwrite("normal",    &vdsim::ContactPoint::normal)
        .def_readwrite("road_dz",   &vdsim::ContactPoint::road_dz)
        .def_readwrite("penetration", &vdsim::ContactPoint::penetration)
        .def_readwrite("is_valid",  &vdsim::ContactPoint::is_valid)
        .def_readwrite("mu_long",   &vdsim::ContactPoint::mu_long)
        .def_readwrite("mu_lat",    &vdsim::ContactPoint::mu_lat)
        .def_readwrite("surface_id", &vdsim::ContactPoint::surface_id);

    // -------- CmdL1 / CmdL3 (VLA plant direct torque path) --------
    py::class_<vdsim::CmdL1> cmd_l1(m, "CmdL1");
    cmd_l1.def(py::init<>());
    def_wheel_array_rw(cmd_l1, "motor_torque", &vdsim::CmdL1::motor_torque);
    def_wheel_array_rw(cmd_l1, "brake_torque", &vdsim::CmdL1::brake_torque);
    cmd_l1.def_readwrite("steer_angle_wheel", &vdsim::CmdL1::steer_angle_wheel);
    py::class_<vdsim::CmdL3>(m, "CmdL3")
        .def(py::init<>())
        .def_readwrite("Fx_total",          &vdsim::CmdL3::Fx_total)
        .def_readwrite("steer_angle_wheel", &vdsim::CmdL3::steer_angle_wheel);

    // -------- CmdL4 (used by step()) --------
    py::class_<vdsim::CmdL4>(m, "CmdL4")
        .def(py::init<>())
        .def_readwrite("throttle",          &vdsim::CmdL4::throttle)
        .def_readwrite("brake",             &vdsim::CmdL4::brake)
        .def_readwrite("steer_angle_wheel", &vdsim::CmdL4::steer_angle_wheel)
        .def_readwrite("gear",              &vdsim::CmdL4::gear);

    // -------- Higher control-ladder commands (cascaded by SimSession) --------
    // L5: longitudinal accel target + steer angle.
    py::class_<vdsim::CmdL5>(m, "CmdL5")
        .def(py::init<>())
        .def_readwrite("ax_target",         &vdsim::CmdL5::ax_target)
        .def_readwrite("steer_angle_wheel", &vdsim::CmdL5::steer_angle_wheel);
    // L6: longitudinal speed target + steer angle.
    py::class_<vdsim::CmdL6>(m, "CmdL6")
        .def(py::init<>())
        .def_readwrite("v_target",          &vdsim::CmdL6::v_target)
        .def_readwrite("steer_angle_wheel", &vdsim::CmdL6::steer_angle_wheel);
    // L7: speed target + path curvature.
    py::class_<vdsim::CmdL7>(m, "CmdL7")
        .def(py::init<>())
        .def_readwrite("v_target", &vdsim::CmdL7::v_target)
        .def_readwrite("kappa",    &vdsim::CmdL7::kappa);

    // ---- Split lon/lat commands (independent axis levels) ----
    // Longitudinal axis levels.
    py::class_<vdsim::LcLonL4>(m, "LcLonL4")
        .def(py::init<>())
        .def_readwrite("throttle", &vdsim::LcLonL4::throttle)
        .def_readwrite("brake",    &vdsim::LcLonL4::brake)
        .def_readwrite("gear",     &vdsim::LcLonL4::gear);
    py::class_<vdsim::LcLonL5>(m, "LcLonL5")
        .def(py::init<>()).def_readwrite("ax_target", &vdsim::LcLonL5::ax_target);
    py::class_<vdsim::LcLonL6>(m, "LcLonL6")
        .def(py::init<>()).def_readwrite("vx_target", &vdsim::LcLonL6::vx_target);
    // Lateral axis levels (L1-L3 need a Dynamic steering subsystem).
    py::class_<vdsim::LcLatL1>(m, "LcLatL1")
        .def(py::init<>()).def_readwrite("steer_torque", &vdsim::LcLatL1::steer_torque);
    py::class_<vdsim::LcLatL2>(m, "LcLatL2")
        .def(py::init<>()).def_readwrite("steer_ang_accel", &vdsim::LcLatL2::steer_ang_accel);
    py::class_<vdsim::LcLatL3>(m, "LcLatL3")
        .def(py::init<>()).def_readwrite("steer_ang_vel", &vdsim::LcLatL3::steer_ang_vel);
    py::class_<vdsim::LcLatL4>(m, "LcLatL4")
        .def(py::init<>()).def_readwrite("steer_angle", &vdsim::LcLatL4::steer_angle);
    py::class_<vdsim::LcLatL5>(m, "LcLatL5")
        .def(py::init<>()).def_readwrite("ay_target", &vdsim::LcLatL5::ay_target);
    py::class_<vdsim::LcLatL6>(m, "LcLatL6")
        .def(py::init<>()).def_readwrite("r_target", &vdsim::LcLatL6::r_target);
    py::class_<vdsim::LcLatL7>(m, "LcLatL7")
        .def(py::init<>()).def_readwrite("kappa", &vdsim::LcLatL7::kappa);
    // CmdSplit: independent lon + lat. lon/lat are std::variant fields; the
    // <stl.h> variant caster accepts any registered LcLon*/LcLat* python object.
    py::class_<vdsim::CmdSplit>(m, "CmdSplit")
        .def(py::init<>())
        .def_readwrite("lon", &vdsim::CmdSplit::lon)
        .def_readwrite("lat", &vdsim::CmdSplit::lat);

    // ControlInput is std::variant<CmdL1..CmdL8, CmdSplit>; pybind11's <stl.h>
    // variant caster converts any registered Cmd python object → ControlInput, so
    // sim.set_input(CmdL6(...)) / sim.set_input(CmdSplit(...)) both dispatch.

    // -------- IVehicleDynamics --------
    py::class_<vdsim::ShiftContext>(m, "ShiftContext")
        .def_readonly("engine_rpm",    &vdsim::ShiftContext::engine_rpm)
        .def_readonly("current_gear",  &vdsim::ShiftContext::current_gear)
        .def_readonly("vehicle_speed", &vdsim::ShiftContext::vehicle_speed)
        .def_readonly("throttle",      &vdsim::ShiftContext::throttle)
        .def_readonly("brake",         &vdsim::ShiftContext::brake)
        .def_readonly("num_gears",     &vdsim::ShiftContext::num_gears);

    // -------- User-defined subsystem modules --------
    // I/O structs passed to/from a user module's callbacks.
    py::class_<vdsim::DriverCmd>(m, "DriverCmd")
        .def(py::init<>())
        .def_readwrite("handwheel_angle", &vdsim::DriverCmd::handwheel_angle)
        .def_readwrite("throttle",        &vdsim::DriverCmd::throttle)
        .def_readwrite("brake",           &vdsim::DriverCmd::brake)
        .def_readwrite("gear",            &vdsim::DriverCmd::gear)
        .def_readwrite("handbrake",       &vdsim::DriverCmd::handbrake);
    py::class_<vdsim::SubsystemContext>(m, "SubsystemContext")
        .def_property_readonly("state",
            [](const vdsim::SubsystemContext& c) -> const vdsim::State& { return c.state; },
            py::return_value_policy::reference_internal)
        .def_property_readonly("cmd",
            [](const vdsim::SubsystemContext& c) -> const vdsim::DriverCmd& { return c.cmd; },
            py::return_value_policy::reference_internal)
        .def_readonly("dt", &vdsim::SubsystemContext::dt)
        .def_readonly("Fz", &vdsim::SubsystemContext::Fz);
    py::class_<vdsim::SteeringOutput>(m, "SteeringOutput")
        .def(py::init<>())
        .def_readwrite("roadwheel_angle", &vdsim::SteeringOutput::roadwheel_angle)
        .def_readwrite("rack_travel",     &vdsim::SteeringOutput::rack_travel);
    py::class_<vdsim::DrivetrainOutput>(m, "DrivetrainOutput")
        .def(py::init<>())
        .def_readwrite("wheel_torque", &vdsim::DrivetrainOutput::wheel_torque);
    py::class_<vdsim::CornerInput>(m, "CornerInput")
        .def(py::init<>())
        .def_readwrite("corner",        &vdsim::CornerInput::corner)
        .def_readwrite("defl",          &vdsim::CornerInput::defl)
        .def_readwrite("defl_rate",     &vdsim::CornerInput::defl_rate)
        .def_readwrite("damping_scale", &vdsim::CornerInput::damping_scale);
    py::class_<vdsim::AxleDefl>(m, "AxleDefl")
        .def(py::init<>())
        .def_readwrite("defl_left",  &vdsim::AxleDefl::defl_left)
        .def_readwrite("defl_right", &vdsim::AxleDefl::defl_right)
        .def_readwrite("rate_left",  &vdsim::AxleDefl::rate_left)
        .def_readwrite("rate_right", &vdsim::AxleDefl::rate_right);

    // Subclassable module bases. Override the listed method (begin_step/reset
    // optional) in a Python subclass, then install with model.set_*_module(obj).
    py::class_<vdsim::IBrakeSystem, PyBrakeSystem, std::shared_ptr<vdsim::IBrakeSystem>>(
            m, "BrakeModule",
            "Subclass and override wheel_torque(ctx)->[4] (per-wheel brake torque, N m). "
            "begin_step(ctx, dt) runs once per step; wheel_torque() per RK4 stage.")
        .def(py::init<>())
        .def("wheel_torque", &vdsim::IBrakeSystem::wheel_torque)
        .def("begin_step",   &vdsim::IBrakeSystem::begin_step)
        .def("reset",        &vdsim::IBrakeSystem::reset);
    py::class_<vdsim::AeroReference>(m, "AeroReference",
        "L5 static aero reference of the last reset (in-reset settle run, work order 51).")
        .def_readonly("ran",       &vdsim::AeroReference::ran)
        .def_readonly("ref_z",     &vdsim::AeroReference::ref_z, "body-origin world z [m]")
        .def_readonly("ref_pitch", &vdsim::AeroReference::ref_pitch, "pitch [rad]")
        .def_readonly("ref_roll",  &vdsim::AeroReference::ref_roll, "roll [rad]")
        .def_readonly("settled",   &vdsim::AeroReference::settled)
        .def_readonly("t_settle",  &vdsim::AeroReference::t_settle, "[s]")
        .def_readonly("unmet",     &vdsim::AeroReference::unmet);
    // Aero module (work order 51): replaces the whole built-in aero of the vehicle.
    py::class_<vdsim::AeroInput>(m, "AeroInput",
        "Input of an aero module; ride quantities relative to the static reference.")
        .def(py::init<>())
        .def_readwrite("v_air_body", &vdsim::AeroInput::v_air_body, "air-relative velocity, body [m/s]")
        .def_readwrite("slip_angle", &vdsim::AeroInput::slip_angle, "atan2(vy, vx) [rad]")
        .def_readwrite("dz_heave",   &vdsim::AeroInput::dz_heave, "body-origin heave vs static [m], + up")
        .def_readwrite("pitch",      &vdsim::AeroInput::pitch, "pitch vs static [rad], ISO + nose down")
        .def_readwrite("roll",       &vdsim::AeroInput::roll, "roll vs static [rad]")
        .def_readwrite("dh_front",   &vdsim::AeroInput::dh_front, "front-axle ride change [m]")
        .def_readwrite("dh_rear",    &vdsim::AeroInput::dh_rear, "rear-axle ride change [m]")
        .def_readwrite("rho",        &vdsim::AeroInput::rho, "air density [kg/m^3]");
    py::class_<vdsim::AeroForce>(m, "AeroForce",
        "One module force: force_body [N] in body axes (drag -x, downforce -z), point [m] "
        "in the aero.elements frame (origin on the ground below the front axle).")
        .def(py::init<>())
        .def(py::init([](std::string name, vdsim::Vec3 force_body, vdsim::Vec3 point) {
                 vdsim::AeroForce f;
                 f.name = std::move(name);
                 f.force_body = force_body;
                 f.point = point;
                 return f;
             }),
             py::arg("name"), py::arg("force_body"), py::arg("point"))
        .def_readwrite("name",       &vdsim::AeroForce::name)
        .def_readwrite("force_body", &vdsim::AeroForce::force_body)
        .def_readwrite("point",      &vdsim::AeroForce::point);
    py::class_<vdsim::IAeroModel, PyAeroModel, std::shared_ptr<vdsim::IAeroModel>>(
            m, "AeroModule",
            "Subclass and override compute(ctx, inp) -> list[AeroForce]. Replaces the "
            "built-in aero; begin_step(ctx, dt) once per step, compute() per force "
            "evaluation (pure), reset() on model reset. Install with dyn.set_aero_module().")
        .def(py::init<>())
        .def("compute",    &vdsim::IAeroModel::compute)
        .def("begin_step", &vdsim::IAeroModel::begin_step)
        .def("reset",      &vdsim::IAeroModel::reset);
    m.def("make_aero_input", &vdsim::make_aero_input, py::arg("vp"), py::arg("v_body"),
          py::arg("state"), "AeroInput from a body velocity and an AeroState (vx ignored).");
    m.def("aero_loads_from_forces", &vdsim::aero_loads_from_forces, py::arg("vp"),
          py::arg("forces"), py::arg("lateral"),
          "Axle / wheel / wrench loads of module forces (same split as compute_aero_loads).");

    // SimpleABS reference module: dyn.set_brake_module(vdsim.make_simple_abs(vp)).
    m.def("make_simple_abs",
          [](const vdsim::VehicleParams& vp, double slip_target, double slip_release) {
              return std::shared_ptr<vdsim::IBrakeSystem>(
                  std::make_shared<vdsim::SimpleABS>(vp, slip_target, slip_release));
          },
          py::arg("vp"), py::arg("slip_target") = 0.12, py::arg("slip_release") = 0.18,
          "Reference anti-lock brake module; install via dyn.set_brake_module(...).");
    py::class_<vdsim::ISteeringSystem, PySteeringSystem, std::shared_ptr<vdsim::ISteeringSystem>>(
            m, "SteeringModule",
            "Subclass and override apply(ctx)->SteeringOutput (roadwheel_angle, rack_travel).")
        .def(py::init<>())
        .def("apply",      &vdsim::ISteeringSystem::apply)
        .def("begin_step", &vdsim::ISteeringSystem::begin_step)
        .def("reset",      &vdsim::ISteeringSystem::reset);
    py::class_<vdsim::IDrivetrain, PyDrivetrain, std::shared_ptr<vdsim::IDrivetrain>>(
            m, "DrivetrainModule",
            "Subclass and override apply(ctx)->DrivetrainOutput. Optionally override "
            "engine_rpm()/current_gear() for telemetry.")
        .def(py::init<>())
        .def("apply",        &vdsim::IDrivetrain::apply)
        .def("begin_step",   &vdsim::IDrivetrain::begin_step)
        .def("reset",        &vdsim::IDrivetrain::reset)
        .def("engine_rpm",   &vdsim::IDrivetrain::engine_rpm)
        .def("current_gear", &vdsim::IDrivetrain::current_gear);
    py::class_<vdsim::ISuspension, PySuspension, std::shared_ptr<vdsim::ISuspension>>(
            m, "SuspensionModule",
            "Subclass and override force(ctx, CornerInput)->double (corner force, N). "
            "Evaluated per RK4 stage; must be memoryless (a function of the deflection).")
        .def(py::init<>())
        .def("force", &vdsim::ISuspension::force)
        .def("reset", &vdsim::ISuspension::reset);
    py::class_<vdsim::IAntiRollBar, PyAntiRollBar, std::shared_ptr<vdsim::IAntiRollBar>>(
            m, "AntiRollBarModule",
            "Subclass and override force(ctx, AxleDefl)->(left, right) wheel forces, N. "
            "Evaluated per RK4 stage; must be memoryless.")
        .def(py::init<>())
        .def("force", &vdsim::IAntiRollBar::force)
        .def("reset", &vdsim::IAntiRollBar::reset);

    py::class_<vdsim::IVehicleDynamics>(m, "IVehicleDynamics")
        .def("level", &vdsim::IVehicleDynamics::level)
        .def("models_channel", &vdsim::IVehicleDynamics::models_channel,
             py::arg("channel"),
             "True when the model computes this channel from its own state; "
             "False when State holds a placeholder 0 for it.")
        .def("initialize",
             [](vdsim::IVehicleDynamics& self, const vdsim::VehicleParams& vp,
                const vdsim::TireParams& tp, const vdsim::SolverParams& sp) {
                 self.initialize(vp, tp, sp);
             })
        .def("initialize_setup",
             [](vdsim::IVehicleDynamics& self, const vdsim::VehicleParams& vp,
                const vdsim::TireSetup& ts, const vdsim::SolverParams& sp) {
                 self.initialize(vp, ts, sp);
             })
        .def("reset", &vdsim::IVehicleDynamics::reset)
        .def("step",
             [](vdsim::IVehicleDynamics& self,
                const vdsim::CmdL4& cmd,
                const vdsim::ContactArray& contacts, double dt) {
                 self.step(vdsim::ControlInput(cmd), contacts, dt);
             })
        .def("state", &vdsim::IVehicleDynamics::state,
             py::return_value_policy::reference_internal)
        .def("tire_Fz",  &vdsim::IVehicleDynamics::tire_Fz)
        .def("tire_forces_body", &vdsim::IVehicleDynamics::tire_forces_body)
        .def("tire_forces_wheel", &vdsim::IVehicleDynamics::tire_forces_wheel)
        .def("engine_rpm",   &vdsim::IVehicleDynamics::engine_rpm)
        .def("current_gear", &vdsim::IVehicleDynamics::current_gear)
        .def("set_shift_policy", &vdsim::IVehicleDynamics::set_shift_policy,
             "Install a Python shift policy: fn(ShiftContext) -> desired gear. "
             "Returns False if this model has no gearbox.")
        .def("set_brake_module",       [](vdsim::IVehicleDynamics& d, py::object obj) {
                 if (obj.is_none()) return d.set_brake_module(nullptr);
                 auto m = hold_python_module<vdsim::IBrakeSystem>(obj);
                 const void* key = m.get();
                 vdsim::register_module_name(key, py::str(obj.get_type().attr("__name__")));
                 const bool ok = d.set_brake_module(std::move(m));
                 vdsim::forget_module_name(key);
                 return ok;
             },
             "Install a user BrakeModule (L2/L3). False if unsupported.")
        .def("set_steering_module",    [](vdsim::IVehicleDynamics& d, py::object obj) {
                 if (obj.is_none()) return d.set_steering_module(nullptr);
                 auto m = hold_python_module<vdsim::ISteeringSystem>(obj);
                 const void* key = m.get();
                 vdsim::register_module_name(key, py::str(obj.get_type().attr("__name__")));
                 const bool ok = d.set_steering_module(std::move(m));
                 vdsim::forget_module_name(key);
                 return ok;
             },
             "Install a user SteeringModule (L2/L3). False if unsupported.")
        .def("set_drivetrain_module",  [](vdsim::IVehicleDynamics& d, py::object obj) {
                 if (obj.is_none()) return d.set_drivetrain_module(nullptr);
                 auto m = hold_python_module<vdsim::IDrivetrain>(obj);
                 const void* key = m.get();
                 vdsim::register_module_name(key, py::str(obj.get_type().attr("__name__")));
                 const bool ok = d.set_drivetrain_module(std::move(m));
                 vdsim::forget_module_name(key);
                 return ok;
             },
             "Install a user DrivetrainModule (L2/L3). False if unsupported.")
        .def("set_aero_module",        [](vdsim::IVehicleDynamics& d, py::object obj) {
                 if (obj.is_none()) return d.set_aero_module(nullptr);
                 auto m = hold_python_module<vdsim::IAeroModel>(obj);
                 const void* key = m.get();
                 vdsim::register_module_name(key, py::str(obj.get_type().attr("__name__")));
                 const bool ok = d.set_aero_module(std::move(m));
                 vdsim::forget_module_name(key);
                 return ok;
             },
             "Install a user AeroModule (L2-L5; replaces the built-in aero). On L5 attach "
             "before reset() so the static-reference settle run happens. False on L1. The "
             "model keeps the Python module object alive.")
        .def("set_suspension_module",  [](vdsim::IVehicleDynamics& d, py::object obj) {
                 if (obj.is_none()) return d.set_suspension_module(nullptr);
                 auto m = hold_python_module<vdsim::ISuspension>(obj);
                 const void* key = m.get();
                 vdsim::register_module_name(key, py::str(obj.get_type().attr("__name__")));
                 const bool ok = d.set_suspension_module(std::move(m));
                 vdsim::forget_module_name(key);
                 return ok;
             },
             "Install a user SuspensionModule (L3 only). False if unsupported.")
        .def("set_antirollbar_module", [](vdsim::IVehicleDynamics& d, int axle, py::object obj) {
                 if (obj.is_none()) return d.set_antirollbar_module(axle, nullptr);
                 auto m = hold_python_module<vdsim::IAntiRollBar>(obj);
                 const void* key = m.get();
                 vdsim::register_module_name(key, py::str(obj.get_type().attr("__name__")));
                 const bool ok = d.set_antirollbar_module(axle, std::move(m));
                 vdsim::forget_module_name(key);
                 return ok;
             },
             py::arg("axle"), py::arg("module"),
             "Install a user AntiRollBarModule on axle 0=front/1=rear (L3 only).")
        .def("wheel_slip_ratio", &vdsim::IVehicleDynamics::wheel_slip_ratio)
        .def("wheel_slip_angle", &vdsim::IVehicleDynamics::wheel_slip_angle)
        .def("wheel_mu",         &vdsim::IVehicleDynamics::wheel_mu)
        .def("wheel_mu_peak",    &vdsim::IVehicleDynamics::wheel_mu_peak)
        .def("wheel_alpha_peak", &vdsim::IVehicleDynamics::wheel_alpha_peak)
        .def("wheel_kappa_peak", &vdsim::IVehicleDynamics::wheel_kappa_peak)
        .def("set_external_body_load", &vdsim::IVehicleDynamics::set_external_body_load,
             py::arg("load"),
             "Set an external body-frame wrench at the CG (0.9.1 A3; False if unsupported).")
        .def("tire",
             [](vdsim::IVehicleDynamics& d, int wheel) { return d.tire(wheel); },
             py::arg("wheel") = 0,
             py::return_value_policy::reference_internal,
             "Live ITireModel for wheel FL0..RR3 (valid while dynamics lives).")
        .def("wheel_overturning_moment", &vdsim::IVehicleDynamics::wheel_overturning_moment)
        .def("roll_angle_qs",  &vdsim::IVehicleDynamics::roll_angle_qs)
        .def("pitch_angle_qs", &vdsim::IVehicleDynamics::pitch_angle_qs)
        .def("ax_body_est",    &vdsim::IVehicleDynamics::ax_body_est)
        .def("ay_body_est",    &vdsim::IVehicleDynamics::ay_body_est)
        .def("set_camber_per_wheel",
             &vdsim::IVehicleDynamics::set_camber_per_wheel);

    // No-arg overloads (disambiguated from the tire-injecting overloads).
    using DynFactory = std::unique_ptr<vdsim::IVehicleDynamics> (*)();
    m.def("create_bicycle",      static_cast<DynFactory>(&vdsim::create_bicycle));
    m.def("create_seven_dof",    static_cast<DynFactory>(&vdsim::create_seven_dof));
    m.def("create_fourteen_dof", static_cast<DynFactory>(&vdsim::create_fourteen_dof));
    m.def("create_fourteen_dof_kinematic",
          static_cast<DynFactory>(&vdsim::create_fourteen_dof_kinematic));
    m.def("create_stunt_dof",    static_cast<DynFactory>(&vdsim::create_stunt_dof));
    m.def("create_dynamics_for_level", &vdsim::create_dynamics_for_level,
          py::arg("level"),
          "Model for a ladder id (K, L0, L1..L5); ValueError for any other string.");
    // Opaque holder so create_*_ground can return providers to Python and be
    // handed to make_sim_session_ground (ownership transfers on that call).
    py::class_<vdsim::IContactProvider>(m, "ContactProvider");
    m.def("create_flat_ground",  &vdsim::create_flat_ground,
          py::arg("z") = 0.0, py::arg("mu") = 1.0);
    m.def("create_split_mu_ground", &vdsim::create_split_mu_ground,
          py::arg("z") = 0.0, py::arg("mu_left") = 1.0, py::arg("mu_right") = 0.5,
          py::arg("boundary_y") = 0.0);
    m.def("create_friction_patch_ground",
          [](double z, double base_mu,
             std::vector<std::tuple<double, double, double>> patches) {
              return vdsim::create_friction_patch_ground(z, base_mu, patches);
          },
          py::arg("z") = 0.0, py::arg("base_mu") = 1.0,
          py::arg("patches") = std::vector<std::tuple<double, double, double>>{});
    py::class_<vdsim::PolygonMuPatch>(m, "PolygonMuPatch")
        .def(py::init<>())
        .def_readwrite("polygon", &vdsim::PolygonMuPatch::polygon)
        .def_readwrite("mu", &vdsim::PolygonMuPatch::mu);
    m.def("create_polygon_friction_ground",
          [](double z, double base_mu,
             std::vector<vdsim::PolygonMuPatch> patches,
             double blend_distance) {
              return vdsim::create_polygon_friction_ground(
                  z, base_mu, patches, blend_distance);
          },
          py::arg("z") = 0.0, py::arg("base_mu") = 1.0,
          py::arg("patches") = std::vector<vdsim::PolygonMuPatch>{},
          py::arg("blend_distance") = 1.0);
    m.def("create_inclined_ground", &vdsim::create_inclined_ground,
          py::arg("z0") = 0.0, py::arg("grade") = 0.0, py::arg("bank") = 0.0,
          py::arg("mu") = 1.0);
    m.def("create_rough_ground", &vdsim::create_rough_ground,
          py::arg("z") = 0.0, py::arg("mu") = 1.0, py::arg("amp") = 0.01,
          py::arg("wavelength") = 4.0);
    m.def("create_iso8608_ground", &vdsim::create_iso8608_ground,
          py::arg("z") = 0.0, py::arg("mu") = 1.0, py::arg("road_class") = 2,
          py::arg("seed") = 1u);
    m.def("create_psd_ground", &vdsim::create_psd_ground,
          py::arg("z") = 0.0, py::arg("mu") = 1.0, py::arg("gd_n0") = 256e-6,
          py::arg("waviness") = 2.0, py::arg("n_break") = 0.0,
          py::arg("waviness_high") = 2.0, py::arg("n_min") = 0.011,
          py::arg("n_max") = 4.0, py::arg("seed") = 1u);
    m.def("create_psd_ground_table", &vdsim::create_psd_ground_table,
          py::arg("z") = 0.0, py::arg("mu") = 1.0, py::arg("n") = std::vector<double>{},
          py::arg("gd") = std::vector<double>{}, py::arg("n_min") = 0.011,
          py::arg("n_max") = 10.0, py::arg("seed") = 1u);

    // Dynamics driven by a full Magic Formula tire loaded from a .tir file.
    // Keep .tir files (which may hold confidential measured data) out of the repo.
    m.def("create_bicycle_from_tir", [](const std::string& tir) {
        return vdsim::create_bicycle(vdsim::create_magic_formula_tire_from_tir(tir));
    }, py::arg("tir_path"));
    m.def("create_seven_dof_from_tir", [](const std::string& tir) {
        return vdsim::create_seven_dof(vdsim::create_magic_formula_tire_from_tir(tir));
    }, py::arg("tir_path"));
    m.def("create_fourteen_dof_from_tir", [](const std::string& tir) {
        return vdsim::create_fourteen_dof(vdsim::create_magic_formula_tire_from_tir(tir));
    }, py::arg("tir_path"));

    // -------- LongAxController / LongVxController / PurePursuit --------
    py::class_<vdsim::LongAxController::Gains>(m, "LongAxGains")
        .def(py::init<>())
        .def_readwrite("kp", &vdsim::LongAxController::Gains::kp)
        .def_readwrite("ki", &vdsim::LongAxController::Gains::ki)
        .def_readwrite("kd", &vdsim::LongAxController::Gains::kd)
        .def_readwrite("kff", &vdsim::LongAxController::Gains::kff)
        .def_readwrite("i_max", &vdsim::LongAxController::Gains::i_max);

    py::class_<vdsim::LongAxController>(m, "LongAxController")
        .def(py::init<>())
        .def("initialize", &vdsim::LongAxController::initialize)
        .def("reset",      &vdsim::LongAxController::reset)
        .def("update",     &vdsim::LongAxController::update);

    py::class_<vdsim::LongVxController::Gains>(m, "LongVxGains")
        .def(py::init<>())
        .def_readwrite("kp", &vdsim::LongVxController::Gains::kp)
        .def_readwrite("ki", &vdsim::LongVxController::Gains::ki)
        .def_readwrite("i_max", &vdsim::LongVxController::Gains::i_max)
        .def_readwrite("ax_clamp", &vdsim::LongVxController::Gains::ax_clamp);

    py::class_<vdsim::CascadeGains>(m, "CascadeGains",
        "Gains of the L5-L8 cascade: vx (LongVxGains), ax (LongAxGains), "
        "pp_lookahead_min [m], pp_lookahead_k [s], yaw_kp, yaw_ki. Defaults "
        "equal the previously hard-coded values.")
        .def(py::init<>())
        .def_readwrite("vx", &vdsim::CascadeGains::vx)
        .def_readwrite("ax", &vdsim::CascadeGains::ax)
        .def_readwrite("pp_lookahead_min", &vdsim::CascadeGains::pp_lookahead_min)
        .def_readwrite("pp_lookahead_k",   &vdsim::CascadeGains::pp_lookahead_k)
        .def_readwrite("yaw_kp", &vdsim::CascadeGains::yaw_kp)
        .def_readwrite("yaw_ki", &vdsim::CascadeGains::yaw_ki);

    py::class_<vdsim::LongVxController>(m, "LongVxController")
        .def(py::init<>())
        .def("initialize", &vdsim::LongVxController::initialize)
        .def("reset",      &vdsim::LongVxController::reset)
        .def("update",     &vdsim::LongVxController::update);

    // -------- Actuator dynamics + sensor delay --------
    py::class_<vdsim::ChannelActuator>(m, "ChannelActuator")
        .def(py::init<>())
        .def_readwrite("dead_time_s", &vdsim::ChannelActuator::dead_time_s)
        .def_readwrite("tau_s",       &vdsim::ChannelActuator::tau_s)
        .def_readwrite("rate_limit",  &vdsim::ChannelActuator::rate_limit)
        .def_readwrite("dead_zone",   &vdsim::ChannelActuator::dead_zone)
        .def_readwrite("out_min",     &vdsim::ChannelActuator::out_min)
        .def_readwrite("out_max",     &vdsim::ChannelActuator::out_max)
        .def_readwrite("backlash",    &vdsim::ChannelActuator::backlash)
        .def_property("user", &channel_user_get, &channel_user_set,
             "Optional user stage: any object with step(u, dt) -> float (and "
             "optionally reset(), get_state(), set_state()). Applied to the "
             "output of the built-in chain; deep-copied per session.");
    py::class_<vdsim::LuGreParams>(m, "LuGreParams")
        .def(py::init<>())
        .def_readwrite("enabled", &vdsim::LuGreParams::enabled)
        .def_readwrite("sigma0",  &vdsim::LuGreParams::sigma0)
        .def_readwrite("sigma1",  &vdsim::LuGreParams::sigma1)
        .def_readwrite("sigma2",  &vdsim::LuGreParams::sigma2)
        .def_readwrite("Tc",      &vdsim::LuGreParams::Tc)
        .def_readwrite("Ts",      &vdsim::LuGreParams::Ts)
        .def_readwrite("ws",      &vdsim::LuGreParams::ws);
    py::class_<vdsim::SteerActuator>(m, "SteerActuator")
        .def(py::init<>())
        .def_readwrite("ch",       &vdsim::SteerActuator::ch)
        .def_readwrite("friction", &vdsim::SteerActuator::friction)
        .def_readwrite("inertia",  &vdsim::SteerActuator::inertia)
        .def_readwrite("servo_kp", &vdsim::SteerActuator::servo_kp)
        .def_readwrite("servo_kd", &vdsim::SteerActuator::servo_kd);
    py::class_<vdsim::BrakeActuator>(m, "BrakeActuator")
        .def(py::init<>())
        .def_readwrite("ch",              &vdsim::BrakeActuator::ch)
        .def_readwrite("thermal_enabled", &vdsim::BrakeActuator::thermal_enabled)
        .def_readwrite("heat_coeff",      &vdsim::BrakeActuator::heat_coeff)
        .def_readwrite("cool_coeff",      &vdsim::BrakeActuator::cool_coeff)
        .def_readwrite("T_ambient",       &vdsim::BrakeActuator::T_ambient)
        .def_readwrite("mu_T_temp",       &vdsim::BrakeActuator::mu_T_temp)
        .def_readwrite("mu_T_scale",      &vdsim::BrakeActuator::mu_T_scale);
    py::class_<vdsim::ActuatorParams>(m, "ActuatorParams")
        .def(py::init<>())
        .def_readwrite("steer",    &vdsim::ActuatorParams::steer)
        .def_readwrite("throttle", &vdsim::ActuatorParams::throttle)
        .def_readwrite("brake",    &vdsim::ActuatorParams::brake);

    // -------- Sensor models --------
    py::class_<vdsim::SensorNoise>(m, "SensorNoise")
        .def(py::init<>())
        .def_readwrite("noise_std", &vdsim::SensorNoise::noise_std)
        .def_readwrite("bias",      &vdsim::SensorNoise::bias)
        .def_readwrite("bias_rw",   &vdsim::SensorNoise::bias_rw)
        .def_readwrite("lag_tau_s", &vdsim::SensorNoise::lag_tau_s);
    py::class_<vdsim::SensorParams>(m, "SensorParams")
        .def(py::init<>())
        .def_readwrite("enabled",     &vdsim::SensorParams::enabled)
        .def_readwrite("seed",        &vdsim::SensorParams::seed)
        .def_readwrite("imu_accel",   &vdsim::SensorParams::imu_accel)
        .def_readwrite("imu_gyro",    &vdsim::SensorParams::imu_gyro)
        .def_readwrite("wheel_speed", &vdsim::SensorParams::wheel_speed)
        .def_readwrite("steer",       &vdsim::SensorParams::steer)
        .def_readwrite("gnss_pos",    &vdsim::SensorParams::gnss_pos)
        .def_readwrite("gnss_vel",    &vdsim::SensorParams::gnss_vel)
        .def_static("from_yaml", &vdsim::SensorParams::from_yaml, py::arg("path"))
        .def("to_yaml", &vdsim::SensorParams::to_yaml, py::arg("path"));
    py::class_<vdsim::SensorMeas>(m, "SensorMeas")
        .def(py::init<>())
        .def_readonly("ax", &vdsim::SensorMeas::ax)
        .def_readonly("ay", &vdsim::SensorMeas::ay)
        .def_readonly("az", &vdsim::SensorMeas::az)
        .def_readonly("wx", &vdsim::SensorMeas::wx)
        .def_readonly("wy", &vdsim::SensorMeas::wy)
        .def_readonly("wz", &vdsim::SensorMeas::wz)
        .def_readonly("wheel_speed", &vdsim::SensorMeas::wheel_speed)
        .def_readonly("steer",   &vdsim::SensorMeas::steer)
        .def_readonly("gnss_x",  &vdsim::SensorMeas::gnss_x)
        .def_readonly("gnss_y",  &vdsim::SensorMeas::gnss_y)
        .def_readonly("gnss_vx", &vdsim::SensorMeas::gnss_vx)
        .def_readonly("gnss_vy", &vdsim::SensorMeas::gnss_vy);

    // Step response of one actuator channel: applies a step command and returns
    // {t, cmd, out} so a GUI can plot the realized vs commanded signal.
    m.def("actuator_step_response",
          [](const vdsim::ActuatorParams& p, const std::string& channel,
             double amplitude, double dt, double duration, double speed_mps,
             double pre_s) {
              vdsim::ActuatorModel act;
              act.initialize(p, dt);
              act.reset();
              // Hold zero for pre_s before the step (t<0) so the step edge and
              // the dead-time delay are visible on the plot.
              const int n_pre = std::max(0, static_cast<int>(pre_s / dt));
              const int n     = std::max(1, static_cast<int>(duration / dt));
              std::vector<double> t, cmd, out;
              t.reserve(n_pre + n); cmd.reserve(n_pre + n); out.reserve(n_pre + n);
              for (int i = -n_pre; i < n; ++i) {
                  const double u = (i < 0) ? 0.0 : amplitude;
                  vdsim::CmdL4 d{};
                  if (channel == "steer")         d.steer_angle_wheel = u;
                  else if (channel == "throttle") d.throttle          = u;
                  else                            d.brake             = u;
                  const vdsim::CmdL4 r = act.apply(d, speed_mps, dt);
                  const double o = (channel == "steer") ? r.steer_angle_wheel
                                 : (channel == "throttle") ? r.throttle : r.brake;
                  t.push_back(i * dt); cmd.push_back(u); out.push_back(o);
              }
              py::dict res;
              res["t"] = t; res["cmd"] = cmd; res["out"] = out;
              return res;
          },
          py::arg("params"), py::arg("channel"), py::arg("amplitude") = 1.0,
          py::arg("dt") = 0.002, py::arg("duration") = 1.0,
          py::arg("speed_mps") = 15.0, py::arg("pre_s") = 0.06);

    // -------- SimSession kernel (Phase 1: web backend access) --------
    py::class_<vdsim::SimOutput>(m, "SimOutput")
        .def_readonly("state",         &vdsim::SimOutput::state)
        .def_readonly("measured",      &vdsim::SimOutput::measured)
        .def_readonly("sim_time",      &vdsim::SimOutput::sim_time)
        .def_readonly("ax",            &vdsim::SimOutput::ax)
        .def_readonly("ay",            &vdsim::SimOutput::ay)
        .def_readonly("az",            &vdsim::SimOutput::az)
        .def_readonly("heave_z",       &vdsim::SimOutput::heave_z)
        .def_readonly("contacts",      &vdsim::SimOutput::contacts)
        .def_readonly("roll",          &vdsim::SimOutput::roll)
        .def_readonly("pitch",         &vdsim::SimOutput::pitch)
        .def_readonly("Fz",            &vdsim::SimOutput::Fz)
        .def_readonly("tire_forces",       &vdsim::SimOutput::tire_forces)
        .def_readonly("tire_forces_wheel", &vdsim::SimOutput::tire_forces_wheel)
        .def_readonly("slip_ratio",        &vdsim::SimOutput::slip_ratio)
        .def_readonly("slip_angle",        &vdsim::SimOutput::slip_angle)
        .def_readonly("wheel_mu",          &vdsim::SimOutput::wheel_mu)
        .def_readonly("wheel_mu_peak",     &vdsim::SimOutput::wheel_mu_peak)
        .def_readonly("wheel_alpha_peak",  &vdsim::SimOutput::wheel_alpha_peak)
        .def_readonly("wheel_kappa_peak",  &vdsim::SimOutput::wheel_kappa_peak)
        .def_readonly("steer_applied",     &vdsim::SimOutput::steer_applied)
        .def_readonly("throttle_applied",  &vdsim::SimOutput::throttle_applied)
        .def_readonly("brake_applied",     &vdsim::SimOutput::brake_applied)
        .def_readonly("rack_torque",   &vdsim::SimOutput::rack_torque)
        .def_readonly("sensors",       &vdsim::SimOutput::sensors)
        .def_readonly("wheel_camber",    &vdsim::SimOutput::wheel_camber)
        .def_readonly("wheel_toe",       &vdsim::SimOutput::wheel_toe)
        .def_readonly("wheel_kin_valid", &vdsim::SimOutput::wheel_kin_valid)
        .def_property_readonly("hardpoints",
             [](const vdsim::SimOutput& o) { return hardpoints_to_py(o.hardpoints); },
             "Per-wheel hardpoints [m], vehicle design frame: 4 lists of (x, y, z)");

    // -------- R5: runtime domain randomization --------
    py::class_<vdsim::DomainRandomization>(m, "DomainRandomization")
        .def(py::init<>())
        .def_readwrite("mass_scale",           &vdsim::DomainRandomization::mass_scale)
        .def_readwrite("mu_scale",             &vdsim::DomainRandomization::mu_scale)
        .def_readwrite("tire_stiffness_scale", &vdsim::DomainRandomization::tire_stiffness_scale)
        .def_readwrite("tire_mu_scale",        &vdsim::DomainRandomization::tire_mu_scale)
        .def_readwrite("sensor_delay_s",       &vdsim::DomainRandomization::sensor_delay_s)
        .def_readwrite("steer_delay_scale",    &vdsim::DomainRandomization::steer_delay_scale)
        .def_readwrite("steer_tau_scale",      &vdsim::DomainRandomization::steer_tau_scale)
        .def_readwrite("rate_limit_scale",     &vdsim::DomainRandomization::rate_limit_scale)
        .def_readwrite("brake_deadzone_add",   &vdsim::DomainRandomization::brake_deadzone_add);

    // -------- R8: session snapshot / restore --------
    py::class_<vdsim::SessionSnapshot>(m, "SessionSnapshot")
        .def(py::init<>())
        .def("__len__", &vdsim::SessionSnapshot::size)
        .def_readwrite("data", &vdsim::SessionSnapshot::d,
             "Flat numeric blob (opaque; the layout is an implementation detail).")
        .def_readwrite("rng", &vdsim::SessionSnapshot::rng,
             "Sensor RNG stream, text form.")
        .def(py::pickle(
            [](const vdsim::SessionSnapshot& s) {
                return py::make_tuple(s.d, s.rng);
            },
            [](py::tuple t) {
                if (t.size() != 2) throw std::runtime_error("bad SessionSnapshot");
                vdsim::SessionSnapshot s;
                s.d = t[0].cast<std::vector<double>>();
                s.rng = t[1].cast<std::string>();
                return s;
            }));

    py::class_<vdsim::ExternalBodyLoad>(m, "ExternalBodyLoad")
        .def(py::init<>())
        .def_readwrite("force",  &vdsim::ExternalBodyLoad::force,
             "Body-frame force [N] (ISO 8855: x forward, y left, z up).")
        .def_readwrite("moment", &vdsim::ExternalBodyLoad::moment,
             "Body-frame moment about the CG [N m].");

    m.def("state_field_names", &vdsim::snap::state_field_names,
          py::return_value_policy::copy,
          "Field names of the State block in SessionSnapshot put_state() order (0.9.1 A5).");

    py::class_<vdsim::ResetOptions>(m, "ResetOptions")
        .def(py::init<>())
        .def_readwrite("has_steer0", &vdsim::ResetOptions::has_steer0)
        .def_readwrite("steer0",     &vdsim::ResetOptions::steer0);

    py::class_<vdsim::SimSession>(m, "SimSession")
        .def("reset",          py::overload_cast<const vdsim::State&>(&vdsim::SimSession::reset))
        .def("reset",          py::overload_cast<const vdsim::State&, const vdsim::ResetOptions&>(
                                     &vdsim::SimSession::reset),
             py::arg("state"), py::arg("options"))
        // set_input / output only touch the session mutex, so they drop the
        // GIL: a Python controller thread waiting on a RealTimeRunner tick
        // does not block other Python threads.
        .def("set_input",
             static_cast<void (vdsim::SimSession::*)(const vdsim::CmdL4&)>(
                 &vdsim::SimSession::set_input),
             py::call_guard<py::gil_scoped_release>())
        .def("set_input",
             static_cast<void (vdsim::SimSession::*)(const vdsim::ControlInput&)>(
                 &vdsim::SimSession::set_input),
             py::call_guard<py::gil_scoped_release>())
        .def("tick",           &vdsim::SimSession::tick)
        .def("snapshot", &vdsim::SimSession::snapshot,
             "Capture state + actuator + delay line + sensor + tire transients (R8).")
        .def("restore",  &vdsim::SimSession::restore, py::arg("snapshot"))
        .def("settle_on_ground",
             [](vdsim::SimSession& s, vdsim::State st) {
                 s.settle_on_ground(st);
                 return st;
             }, py::arg("state"),
             "Return the spawn pose dropped onto this session's ground (R7).")
        .def("aero_reference", &vdsim::SimSession::aero_reference,
             "L5 static aero reference of the last reset (settle run, work order 51).")
        .def("set_external_load",
             [](vdsim::SimSession& s,
                const std::optional<vdsim::Vec3>& force,
                const std::optional<vdsim::Vec3>& moment,
                const std::optional<vdsim::Vec3>& point,
                double ramp_s) {
                 s.set_external_load(
                     force.value_or(vdsim::Vec3::Zero()),
                     moment.value_or(vdsim::Vec3::Zero()),
                     point.value_or(vdsim::Vec3::Zero()),
                     ramp_s);
             },
             py::arg("force") = py::none(),
             py::arg("moment") = py::none(),
             py::arg("point") = py::none(),
             py::arg("ramp_s") = 0.0,
             "Apply an external body-frame wrench (force [N], moment [N m]) at CG-relative "
             "point [m] with optional linear ramp_s [s] (0.9.1 A3). Raises ValueError on "
             "unsupported models or out-of-plane components on L1/L2 (H3).")
        .def("clear_external_load", &vdsim::SimSession::clear_external_load,
             py::arg("ramp_s") = 0.0,
             "Clear the external body load to zero over ramp_s [s] (0.9.1 A3).")
        .def("state_dict",
             [](const vdsim::SimSession& s) {
                 const auto snap = s.snapshot();
                 const auto& names = vdsim::snap::state_field_names();
                 if (snap.d.size() < 2 + names.size())
                     throw std::runtime_error("SessionSnapshot: truncated state block");
                 auto slot = [&](const std::string& key) -> double {
                     for (std::size_t i = 0; i < names.size(); ++i)
                         if (names[i] == key) return snap.d[2 + i];
                     throw std::runtime_error("missing state field: " + key);
                 };
                 const vdsim::Quat q(slot("qw"), slot("qx"), slot("qy"), slot("qz"));
                 const vdsim::Euler e = vdsim::euler_from_quat(q);
                 py::dict out;
                 for (const char* k : {"X", "Y", "Z", "vx", "vy", "vz",
                                       "p", "q", "r", "rack_travel", "rack_velocity"}) {
                     out[py::str(k)] = slot(k);
                 }
                 out["roll"]  = e.roll;
                 out["pitch"] = e.pitch;
                 out["psi"]   = e.yaw;
                 static const char* kWheels[4] = {"FL", "FR", "RL", "RR"};
                 for (const char* grp : {"wheel_spin", "susp_compression", "susp_velocity"}) {
                     py::list lst;
                     for (int i = 0; i < 4; ++i)
                         lst.append(slot(std::string(grp) + "_" + kWheels[i]));
                     out[py::str(grp)] = std::move(lst);
                 }
                 for (const char* grp : {"unsprung_pos", "unsprung_vel"}) {
                     py::list outer;
                     for (int i = 0; i < 4; ++i) {
                         py::list v;
                         v.append(slot(std::string(grp) + "_" + kWheels[i] + "_x"));
                         v.append(slot(std::string(grp) + "_" + kWheels[i] + "_y"));
                         v.append(slot(std::string(grp) + "_" + kWheels[i] + "_z"));
                         outer.append(std::move(v));
                     }
                     out[py::str(grp)] = std::move(outer);
                 }
                 return out;
             },
             "Return the true State as a named dict (0.9.1 A5; unsprung_* are read-only).")
        .def("set_state_fields",
             [](vdsim::SimSession& s, const py::dict& fields) {
                 const auto& names = vdsim::snap::state_field_names();
                 std::unordered_map<std::string, std::size_t> idx;
                 idx.reserve(names.size());
                 for (std::size_t i = 0; i < names.size(); ++i) idx[names[i]] = i;

                 static const std::unordered_set<std::string> kScalars = {
                     "X", "Y", "Z", "vx", "vy", "vz", "p", "q", "r",
                     "rack_travel", "rack_velocity"
                 };
                 static const std::unordered_set<std::string> kLists = {
                     "wheel_spin", "susp_compression", "susp_velocity"
                 };
                 static const std::unordered_set<std::string> kAngles = {
                     "roll", "pitch", "psi"
                 };
                 static const char* kWheels[4] = {"FL", "FR", "RL", "RR"};

                 // Validate all keys and values before mutating the session.
                 std::vector<std::pair<std::size_t, double>> scalar_writes;
                 bool has_roll = false, has_pitch = false, has_psi = false;
                 double roll_v = 0.0, pitch_v = 0.0, psi_v = 0.0;
                 for (auto item : fields) {
                     const std::string key = py::cast<std::string>(item.first);
                     if (kScalars.count(key)) {
                         const double v = py::cast<double>(item.second);
                         if (!std::isfinite(v))
                             throw std::invalid_argument("set_state_fields: non-finite value for " + key);
                         scalar_writes.emplace_back(2 + idx.at(key), v);
                     } else if (kLists.count(key)) {
                         const auto vec = py::cast<std::vector<double>>(item.second);
                         if (vec.size() != 4)
                             throw std::invalid_argument("set_state_fields: " + key + " must have length 4");
                         for (int i = 0; i < 4; ++i) {
                             if (!std::isfinite(vec[i]))
                                 throw std::invalid_argument("set_state_fields: non-finite value in " + key);
                             scalar_writes.emplace_back(
                                 2 + idx.at(key + "_" + kWheels[i]), vec[i]);
                         }
                     } else if (kAngles.count(key)) {
                         const double v = py::cast<double>(item.second);
                         if (!std::isfinite(v))
                             throw std::invalid_argument("set_state_fields: non-finite angle for " + key);
                         if (key == "roll")       { has_roll = true;  roll_v = v; }
                         else if (key == "pitch") { has_pitch = true; pitch_v = v; }
                         else                     { has_psi = true;   psi_v = v; }
                     } else {
                         throw py::key_error("unknown or read-only state field: " + key);
                     }
                 }

                 auto snap = s.snapshot();
                 if (snap.d.size() < 2 + names.size())
                     throw std::runtime_error("SessionSnapshot: truncated state block");
                 for (const auto& kv : scalar_writes)
                     snap.d[kv.first] = kv.second;
                 if (has_roll || has_pitch || has_psi) {
                     const std::size_t iqw = 2 + idx.at("qw");
                     const std::size_t iqx = 2 + idx.at("qx");
                     const std::size_t iqy = 2 + idx.at("qy");
                     const std::size_t iqz = 2 + idx.at("qz");
                     vdsim::Euler e = vdsim::euler_from_quat(
                         vdsim::Quat(snap.d[iqw], snap.d[iqx], snap.d[iqy], snap.d[iqz]));
                     if (has_roll)  e.roll  = roll_v;
                     if (has_pitch) e.pitch = pitch_v;
                     if (has_psi)   e.yaw   = psi_v;
                     const vdsim::Quat q = vdsim::quat_from_euler(e);
                     snap.d[iqw] = q.w();
                     snap.d[iqx] = q.x();
                     snap.d[iqy] = q.y();
                     snap.d[iqz] = q.z();
                 }
                 s.restore(snap);
             },
             py::arg("fields"),
             "Partially update named State fields while preserving actuator and tire transients "
             "(0.9.1 A5). Angles (roll/pitch/psi) update the quaternion while keeping the other "
             "two angles. Raises KeyError on unknown or read-only fields without modifying state.")
        .def("reset_settled", &vdsim::SimSession::reset_settled, py::arg("state"),
             "settle_on_ground() then reset(); returns the settled state.")
        .def("set_seed", &vdsim::SimSession::set_seed, py::arg("seed"),
             "Arm this session's noise stream; re-applied at every reset().")
        .def("set_randomization", &vdsim::SimSession::set_randomization,
             py::arg("spec"),
             "Latch a DomainRandomization; applied at the next reset().")
        .def("randomization",  &vdsim::SimSession::randomization)
        .def("set_actuator", &vdsim::SimSession::set_actuator, py::arg("actuator"),
             "Swap ActuatorParams on a live session, keeping actuator memory "
             "(delay rings, lag, LuGre, brake temperature). Takes effect on the "
             "next tick(); the next reset() returns to the as-built params.")
        .def("actuator", &vdsim::SimSession::actuator,
             "The ActuatorParams currently in force on this session.")
        .def("set_cascade_gains", &vdsim::SimSession::set_cascade_gains, py::arg("gains"),
             "Retune the L5-L8 cascade on a live session, keeping integrators. "
             "Persists across reset(). ValueError on negative/non-finite gains. "
             "No effect on a direct-control session (it never runs the cascade).")
        .def("cascade_gains", &vdsim::SimSession::cascade_gains,
             "The CascadeGains currently in force on this session.")
        .def("state",          &vdsim::SimSession::state)
        .def("measured_state", &vdsim::SimSession::measured_state)
        .def("output",         &vdsim::SimSession::output,
             py::call_guard<py::gil_scoped_release>())
        .def("sim_time",       &vdsim::SimSession::sim_time)
        .def("dynamics",       &vdsim::SimSession::dynamics,
             py::return_value_policy::reference_internal,
             "Access the plant to install subsystem modules (e.g. set_brake_module).");

    // -------- RealTimeRunner: wall-clock pacing on a C++ thread --------
    // The loop never calls into Python; start/stop release the GIL so the
    // caller's other Python threads (e.g. a controller) keep running.
    py::class_<vdsim::RealTimeRunner::Config>(m, "RealTimeRunnerConfig")
        .def(py::init<>())
        .def_readwrite("dt",            &vdsim::RealTimeRunner::Config::dt)
        .def_readwrite("cmd_timeout_s", &vdsim::RealTimeRunner::Config::cmd_timeout_s)
        .def_readwrite("failsafe",      &vdsim::RealTimeRunner::Config::failsafe)
        .def_readwrite("max_ticks",     &vdsim::RealTimeRunner::Config::max_ticks)
        .def_readwrite("cpu",           &vdsim::RealTimeRunner::Config::cpu);

    py::class_<vdsim::RealTimeRunner::Stats>(m, "RealTimeRunnerStats")
        .def_readonly("ticks",            &vdsim::RealTimeRunner::Stats::ticks)
        .def_readonly("late_ticks",       &vdsim::RealTimeRunner::Stats::late_ticks)
        .def_readonly("failsafe_latches", &vdsim::RealTimeRunner::Stats::failsafe_latches)
        .def_readonly("max_lag_s",        &vdsim::RealTimeRunner::Stats::max_lag_s)
        .def_readonly("wall_elapsed_s",   &vdsim::RealTimeRunner::Stats::wall_elapsed_s)
        .def_readonly("sim_elapsed_s",    &vdsim::RealTimeRunner::Stats::sim_elapsed_s)
        .def_readonly("finished",         &vdsim::RealTimeRunner::Stats::finished)
        .def_readonly("affinity_applied", &vdsim::RealTimeRunner::Stats::affinity_applied)
        .def_readonly("error",            &vdsim::RealTimeRunner::Stats::error);

    py::class_<vdsim::RealTimeRunner>(m, "RealTimeRunner")
        .def(py::init<vdsim::SimSession&, const vdsim::RealTimeRunner::Config&>(),
             py::arg("session"), py::arg("config"),
             py::keep_alive<1, 2>(),
             "Pace session.tick(config.dt) to the wall clock on a C++ thread.")
        .def("start",    &vdsim::RealTimeRunner::start,
             py::call_guard<py::gil_scoped_release>())
        .def("stop",     &vdsim::RealTimeRunner::stop,
             py::call_guard<py::gil_scoped_release>(),
             "Ask the loop to exit and join the thread.")
        .def("running",  &vdsim::RealTimeRunner::running)
        .def("finished", &vdsim::RealTimeRunner::finished,
             "True once the loop exited by itself (max_ticks or an error).")
        .def("ticks",    &vdsim::RealTimeRunner::ticks)
        .def("stats",    &vdsim::RealTimeRunner::stats,
             py::call_guard<py::gil_scoped_release>());

    // The session factories take a TireSetup (per-axle or per-wheel tyres, work order
    // 52); a TireParams converts to TireSetup(tp), the same session as before.
    py::implicitly_convertible<vdsim::TireParams, vdsim::TireSetup>();

    // Factory: build a SimSession (flat ground) from level + params.
    m.def("make_sim_session",
          [](const vdsim::VehicleParams& vp, const vdsim::TireSetup& tp,
             const std::string& level, double sensor_delay_s, double mu,
             double nominal_dt, const vdsim::ActuatorParams& actuator,
             const vdsim::SolverParams& solver, const vdsim::SensorParams& sensors,
             double mu_right, double mu_boundary_y, double grade, double bank,
             double rough_amp, double rough_wavelength, int iso_class) {
              return build_ground_session(
                  vp, tp, level, sensor_delay_s, mu, nominal_dt, actuator,
                  solver, sensors, mu_right, mu_boundary_y, grade, bank,
                  rough_amp, rough_wavelength, iso_class);
          },
          py::arg("vehicle"), py::arg("tire"), py::arg("level") = "L2",
          py::arg("sensor_delay_s") = 0.0, py::arg("mu") = 1.0,
          py::arg("nominal_dt") = 0.005,
          py::arg("actuator") = vdsim::ActuatorParams{},
          py::arg("solver") = vdsim::SolverParams{},
          py::arg("sensors") = vdsim::SensorParams{},
          py::arg("mu_right") = -1.0, py::arg("mu_boundary_y") = 0.0,
          py::arg("grade") = 0.0, py::arg("bank") = 0.0,
          py::arg("rough_amp") = 0.0, py::arg("rough_wavelength") = 4.0,
          py::arg("iso_class") = -1);

    // -------- R3/R4: termination spec + observation layout --------
    py::class_<vdsim::TermSpec>(m, "TermSpec")
        .def(py::init<>())
        .def_readwrite("lane_y",       &vdsim::TermSpec::lane_y)
        .def_readwrite("max_lateral",  &vdsim::TermSpec::max_lateral)
        .def_readwrite("max_roll",     &vdsim::TermSpec::max_roll)
        .def_readwrite("max_beta",     &vdsim::TermSpec::max_beta)
        .def_readwrite("max_yaw_rate", &vdsim::TermSpec::max_yaw_rate)
        .def_readwrite("time_limit_s", &vdsim::TermSpec::time_limit_s)
        .def_readwrite("min_speed",    &vdsim::TermSpec::min_speed)
        .def_readwrite("check_nan",    &vdsim::TermSpec::check_nan);

    m.attr("TERM_NONE")       = (int)vdsim::TERM_NONE;
    m.attr("TERM_OFF_TRACK")  = (int)vdsim::TERM_OFF_TRACK;
    m.attr("TERM_ROLLOVER")   = (int)vdsim::TERM_ROLLOVER;
    m.attr("TERM_SPIN_OUT")   = (int)vdsim::TERM_SPIN_OUT;
    m.attr("TERM_NAN_STATE")  = (int)vdsim::TERM_NAN_STATE;
    m.attr("TERM_TIME_LIMIT") = (int)vdsim::TERM_TIME_LIMIT;
    m.attr("TERM_STALL")      = (int)vdsim::TERM_STALL;

    m.def("obs_field_names", &vdsim::obs_field_names,
          "Observation field names accepted by VecSession.set_obs_fields().\n"
          "'az' is the body vertical acceleration [m/s^2] (SimOutput.az): gravity\n"
          "excluded (0 at rest), not an accelerometer's specific force; 0 on the\n"
          "planar levels K, L0, L1, L2.");

    // -------- VecSession: N independent sessions, one worker pool (RL) --------
    py::class_<vdsim::VecSession>(m, "VecSession")
        .def("__len__", &vdsim::VecSession::size)
        .def_property_readonly("num_envs", &vdsim::VecSession::size)
        .def_property_readonly("threads", &vdsim::VecSession::threads,
             "Worker threads incl. the calling thread.")
        .def("at", &vdsim::VecSession::at, py::arg("index"),
             py::return_value_policy::reference_internal,
             "Borrow env i as a SimSession (do NOT tick it while tick() runs).")
        .def("set_inputs",
             py::overload_cast<const std::vector<vdsim::CmdL4>&>(
                 &vdsim::VecSession::set_inputs),
             py::arg("commands"),
             "Latch one CmdL4 per env (a list of length 1 broadcasts).")
        .def("set_inputs",
             py::overload_cast<const std::vector<vdsim::CmdL5>&>(
                 &vdsim::VecSession::set_inputs),
             py::arg("commands"),
             "Latch one CmdL5 (ax target + wheel steer) per env; each env's "
             "cascade PI turns it into pedals (a list of length 1 broadcasts).")
        .def("set_input_all", &vdsim::VecSession::set_input_all, py::arg("command"))
        .def("reset_all", &vdsim::VecSession::reset_all, py::arg("states"),
             py::arg("settle") = false,
             "Reset each env (a list of length 1 broadcasts); settle=True drops "
             "each spawn pose onto the ground first.")
        .def("tick", &vdsim::VecSession::tick_all,
             py::arg("dt"), py::arg("repeat") = 1,
             py::call_guard<py::gil_scoped_release>(),
             "Advance every env by `repeat` ticks of dt on the pool. Releases "
             "the GIL, so this is the only call that scales with cores.")
        .def("reset_subset", &vdsim::VecSession::reset_subset,
             py::arg("indices"), py::arg("states"), py::arg("settle") = false,
             "Reset only the listed envs (RL auto-reset after done).")
        .def("set_seeds", &vdsim::VecSession::set_seeds, py::arg("seeds"),
             "Per-env seeds (a list of length 1 means seed, seed+1, ...).")
        .def("set_randomizations", &vdsim::VecSession::set_randomizations,
             py::arg("specs"),
             "Per-env DomainRandomization (a list of length 1 broadcasts).")
        .def("set_actuators", &vdsim::VecSession::set_actuators,
             py::arg("actuators"),
             "Per-env ActuatorParams swap, effective immediately and keeping "
             "actuator memory (a list of length 1 broadcasts).")
        .def("set_cascade_gains", &vdsim::VecSession::set_cascade_gains,
             py::arg("gains"),
             "Per-env CascadeGains swap, keeping controller memory (a list of "
             "length 1 broadcasts).")
        .def("actuators", &vdsim::VecSession::actuators,
             "The ActuatorParams currently in force on each env.")
        .def("set_obs_fields", &vdsim::VecSession::set_obs_fields, py::arg("fields"),
             "Declare the flat observation layout; a bare per-wheel name "
             "expands to 4 columns (FL FR RL RR), 'slip_ratio.2' picks one.")
        .def_property_readonly("obs_dim", &vdsim::VecSession::obs_dim)
        .def("set_term_spec", &vdsim::VecSession::set_term_spec, py::arg("spec"))
        .def("advance",
             [](vdsim::VecSession& v, double dt, int repeat,
                py::array_t<float, py::array::c_style> obs,
                py::array_t<std::int32_t, py::array::c_style> term) {
                 float*        op = nullptr;
                 std::int32_t* tp = nullptr;
                 if (obs.size() > 0) {
                     if (obs.ndim() != 2 ||
                         static_cast<std::size_t>(obs.shape(0)) != v.size() ||
                         static_cast<std::size_t>(obs.shape(1)) != v.obs_dim())
                         throw std::invalid_argument(
                             "advance: obs must be a (num_envs, obs_dim) float32 array");
                     op = obs.mutable_data();
                 }
                 if (term.size() > 0) {
                     if (term.ndim() != 1 ||
                         static_cast<std::size_t>(term.shape(0)) != v.size())
                         throw std::invalid_argument(
                             "advance: term must be a (num_envs,) int32 array");
                     tp = term.mutable_data();
                 }
                 py::gil_scoped_release nogil;
                 v.advance(dt, repeat, op, tp);
             },
             py::arg("dt"), py::arg("repeat"), py::arg("obs"), py::arg("term"),
             "Tick every env `repeat` times (stopping early on termination), "
             "then write its obs row and reason code in place. Zero-copy: the "
             "caller owns both buffers. GIL released.")
        .def("observe",
             [](const vdsim::VecSession& v,
                py::array_t<float, py::array::c_style> obs) {
                 if (obs.ndim() != 2 ||
                     static_cast<std::size_t>(obs.shape(0)) != v.size() ||
                     static_cast<std::size_t>(obs.shape(1)) != v.obs_dim())
                     throw std::invalid_argument(
                         "observe: obs must be a (num_envs, obs_dim) float32 array");
                 float* op = obs.mutable_data();
                 py::gil_scoped_release nogil;
                 v.observe(op);
             },
             py::arg("obs"), "Fill the obs buffer without stepping (after reset).")
        .def("snapshots", &vdsim::VecSession::snapshots,
             "One SessionSnapshot per env (R8).")
        .def("restore", &vdsim::VecSession::restore, py::arg("snapshots"),
             "Restore every env (a list of length 1 broadcasts).")
        .def("restore_subset", &vdsim::VecSession::restore_subset,
             py::arg("indices"), py::arg("snapshots"))
        .def("states", &vdsim::VecSession::states)
        .def("outputs", &vdsim::VecSession::outputs);

    // Factory: N identical flat-ground sessions + a persistent worker pool.
    // threads<=0 -> hardware_concurrency (capped at num_envs).
    m.def("solver_substep_clamp_count", &vdsim::solver_substep_clamp_count,
          "Times the solver had to integrate with h > max_substep_dt because "
          "max_substeps was too low (see SolverParams).");
    m.def("reset_solver_substep_clamp_count", &vdsim::reset_solver_substep_clamp_count,
          "Zero the substep clamp counter.");

    m.def("make_vec_session",
          [](int num_envs, const vdsim::VehicleParams& vp, const vdsim::TireSetup& tp,
             const std::string& level, double sensor_delay_s, double mu,
             double nominal_dt, const vdsim::ActuatorParams& actuator,
             const vdsim::SolverParams& solver, const vdsim::SensorParams& sensors,
             double mu_right, double mu_boundary_y, double grade, double bank,
             double rough_amp, double rough_wavelength, int iso_class,
             int threads, unsigned ground_seed, double psd_gd_n0,
             double psd_waviness, double psd_n_break, double psd_waviness_high,
             double psd_n_min, double psd_n_max, const std::vector<double>& psd_n,
             const std::vector<double>& psd_gd) {
              if (num_envs < 1)
                  throw std::invalid_argument("make_vec_session: num_envs must be >= 1");
              // RL on L5 has not been validated (observation layout, solver
              // resolution, reset); refuse it until a work order opens it.
              if (level == "L5")
                  throw std::invalid_argument(
                      "L5 is not supported in VecSession yet");
              std::vector<std::unique_ptr<vdsim::SimSession>> v;
              v.reserve(static_cast<std::size_t>(num_envs));
              for (int i = 0; i < num_envs; ++i)
                  v.push_back(build_ground_session(
                      vp, tp, level, sensor_delay_s, mu, nominal_dt, actuator,
                      solver, sensors, mu_right, mu_boundary_y, grade, bank,
                      rough_amp, rough_wavelength, iso_class,
                      ground_seed + static_cast<unsigned>(i), psd_gd_n0,
                      psd_waviness, psd_n_break, psd_waviness_high, psd_n_min,
                      psd_n_max, psd_n, psd_gd));
              return std::make_unique<vdsim::VecSession>(std::move(v), threads);
          },
          py::arg("num_envs"), py::arg("vehicle"), py::arg("tire"),
          py::arg("level") = "L2",
          py::arg("sensor_delay_s") = 0.0, py::arg("mu") = 1.0,
          py::arg("nominal_dt") = 0.005,
          py::arg("actuator") = vdsim::ActuatorParams{},
          py::arg("solver") = vdsim::SolverParams{},
          py::arg("sensors") = vdsim::SensorParams{},
          py::arg("mu_right") = -1.0, py::arg("mu_boundary_y") = 0.0,
          py::arg("grade") = 0.0, py::arg("bank") = 0.0,
          py::arg("rough_amp") = 0.0, py::arg("rough_wavelength") = 4.0,
          py::arg("iso_class") = -1, py::arg("threads") = 0,
          py::arg("ground_seed") = 1u,
          // General PSD road, env i seeded ground_seed + i: psd_n/psd_gd table
          // (both non-empty) or analytic psd_gd_n0 > 0; see make_sim_session_psd.
          py::arg("psd_gd_n0") = -1.0, py::arg("psd_waviness") = 2.0,
          py::arg("psd_n_break") = 0.0, py::arg("psd_waviness_high") = 2.0,
          py::arg("psd_n_min") = 0.011, py::arg("psd_n_max") = 4.0,
          py::arg("psd_n") = std::vector<double>{},
          py::arg("psd_gd") = std::vector<double>{});

    // Build a SimSession on a heightmap terrain (2D array h[ny][nx]). Per-wheel
    // bilinear height + gradient normal -> slope-gravity works on arbitrary
    // terrain (Blender mesh baked to a heightmap).
    m.def("make_sim_session_heightmap",
          [](const vdsim::VehicleParams& vp, const vdsim::TireSetup& tp,
             const std::string& level,
             py::array_t<double, py::array::c_style | py::array::forcecast> arr,
             double x0, double y0, double dx, double dy, double mu,
             double nominal_dt, const vdsim::SolverParams& solver) {
              auto info = arr.request();
              if (info.ndim != 2)
                  throw std::runtime_error("heightmap must be a 2D array [ny][nx]");
              const int ny = (int)info.shape[0], nx = (int)info.shape[1];
              const double* p = static_cast<double*>(info.ptr);
              std::vector<double> h(p, p + (size_t)nx * ny);
              std::unique_ptr<vdsim::IVehicleDynamics> dyn =
                  vdsim::create_dynamics_for_level(level);
              vdsim::SimConfig cfg; cfg.nominal_dt = nominal_dt;
              return std::make_unique<vdsim::SimSession>(
                  std::move(dyn),
                  vdsim::create_heightmap_ground(std::move(h), nx, ny, x0, y0, dx, dy, mu),
                  vp, tp, solver, cfg);
          },
          py::arg("vehicle"), py::arg("tire"), py::arg("level"), py::arg("heightmap"),
          py::arg("x0") = 0.0, py::arg("y0") = 0.0, py::arg("dx") = 1.0,
          py::arg("dy") = 1.0, py::arg("mu") = 1.0, py::arg("nominal_dt") = 0.005,
          py::arg("solver") = vdsim::SolverParams{});

    // Session on a PSD road. Analytic Gd0/waviness(/dual-slope), or a measured
    // (n, Gd) table when both n and gd are non-empty.
    m.def("make_sim_session_psd",
          [](const vdsim::VehicleParams& vp, const vdsim::TireSetup& tp,
             const std::string& level, double gd_n0, double waviness,
             double n_break, double waviness_high, double n_min, double n_max,
             double mu, std::vector<double> n, std::vector<double> gd,
             double nominal_dt, const vdsim::SolverParams& solver, unsigned seed) {
              std::unique_ptr<vdsim::IVehicleDynamics> dyn =
                  vdsim::create_dynamics_for_level(level);
              std::unique_ptr<vdsim::IContactProvider> ground =
                  (!n.empty() && n.size() == gd.size())
                  ? vdsim::create_psd_ground_table(0.0, mu, std::move(n), std::move(gd),
                                                   n_min, n_max, seed)
                  : vdsim::create_psd_ground(0.0, mu, gd_n0, waviness, n_break,
                                             waviness_high, n_min, n_max, seed);
              vdsim::SimConfig cfg; cfg.nominal_dt = nominal_dt;
              return std::make_unique<vdsim::SimSession>(
                  std::move(dyn), std::move(ground), vp, tp, solver, cfg);
          },
          py::arg("vehicle"), py::arg("tire"), py::arg("level") = "L3",
          py::arg("gd_n0") = 256e-6, py::arg("waviness") = 2.0,
          py::arg("n_break") = 0.0, py::arg("waviness_high") = 2.0,
          py::arg("n_min") = 0.011, py::arg("n_max") = 4.0, py::arg("mu") = 1.0,
          py::arg("n") = std::vector<double>{}, py::arg("gd") = std::vector<double>{},
          py::arg("nominal_dt") = 0.005, py::arg("solver") = vdsim::SolverParams{},
          py::arg("seed") = 1u);

    py::class_<vdsim::FrictionMapConfig>(m, "FrictionMapConfig")
        .def(py::init<>())
        .def_readwrite("z", &vdsim::FrictionMapConfig::z)
        .def_readwrite("base_mu", &vdsim::FrictionMapConfig::base_mu)
        .def_readwrite("x_bands", &vdsim::FrictionMapConfig::x_bands)
        .def_readwrite("polygons", &vdsim::FrictionMapConfig::polygons)
        .def_readwrite("blend_distance", &vdsim::FrictionMapConfig::blend_distance);

    py::class_<vdsim::DirectControlSessionOptions>(m, "DirectControlSessionOptions")
        .def(py::init<>())
        .def_readwrite("friction", &vdsim::DirectControlSessionOptions::friction)
        .def_readwrite("nominal_dt", &vdsim::DirectControlSessionOptions::nominal_dt)
        .def_readwrite("level", &vdsim::DirectControlSessionOptions::level)
        .def_readwrite("actuator", &vdsim::DirectControlSessionOptions::actuator)
        .def_readwrite("drive_torque_ref", &vdsim::DirectControlSessionOptions::drive_torque_ref)
        .def_readwrite("brake_torque_ref", &vdsim::DirectControlSessionOptions::brake_torque_ref);

    m.def("make_direct_control_session",
          [](const vdsim::VehicleParams& vp, const vdsim::TireSetup& ts,
             const vdsim::SolverParams& solver,
             const vdsim::DirectControlSessionOptions& opts) {
              return vdsim::make_direct_control_session(vp, ts, solver, opts);
          },
          py::arg("vehicle"), py::arg("tire_setup"),
          py::arg("solver") = vdsim::SolverParams{},
          py::arg("options") = vdsim::DirectControlSessionOptions{});

    m.def("make_vla_plant_session",
          [](const vdsim::VehicleParams& vp, const vdsim::TireParams& tp,
             double z, double base_mu,
             std::vector<std::tuple<double, double, double>> patches,
             std::vector<vdsim::PolygonMuPatch> poly_patches,
             double blend_distance,
             const vdsim::SolverParams& solver, double nominal_dt) {
              vdsim::DirectControlSessionOptions opts;
              opts.nominal_dt = nominal_dt;
              opts.friction.z = z;
              opts.friction.base_mu = base_mu;
              opts.friction.x_bands = std::move(patches);
              opts.friction.polygons = std::move(poly_patches);
              opts.friction.blend_distance = blend_distance;
              return vdsim::make_direct_control_session(
                  vp, vdsim::TireSetup(tp), solver, opts);
          },
          py::arg("vehicle"), py::arg("tire"),
          py::arg("z") = 0.0, py::arg("base_mu") = 1.0,
          py::arg("patches") = std::vector<std::tuple<double, double, double>>{},
          py::arg("poly_patches") = std::vector<vdsim::PolygonMuPatch>{},
          py::arg("blend_distance") = 1.0,
          py::arg("solver") = vdsim::SolverParams{},
          py::arg("nominal_dt") = 0.001);
}
