// Apply the two historical servo hypotheses after MJCF compilation.
// This tool has no policy, hardware transport, or access to the expected results.
#include <mujoco/mujoco.h>
#include <array>
#include <filesystem>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>

int main(int argc, char** argv) {
    try {
        if (argc != 4 || mj_version() != mjVERSION_HEADER || mj_version() != 4002000)
            throw std::runtime_error("Expected MuJoCo 4.2.0, MODE, scene.xml and model.mjb");
        const std::string mode = argv[1];
        if (mode != "light" && mode != "strong") throw std::runtime_error("Unexpected servo hypothesis");
        if (std::filesystem::exists(argv[3])) throw std::runtime_error("Refusing to overwrite model");
        char error[1024] = {};
        std::unique_ptr<mjModel, decltype(&mj_deleteModel)> m(
            mj_loadXML(argv[2], nullptr, error, sizeof(error)), mj_deleteModel);
        if (!m) throw std::runtime_error(error);
        if (m->nu != 6 || m->nbody < 11 || m->nsite != 2 || m->opt.timestep != .001)
            throw std::runtime_error("Unexpected stock topology");
        const double ratio = .47;
        const std::array<const char*, 6> motor = {
            "shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"
        };
        for (int i = 0; i < 6; ++i) {
            int j = m->actuator_trnid[2*i];
            if (j != 2*i || mj_name2id(m.get(), mjOBJ_JOINT, motor[i]) != j
                         || mj_name2id(m.get(), mjOBJ_ACTUATOR, motor[i]) != i)
                throw std::runtime_error("Joint / gripper mapping mismatch");
            int v = m->jnt_dofadr[j];
            m->actuator_gainprm[i*mjNGAIN] = 1;
            for (int k = 0; k < mjNBIAS; ++k) m->actuator_biasprm[i*mjNBIAS+k] = 0;
            m->actuator_ctrllimited[i] = 0;
            m->dof_frictionloss[v] = .11;
            if (mode == "strong") {
                m->dof_damping[v] *= 1 / ratio;
                for (int k = 0; k < 2; ++k) m->actuator_forcerange[2*i+k] *= 1 / ratio;
            }
        }
        if (mode == "light") {
            for (auto name : {"shoulder", "upper_arm", "lower_arm", "wrist", "gripper",
                              "moving_jaw_so101_v1", "socket_jaw", "socket_pad"}) {
                int b = mj_name2id(m.get(), mjOBJ_BODY, name);
                if (b < 2 || b >= 10) throw std::runtime_error("Unexpected link mapping");
                m->body_mass[b] *= ratio;
                for (int i = 0; i < 3; ++i) m->body_inertia[3*b+i] *= ratio;
            }
            std::unique_ptr<mjData, decltype(&mj_deleteData)> d(mj_makeData(m.get()), mj_deleteData);
            if (!d) throw std::runtime_error("Unable to allocate model state");
            mj_setConst(m.get(), d.get());
        }
        mj_saveModel(m.get(), argv[3], nullptr, 0);
        if (std::filesystem::file_size(argv[3]) != static_cast<size_t>(mj_sizeModel(m.get())))
            throw std::runtime_error("Incomplete model write");
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "Scene compiler error: " << e.what() << '\n';
        return 1;
    }
}
