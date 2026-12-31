/* Public upstream model only. No calibration, target trajectory or devices. */
#include <mujoco/mujoco.h>
#include <math.h>
#include <stdio.h>

int main(int argc, char **argv) {
    if (argc != 2 || mj_version() != mjVERSION_HEADER) return 1;
    char error[1024] = {0};
    mjModel *m = mj_loadXML(argv[1], NULL, error, sizeof error);
    if (!m) {
        fprintf(stderr, "%s\n", error);
        return 2;
    }
    const char *names[] = {"shoulder_pan", "shoulder_lift", "elbow_flex",
                           "wrist_flex", "wrist_roll", "gripper"};
    int ok = m->nq == 6 && m->nv == 6 && m->nu == 6;
    for (int i = 0; i < 6 && ok; i++) {
        int j = mj_name2id(m, mjOBJ_JOINT, names[i]);
        int a = mj_name2id(m, mjOBJ_ACTUATOR, names[i]);
        ok = j == i && a == i && m->actuator_trnid[2*a] == j;
    }
    mjData *d = mj_makeData(m);
    if (!d) ok = 0;
    for (int step = 1; step <= 100 && ok; step++) {
        mj_step(m, d);
        ok = isfinite(d->time) && fabs(d->time - step * m->opt.timestep) < 1e-9;
        for (int i = 0; i < 6 && ok; i++)
            ok = isfinite(d->qpos[i]) && isfinite(d->qvel[i]) && isfinite(d->actuator_force[i]);
    }
    if (ok) printf("MuJoCo %s, stock joints and gripper verified, 100 simulation steps\n",
                   mj_versionString());
    if (d) mj_deleteData(d);
    mj_deleteModel(m);
    return ok ? 0 : 3;
}
