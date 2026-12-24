#include "orbital_c99.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

int main(void) {
    OrbShipState ship;
    OrbArena arena;
    orbital_init_binary_slalom(&ship, &arena);

    OrbCmd cmd = {
        .main_throttle = 0.65f,
        .gimbal_des = {0.04f, -0.02f},
        .wheel_torque = {2.0f, -1.5f, 0.8f},
        .rcs_bits = (1u << 0) | (1u << 6)
    };

    float t = 0.0f;
    const float dt = 0.01f;
    for (int i = 0; i < 500; ++i) {
        orbital_step_rk4(&ship, &cmd, &arena, t, dt);
        t += dt;
        assert(!isnan(ship.pos.x) && !isnan(ship.vel.x) && !isnan(ship.quat.w));
        float qnorm = sqrtf(ship.quat.x * ship.quat.x + ship.quat.y * ship.quat.y +
                            ship.quat.z * ship.quat.z + ship.quat.w * ship.quat.w);
        assert(fabsf(qnorm - 1.0f) < 1e-4f);
    }

    printf("test_orbital_c99 PASSED: t=%.2fs pos=(%.2f, %.2f, %.2f) fuel=%.2fkg gates=%u score=%.1f\n",
           t, ship.pos.x, ship.pos.y, ship.pos.z, ship.fuel_kg, ship.gates_cleared, ship.score);
    return 0;
}
